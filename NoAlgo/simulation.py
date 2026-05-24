"""
simulation.py — Orchestration layer.

VehicleTracker : collects per-vehicle emissions/speed/wait into CorridorMetrics.
SimulationRunner: coordinates the main sim loop, wiring all components together.
"""
from __future__ import annotations

from typing import Dict, Optional, Tuple

import traci

from sim_logger import CorridorMetrics, save_phase_log, METRICS_INTERVAL

from config import (
    ScenarioConfig, SUMO_CFG, GRIDLOCK_CFG,
)
from state_estimators import StateEstimator
from traffic_light import TLSController
from mpc_controllers import (
    UpperMPC, UpperMPCGridlock,
    LowerMPCSimple, LowerMPCGridlock,
    GridlockDetector,
)


# ── VehicleTracker ────────────────────────────────────────────────────────────────

class VehicleTracker:
    """
    Handles the per-vehicle TraCI data collection loop.
    Extracted from the main loop to satisfy SRP:
      on_departed  → register new vehicles
      on_step      → collect emissions, speed, stop events
      on_arrived   → finalize travel stats into CorridorMetrics
    """

    def __init__(self, metrics: CorridorMetrics) -> None:
        self._metrics = metrics
        self._depart_times:     Dict[str, float]               = {}
        self._prev_speeds:      Dict[str, float]               = {}
        self._last_known_stats: Dict[str, Tuple[float, float]] = {}

    def on_departed(self, t: float) -> None:
        for veh_id in traci.simulation.getDepartedIDList():
            self._depart_times[veh_id]     = t
            self._prev_speeds[veh_id]      = 0.0
            self._last_known_stats[veh_id] = (0.0, 0.0)

    def on_step(self) -> None:
        m = self._metrics
        for veh_id in traci.vehicle.getIDList():
            try:
                spd = traci.vehicle.getSpeed(veh_id)

                prev = self._prev_speeds.get(veh_id, spd)
                if prev >= 0.1 > spd:
                    m.total_stops += 1
                self._prev_speeds[veh_id] = spd

                co2_val  = traci.vehicle.getCO2Emission(veh_id)
                nox_val  = traci.vehicle.getNOxEmission(veh_id)
                pmx_val  = traci.vehicle.getPMxEmission(veh_id)
                co_val   = traci.vehicle.getCOEmission(veh_id)
                hc_val   = traci.vehicle.getHCEmission(veh_id)
                fuel_val = traci.vehicle.getFuelConsumption(veh_id)

                m.add_step_vehicle(spd, co2_val)
                if nox_val  > 0: m.nox_mg  += nox_val
                if pmx_val  > 0: m.pmx_mg  += pmx_val
                if co_val   > 0: m.co_mg   += co_val
                if hc_val   > 0: m.hc_mg   += hc_val
                if fuel_val > 0: m.fuel_mg += fuel_val

                self._last_known_stats[veh_id] = (
                    traci.vehicle.getTimeLoss(veh_id),
                    traci.vehicle.getAccumulatedWaitingTime(veh_id),
                )
            except traci.TraCIException:
                pass

    def on_arrived(self, t: float) -> None:
        for veh_id in traci.simulation.getArrivedIDList():
            if veh_id in self._depart_times:
                loss, wait = self._last_known_stats.get(veh_id, (0.0, 0.0))
                self._metrics.record_vehicle(t - self._depart_times[veh_id], loss, wait)
            self._depart_times.pop(veh_id, None)
            self._prev_speeds.pop(veh_id, None)
            self._last_known_stats.pop(veh_id, None)


# ── SimulationRunner ──────────────────────────────────────────────────────────────

class SimulationRunner:
    """
    Wires together all components and runs the main simulation loop.
    Feature flags in ScenarioConfig determine which controllers are active.

    Scenarios:
      NoAlgo        → passive logging only (no control)
      OffsetOnly    → UpperMPC (standard)
      OffsetSplit   → UpperMPC (standard) + LowerMPCSimple
      Gridlock      → UpperMPCGridlock + LowerMPCGridlock + GridlockDetector
                      + offset-freeze hysteresis
    """

    def __init__(self, cfg: ScenarioConfig) -> None:
        self._cfg       = cfg
        self._metrics   = CorridorMetrics()
        self._tracker   = VehicleTracker(self._metrics)
        self._estimator = StateEstimator(cfg)
        self._tls       = TLSController(cfg)

        self._upper_mpc:  Optional[UpperMPC]        = None
        self._lower_mpc:  Optional[LowerMPCSimple]  = None
        self._gridlock:   Optional[GridlockDetector] = None
        self._offset_enabled: bool = True

        if cfg.enable_upper_mpc:
            self._upper_mpc = (
                UpperMPCGridlock(cfg) if cfg.upper_mpc_variant == "gridlock"
                else UpperMPC(cfg)
            )

        if cfg.enable_lower_mpc:
            self._lower_mpc = (
                LowerMPCGridlock(cfg) if cfg.lower_mpc_variant == "gridlock"
                else LowerMPCSimple(cfg)
            )

        if cfg.enable_gridlock:
            self._gridlock = GridlockDetector(GRIDLOCK_CFG)

    # ── Public entry point ────────────────────────────────────────────────────────

    def run(self, output_dir: str = ".") -> None:
        cfg = self._cfg
        traci.start([SUMO_CFG.binary, "-c", SUMO_CFG.cfg_file, "--no-step-log"])

        self._print_init_banner()

        last_upper_t   = -cfg.upper_interval
        last_lower_t   = -cfg.lower_interval
        last_metrics_t = -METRICS_INTERVAL

        while traci.simulation.getMinExpectedNumber() > 0:
            traci.simulationStep()
            t = traci.simulation.getTime()

            # ── 1. Vehicle tracking (every step) ─────────────────────────────────
            self._tracker.on_departed(t)
            self._tracker.on_step()
            self._tracker.on_arrived(t)

            # ── 2. Queue update + metrics snapshot ───────────────────────────────
            est = self._estimator
            tls = self._tls

            est.update_queues()
            self._metrics.update_queues_per_step(est.raw_queues)
            if t - last_metrics_t >= METRICS_INTERVAL:
                last_metrics_t = t
                self._metrics.record_interval_snapshot(t)

            # ── 3. NoAlgo branch: passive TLS logging, no control ────────────────
            if not cfg.enable_upper_mpc:
                tls.read_and_log_passive(t)
                continue   # skip all control logic

            # ── 4. Speed + flow accumulators (every step) ────────────────────────
            est.update_speeds()
            est.update_flow_accumulators()

            # ── 5. Phase-edge detection (for MPC timing anchors) ─────────────────
            tls.detect_phase_edges(t)

            # ── 6. Offset-freeze hysteresis (Gridlock scenario only) ──────────────
            if cfg.enable_offset_freeze:
                self._update_offset_freeze(t)

            # ── 7. Upper MPC ──────────────────────────────────────────────────────
            if (self._upper_mpc is not None
                    and t - last_upper_t >= cfg.upper_interval
                    and tls.t_jab_green_start is not None
                    and tls.t_jas_green_start is not None
                    and self._offset_enabled):
                last_upper_t = t
                target_off, J_up = self._upper_mpc.optimize(
                    ema_speed=est.ema_speed,
                    ema_queue=est.ema_queue,
                    splits=tls.splits,
                    flow_we=float(est.flow_acc["WE"]),
                    flow_ew=float(est.flow_acc["EW"]),
                    t_jab_green=tls.t_jab_green_start,
                    t_jas_green=tls.t_jas_green_start,
                )
                est.reset_flow_acc()
                tls.schedule_offsets(target_off)
                print(f"[{t:.0f}s] Upper MPC: J={J_up:.3f}  "
                      f"Jam={target_off['Jam']:.1f}  Jas={target_off['Jas']:.1f}")

            # ── 8. Lower MPC ──────────────────────────────────────────────────────
            if self._lower_mpc is not None and t - last_lower_t >= cfg.lower_interval:
                elapsed      = t - last_lower_t
                last_lower_t = t

                est.update_ema_queues_interval()
                est.update_ema_inflow(elapsed)

                best_sp, J_lo = self._lower_mpc.optimize(
                    ema_queue=est.ema_queue,
                    ema_inflow=est.ema_inflow,
                    prev_splits=tls.splits,
                    min_green=cfg.min_green,
                )

                # Gridlock override: clamp Jam green to prevent deadlock
                if self._gridlock is not None:
                    self._gridlock.update(t)
                    if self._gridlock.active:
                        best_sp = dict(best_sp)
                        best_sp["Jam"] = cfg.min_green

                tls.schedule_splits(best_sp)
                q_jab = est.ema_queue.get("Jab_WE", 0) + est.ema_queue.get("Jab_EW", 0)
                print(f"[{t:.0f}s] Lower MPC: J={J_lo:.3f} | Jab queues={q_jab:.1f} veh")

            # ── 9. Commit pending plans at cycle boundary ─────────────────────────
            tls.commit_pending(t)

            # ── 10. Drive TLS signals + log phase transitions ─────────────────────
            tls.drive_and_log(t)

        traci.close()
        self._metrics.final_report(
            scenario_name=cfg.name,
            output_dir=output_dir,
            verbose=cfg.verbose_report,
        )
        save_phase_log(tls.phase_log, output_dir=output_dir)

    # ── Internal helpers ──────────────────────────────────────────────────────────

    def _update_offset_freeze(self, t: float) -> None:
        """Apply hysteresis on offset-enable flag based on corridor speed."""
        avg_spd = self._estimator.avg_corridor_speed()
        cfg_gl  = GRIDLOCK_CFG
        if self._offset_enabled and avg_spd < cfg_gl.freeze_speed_off:
            self._offset_enabled = False
            print(f"[{t:.0f}s OFFSET FROZEN]  {avg_spd * 3.6:.1f} km/h")
        elif not self._offset_enabled and avg_spd > cfg_gl.freeze_speed_on:
            self._offset_enabled = True
            print(f"[{t:.0f}s OFFSET RESUMED] {avg_spd * 3.6:.1f} km/h")

    def _print_init_banner(self) -> None:
        cfg = self._cfg
        n_up = len(list(cfg.upper_deltas)) ** 2 if cfg.enable_upper_mpc else 0
        n_lo = len(list(cfg.lower_deltas)) ** 3 if cfg.enable_lower_mpc else 0
        print(
            f"[INIT] scenario={cfg.name}  C={self._tls.C}s  "
            f"upper_candidates={n_up}  lower_candidates={n_lo}"
        )

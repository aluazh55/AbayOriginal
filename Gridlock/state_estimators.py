"""
state_estimators.py — Reads TraCI detector data, maintains EMA state estimates.
No control logic here — pure observation and filtering.
"""
from __future__ import annotations

from typing import Dict, List, Optional

import traci

from config import (
    ScenarioConfig, SPEED_DET, FLOW_DET, NETWORK,
)
from sim_logger import QUEUE_DET, get_queue_length


# ── Low-level TraCI helpers ───────────────────────────────────────────────────────

def _safe_mean_speed(det_id: str) -> Optional[float]:
    """Returns positive mean speed or None on error / stopped traffic."""
    try:
        s = float(traci.inductionloop.getLastStepMeanSpeed(det_id))
        return s if s > 0 else None
    except traci.TraCIException:
        return None


def _safe_veh_count(det_id: str) -> int:
    try:
        return int(traci.inductionloop.getLastStepVehicleNumber(det_id))
    except traci.TraCIException:
        return 0


def get_approach_speed(detector_ids: List[str], default_speed: float) -> float:
    """Mean speed across detectors; returns default when no valid readings."""
    speeds = [s for d in detector_ids if (s := _safe_mean_speed(d)) is not None]
    return sum(speeds) / len(speeds) if speeds else default_speed


def get_total_flow(detector_ids: List[str]) -> int:
    """Sum of last-step vehicle counts across detector list."""
    return sum(_safe_veh_count(d) for d in detector_ids)


# ── Inflow detector → movement mapping ───────────────────────────────────────────
_DET_TO_MOVEMENTS: Dict[str, List[str]] = {
    "BM_WE":      ["Jab_WE", "Jam_WE"],
    "MS_WE":      ["Jas_WE"],
    "MS_EW":      ["Jas_EW", "Jam_EW"],
    "BM_EW":      ["Jab_EW"],
    "Jas_NS_app": ["Jas_NS"],
    "Jas_SN_app": ["Jas_SN"],
}


class StateEstimator:
    """
    Maintains per-step EMA estimates of:
      - approach speeds  (ema_speed)
      - queue lengths    (ema_queue / raw_queues)
      - directional flow accumulators (flow_acc)
      - movement-level inflow EMA (ema_inflow) — used by LowerMPC
    """

    def __init__(self, cfg: ScenarioConfig) -> None:
        self._cfg = cfg
        vd = NETWORK.v_default

        self.ema_speed:  Dict[str, float] = {k: vd  for k in SPEED_DET}
        self.ema_queue:  Dict[str, float] = {k: 0.0 for k in QUEUE_DET}
        self.raw_queues: Dict[str, float] = {k: 0.0 for k in QUEUE_DET}
        self.flow_acc:   Dict[str, int]   = {"WE": 0, "EW": 0}
        self.ema_inflow: Dict[str, float] = dict(cfg.init_ema_inflow)

        # Accumulated counts between lower-MPC triggers (elapsed-mode only)
        self._inflow_acc: Dict[str, int] = {k: 0 for k in SPEED_DET}

    # ── Per-step updates (called every sim step) ──────────────────────────────────

    def update_speeds(self) -> None:
        """Update EMA of approach speeds from induction-loop detectors."""
        a  = self._cfg.ema_speed_a
        vd = NETWORK.v_default
        for key, dets in SPEED_DET.items():
            v = get_approach_speed(dets, vd)
            self.ema_speed[key] = a * v + (1 - a) * self.ema_speed[key]

    def update_queues(self) -> None:
        """
        Read raw queue lengths.
        If ema_queue_every_step=True (Gridlock), also update EMA immediately.
        """
        self.raw_queues = {k: get_queue_length(v) for k, v in QUEUE_DET.items()}
        if self._cfg.ema_queue_every_step:
            a = self._cfg.ema_alpha
            for k in QUEUE_DET:
                self.ema_queue[k] = a * self.raw_queues[k] + (1 - a) * self.ema_queue[k]

    def update_flow_accumulators(self) -> None:
        """Accumulate directional flow and per-detector inflow counts."""
        for direction, dets in FLOW_DET.items():
            self.flow_acc[direction] += get_total_flow(dets)
        for key, dets in SPEED_DET.items():
            self._inflow_acc[key] += get_total_flow(dets)

    # ── Interval updates (called on lower-MPC trigger) ────────────────────────────

    def update_ema_queues_interval(self) -> None:
        """
        Update queue EMA from last raw reading.
        No-op when ema_queue_every_step=True (already done per-step).
        """
        if self._cfg.ema_queue_every_step:
            return
        a = self._cfg.ema_alpha
        for k in QUEUE_DET:
            self.ema_queue[k] = a * self.raw_queues[k] + (1 - a) * self.ema_queue[k]

    def update_ema_inflow(self, elapsed: float) -> None:
        """
        Compute inflow EMA for LowerMPC.

        inflow_elapsed_mode=True  (Gridlock):
            raw = _inflow_acc[det] / elapsed  →  veh/s units
        inflow_elapsed_mode=False (OffsetSplit):
            raw = fresh_count × (C / lower_interval)  →  veh/cycle units
        """
        cfg = self._cfg
        a   = cfg.ema_flow_a
        C   = NETWORK.cycle

        for det_key, movement_keys in _DET_TO_MOVEMENTS.items():
            if cfg.inflow_elapsed_mode:
                raw = self._inflow_acc[det_key] / max(1.0, elapsed)
            else:
                raw = get_total_flow(SPEED_DET[det_key]) * (C / cfg.lower_interval)

            for mk in movement_keys:
                self.ema_inflow[mk] = a * raw + (1 - a) * self.ema_inflow[mk]

        # Reset accumulator regardless of mode
        for k in self._inflow_acc:
            self._inflow_acc[k] = 0

    def reset_flow_acc(self) -> None:
        """Clear directional flow accumulator after upper-MPC consumption."""
        self.flow_acc = {"WE": 0, "EW": 0}

    def avg_corridor_speed(self) -> float:
        """Mean instantaneous speed across all main-corridor approaches."""
        speeds: List[float] = []
        for key in ("BM_WE", "MS_WE", "MS_EW", "BM_EW"):
            for det_id in SPEED_DET[key]:
                s = _safe_mean_speed(det_id)
                if s is not None:
                    speeds.append(s)
        return sum(speeds) / len(speeds) if speeds else NETWORK.v_default

"""
mpc_controllers.py — Pure optimisation classes.
Each controller receives clean state data and returns optimal parameters.
No global variables, no TraCI calls (except GridlockDetector which reads lanearea).
"""
from __future__ import annotations

from itertools import product as iproduct
from typing import Dict, Tuple

import traci

from config import (
    ScenarioConfig, GridlockConfig, NETWORK,
    MOV_SAT, STORAGE, BETA_BM, BETA_MS, SAT_FLOW_SIMPLE,
)
from sim_logger import SAT_THR, QUEUE_DET


# ── Shared geometry helpers ────────────────────────────────────────────────────────

def _circ_dist(a: float, b: float, period: float) -> float:
    d = abs(a - b) % period
    return min(d, period - d)


def _formula_offsets(v_bm: float, v_ms: float, C: int) -> Tuple[float, float]:
    """Physics-based green-wave offset formula."""
    off_jam = (NETWORK.d_bm / v_bm) % C
    off_jas = (NETWORK.d_bm / v_bm + NETWORK.d_ms / v_ms) % C
    return off_jam, off_jas


def _predict_arrivals(t_green: float, v1: float, v2: float) -> Tuple[float, float]:
    arr1 = t_green + NETWORK.d_bm / v1
    arr2 = arr1    + NETWORK.d_ms / v2
    return arr1, arr2


def _clamp(v: float, lo: float, hi: float) -> int:
    return int(max(lo, min(hi, v)))


# ══════════════════════════════════════════════════════════════════════════════════
#  UPPER MPC — offset optimisation
# ══════════════════════════════════════════════════════════════════════════════════

class UpperMPC:
    """
    Standard upper-layer MPC.
    Minimises green-wave misalignment for WE + EW directions.
    Used by: OffsetOnly, OffsetSplit.
    """

    def __init__(self, cfg: ScenarioConfig) -> None:
        self._cfg = cfg
        self.C    = NETWORK.cycle

    def optimize(
        self,
        ema_speed:   Dict[str, float],
        ema_queue:   Dict[str, float],
        splits:      Dict[str, int],
        flow_we:     float,
        flow_ew:     float,
        t_jab_green: float,
        t_jas_green: float,
    ) -> Tuple[Dict[str, float], float]:
        C  = self.C
        W  = self._cfg.weights
        vd = NETWORK.v_default

        v_bm_we = ema_speed.get("BM_WE", vd)
        v_ms_we = ema_speed.get("MS_WE", vd)
        v_ms_ew = ema_speed.get("MS_EW", vd)

        total = flow_we + flow_ew + 1e-6
        w_we  = max(0.2, min(0.8, flow_we / total))
        w_ew  = 1.0 - w_we

        arr_jam_we, arr_jas_we = _predict_arrivals(t_jab_green, v_bm_we, v_ms_we)
        arr_jam_ew             = t_jas_green + NETWORK.d_ms / v_ms_ew

        jam_centre  = splits["Jam"] / 2.0
        jas_centre  = (132 - splits["Jas"]) + splits["Jas"] / 2.0
        base_jam, base_jas = _formula_offsets(v_bm_we, v_ms_we, C)

        spillback = max(0.0, ema_queue.get("Jas_WE", 0.0) + ema_queue.get("Jas_EW", 0.0) - SAT_THR)
        best_J, best_off = float("inf"), (base_jam, base_jas)

        for d_jam, d_jas in iproduct(self._cfg.upper_deltas, self._cfg.upper_deltas):
            off_jam = (base_jam + d_jam) % C
            off_jas = (base_jas + d_jas) % C

            miss_jam_we = _circ_dist((arr_jam_we - off_jam) % C, jam_centre, C)
            miss_jas_we = _circ_dist((arr_jas_we - off_jas) % C, jas_centre, C)
            miss_jam_ew = _circ_dist((arr_jam_ew - off_jam) % C, jam_centre, C)

            J = (W.w_align * (w_we * (miss_jam_we + miss_jas_we) + w_ew * miss_jam_ew)
                 + W.w_spillback_u * spillback)

            if J < best_J:
                best_J, best_off = J, (off_jam, off_jas)

        return {"Jab": 0.0, "Jam": best_off[0], "Jas": best_off[1]}, best_J


class UpperMPCGridlock(UpperMPC):
    """
    Extended upper MPC with:
      - full bi-directional cost (adds Jab EW miss term)
      - spillback-biased directional weights
      - spillback penalty added after search loop
    Used by: Gridlock scenario.
    """

    def optimize(
        self,
        ema_speed:   Dict[str, float],
        ema_queue:   Dict[str, float],
        splits:      Dict[str, int],
        flow_we:     float,
        flow_ew:     float,
        t_jab_green: float,
        t_jas_green: float,
    ) -> Tuple[Dict[str, float], float]:
        C  = self.C
        W  = self._cfg.weights
        vd = NETWORK.v_default

        v_bm_we = ema_speed.get("BM_WE", vd)
        v_ms_we = ema_speed.get("MS_WE", vd)
        v_ms_ew = ema_speed.get("MS_EW", vd)
        v_bm_ew = ema_speed.get("BM_EW", vd)

        total = flow_we + flow_ew + 1e-6
        w_we  = max(0.2, min(0.8, flow_we / total))
        w_ew  = 1.0 - w_we

        arr_jam_we, arr_jas_we = _predict_arrivals(t_jab_green, v_bm_we, v_ms_we)

        jam_centre       = splits["Jam"] / 2.0
        jas_centre       = (132 - splits["Jas"]) + splits["Jas"] / 2.0
        jab_centre_ew    = 121.0
        jas_phase9_local = 132.0 - splits["Jas"]
        base_jam, base_jas = _formula_offsets(v_bm_we, v_ms_we, C)

        spillback = max(0.0, ema_queue.get("Jas_WE", 0.0) + ema_queue.get("Jas_EW", 0.0) - SAT_THR)
        if spillback > 0:
            spill_bias = min(0.3, 0.1 * spillback / SAT_THR)
            w_we = min(0.95, w_we + spill_bias)
            w_ew = 1.0 - w_we

        best_J, best_off = float("inf"), (base_jam, base_jas)

        for d_jam, d_jas in iproduct(self._cfg.upper_deltas, self._cfg.upper_deltas):
            off_jam = (base_jam + d_jam) % C
            off_jas = (base_jas + d_jas) % C

            miss_jam_we     = _circ_dist((arr_jam_we  - off_jam) % C, jam_centre, C)
            miss_jas_we     = _circ_dist((arr_jas_we  - off_jas) % C, jas_centre, C)
            arr_jam_ew_pred = off_jas + jas_phase9_local + NETWORK.d_ms / v_ms_ew
            arr_jab_ew_pred = arr_jam_ew_pred + NETWORK.d_bm / v_bm_ew
            miss_jam_ew     = _circ_dist((arr_jam_ew_pred - off_jam) % C, jam_centre, C)
            miss_jab_ew     = _circ_dist(arr_jab_ew_pred % C, jab_centre_ew, C)

            J = W.w_align * (w_we * (miss_jam_we + miss_jas_we) +
                             w_ew * (miss_jam_ew + miss_jab_ew))
            if J < best_J:
                best_J, best_off = J, (off_jam, off_jas)

        best_J += W.w_spillback_u * spillback
        return {"Jab": 0.0, "Jam": best_off[0], "Jas": best_off[1]}, best_J


# ══════════════════════════════════════════════════════════════════════════════════
#  LOWER MPC — split optimisation
# ══════════════════════════════════════════════════════════════════════════════════

class LowerMPCSimple:
    """
    Lower-layer MPC with simplified single-lane saturation model.
    - Service per junction: SAT_FLOW_SIMPLE × g_eff  (scalar, not per-movement)
    - Inflow units: veh/cycle
    - Delay uses raw splits (not g_eff) for red-fraction
    Used by: OffsetSplit scenario.
    """

    def __init__(self, cfg: ScenarioConfig) -> None:
        self._cfg = cfg
        self.C    = NETWORK.cycle

    def _queue_predict(
        self,
        q0:      Dict[str, float],
        inflow:  Dict[str, float],
        splits:  Dict[str, int],
    ) -> Tuple[Dict[str, float], Dict[str, float], float]:
        cfg       = self._cfg
        C         = self.C
        tls_ids   = ("Jab", "Jam", "Jas")
        q         = dict(q0)
        cum_delay: Dict[str, float] = {tl: 0.0 for tl in tls_ids}
        cum_sb    = 0.0

        for _ in range(cfg.mpc_horizon):
            g_eff = {tl: max(0.0, splits[tl] - cfg.lost_time[tl]) for tl in tls_ids}
            out   = {tl: SAT_FLOW_SIMPLE * g_eff[tl] for tl in tls_ids}

            jas_ns_eff = max(0.0, (74 - splits["Jas"]) - cfg.lost_time["Jas"])
            out_ns     = SAT_FLOW_SIMPLE * jas_ns_eff

            demand = {
                "Jab_WE": inflow.get("Jab_WE", 3.0),
                "Jam_WE": inflow.get("Jam_WE", 3.0) + BETA_BM * out["Jab"],
                "Jas_WE": inflow.get("Jas_WE", 2.0) + BETA_MS * out["Jam"],
                "Jas_EW": inflow.get("Jas_EW", 3.0),
                "Jam_EW": inflow.get("Jam_EW", 3.0) + BETA_MS * out["Jas"],
                "Jab_EW": inflow.get("Jab_EW", 2.0) + BETA_BM * out["Jam"],
                "Jas_NS": inflow.get("Jas_NS", 2.0),
                "Jas_SN": inflow.get("Jas_SN", 2.0),
            }

            q_next: Dict[str, float] = {}
            for key in QUEUE_DET:
                tl = key[:3]
                if key in ("Jas_NS", "Jas_SN"):
                    service  = out_ns
                    red_frac = (C - jas_ns_eff) / C
                else:
                    service  = out[tl]
                    red_frac = (C - splits[tl]) / C   # uses raw split (not g_eff)
                q_next[key]    = min(STORAGE.get(tl, 80.0), max(0.0, q[key] + demand[key] - service))
                cum_delay[tl] += q_next[key] * red_frac
                cum_sb        += max(0.0, q_next[key] - SAT_THR)
            q = q_next

        return q, cum_delay, cum_sb

    def optimize(
        self,
        ema_queue:   Dict[str, float],
        ema_inflow:  Dict[str, float],
        prev_splits: Dict[str, int],
        min_green:   int,
    ) -> Tuple[Dict[str, int], float]:
        cfg     = self._cfg
        W       = cfg.weights
        best_J  = float("inf")
        best_sp = dict(prev_splits)

        for ds_jab, ds_jam, ds_jas in iproduct(cfg.lower_deltas, cfg.lower_deltas, cfg.lower_deltas):
            cand = {
                "Jab": _clamp(cfg.base_split["Jab"] + ds_jab, min_green, cfg.max_split["Jab"]),
                "Jam": _clamp(cfg.base_split["Jam"] + ds_jam, min_green, cfg.max_split["Jam"]),
                "Jas": _clamp(cfg.base_split["Jas"] + ds_jas, min_green, cfg.max_split["Jas"]),
            }
            q_T, delay_T, sb = self._queue_predict(ema_queue, ema_inflow, cand)
            smooth = sum((cand[tl] - prev_splits[tl]) ** 2 for tl in ("Jab", "Jam", "Jas"))
            J = (W.w_queue * sum(q_T.values())
                 + W.w_delay * sum(delay_T.values())
                 + W.w_smooth * smooth
                 + W.w_spillback_l * sb)
            if J < best_J:
                best_J, best_sp = J, cand

        return best_sp, best_J


class LowerMPCGridlock(LowerMPCSimple):
    """
    Lower-layer MPC with multi-lane MOV_SAT saturation model.
    - Service per movement: MOV_SAT[key] × g_eff  (per-movement, per-lane)
    - Inflow units: veh/s (multiplied by C in demand)
    - Delay uses g_eff for red-fraction
    Used by: Gridlock scenario.
    """

    def _queue_predict(
        self,
        q0:      Dict[str, float],
        inflow:  Dict[str, float],
        splits:  Dict[str, int],
    ) -> Tuple[Dict[str, float], Dict[str, float], float]:
        cfg      = self._cfg
        C        = self.C
        tls_ids  = ("Jab", "Jam", "Jas")
        q        = dict(q0)
        cum_delay: Dict[str, float] = {tl: 0.0 for tl in tls_ids}
        cum_sb   = 0.0

        for _ in range(cfg.mpc_horizon):
            g_eff      = {tl: max(0.0, splits[tl] - cfg.lost_time[tl]) for tl in tls_ids}
            jas_ns_eff = max(0.0, (74 - splits["Jas"]) - cfg.lost_time["Jas"])

            def svc(key: str) -> float:
                eff = jas_ns_eff if key in ("Jas_NS", "Jas_SN") else g_eff[key[:3]]
                return MOV_SAT[key] * eff

            demand = {
                "Jab_WE": inflow.get("Jab_WE", 0.022) * C,
                "Jam_WE": inflow.get("Jam_WE", 0.022) * C + BETA_BM * svc("Jab_WE"),
                "Jas_WE": inflow.get("Jas_WE", 0.015) * C + BETA_MS * svc("Jam_WE"),
                "Jas_EW": inflow.get("Jas_EW", 0.022) * C,
                "Jam_EW": inflow.get("Jam_EW", 0.022) * C + BETA_MS * svc("Jas_EW"),
                "Jab_EW": inflow.get("Jab_EW", 0.015) * C + BETA_BM * svc("Jam_EW"),
                "Jas_NS": inflow.get("Jas_NS", 0.015) * C,
                "Jas_SN": inflow.get("Jas_SN", 0.015) * C,
            }

            q_next: Dict[str, float] = {}
            for key in QUEUE_DET:
                tl      = key[:3]
                service = svc(key)
                eff_key = jas_ns_eff if key in ("Jas_NS", "Jas_SN") else g_eff[tl]
                red_frac      = (C - eff_key) / C   # uses g_eff for red-fraction
                q_next[key]   = min(STORAGE.get(tl, 80.0), max(0.0, q[key] + demand[key] - service))
                cum_delay[tl] += q_next[key] * red_frac
                cum_sb        += max(0.0, q_next[key] - SAT_THR)
            q = q_next

        return q, cum_delay, cum_sb


# ══════════════════════════════════════════════════════════════════════════════════
#  GRIDLOCK DETECTOR
# ══════════════════════════════════════════════════════════════════════════════════

class GridlockDetector:
    """
    Occupancy-based gridlock detection using lanearea (E2) detectors.
    Hysteresis: activates at on_thr, deactivates at off_thr.
    """

    def __init__(self, cfg: GridlockConfig) -> None:
        self._cfg  = cfg
        self.active = False
        self._all_dets = list(cfg.dets_we) + list(cfg.dets_ew)
        self._n_dets   = len(self._all_dets)

    def update(self, t: float) -> None:
        """Read lanearea detectors and update gridlock state."""
        occ_vehs = sum(
            traci.lanearea.getLastStepVehicleNumber(d) for d in self._all_dets
        )
        occ = occ_vehs * self._cfg.veh_length / (self._n_dets * self._cfg.det_len)

        if not self.active and occ >= self._cfg.on_thr:
            self.active = True
            print(f"[{t:.0f}s GRIDLOCK ON]  occ={occ:.0%}")
        elif self.active and occ < self._cfg.off_thr:
            self.active = False
            print(f"[{t:.0f}s GRIDLOCK OFF] occ={occ:.0%}")

"""
traffic_light.py — Encapsulates all traffic-light logic:
  - Phase table construction and lookup
  - Offset and split management (pending → commit at cycle boundary)
  - TraCI signal commands
  - Phase-change logging
  - Phase-edge detection (rising edges of Jab-green / Jas-phase9)
"""
from __future__ import annotations

from typing import Dict, List, Optional, Tuple

import traci

from config import ScenarioConfig, TLS_IDS, TLS_MAP, NETWORK

# Type alias for phase tables: tl_id → [(cumulative_end_time, rygState), ...]
PhaseTable = Dict[str, List[Tuple[float, str]]]


# ── Pure functions: phase table construction ──────────────────────────────────────

def _cumul(durs: List[int], states: List[str]) -> List[Tuple[float, str]]:
    """Convert (durations, states) into cumulative-end-time table."""
    acc, out = 0.0, []
    for d, s in zip(durs, states):
        acc += d
        out.append((float(acc), s))
    return out


def build_phase_table(splits: Dict[str, int]) -> PhaseTable:
    """Build cumulative phase table for all three intersections given splits."""
    table: PhaseTable = {}

    g = splits["Jab"]
    table["Jab"] = _cumul(
        [g, 3, 21, 3, 80 - g, 3, 22, 3],
        [
            "ggggrrrrrrggggrrrrrrr", "yyyyrrrrrrggggrrrrrrr",
            "rrrrrrrrrrggggggrrrrr", "rrrrrrrrrrgyyyyyrrrrr",
            "rrrrrrgggggrrrrrggggg", "rrrrrrggyygrrrrryyyyy",
            "ggggggggrrgrrrrrrrrrr", "ggggyyyyrrgrrrrrrrrrr",
        ],
    )

    g = splits["Jam"]
    table["Jam"] = _cumul(
        [g, 3, 6, 123 - g, 3],
        [
            "ggggggrrrrggggggrrrr", "yyyyyyrrrryyyyyyrrrr",
            "rrrrrrrrrrrrrrrrrrrr", "rrrrrrggggrrrrrrgggg",
            "rrrrrryyyyrrrrrryyyy",
        ],
    )

    g = splits["Jas"]
    table["Jas"] = _cumul(
        [22, 3, 62 - g, 3, 12, 3, 21, 3, 3, g, 3],
        [
            "rrrrrrrrrrrrggggggrrrrrr", "rrrrrrrrrrrryyyyyyrrrrrr",
            "rrrrrrggggggrrrrrrgggggg", "rrrrrrggggggrrrrrryyyyyy",
            "rrrrrrggggggrrrrrrrrrrrr", "rrrrrryyyyyyrrrrrrrrrrrr",
            "ggggggrrrrrrrrrrrrrrrrrr", "gggggyrrrrrrrrrrrrrrrrrr",
            "gggggrrrrrrrrrrrrrrrrrrr", "gggggrrrrrrrgggggrrrrrrr",
            "yyyyyrrrrrrrgggggrrrrrrr",
        ],
    )
    return table


def state_for(tl_id: str, t_local: float, table: PhaseTable) -> str:
    """Return RYG state string for tl_id at local cycle time t_local."""
    for end, state in table[tl_id]:
        if t_local < end:
            return state
    return table[tl_id][-1][1]


# ── TLSController ─────────────────────────────────────────────────────────────────

class TLSController:
    """
    Drives all TLS signals, manages offsets/splits, and maintains phase log.

    Responsibilities:
      - compute current RYG state from (t, offset, phase_table)
      - send setRedYellowGreenState to SUMO
      - log every phase transition
      - apply pending offsets/splits smoothly at cycle boundary
      - detect Jab-green and Jas-phase9 rising edges (for MPC timing)
    """

    def __init__(self, cfg: ScenarioConfig) -> None:
        self._cfg  = cfg
        self.C     = NETWORK.cycle

        self.offsets: Dict[str, float] = dict(cfg.init_offsets)
        self.splits:  Dict[str, int]   = dict(cfg.base_split)
        self._table:  PhaseTable        = build_phase_table(self.splits)

        self._pending_offsets: Optional[Dict[str, float]] = None
        self._pending_splits:  Optional[Dict[str, int]]   = None

        # Phase-log state
        self._phase_log:   Dict[str, List[Dict]]  = {tl: [] for tl in TLS_IDS}
        self._prev_state:  Dict[str, str]          = {tl: "" for tl in TLS_IDS}
        self._phase_start: Dict[str, float]        = {tl: 0.0 for tl in TLS_IDS}

        # Phase-edge detection
        self._jab_was_green:  bool  = False
        self._jas_was_phase9: bool  = False
        self.t_jab_green_start: Optional[float] = None
        self.t_jas_green_start: Optional[float] = None

    # ── Schedule helpers (called by MPC controllers) ──────────────────────────────

    def schedule_offsets(self, offsets: Dict[str, float]) -> None:
        """Queue new target offsets; applied gradually at cycle boundaries."""
        self._pending_offsets = offsets

    def schedule_splits(self, splits: Dict[str, int]) -> None:
        """Queue new target splits; committed atomically at next cycle boundary."""
        self._pending_splits = splits

    # ── Per-step methods ──────────────────────────────────────────────────────────

    def detect_phase_edges(self, t: float) -> None:
        """
        Detect rising edges of:
          - Jab phase-0 (first green phase)
          - Jas phase-9 (main EW-corridor green)
        Results stored in t_jab_green_start / t_jas_green_start.
        """
        C = self.C

        jab_t_local  = (t - self.offsets["Jab"]) % C
        jab_in_green = jab_t_local < self._table["Jab"][0][0]
        if jab_in_green and not self._jab_was_green:
            self.t_jab_green_start = t
        self._jab_was_green = jab_in_green

        jas_t_local      = (t - self.offsets["Jas"]) % C
        jas_phase9_start = 132 - self.splits["Jas"]
        jas_in_phase9    = jas_phase9_start <= jas_t_local < jas_phase9_start + self.splits["Jas"]
        if jas_in_phase9 and not self._jas_was_phase9:
            self.t_jas_green_start = t
        self._jas_was_phase9 = jas_in_phase9

    def commit_pending(self, t: float) -> None:
        """
        At cycle boundary (t % C < 1.0): step offsets toward target and
        atomically swap in pending splits + rebuild phase table.
        """
        if (t % self.C) >= 1.0:
            return

        if self._pending_offsets is not None:
            max_d = self._cfg.offset_max_d
            C     = self.C
            for tl in ("Jam", "Jas"):
                diff             = (self._pending_offsets[tl] - self.offsets[tl] + C / 2) % C - C / 2
                step             = max(-max_d, min(max_d, diff))
                self.offsets[tl] = (self.offsets[tl] + step) % C
            converged = all(
                abs((self._pending_offsets[tl] - self.offsets[tl] + C / 2) % C - C / 2) < 0.5
                for tl in ("Jam", "Jas")
            )
            if converged:
                self._pending_offsets = None

        if self._pending_splits is not None:
            self.splits          = self._pending_splits
            self._table          = build_phase_table(self.splits)
            self._pending_splits = None

    def drive_and_log(self, t: float) -> None:
        """
        For controlled scenarios: compute state, log transitions, send to SUMO.
        """
        C = self.C
        for tl_id in TLS_IDS:
            t_local   = (t - self.offsets[tl_id]) % C
            new_state = state_for(tl_id, t_local, self._table)
            self._log_transition(tl_id, t, new_state, use_offset=True)
            traci.trafficlight.setRedYellowGreenState(TLS_MAP[tl_id], new_state)

    def read_and_log_passive(self, t: float) -> None:
        """
        For NoAlgo: read current SUMO state (no control) and log transitions.
        """
        C = self.C
        for tl_id in TLS_IDS:
            try:
                new_state = traci.trafficlight.getRedYellowGreenState(TLS_MAP[tl_id])
            except traci.TraCIException:
                continue
            self._log_transition(tl_id, t, new_state, use_offset=False)

    # ── Internal helpers ──────────────────────────────────────────────────────────

    def _log_transition(self, tl_id: str, t: float, new_state: str, use_offset: bool) -> None:
        """Record a phase-change entry when state transitions."""
        if new_state == self._prev_state[tl_id]:
            return
        if self._prev_state[tl_id]:
            C      = self.C
            offset = self.offsets[tl_id] if use_offset else 0.0
            t_loc  = ((self._phase_start[tl_id] - offset) % C) if use_offset \
                     else (self._phase_start[tl_id] % C)
            self._phase_log[tl_id].append({
                "t_start":  self._phase_start[tl_id],
                "duration": t - self._phase_start[tl_id],
                "offset":   offset,
                "t_local":  t_loc,
                "state":    self._prev_state[tl_id],
            })
        self._prev_state[tl_id]  = new_state
        self._phase_start[tl_id] = t

    # ── Read-only property ────────────────────────────────────────────────────────

    @property
    def phase_log(self) -> Dict[str, List[Dict]]:
        return self._phase_log

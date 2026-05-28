"""
config.py — Single source of truth for all constants and scenario definitions.
All tuneable parameters live here; no magic strings or numbers elsewhere.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


# ── SUMO ─────────────────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class SumoConfig:
    binary:   str = "sumo-gui"
    cfg_file: str = "Original.sumocfg"


# ── NETWORK GEOMETRY ──────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class NetworkGeometry:
    cycle:     int   = 135      # signal cycle length [s]
    d_bm:      float = 283.0    # Jab → Jam link distance [m]
    d_ms:      float = 285.3    # Jam → Jas link distance [m]
    v_default: float = 13.89    # fallback free-flow speed [m/s]


# ── TLS IDENTITY MAP ─────────────────────────────────────────────────────────────
TLS_IDS: Tuple[str, ...] = ("Jab", "Jam", "Jas")
TLS_MAP: Dict[str, str] = {
    "Jab": "J_Abay_Baitursynov",
    "Jam": "J_Abay_Masanchi",
    "Jas": "J_Abay_Seifullin",
}


# ── DETECTOR MAPS ─────────────────────────────────────────────────────────────────
SPEED_DET: Dict[str, List[str]] = {
    "BM_WE":      ["E1_JAM_WE_0", "E1_JAM_WE_1", "E1_JAM_WE_2", "E1_JAM_WE_3"],
    "MS_WE":      ["E1_JAS_WE_0", "E1_JAS_WE_1", "E1_JAS_WE_2", "E1_JAS_WE_3"],
    "MS_EW":      ["E1_JAM_EW_0", "E1_JAM_EW_1", "E1_JAM_EW_2", "E1_JAM_EW_3"],
    "BM_EW":      ["E1_JAB_EW_0", "E1_JAB_EW_1", "E1_JAB_EW_2", "E1_JAB_EW_3"],
    "Jas_NS_app": ["E1_JAS_NS_0", "E1_JAS_NS_1"],
    "Jas_SN_app": ["E1_JAS_SN_0", "E1_JAS_SN_1", "E1_JAS_SN_2"],
}

FLOW_DET: Dict[str, List[str]] = {
    "WE": ["E1_JAB_WE_0", "E1_JAB_WE_1", "E1_JAB_WE_2", "E1_JAB_WE_3"],
    "EW": ["E1_JAS_EW_0", "E1_JAS_EW_1", "E1_JAS_EW_2", "E1_JAS_EW_3"],
}


# ── LOWER MPC — SATURATION & STORAGE MODEL (Gridlock variant) ────────────────────
BASE_SAT_FLOW: float = 0.50   # sat flow per lane [veh/(s·lane)]
N_LANES: Dict[str, int] = {
    "Jab_WE": 3, "Jab_EW": 3,
    "Jam_WE": 4, "Jam_EW": 4,
    "Jas_WE": 3, "Jas_EW": 3,
    "Jas_NS": 3, "Jas_SN": 3,
}
MOV_SAT: Dict[str, float] = {k: BASE_SAT_FLOW * v for k, v in N_LANES.items()}
STORAGE: Dict[str, float]  = {"Jab": 80.0, "Jam": 80.0, "Jas": 80.0}
BETA_BM: float = 0.80
BETA_MS: float = 0.80

# Lower MPC — Simple variant (OffsetSplit)
SAT_FLOW_SIMPLE: float = 0.50   # scalar sat flow per junction [veh/s·green]


# ── GRIDLOCK DETECTOR ─────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class GridlockConfig:
    dets_we: Tuple[str, ...] = (
        "E2_JAS_WE_WN_0", "E2_JAS_WE_WN_0_0", "E2_JAS_WE_2_2", "E2_JAS_WN_3_3",
    )
    dets_ew: Tuple[str, ...] = (
        "E2_JAB_EW_EN_0", "E2_JAB_EW_EN_0_0", "E2_JAB_EW_2_2", "E2_JAB_EW_1-0_1",
    )
    det_len:         float = 150.0
    veh_length:      float = 5.0
    on_thr:          float = 0.70
    off_thr:         float = 0.50
    freeze_speed_off: float = 10.0 / 3.6   # m/s — freeze offsets below this
    freeze_speed_on:  float = 15.0 / 3.6   # m/s — resume offsets above this


# ── MPC COST WEIGHTS ─────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class MPCWeights:
    w_align:       float = 1.0
    w_spillback_u: float = 3.0
    w_queue:       float = 1.0
    w_delay:       float = 0.5
    w_smooth:      float = 0.3
    w_spillback_l: float = 2.0


# ── SCENARIO CONFIG ───────────────────────────────────────────────────────────────
@dataclass
class ScenarioConfig:
    # ── Identity ─────────────────────────────────────────────────────────────────
    name:         str
    base_split:   Dict[str, int]
    init_offsets: Dict[str, float]

    # ── TLS constraints (lower MPC) ───────────────────────────────────────────────
    max_split: Optional[Dict[str, int]] = None
    lost_time: Dict[str, int] = field(
        default_factory=lambda: {"Jab": 3, "Jam": 2, "Jas": 4}
    )
    min_green: int = 10

    # ── EMA parameters ────────────────────────────────────────────────────────────
    ema_alpha:   float = 0.25   # queue EMA smoothing
    ema_speed_a: float = 0.20   # speed EMA smoothing
    ema_flow_a:  float = 0.20   # inflow EMA smoothing

    # ── MPC timing & tuning ───────────────────────────────────────────────────────
    upper_interval: float = 600.0
    lower_interval: float = 60.0
    mpc_horizon:    int   = 4
    offset_max_d:   float = 2.0
    upper_deltas:   range = field(default_factory=lambda: range(-10, 12, 2))
    lower_deltas:   range = field(default_factory=lambda: range(-10, 12, 5))
    weights:        MPCWeights = field(default_factory=MPCWeights)

    # ── Feature flags ─────────────────────────────────────────────────────────────
    enable_upper_mpc:     bool = False
    enable_lower_mpc:     bool = False
    enable_gridlock:      bool = False
    enable_offset_freeze: bool = False
    verbose_report:       bool = True

    # ── Variant selectors ─────────────────────────────────────────────────────────
    upper_mpc_variant:    str  = "standard"    # "standard" | "gridlock"
    lower_mpc_variant:    str  = "simple"      # "simple"   | "gridlock"

    # ── State estimator modes ─────────────────────────────────────────────────────
    # True  → queue EMA updated every sim-step (Gridlock scenario)
    # False → queue EMA updated only on lower-MPC interval trigger (OffsetSplit)
    ema_queue_every_step: bool = False
    # True  → inflow rate = accumulated_count / elapsed_s  (veh/s, Gridlock)
    # False → inflow = fresh_count * (C / lower_interval) (veh/cycle, OffsetSplit)
    inflow_elapsed_mode:  bool = False

    # ── Initial inflow EMA values (units depend on lower_mpc_variant) ─────────────
    init_ema_inflow: Dict[str, float] = field(default_factory=lambda: {
        "Jab_WE": 3.0, "Jam_WE": 3.0, "Jas_WE": 2.0,
        "Jas_EW": 3.0, "Jam_EW": 3.0, "Jab_EW": 2.0,
        "Jas_NS": 2.0, "Jas_SN": 2.0,
    })


# ═══════════════════════════════════════════════════════════════════════════════════
#  PREDEFINED SCENARIOS
# ═══════════════════════════════════════════════════════════════════════════════════

SCENARIO_NO_ALGO = ScenarioConfig(
    name="NoAlgo",
    base_split={"Jab": 28, "Jam": 69, "Jas": 22},
    init_offsets={"Jab": 0.0, "Jam": 0.0, "Jas": 0.0},
    verbose_report=False,
)

SCENARIO_OFFSET_ONLY = ScenarioConfig(
    name="OffsetOnly",
    base_split={"Jab": 28, "Jam": 69, "Jas": 22},
    # Changed something
    init_offsets={"Jab": 0.0, "Jam": 23.0, "Jas": 47.0},
    ema_alpha=0.25,
    ema_speed_a=0.20,
    upper_interval=600.0,
    offset_max_d=5.0,
    upper_deltas=range(-10, 12, 2),
    enable_upper_mpc=True,
)

SCENARIO_OFFSET_SPLIT = ScenarioConfig(
    name="OffsetSplit",
    base_split={"Jab": 28, "Jam": 69, "Jas": 22},
    max_split={"Jab": 40, "Jam": 83, "Jas": 38},
    init_offsets={"Jab": 0.0, "Jam": 23.0, "Jas": 47.0},
    lost_time={"Jab": 3, "Jam": 2, "Jas": 4},
    min_green=10,
    ema_alpha=0.25,
    ema_speed_a=0.20,
    ema_flow_a=0.20,
    upper_interval=600.0,
    lower_interval=60.0,
    mpc_horizon=4,
    offset_max_d=5.0,
    upper_deltas=range(-10, 12, 2),
    lower_deltas=range(-10, 12, 5),
    enable_upper_mpc=True,
    enable_lower_mpc=True,
    lower_mpc_variant="simple",
    ema_queue_every_step=False,
    inflow_elapsed_mode=False,
    init_ema_inflow={
        "Jab_WE": 3.0, "Jam_WE": 3.0, "Jas_WE": 2.0,
        "Jas_EW": 3.0, "Jam_EW": 3.0, "Jab_EW": 2.0,
        "Jas_NS": 2.0, "Jas_SN": 2.0,
    },
)

SCENARIO_GRIDLOCK = ScenarioConfig(
    name="mpc_Gridlock",
    base_split={"Jab": 28, "Jam": 69, "Jas": 22},
    max_split={"Jab": 40, "Jam": 83, "Jas": 38},
    init_offsets={"Jab": 0.0, "Jam": 23.0, "Jas": 47.0},
    lost_time={"Jab": 3, "Jam": 2, "Jas": 4},
    min_green=25,
    ema_alpha=0.35,
    ema_speed_a=0.30,
    ema_flow_a=0.30,
    upper_interval=300.0,
    lower_interval=30.0,
    mpc_horizon=6,
    offset_max_d=6.0,
    upper_deltas=range(-24, 26, 8),
    lower_deltas=range(-12, 14, 6),
    weights=MPCWeights(),
    enable_upper_mpc=True,
    enable_lower_mpc=True,
    enable_gridlock=True,
    enable_offset_freeze=True,
    upper_mpc_variant="gridlock",
    lower_mpc_variant="gridlock",
    ema_queue_every_step=True,
    inflow_elapsed_mode=True,
    init_ema_inflow={
        "Jab_WE": 0.022, "Jam_WE": 0.022, "Jas_WE": 0.015,
        "Jas_EW": 0.022, "Jam_EW": 0.022, "Jab_EW": 0.015,
        "Jas_NS": 0.015, "Jas_SN": 0.015,
    },
)

# ── Module-level singletons (import directly where needed) ────────────────────────
SUMO_CFG     = SumoConfig()
NETWORK      = NetworkGeometry()
GRIDLOCK_CFG = GridlockConfig()

import traci
from itertools import product
from typing import Dict, List, Optional, Tuple
from sim_logger import (
    CorridorMetrics, save_phase_log, get_queue_length,
    QUEUE_DET, SAT_THR, METRICS_INTERVAL, FUEL_DENSITY_MG_PER_L,
)

# ─── SUMO КОНФИГУРАЦИЯ ──────────────────────────────────────────────────────────
SUMO_BINARY = "sumo-gui"
SUMO_CFG    = "Original.sumocfg"

# ─── КОНСТАНТЫ СЕТИ И СВЕТОФОРОВ ────────────────────────────────────────────────
TLS_IDS = ("Jab", "Jam", "Jas")
TLS_MAP = {
    "Jab": "J_Abay_Baitursynov",
    "Jam": "J_Abay_Masanchi",
    "Jas": "J_Abay_Seifullin",
}

C         = 135
MIN_GREEN = 25
BASE_SPLIT = {"Jab": 55, "Jam": 95, "Jas": 45}
MAX_SPLIT  = {"Jab": 62, "Jam": 102, "Jas": 50}
LOST_TIME  = {"Jab": 3,  "Jam": 2,   "Jas": 4}

D_BM      = 283.0
D_MS      = 285.3
V_DEFAULT = 13.89

BASE_SAT_FLOW = 0.50
N_LANES = {
    "Jab_WE": 3, "Jab_EW": 3,
    "Jam_WE": 4, "Jam_EW": 4,
    "Jas_WE": 3, "Jas_EW": 3,
    "Jas_NS": 3, "Jas_SN": 3,
}
MOV_SAT = {k: BASE_SAT_FLOW * v for k, v in N_LANES.items()}

STORAGE  = {"Jab": 80.0, "Jam": 80.0, "Jas": 80.0}
BETA_BM  = 0.80
BETA_MS  = 0.80

# Gridlock
GRIDLOCK_DETS_WE = ["E2_JAS_WE_WN_0", "E2_JAS_WE_WN_0_0", "E2_JAS_WE_2_2", "E2_JAS_WN_3_3"]
GRIDLOCK_DETS_EW = ["E2_JAB_EW_EN_0", "E2_JAB_EW_EN_0_0", "E2_JAB_EW_2_2", "E2_JAB_EW_1-0_1"]
GRIDLOCK_DET_LEN = 150.0
VEH_LENGTH       = 5.0
GRIDLOCK_ON_THR  = 0.70
GRIDLOCK_OFF_THR = 0.50

# Offset freeze
FREEZE_SPEED_OFF = 10.0 / 3.6
FREEZE_SPEED_ON  = 15.0 / 3.6

# ─── ДЕТЕКТОРЫ СКОРОСТИ И ПОТОКА ────────────────────────────────────────────────
SPEED_DET = {
    "BM_WE":      ["E1_JAM_WE_0", "E1_JAM_WE_1", "E1_JAM_WE_2", "E1_JAM_WE_3"],
    "MS_WE":      ["E1_JAS_WE_0", "E1_JAS_WE_1", "E1_JAS_WE_2", "E1_JAS_WE_3"],
    "MS_EW":      ["E1_JAM_EW_0", "E1_JAM_EW_1", "E1_JAM_EW_2", "E1_JAM_EW_3"],
    "BM_EW":      ["E1_JAB_EW_0", "E1_JAB_EW_1", "E1_JAB_EW_2", "E1_JAB_EW_3"],
    "Jas_NS_app": ["E1_JAS_NS_0", "E1_JAS_NS_1"],
    "Jas_SN_app": ["E1_JAS_SN_0", "E1_JAS_SN_1", "E1_JAS_SN_2"],
}

FLOW_DET = {
    "WE": ["E1_JAB_WE_0", "E1_JAB_WE_1", "E1_JAB_WE_2", "E1_JAB_WE_3"],
    "EW": ["E1_JAS_EW_0", "E1_JAS_EW_1", "E1_JAS_EW_2", "E1_JAS_EW_3"],
}

# ─── ПАРАМЕТРЫ MPC ──────────────────────────────────────────────────────────────
EMA_ALPHA      = 0.35
EMA_SPEED_A    = 0.30
EMA_FLOW_A     = 0.30
UPPER_INTERVAL = 300
LOWER_INTERVAL = 30
MPC_HORIZON    = 6

W_ALIGN       = 1.0
W_SPILLBACK_U = 3.0
W_QUEUE       = 1.0
W_DELAY       = 0.5
W_SMOOTH      = 0.3
W_SPILLBACK_L = 2.0
OFFSET_MAX_D  = 6.0

UPPER_DELTAS = range(-24, 26, 8)
LOWER_DELTAS = range(-12, 14, 6)


# ─── ФУНКЦИИ АГРЕГАЦИИ ДАННЫХ ДЕТЕКТОРОВ ────────────────────────────────────────

def get_approach_speed(detector_ids: List[str], default_speed: float) -> float:
    valid_speeds = []
    for det_id in detector_ids:
        try:
            speed = float(traci.inductionloop.getLastStepMeanSpeed(det_id))
            if speed > 0:
                valid_speeds.append(speed)
        except traci.TraCIException:
            pass
    return sum(valid_speeds) / len(valid_speeds) if valid_speeds else default_speed


def get_total_flow(detector_ids: List[str]) -> int:
    total_flow = 0
    for det_id in detector_ids:
        try:
            total_flow += int(traci.inductionloop.getLastStepVehicleNumber(det_id))
        except traci.TraCIException:
            pass
    return total_flow


# ─── ФУНКЦИИ ФАЗ И ТАЙМИНГОВ ────────────────────────────────────────────────────

def build_phase_table(splits: Dict[str, int]) -> Dict[str, List[Tuple[float, str]]]:
    table: Dict[str, List[Tuple[float, str]]] = {}
    g = splits["Jab"]
    table["Jab"] = cumul(
        [g, 3, 21, 3, 80 - g, 3, 22, 3],
        ["ggggrrrrrrggggrrrrrrr", "yyyyrrrrrrggggrrrrrrr", "rrrrrrrrrrggggggrrrrr",
         "rrrrrrrrrrgyyyyyrrrrr", "rrrrrrgggggrrrrrggggg", "rrrrrrggyygrrrrryyyyy",
         "ggggggggrrgrrrrrrrrrr", "ggggyyyyrrgrrrrrrrrrr"]
    )
    g = splits["Jam"]
    table["Jam"] = cumul(
        [g, 3, 6, 123 - g, 3],
        ["ggggggrrrrggggggrrrr", "yyyyyyrrrryyyyyyrrrr", "rrrrrrrrrrrrrrrrrrrr",
         "rrrrrrggggrrrrrrgggg", "rrrrrryyyyrrrrrryyyy"]
    )
    g = splits["Jas"]
    table["Jas"] = cumul(
        [22, 3, 62 - g, 3, 12, 3, 21, 3, 3, g, 3],
        ["rrrrrrrrrrrrggggggrrrrrr", "rrrrrrrrrrrryyyyyyrrrrrr", "rrrrrrggggggrrrrrrgggggg",
         "rrrrrrggggggrrrrrryyyyyy", "rrrrrrggggggrrrrrrrrrrrr", "rrrrrryyyyyyrrrrrrrrrrrr",
         "ggggggrrrrrrrrrrrrrrrrrr", "gggggyrrrrrrrrrrrrrrrrrr", "gggggrrrrrrrrrrrrrrrrrrr",
         "gggggrrrrrrrgggggrrrrrrr", "yyyyyrrrrrrrgggggrrrrrrr"]
    )
    return table


def cumul(durs: List[int], states: List[str]) -> List[Tuple[float, str]]:
    acc, out = 0.0, []
    for d, s in zip(durs, states):
        acc += d
        out.append((float(acc), s))
    return out


def state_for(tl_id: str, t_local: float, table: Dict[str, List[Tuple[float, str]]]) -> str:
    for end, state in table[tl_id]:
        if t_local < end:
            return state
    return table[tl_id][-1][1]


# ─── UPPER MPC ───────────────────────────────────────────────────────────────────

def predict_arrivals(t_green: float, v1: float, v2: float) -> Tuple[float, float]:
    arr1 = t_green + D_BM / v1
    arr2 = arr1 + D_MS / v2
    return arr1, arr2


def formula_offsets(v_bm: float, v_ms: float) -> Tuple[float, float]:
    off_jam = (D_BM / v_bm) % C
    off_jas = (D_BM / v_bm + D_MS / v_ms) % C
    return off_jam, off_jas


def circ_dist(a: float, b: float, period: float) -> float:
    d = abs(a - b) % period
    return min(d, period - d)


def upper_mpc(v_bm_we: float, v_ms_we: float, v_ms_ew: float, v_bm_ew: float,
              t_jab_green: float, t_jas_green: float,
              ema_q: Dict[str, float], splits: Dict[str, int],
              flow_we: float, flow_ew: float) -> Tuple[Dict[str, float], float]:

    total = flow_we + flow_ew + 1e-6
    w_we  = max(0.2, min(0.8, flow_we / total))
    w_ew  = 1.0 - w_we

    arr_jam_we, arr_jas_we = predict_arrivals(t_jab_green, v_bm_we, v_ms_we)

    jam_centre       = splits["Jam"] / 2.0
    jas_centre       = (132 - splits["Jas"]) + splits["Jas"] / 2.0
    jab_centre_ew    = 121.0
    jas_phase9_local = 132.0 - splits["Jas"]

    base_jam, base_jas = formula_offsets(v_bm_we, v_ms_we)

    # Spillback корректирует веса ДО цикла
    spillback = max(0.0, ema_q.get("Jas_WE", 0.0) + ema_q.get("Jas_EW", 0.0) - SAT_THR)
    if spillback > 0:
        spill_bias = min(0.3, 0.1 * spillback / SAT_THR)
        w_we = min(0.95, w_we + spill_bias)
        w_ew = 1.0 - w_we

    best_J   = float("inf")
    best_off = (base_jam, base_jas)

    for d_jam, d_jas in product(UPPER_DELTAS, UPPER_DELTAS):
        off_jam = (base_jam + d_jam) % C
        off_jas = (base_jas + d_jas) % C

        miss_jam_we     = circ_dist((arr_jam_we - off_jam) % C, jam_centre, C)
        miss_jas_we     = circ_dist((arr_jas_we - off_jas) % C, jas_centre, C)
        arr_jam_ew_pred = off_jas + jas_phase9_local + D_MS / v_ms_ew
        arr_jab_ew_pred = arr_jam_ew_pred + D_BM / v_bm_ew
        miss_jam_ew     = circ_dist((arr_jam_ew_pred - off_jam) % C, jam_centre, C)
        miss_jab_ew     = circ_dist(arr_jab_ew_pred % C, jab_centre_ew, C)

        J = W_ALIGN * (w_we * (miss_jam_we + miss_jas_we) +
                       w_ew * (miss_jam_ew + miss_jab_ew))

        if J < best_J:
            best_J, best_off = J, (off_jam, off_jas)

    best_J += W_SPILLBACK_U * spillback

    return {"Jab": 0.0, "Jam": best_off[0], "Jas": best_off[1]}, best_J


# ─── LOWER MPC ───────────────────────────────────────────────────────────────────

def clamp(v: float, lo: float, hi: float) -> int:
    return int(max(lo, min(hi, v)))


def queue_predict(q0: Dict[str, float], inflow: Dict[str, float], splits: Dict[str, int],
                  horizon: int) -> Tuple[Dict[str, float], Dict[str, float], float]:
    q         = dict(q0)
    cum_delay = {tl: 0.0 for tl in TLS_IDS}
    cum_sb    = 0.0

    for _ in range(horizon):
        g_eff      = {tl: max(0.0, splits[tl] - LOST_TIME[tl]) for tl in TLS_IDS}
        jas_ns_eff = max(0.0, (74 - splits["Jas"]) - LOST_TIME["Jas"])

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
            tl       = key[:3]
            service  = svc(key)
            eff_key  = jas_ns_eff if key in ("Jas_NS", "Jas_SN") else g_eff[tl]
            red_frac = (C - eff_key) / C
            q_next[key]    = min(STORAGE.get(tl, 80.0), max(0.0, q[key] + demand[key] - service))
            cum_delay[tl] += q_next[key] * red_frac
            cum_sb        += max(0.0, q_next[key] - SAT_THR)
        q = q_next

    return q, cum_delay, cum_sb


def lower_mpc(ema_q: Dict[str, float], ema_inflow: Dict[str, float],
              prev_splits: Dict[str, int]) -> Tuple[Dict[str, int], float]:
    best_J      = float("inf")
    best_splits = dict(prev_splits)

    for ds_jab, ds_jam, ds_jas in product(LOWER_DELTAS, LOWER_DELTAS, LOWER_DELTAS):
        cand = {
            "Jab": clamp(BASE_SPLIT["Jab"] + ds_jab, MIN_GREEN, MAX_SPLIT["Jab"]),
            "Jam": clamp(BASE_SPLIT["Jam"] + ds_jam, MIN_GREEN, MAX_SPLIT["Jam"]),
            "Jas": clamp(BASE_SPLIT["Jas"] + ds_jas, MIN_GREEN, MAX_SPLIT["Jas"]),
        }
        q_T, delay_T, sb = queue_predict(ema_q, ema_inflow, cand, MPC_HORIZON)
        smooth = sum((cand[tl] - prev_splits[tl]) ** 2 for tl in TLS_IDS)
        J = (W_QUEUE * sum(q_T.values())
             + W_DELAY * sum(delay_T.values())
             + W_SMOOTH * smooth
             + W_SPILLBACK_L * sb)
        if J < best_J:
            best_J, best_splits = J, cand

    return best_splits, best_J


# ─── ОСНОВНОЙ ЦИКЛ СИМУЛЯЦИИ ────────────────────────────────────────────────────

def run(scenario_name: str = "mpc_Gridlock", output_dir: str = "."):
    traci.start([SUMO_BINARY, "-c", SUMO_CFG, "--no-step-log"])

    offsets = {"Jab": 0.0, "Jam": 23.0, "Jas": 47.0}
    splits  = dict(BASE_SPLIT)
    table   = build_phase_table(splits)

    pending_offsets: Optional[Dict[str, float]] = None
    pending_splits:  Optional[Dict[str, int]]   = None

    ema_speed  = {key: V_DEFAULT for key in SPEED_DET}
    ema_queue  = {key: 0.0       for key in QUEUE_DET}
    ema_inflow = {
        "Jab_WE": 0.022, "Jam_WE": 0.022, "Jas_WE": 0.015,
        "Jas_EW": 0.022, "Jam_EW": 0.022, "Jab_EW": 0.015,
        "Jas_NS": 0.015, "Jas_SN": 0.015,
    }

    inflow_acc: Dict[str, int] = {key: 0 for key in SPEED_DET}

    gridlock_active = False
    offset_enabled  = True
    flow_acc        = {"WE": 0, "EW": 0}

    last_upper_t   = -UPPER_INTERVAL
    last_lower_t   = -LOWER_INTERVAL
    last_metrics_t = 0.0

    t_jab_green_start: Optional[float] = None
    t_jas_green_start: Optional[float] = None
    jab_was_green  = False
    jas_was_phase9 = False

    depart_times:     Dict[str, float]               = {}
    prev_speeds:      Dict[str, float]               = {}
    last_known_stats: Dict[str, Tuple[float, float]] = {}

    metrics = CorridorMetrics()

    phase_log:   Dict[str, List]  = {tl: [] for tl in TLS_IDS}
    prev_state:  Dict[str, str]   = {tl: "" for tl in TLS_IDS}
    phase_start: Dict[str, float] = {tl: 0.0 for tl in TLS_IDS}

    n_upper = len(list(UPPER_DELTAS)) ** 2
    n_lower = len(list(LOWER_DELTAS)) ** 3
    print(f"[INIT] scenario={scenario_name}  C={C}s  "
          f"upper_candidates={n_upper}  lower_candidates={n_lower} × horizon={MPC_HORIZON}\n"
          f"       BASE_SPLIT={BASE_SPLIT}  MIN_GREEN={MIN_GREEN}  offsets={offsets}  "
          f"METRICS_INTERVAL={METRICS_INTERVAL}s")

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        t = traci.simulation.getTime()

        # ── 0.5 Регистрация отправлений ─────────────────────────────────────────
        for veh_id in traci.simulation.getDepartedIDList():
            depart_times[veh_id]     = t
            prev_speeds[veh_id]      = 0.0
            last_known_stats[veh_id] = (0.0, 0.0)

        # ── 0.6 Сбор метрик по ТС ───────────────────────────────────────────────
        for veh_id in traci.vehicle.getIDList():
            try:
                spd = traci.vehicle.getSpeed(veh_id)

                prev = prev_speeds.get(veh_id, spd)
                if prev >= 0.1 > spd:
                    metrics.total_stops += 1
                prev_speeds[veh_id] = spd

                co2_val  = traci.vehicle.getCO2Emission(veh_id)
                nox_val  = traci.vehicle.getNOxEmission(veh_id)
                pmx_val  = traci.vehicle.getPMxEmission(veh_id)
                co_val   = traci.vehicle.getCOEmission(veh_id)
                hc_val   = traci.vehicle.getHCEmission(veh_id)
                fuel_val = traci.vehicle.getFuelConsumption(veh_id)

                # add_step_vehicle обновляет speed_samples, co2_mg и интервальные данные
                metrics.add_step_vehicle(spd, co2_val)

                if nox_val  > 0: metrics.nox_mg  += nox_val
                if pmx_val  > 0: metrics.pmx_mg  += pmx_val
                if co_val   > 0: metrics.co_mg   += co_val
                if hc_val   > 0: metrics.hc_mg   += hc_val
                if fuel_val > 0: metrics.fuel_mg += fuel_val

                last_known_stats[veh_id] = (
                    traci.vehicle.getTimeLoss(veh_id),
                    traci.vehicle.getAccumulatedWaitingTime(veh_id),
                )
            except traci.TraCIException:
                pass

        # ── 0.7 Регистрация прибытий ─────────────────────────────────────────────
        for veh_id in traci.simulation.getArrivedIDList():
            if veh_id in depart_times:
                travel_t           = t - depart_times[veh_id]
                time_loss, accum_w = last_known_stats.get(veh_id, (0.0, 0.0))
                metrics.record_vehicle(travel_t, time_loss, accum_w)
            depart_times.pop(veh_id, None)
            prev_speeds.pop(veh_id, None)
            last_known_stats.pop(veh_id, None)

        # ── 0.8 Очереди + EMA очередей (каждый шаг) ─────────────────────────────
        raw_queues = {key: get_queue_length(det_list) for key, det_list in QUEUE_DET.items()}
        metrics.update_queues_per_step(raw_queues)
        for key in QUEUE_DET:
            ema_queue[key] = EMA_ALPHA * raw_queues[key] + (1 - EMA_ALPHA) * ema_queue[key]

        # ── 0.9 Снимок time-series ───────────────────────────────────────────────
        if t - last_metrics_t >= METRICS_INTERVAL:
            last_metrics_t = t
            metrics.record_interval_snapshot(t)

        # ── 0.95 Offset freeze hysteresis ───────────────────────────────────────
        _freeze_speeds = []
        for _key in ("BM_WE", "MS_WE", "MS_EW", "BM_EW"):
            for _det in SPEED_DET[_key]:
                try:
                    _s = traci.inductionloop.getLastStepMeanSpeed(_det)
                    if _s > 0:
                        _freeze_speeds.append(_s)
                except traci.TraCIException:
                    pass
        avg_approach = sum(_freeze_speeds) / len(_freeze_speeds) if _freeze_speeds else V_DEFAULT
        if offset_enabled and avg_approach < FREEZE_SPEED_OFF:
            offset_enabled = False
            print(f"[{t:.0f}s OFFSET FROZEN]  {avg_approach * 3.6:.1f} km/h")
        elif not offset_enabled and avg_approach > FREEZE_SPEED_ON:
            offset_enabled = True
            print(f"[{t:.0f}s OFFSET RESUMED] {avg_approach * 3.6:.1f} km/h")

        # ── 1. EMA speed update ─────────────────────────────────────────────────
        for key, det_list in SPEED_DET.items():
            v              = get_approach_speed(det_list, V_DEFAULT)
            ema_speed[key] = EMA_SPEED_A * v + (1 - EMA_SPEED_A) * ema_speed[key]

        # ── 2. Accumulate directional flow + inflow per detector ─────────────────
        for direction, det_list in FLOW_DET.items():
            flow_acc[direction] += get_total_flow(det_list)

        for det_key, det_list in SPEED_DET.items():
            inflow_acc[det_key] += get_total_flow(det_list)

        # ── 3. Detect phase edges ────────────────────────────────────────────────
        jab_t_local  = (t - offsets["Jab"]) % C
        jab_in_green = jab_t_local < table["Jab"][0][0]
        if jab_in_green and not jab_was_green:
            t_jab_green_start = t
        jab_was_green = jab_in_green

        jas_t_local      = (t - offsets["Jas"]) % C
        jas_phase9_local = 132 - splits["Jas"]
        jas_in_phase9    = jas_phase9_local <= jas_t_local < jas_phase9_local + splits["Jas"]
        if jas_in_phase9 and not jas_was_phase9:
            t_jas_green_start = t
        jas_was_phase9 = jas_in_phase9

        # ── 4. Upper MPC ────────────────────────────────────────────────────────
        if (t - last_upper_t >= UPPER_INTERVAL
                and t_jab_green_start is not None
                and t_jas_green_start is not None
                and offset_enabled):
            last_upper_t = t
            target_off, J_up = upper_mpc(
                v_bm_we=ema_speed["BM_WE"],
                v_ms_we=ema_speed["MS_WE"],
                v_ms_ew=ema_speed.get("MS_EW", V_DEFAULT),
                v_bm_ew=ema_speed.get("BM_EW", V_DEFAULT),
                t_jab_green=t_jab_green_start,
                t_jas_green=t_jas_green_start,
                ema_q=ema_queue, splits=splits,
                flow_we=flow_acc["WE"], flow_ew=flow_acc["EW"],
            )
            flow_acc        = {"WE": 0, "EW": 0}
            pending_offsets = target_off
            print(f"\n[{t:.0f}s UPPER MPC] J_upper={J_up:.3f}  "
                  f"target_off: Jam={target_off['Jam']:.1f}  Jas={target_off['Jas']:.1f}")

        # ── 5. Lower MPC ────────────────────────────────────────────────────────
        if t - last_lower_t >= LOWER_INTERVAL:
            elapsed      = t - last_lower_t
            last_lower_t = t

            for det_key in SPEED_DET:
                raw = inflow_acc[det_key] / max(1.0, elapsed)
                if   det_key == "BM_WE":
                    ema_inflow["Jab_WE"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jab_WE"]
                    ema_inflow["Jam_WE"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jam_WE"]
                elif det_key == "MS_WE":
                    ema_inflow["Jas_WE"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jas_WE"]
                elif det_key == "MS_EW":
                    ema_inflow["Jas_EW"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jas_EW"]
                    ema_inflow["Jam_EW"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jam_EW"]
                elif det_key == "BM_EW":
                    ema_inflow["Jab_EW"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jab_EW"]
                elif det_key == "Jas_NS_app":
                    ema_inflow["Jas_NS"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jas_NS"]
                elif det_key == "Jas_SN_app":
                    ema_inflow["Jas_SN"] = EMA_FLOW_A * raw + (1 - EMA_FLOW_A) * ema_inflow["Jas_SN"]

            for det_key in inflow_acc:
                inflow_acc[det_key] = 0

            best_sp, J_lo = lower_mpc(ema_queue, ema_inflow, splits)

            # ── 5b. Gridlock protection ──────────────────────────────────────────
            _occ_vehs = sum(traci.lanearea.getLastStepVehicleNumber(d)
                            for d in GRIDLOCK_DETS_WE + GRIDLOCK_DETS_EW)
            _n_dets   = len(GRIDLOCK_DETS_WE) + len(GRIDLOCK_DETS_EW)
            _occ      = _occ_vehs * VEH_LENGTH / (_n_dets * GRIDLOCK_DET_LEN)

            if not gridlock_active and _occ >= GRIDLOCK_ON_THR:
                gridlock_active = True
                print(f"[{t:.0f}s GRIDLOCK ON]  occ={_occ:.0%}")
            elif gridlock_active and _occ < GRIDLOCK_OFF_THR:
                gridlock_active = False
                print(f"[{t:.0f}s GRIDLOCK OFF] occ={_occ:.0%}")

            if gridlock_active:
                best_sp        = dict(best_sp)
                best_sp["Jam"] = MIN_GREEN

            pending_splits = best_sp
            q_jab = ema_queue.get("Jab_WE", 0) + ema_queue.get("Jab_EW", 0)
            print(f"[{t:.0f}s LOWER MPC] J_lower={J_lo:.3f} | Jab queues={q_jab:.1f} veh")

        # ── 6. Cycle boundary: commit pending plans ──────────────────────────────
        at_boundary = (t % C) < 1.0
        if at_boundary:
            if pending_offsets is not None:
                for tl in ("Jam", "Jas"):
                    diff        = (pending_offsets[tl] - offsets[tl] + C / 2) % C - C / 2
                    step        = max(-OFFSET_MAX_D, min(OFFSET_MAX_D, diff))
                    offsets[tl] = (offsets[tl] + step) % C
                converged = all(
                    abs((pending_offsets[tl] - offsets[tl] + C / 2) % C - C / 2) < 0.5
                    for tl in ("Jam", "Jas")
                )
                if converged:
                    pending_offsets = None

            if pending_splits is not None:
                splits         = pending_splits
                table          = build_phase_table(splits)
                pending_splits = None

        # ── 7. Drive TLS + phase logging ─────────────────────────────────────────
        for tl_id in TLS_IDS:
            t_local   = (t - offsets[tl_id]) % C
            new_state = state_for(tl_id, t_local, table)

            if new_state != prev_state[tl_id]:
                if prev_state[tl_id]:
                    phase_log[tl_id].append({
                        "t_start":  phase_start[tl_id],
                        "duration": t - phase_start[tl_id],
                        "offset":   offsets[tl_id],
                        "t_local":  (phase_start[tl_id] - offsets[tl_id]) % C,
                        "state":    prev_state[tl_id],
                    })
                prev_state[tl_id]  = new_state
                phase_start[tl_id] = t

            traci.trafficlight.setRedYellowGreenState(TLS_MAP[tl_id], new_state)

    traci.close()
    metrics.final_report(scenario_name=scenario_name, output_dir=output_dir)
    save_phase_log(phase_log, output_dir=output_dir)


if __name__ == "__main__":
    run(scenario_name="mpc_Gridlock", output_dir=".")

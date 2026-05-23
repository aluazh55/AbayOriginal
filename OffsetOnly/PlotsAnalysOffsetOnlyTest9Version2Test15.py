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

C          = 135
BASE_SPLIT = {"Jab": 55, "Jam": 95, "Jas": 22}

D_BM      = 283.0
D_MS      = 285.3
V_DEFAULT = 13.89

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
    "WE": ["E1_JAB_WE_1", "E1_JAB_WE_2", "E1_JAB_WE_3", "E1_JAB_WE_0"],
    "EW": ["E1_JAS_EW_0", "E1_JAS_EW_1", "E1_JAS_EW_2", "E1_JAS_EW_3"],
}

# ─── ПАРАМЕТРЫ MPC ──────────────────────────────────────────────────────────────
EMA_ALPHA      = 0.25
EMA_SPEED_A    = 0.20
UPPER_INTERVAL = 600
W_ALIGN        = 1.0
W_SPILLBACK_U  = 3.0
OFFSET_MAX_D   = 2.0
UPPER_DELTAS   = range(-10, 12, 2)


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
    arr_jam_ew             = t_jas_green + D_MS / v_ms_ew

    jam_centre         = splits["Jam"] / 2.0
    jas_centre         = (132 - splits["Jas"]) + splits["Jas"] / 2.0
    base_jam, base_jas = formula_offsets(v_bm_we, v_ms_we)

    spillback = max(0.0, ema_q.get("Jas_WE", 0.0) + ema_q.get("Jas_EW", 0.0) - SAT_THR)

    best_J   = float("inf")
    best_off = (base_jam, base_jas)

    for d_jam, d_jas in product(UPPER_DELTAS, UPPER_DELTAS):
        off_jam = (base_jam + d_jam) % C
        off_jas = (base_jas + d_jas) % C

        miss_jam_we = circ_dist((arr_jam_we - off_jam) % C, jam_centre, C)
        miss_jas_we = circ_dist((arr_jas_we - off_jas) % C, jas_centre, C)
        miss_jam_ew = circ_dist((arr_jam_ew - off_jam) % C, jam_centre, C)

        J = (W_ALIGN * (w_we * (miss_jam_we + miss_jas_we) + w_ew * miss_jam_ew)
             + W_SPILLBACK_U * spillback)

        if J < best_J:
            best_J, best_off = J, (off_jam, off_jas)

    return {"Jab": 0.0, "Jam": best_off[0], "Jas": best_off[1]}, best_J


# ─── ОСНОВНОЙ ЦИКЛ СИМУЛЯЦИИ ────────────────────────────────────────────────────

def run(scenario_name: str = "OffsetOnly", output_dir: str = "."):
    traci.start([SUMO_BINARY, "-c", SUMO_CFG, "--no-step-log"])

    offsets = {"Jab": 0.0, "Jam": 23.0, "Jas": 47.0}
    splits  = dict(BASE_SPLIT)
    table   = build_phase_table(splits)

    pending_offsets: Optional[Dict[str, float]] = None
    ema_speed = {key: V_DEFAULT for key in SPEED_DET}
    ema_queue = {key: 0.0       for key in QUEUE_DET}
    flow_acc  = {"WE": 0, "EW": 0}

    last_upper_t   = -UPPER_INTERVAL
    last_metrics_t = -METRICS_INTERVAL

    t_jab_green_start: Optional[float] = None
    t_jas_green_start: Optional[float] = None
    jab_was_green  = False
    jas_was_phase9 = False

    depart_times:     Dict[str, float]               = {}
    prev_speeds:      Dict[str, float]               = {}
    last_known_stats: Dict[str, Tuple[float, float]] = {}

    metrics = CorridorMetrics()

    # ── Phase log ────────────────────────────────────────────────────────────────
    phase_log:   Dict[str, List]  = {tl: [] for tl in TLS_IDS}
    prev_state:  Dict[str, str]   = {tl: "" for tl in TLS_IDS}
    phase_start: Dict[str, float] = {tl: 0.0 for tl in TLS_IDS}

    print(f"[INIT] Scenario: {scenario_name} | Metrics Interval: {METRICS_INTERVAL}s")

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        t = traci.simulation.getTime()

        # ── 1. Регистрация авто ──────────────────────────────────────────────────
        for veh_id in traci.simulation.getDepartedIDList():
            depart_times[veh_id]     = t
            prev_speeds[veh_id]      = 0.0
            last_known_stats[veh_id] = (0.0, 0.0)

        for veh_id in traci.vehicle.getIDList():
            try:
                spd = traci.vehicle.getSpeed(veh_id)
                co2 = traci.vehicle.getCO2Emission(veh_id)

                metrics.add_step_vehicle(spd, co2)

                metrics.nox_mg  += max(0.0, traci.vehicle.getNOxEmission(veh_id))
                metrics.pmx_mg  += max(0.0, traci.vehicle.getPMxEmission(veh_id))
                metrics.co_mg   += max(0.0, traci.vehicle.getCOEmission(veh_id))
                metrics.hc_mg   += max(0.0, traci.vehicle.getHCEmission(veh_id))
                metrics.fuel_mg += max(0.0, traci.vehicle.getFuelConsumption(veh_id))

                if prev_speeds.get(veh_id, 0.0) >= 0.1 and spd < 0.1:
                    metrics.total_stops += 1
                prev_speeds[veh_id] = spd

                last_known_stats[veh_id] = (
                    traci.vehicle.getTimeLoss(veh_id),
                    traci.vehicle.getAccumulatedWaitingTime(veh_id),
                )
            except traci.TraCIException:
                pass

        for veh_id in traci.simulation.getArrivedIDList():
            if veh_id in depart_times:
                loss, wait = last_known_stats.get(veh_id, (0.0, 0.0))
                metrics.record_vehicle(t - depart_times[veh_id], loss, wait)
            for d in (depart_times, prev_speeds, last_known_stats):
                d.pop(veh_id, None)

        # ── 2. Очереди и снимки ──────────────────────────────────────────────────
        raw_queues = {key: get_queue_length(det_list) for key, det_list in QUEUE_DET.items()}
        metrics.update_queues_per_step(raw_queues)

        if t - last_metrics_t >= METRICS_INTERVAL:
            last_metrics_t = t
            metrics.record_interval_snapshot(t)

        # ── 3. EMA скорости и потока ─────────────────────────────────────────────
        for key, det_list in SPEED_DET.items():
            v              = get_approach_speed(det_list, V_DEFAULT)
            ema_speed[key] = EMA_SPEED_A * v + (1 - EMA_SPEED_A) * ema_speed[key]

        for key in QUEUE_DET:
            ema_queue[key] = EMA_ALPHA * raw_queues[key] + (1 - EMA_ALPHA) * ema_queue[key]

        for direction, det_list in FLOW_DET.items():
            flow_acc[direction] += get_total_flow(det_list)

        # ── 4. Детекция фаз для офсетов ──────────────────────────────────────────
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

        # ── 5. Upper MPC ─────────────────────────────────────────────────────────
        if (t - last_upper_t >= UPPER_INTERVAL
                and t_jab_green_start is not None
                and t_jas_green_start is not None):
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
            print(f"[{t:.0f}s] Upper MPC: J={J_up:.2f}  "
                  f"Jam={target_off['Jam']:.1f}  Jas={target_off['Jas']:.1f}")

        # ── 6. Применение офсетов на границе цикла ───────────────────────────────
        if (t % C) < 1.0 and pending_offsets is not None:
            for tl in ("Jam", "Jas"):
                diff        = (pending_offsets[tl] - offsets[tl] + C / 2) % C - C / 2
                step        = max(-OFFSET_MAX_D, min(OFFSET_MAX_D, diff))
                offsets[tl] = (offsets[tl] + step) % C
            if all(
                abs((pending_offsets[tl] - offsets[tl] + C / 2) % C - C / 2) < 0.5
                for tl in ("Jam", "Jas")
            ):
                pending_offsets = None

        # ── 7. Управление светофорами + phase logging ────────────────────────────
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
    run(scenario_name="OffsetOnly")
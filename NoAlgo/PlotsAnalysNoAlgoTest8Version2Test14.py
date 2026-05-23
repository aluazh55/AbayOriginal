import traci
from typing import Dict, List, Tuple
from sim_logger import (
    CorridorMetrics, save_phase_log, get_queue_length,
    QUEUE_DET, METRICS_INTERVAL,
)

# ─── SUMO КОНФИГУРАЦИЯ ──────────────────────────────────────────────────────────
SUMO_BINARY = "sumo-gui"
SUMO_CFG    = "Original.sumocfg"

# ─── КОНСТАНТЫ СВЕТОФОРОВ (для логирования фаз) ─────────────────────────────────
C       = 135
TLS_IDS = ("Jab", "Jam", "Jas")
TLS_MAP = {
    "Jab": "J_Abay_Baitursynov",
    "Jam": "J_Abay_Masanchi",
    "Jas": "J_Abay_Seifullin",
}


# ─── ОСНОВНОЙ ЦИКЛ СИМУЛЯЦИИ ────────────────────────────────────────────────────
def run(scenario_name: str = "NoAlgo", output_dir: str = "."):
    traci.start([SUMO_BINARY, "-c", SUMO_CFG, "--no-step-log"])
    metrics = CorridorMetrics()

    depart_times:     Dict[str, float]               = {}
    prev_speeds:      Dict[str, float]               = {}
    last_known_stats: Dict[str, Tuple[float, float]] = {}
    last_metrics_t   = -METRICS_INTERVAL

    # ── Phase log ────────────────────────────────────────────────────────────────
    phase_log:   Dict[str, List]  = {tl: [] for tl in TLS_IDS}
    prev_state:  Dict[str, str]   = {tl: "" for tl in TLS_IDS}
    phase_start: Dict[str, float] = {tl: 0.0 for tl in TLS_IDS}

    print(f"[INIT] Scenario: {scenario_name} | Logging every {METRICS_INTERVAL}s")

    while traci.simulation.getMinExpectedNumber() > 0:
        traci.simulationStep()
        t = traci.simulation.getTime()

        # 1. Регистрация отправлений
        for veh_id in traci.simulation.getDepartedIDList():
            depart_times[veh_id]     = t
            prev_speeds[veh_id]      = 0.0
            last_known_stats[veh_id] = (0.0, 0.0)

        # 2. Сбор данных в каждом шаге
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

        # 3. Регистрация прибытий
        for veh_id in traci.simulation.getArrivedIDList():
            if veh_id in depart_times:
                loss, wait = last_known_stats.get(veh_id, (0.0, 0.0))
                metrics.record_vehicle(t - depart_times[veh_id], loss, wait)
            for d in (depart_times, prev_speeds, last_known_stats):
                d.pop(veh_id, None)

        # 4. Очереди (каждый шаг)
        raw_queues = {k: get_queue_length(v) for k, v in QUEUE_DET.items()}
        metrics.update_queues_per_step(raw_queues)

        # 5. Снимок time-series
        if t - last_metrics_t >= METRICS_INTERVAL:
            last_metrics_t = t
            metrics.record_interval_snapshot(t)

        # 6. Phase logging — читаем состояние из SUMO (нет своего управления)
        for tl_id in TLS_IDS:
            try:
                new_state = traci.trafficlight.getRedYellowGreenState(TLS_MAP[tl_id])
            except traci.TraCIException:
                continue
            if new_state != prev_state[tl_id]:
                if prev_state[tl_id]:
                    phase_log[tl_id].append({
                        "t_start":  phase_start[tl_id],
                        "duration": t - phase_start[tl_id],
                        "offset":   0.0,
                        "t_local":  phase_start[tl_id] % C,
                        "state":    prev_state[tl_id],
                    })
                prev_state[tl_id]  = new_state
                phase_start[tl_id] = t

    traci.close()
    metrics.final_report(scenario_name=scenario_name, output_dir=output_dir, verbose=False)
    save_phase_log(phase_log, output_dir=output_dir)


if __name__ == "__main__":
    run(scenario_name="NoAlgo")
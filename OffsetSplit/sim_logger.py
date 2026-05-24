"""
sim_logger.py — общий модуль сбора данных для всех сценариев симуляции.

Использование в любом файле сценария:
    from sim_logger import CorridorMetrics, save_phase_log, get_queue_length, QUEUE_DET, SAT_THR
"""

import csv
import os
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import traci

# ─── ОБЩИЕ КОНСТАНТЫ ────────────────────────────────────────────────────────────
SAT_THR               = 30.0
METRICS_INTERVAL      = 60
FUEL_DENSITY_MG_PER_L = 750_000.0

# ─── ДЕТЕКТОРЫ ОЧЕРЕДЕЙ (одинаковы во всех сценариях) ───────────────────────────
QUEUE_DET: Dict[str, List[str]] = {
    "Jab_WE": ["E2_JAB_WE_1", "E2_JAB_WE_2", "E2_JAB_WE_3", "E2_JAB_WN_4", "E2_JAB_WN_5"],
    "Jab_EW": ["E2_JAB_EW_1", "E2_JAB_EW_1-0_1", "E2_JAB_EW_2", "E2_JAB_EW_2_2",
               "E2_JAB_EW_EN_0", "E2_JAB_EW_EN_0_0"],
    "Jam_WE": ["E2_JAM_WE_0", "E2_JAM_WE_0_0", "E2_JAM_WE_1", "E2_JAM_WE_1_1",
               "E2_JAM_WE_2", "E2_JAM_WE_2_2", "E2_JAM_WE_3", "E2_JAM_WE_3_3"],
    "Jam_EW": ["E2_JAM_EW_0", "E2_JAM_EW_0_0", "E2_JAM_EW_1", "E2_JAM_EW_1_1",
               "E2_JAM_EW_2", "E2_JAM_EW_2_2", "E2_JAM_EW_3", "E2_JAM_EW_3_3"],
    "Jas_WE": ["E2_JAS_WE_1", "E2_JAS_WE_2", "E2_JAS_WE_2_2", "E2_JAS_WE_WN_0",
               "E2_JAS_WE_WN_0_0", "E2_JAS_WE_WN_0-1_1", "E2_JAS_WN_3", "E2_JAS_WN_3_3"],
    "Jas_EW": ["E2_JAS_EW_1", "E2_JAS_EW_2", "E2_JAS_EW_2_2", "E2_JAS_EW_EN_0",
               "E2_JAS_EW_EN_0_0", "E2_JAS_EW_EN_0-1_1", "E2_JAS_ES_3", "E2_JAS_ES_3_3"],
    "Jas_NS": ["E2_JAS_NS_0", "E2_JAS_NS_1", "E2_JAS_NS_2"],
    "Jas_SN": ["E2_JAS_SN_0", "E2_JAS_SN_1", "E2_JAS_SN_2"],
}

# ─── ВСПОМОГАТЕЛЬНАЯ ФУНКЦИЯ ─────────────────────────────────────────────────────
def get_queue_length(detector_ids: List[str]) -> float:
    total = 0.0
    for det_id in detector_ids:
        try:
            total += float(traci.lanearea.getLastStepHaltingNumber(det_id))
        except traci.TraCIException:
            pass
    return total


# ─── КЛАСС МЕТРИК ───────────────────────────────────────────────────────────────
@dataclass
class CorridorMetrics:
    # Итоговые показатели
    travel_times:        List[float] = field(default_factory=list)
    time_losses:         List[float] = field(default_factory=list)
    waiting_times_final: List[float] = field(default_factory=list)
    max_waiting_time:    float       = 0.0
    speed_samples:       List[float] = field(default_factory=list)
    total_stops:         int         = 0
    completed_vehicles:  int         = 0
    co2_mg:  float = 0.0
    nox_mg:  float = 0.0
    pmx_mg:  float = 0.0
    co_mg:   float = 0.0
    hc_mg:   float = 0.0
    fuel_mg: float = 0.0
    queue_acc:       float = 0.0
    queue_steps:     int   = 0
    queue_max:       float = 0.0
    spillback_count: int   = 0

    # Time-series (снимки каждые METRICS_INTERVAL секунд)
    ts_time:        List[float] = field(default_factory=list)
    ts_travel_time: List[float] = field(default_factory=list)
    ts_queue:       List[float] = field(default_factory=list)
    ts_throughput:  List[int]   = field(default_factory=list)
    ts_speed:       List[float] = field(default_factory=list)
    ts_spillback:   List[int]   = field(default_factory=list)
    ts_co2_rate:    List[float] = field(default_factory=list)

    # Интервальные аккумуляторы (внутренние)
    _iv_travel_times: List[float] = field(default_factory=list, repr=False)
    _iv_speeds:       List[float] = field(default_factory=list, repr=False)
    _iv_completed:    int         = field(default=0,   repr=False)
    _iv_spillback:    int         = field(default=0,   repr=False)
    _iv_co2:          float       = field(default=0.0, repr=False)
    _iv_queue_acc:    float       = field(default=0.0, repr=False)
    _iv_queue_steps:  int         = field(default=0,   repr=False)

    def record_vehicle(self, travel_t: float, time_loss: float, wait_t: float):
        self.travel_times.append(travel_t)
        self.time_losses.append(time_loss)
        self.waiting_times_final.append(wait_t)
        self.max_waiting_time = max(self.max_waiting_time, wait_t)
        self.completed_vehicles += 1
        self._iv_completed += 1
        self._iv_travel_times.append(travel_t)

    def update_queues_per_step(self, raw_queues: Dict[str, float]):
        q_total = sum(raw_queues.values())
        self.queue_acc   += q_total
        self.queue_steps += 1
        self.queue_max    = max(self.queue_max, q_total)
        is_spillback = any(
            raw_queues.get(k, 0) > SAT_THR
            for k in ("Jam_WE", "Jam_EW", "Jas_WE", "Jas_EW", "Jas_NS", "Jas_SN")
        )
        if is_spillback:
            self.spillback_count += 1
            self._iv_spillback   += 1
        self._iv_queue_acc   += q_total
        self._iv_queue_steps += 1

    def add_step_vehicle(self, spd: float, co2: float):
        self._iv_speeds.append(spd)
        self.speed_samples.append(spd)
        if co2 > 0:
            self._iv_co2  += co2
            self.co2_mg   += co2

    def record_interval_snapshot(self, t: float):
        self.ts_time.append(t)
        self.ts_travel_time.append(
            sum(self._iv_travel_times) / len(self._iv_travel_times)
            if self._iv_travel_times else float("nan")
        )
        self.ts_queue.append(
            self._iv_queue_acc / self._iv_queue_steps
            if self._iv_queue_steps > 0 else 0.0
        )
        self.ts_throughput.append(self._iv_completed)
        self.ts_speed.append(
            sum(self._iv_speeds) / len(self._iv_speeds)
            if self._iv_speeds else 0.0
        )
        self.ts_spillback.append(self._iv_spillback)
        self.ts_co2_rate.append(self._iv_co2)

        self._iv_travel_times.clear()
        self._iv_speeds.clear()
        self._iv_completed   = 0
        self._iv_spillback   = 0
        self._iv_co2         = 0.0
        self._iv_queue_acc   = 0.0
        self._iv_queue_steps = 0

    def save_timeseries_csv(self, scenario_name: str = "scenario", output_dir: str = "."):
        os.makedirs(output_dir, exist_ok=True)
        csv_path = os.path.join(output_dir, f"metrics_{scenario_name}.csv")
        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(["time", "travel_time", "queue", "throughput",
                             "speed", "spillback", "co2_rate_mg"])
            for row in zip(self.ts_time, self.ts_travel_time, self.ts_queue,
                           self.ts_throughput, self.ts_speed,
                           self.ts_spillback, self.ts_co2_rate):
                writer.writerow(row)
        print(f"\n  Time-series CSV сохранён → {csv_path}  ({len(self.ts_time)} строк)")

    def final_report(self, scenario_name: str = "scenario", output_dir: str = ".",
                     verbose: bool = True):
        """
        verbose=True  → полный отчёт (для MPC-сценариев)
        verbose=False → краткий отчёт (для NoAlgo)
        """
        n             = max(1, self.completed_vehicles)
        avg_tt        = sum(self.travel_times) / n        if self.travel_times        else float("nan")
        avg_tl        = sum(self.time_losses)  / n        if self.time_losses         else float("nan")
        avg_wt        = sum(self.waiting_times_final) / n if self.waiting_times_final else float("nan")
        avg_spd       = sum(self.speed_samples) / max(1, len(self.speed_samples))
        avg_q         = self.queue_acc / max(1, self.queue_steps)
        stops_per_veh = self.total_stops / n
        fuel_liters   = self.fuel_mg / FUEL_DENSITY_MG_PER_L

        print("\n" + "=" * 55)
        print("          ИТОГОВЫЕ МЕТРИКИ СИМУЛЯЦИИ")
        print("=" * 55)
        print(f"  Сценарий:                   {scenario_name}")
        print(f"  Завершили маршрут:          {self.completed_vehicles} авт.")
        print(f"\n  [Временные показатели]")
        print(f"  Среднее время в пути:       {avg_tt:.1f} с")

        if verbose:
            print(f"  Среднее время потерь:       {avg_tl:.1f} с/авт.")
            print(f"  Среднее время ожидания:     {avg_wt:.1f} с/авт.")
            print(f"  Макс. время ожидания:       {self.max_waiting_time:.1f} с")
            print(f"\n  [Плавность движения]")
            print(f"  Средняя скорость:           {avg_spd:.2f} м/с  ({avg_spd * 3.6:.1f} км/ч)")
            print(f"  Остановок на авт.:          {stops_per_veh:.2f}")
            print(f"\n  [Очереди]")
            print(f"  Средняя длина очереди:      {avg_q:.1f} авт.")
            print(f"  Макс. длина очереди:        {self.queue_max:.1f} авт.")
            print(f"  Шагов со Spillback:         {self.spillback_count}")
            print(f"\n  [Пропускная способность]")
            print(f"  Throughput:                 {self.completed_vehicles} авт.")
            print(f"\n  [Экология (всего за симуляцию)]")
            print(f"  CO2:  {self.co2_mg / 1e6:.3f} кг  |  NOx: {self.nox_mg / 1e3:.3f} г")
            print(f"  PMx:  {self.pmx_mg / 1e3:.4f} г   |  CO:  {self.co_mg / 1e3:.3f} г")
            print(f"  HC:   {self.hc_mg / 1e3:.3f} г    |  Топливо: {fuel_liters:.3f} л")
        else:
            print(f"  Средняя скорость:           {avg_spd:.2f} м/с")
            print(f"  Макс. длина очереди:        {self.queue_max:.1f} авт.")
            print(f"  Топливо:                    {fuel_liters:.3f} л")

        print("=" * 55)
        self.save_timeseries_csv(scenario_name=scenario_name, output_dir=output_dir)


# ─── ЛОГИРОВАНИЕ ФАЗ (только для сценариев с управлением светофорами) ───────────
def save_phase_log(phase_log: Dict[str, List], output_dir: str = "."):
    """Сохраняет лог переключений фаз. Вызывается только в MPC-сценариях."""
    os.makedirs(output_dir, exist_ok=True)
    for tl_id, entries in phase_log.items():
        path = os.path.join(output_dir, f"phaseOffsetSplit_log_{tl_id}.csv")
        with open(path, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(
                f, fieldnames=["t_start", "duration", "offset", "t_local", "state"]
            )
            writer.writeheader()
            writer.writerows(entries)
        print(f"  Phase log → {path}  ({len(entries)} смен фаз)")

"""Entry point: NoAlgo baseline — SUMO runs its fixed-time plan, we only log."""
from config import SCENARIO_NO_ALGO
from simulation import SimulationRunner

if __name__ == "__main__":
    SimulationRunner(SCENARIO_NO_ALGO).run(output_dir=".")

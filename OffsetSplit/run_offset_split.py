"""Entry point: OffsetSplit — upper + lower MPC (simple saturation model)."""
from config import SCENARIO_OFFSET_SPLIT
from simulation import SimulationRunner

if __name__ == "__main__":
    SimulationRunner(SCENARIO_OFFSET_SPLIT).run(output_dir=".")

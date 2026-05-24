"""Entry point: OffsetOnly — upper MPC adjusts offsets, splits stay fixed."""
from config import SCENARIO_OFFSET_ONLY
from simulation import SimulationRunner

if __name__ == "__main__":
    SimulationRunner(SCENARIO_OFFSET_ONLY).run(output_dir=".")

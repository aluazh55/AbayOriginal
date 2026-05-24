"""Entry point: Gridlock — full MPC with gridlock detection and offset freeze."""
from config import SCENARIO_GRIDLOCK
from simulation import SimulationRunner

if __name__ == "__main__":
    SimulationRunner(SCENARIO_GRIDLOCK).run(output_dir=".")

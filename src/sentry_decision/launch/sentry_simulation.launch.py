"""Compatibility alias: all simulation decisions now use the 2027 MPC entry."""
import runpy
from pathlib import Path

def generate_launch_description():
    return runpy.run_path(str(Path(__file__).with_name('mpc_simulation.launch.py')))[
        'generate_launch_description']()

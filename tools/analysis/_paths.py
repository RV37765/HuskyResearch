"""Shared paths for the analysis tools.

SCRIPTS is the husky_custom_sim scripts folder: the detector, state machine, safety and drift modules
these tools import, so every tool runs the exact code the robot runs. CONFIG is the matching config
folder. BAGS is a default folder for recorded runs, taken from the HUSKY_BAGS environment variable;
every tool that reads a bag also accepts the bag path as an argument.

    export HUSKY_BAGS=/path/to/HuskyBags/2026-10-28      (Linux / WSL)
    set HUSKY_BAGS=C:\\path\\to\\HuskyBags\\2026-10-28     (Windows cmd)
"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, "..", ".."))
SCRIPTS = os.path.join(REPO, "src", "husky_custom_sim", "scripts")
CONFIG = os.path.join(REPO, "src", "husky_custom_sim", "config")
BAGS = os.environ.get("HUSKY_BAGS", os.path.join(HERE, "bags"))

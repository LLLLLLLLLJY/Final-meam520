"""MEAM 5200 final project, Team 14. Course entry: run from labs/final/ as `python final.py`.

The project code is in team14_static_v2/ next to this file. This file keeps the course start
block (move to start_position, team banner, wait for ENTER) as the start code gives it; nothing
moves before it, and the match starts after ENTER.
"""
import runpy
import sys
from pathlib import Path

import numpy as np


if __name__ == "__main__":
    folder = Path(__file__).resolve().parent / "team14_static_v2"
    sys.path.insert(0, str(folder))
    project = runpy.run_path(str(folder / "final.py"))
    match = project["prepare"](competition=True)      # ROS node, arm and camera; no motion
    arm, team = match["arm"], match["team"]

    start_position = np.array([-0.01779206, -0.76012354,  0.01978261, -2.34205014, 0.02984053, 1.54119353, 0.75344866])
    arm.safe_move_to_position(start_position) # on your mark!

    print("\n****************")
    if team == 'blue':
        print("** BLUE TEAM  **")
    else:
        print("**  RED TEAM  **")
    print("****************")
    input("\nWaiting for start... Press ENTER to begin!\n") # get set!
    print("Go!\n") # go!

    project["play"](match)

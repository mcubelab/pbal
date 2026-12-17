#!/usr/bin/env python3
"""Run one trial of the IROS 2023 ablation (Table I of the paper) on a recorded experiment.

Calls the authors' functions in src/Modelling/ablation_analysis01.py with the parameters
of its __main__ block (ground_x, wall_y, rect_w, rect_h), but with the data path taken
from PBAL_DATA instead of the hard-coded lab path.

The vision shape prior (Estimation/image_segmentation.py) samples boundary points with
Python's `random`, so results vary run to run; PBAL_SEED (default 0) seeds it, and
PBAL_SEED=none leaves it unseeded as in the original code.

usage: run_ablation.py wall_pivot|triangle_pivot|object_corner
"""
import os
import random
import sys

SRC = os.path.join(os.environ.get("PBAL_ROOT", "/opt/pbal"), "src")
sys.path.insert(0, SRC)
sys.path.insert(0, os.path.join(SRC, "Estimation"))

import matplotlib  # noqa: E402

matplotlib.use("Agg")

from Modelling import ablation_analysis01 as ab  # noqa: E402

DATA = os.environ.get("PBAL_DATA", "/data/IROS_ablation_data")
FRAME_RATE = 10

TRIALS = {
    # (a) Wall Pivot: rectangle pivoted against the wall
    "wall_pivot": lambda: ab.wall_pivot_ablation(
        "/test_data-experiment0002.pickle", DATA, FRAME_RATE, ground_x=0.0, wall_y=-.25144),
    # (b) Triangle Pivot
    "triangle_pivot": lambda: ab.wall_pivot_ablation(
        "/test_data-experiment0003.pickle", DATA, FRAME_RATE, ground_x=.04358, wall_y=-.22855),
    # (c) Object Corner: rectangle rotated about the hand-side corner, flush with the wall
    "object_corner": lambda: ab.hand_corner_rotate_ablation(
        "/test_data-experiment0004.pickle", DATA, FRAME_RATE,
        ground_x=0.0, wall_y=-.1623, rect_w=.11, rect_h=.18),
}

if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in TRIALS:
        sys.exit("usage: run_ablation.py " + "|".join(TRIALS))
    seed = os.environ.get("PBAL_SEED", "0")
    if seed.lower() != "none":
        random.seed(int(seed))
        print("[ablation] random seed", seed)
    TRIALS[sys.argv[1]]()

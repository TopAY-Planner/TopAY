#!/usr/bin/env python3
"""Upper bound of the success rate: can the base disc alone get from start to goal?

For each stored map, connect the cells whose distance to the nearest obstacle below the base top is
at least the base radius (0.40 m), on a 5 cm grid, and look whether start and goal are in one part.
A problem that fails this test has no solution for any planner. The second column uses 0.50 m, the
clearance of the planner's own grid search.
"""
import csv
import glob
import os
import re
import sys

import numpy as np
from scipy.ndimage import label

from check_trajectories import SIZE, Map

CELL = 0.05


def connected(free, start, goal):
    parts, _ = label(free, np.ones((3, 3)))
    found = []
    for point in (start, goal):
        index = np.floor((point + SIZE[:2] / 2) / CELL).astype(int)
        low = np.maximum(index - 1, 0)
        window = parts[low[0]:index[0] + 2, low[1]:index[1] + 2]
        found.append(set(window[window > 0]))
    return bool(found[0] & found[1])


def main():
    for folder in sys.argv[1:]:
        ends = {}
        with open(os.path.join(folder, "trials.csv"), newline="") as handle:
            for row in csv.reader(handle):
                item = ends.setdefault(int(row[0]), {"ok": {}})
                item["start"], item["goal"] = np.array(row[5:7], float), np.array(row[15:17], float)
                item["ok"][row[1]] = row[2] == "1"
        counts = {0.40: [0, 0], 0.50: [0, 0]}
        solved = total = 0
        for name in glob.glob(os.path.join(folder, "map_*.f32")):
            item = ends[int(re.search(r"map_(\d+)", name).group(1))]
            obstacles = Map(name)
            axes = [-SIZE[k] / 2 + CELL * (np.arange(int(round(SIZE[k] / CELL))) + 0.5) for k in (0, 1)]
            cells = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1)
            distance = obstacles.grid2(cells.reshape(-1, 2)).reshape(cells.shape[:2])
            success = any(item["ok"].values())
            total += 1
            solved += success
            for radius, count in counts.items():
                possible = connected(distance >= radius, item["start"], item["goal"])
                count[0] += possible
                count[1] += success and not possible
        print("%s: %d maps, solved by some method %d (%.1f %%); base can reach the goal: %d (%.1f %%) with "
              "0.40 m, %d (%.1f %%) with 0.50 m; solved although not reachable: %d, %d"
              % (os.path.basename(folder.rstrip("/")), total, solved, 100.0 * solved / total,
                 counts[0.40][0], 100.0 * counts[0.40][0] / total, counts[0.50][0],
                 100.0 * counts[0.50][0] / total, counts[0.40][1], counts[0.50][1]))
    return 0


if __name__ == "__main__":
    sys.exit(main())

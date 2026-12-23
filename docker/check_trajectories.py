#!/usr/bin/env python3
"""Independent check of the trajectories and maps written by a benchmark run.

It uses none of the planner's code: polynomials, integration of the base, forward kinematics and
distances are computed here with NumPy and SciPy. The robot model (limits, spheres) is the one of
fake_moma/moma_param.h.
"""
import argparse
import csv
import glob
import os
import re
import sys

import numpy as np
from scipy.interpolate import RegularGridInterpolator
from scipy.ndimage import distance_transform_edt
from scipy.spatial import cKDTree

LIMITS_VEL = np.array([1.25, 1.0] + [2.35] * 7)      # yaw rate, speed, joints
LIMITS_ACC = np.array([1.0, 0.8] + [6.28] * 7)
LIMITS_POS = np.array([3.1, 2.26, 3.1, 2.355, 3.1, 2.23, 6.28])
BASE_RADIUS, BASE_HEIGHT = 0.4, 0.155
LENGTHS = [0.139, 0.1015, 0.1525, 0.1035, 0.1285, 0.0815, 0.144, 0.05]
SPHERES = [[(0.049, 0.06), (0.139, 0.06)], [(0.1015, 0.08)], [(0.0725, 0.055), (0.1525, 0.055)],
           [(0.1035, 0.07)], [(0.0585, 0.055), (0.1285, 0.055)], [(0.0815, 0.06)],
           [(0.074, 0.055), (0.144, 0.055)], [(0.1, 0.08)]]
RADII = np.array([r for link in SPHERES for _, r in link])
# Section IV-B of the paper has smaller radii than the code for six spheres (4 and 3.5 cm, not 5.5).
RADII_PAPER = np.array([6, 6, 8, 4, 4, 7, 3.5, 3.5, 6, 3.5, 3.5, 8]) / 100.0
CELL, SIZE = 0.1, np.array([20.0, 20.0, 1.6])
STEP = 0.01


def rot(angle, axis):
    c, s, o, i = np.cos(angle), np.sin(angle), np.zeros_like(angle), np.ones_like(angle)
    rows = [[c, -s, o], [s, c, o], [o, o, i]] if axis == "z" else [[c, o, s], [o, i, o], [-s, o, c]]
    return np.moveaxis(np.array(rows), 2, 0)


def arm_spheres(base, joints):
    """Centres (time, sphere, 3) of the twelve arm spheres."""
    turn = rot(base[:, 2], "z")
    point = np.column_stack([base[:, 0], base[:, 1], np.full(len(base), BASE_HEIGHT)])
    point = point + turn @ np.array([0.0, 0.115, 0.016])
    half = np.sqrt(0.5)
    turn = turn @ np.array([[half, half, 0.0], [-half, half, 0.0], [0.0, 0.0, 1.0]])
    centres = []
    for link, spheres in enumerate(SPHERES):
        for offset, _ in spheres:
            centres.append(point + turn[:, :, 2] * offset)
        point = point + turn[:, :, 2] * LENGTHS[link]
        if link < 7:
            turn = turn @ rot(joints[:, link], "z" if link % 2 == 0 else "y")
    return np.stack(centres, axis=1)


ZERO = arm_spheres(np.zeros((1, 3)), np.zeros((1, 7)))[0]
PAIRS = [(i, j) for i in range(12) for j in range(i + 1, 12)
         if np.linalg.norm(ZERO[i] - ZERO[j]) >= RADII[i] + RADII[j]]


def evaluate(coeffs, times, order):
    """Value of the order-th derivative; coefficients have the highest power first."""
    out = np.zeros((len(times), 9))
    for column in range(6 - order):
        power = 5 - column
        factor = np.prod([power - k for k in range(order)]) if order else 1.0
        out += factor * coeffs[:, column] * times[:, None] ** (power - order)
    return out


def load(path):
    with open(path) as handle:
        start = np.array(handle.readline().split(), float)
        rows = np.array([line.split() for line in handle], float)
    return start, rows[:, 0], rows[:, 1:].reshape(-1, 9, 6)


def sample(durations, coeffs, order, step):
    total = durations.sum()
    times = np.append(np.arange(0.0, total, step), total)
    edges = np.concatenate([[0.0], np.cumsum(durations)])
    piece = np.clip(np.searchsorted(edges, times, side="right") - 1, 0, len(durations) - 1)
    out = np.zeros((len(times), 9))
    for index in np.unique(piece):
        mask = piece == index
        out[mask] = evaluate(coeffs[index], times[mask] - edges[index], order)
    return times, out


def base_path(start, durations, coeffs):
    """x, y, yaw at every STEP: Simpson's rule on each 1 ms interval."""
    fine = 0.0005
    times, pos = sample(durations, coeffs, 0, fine)
    _, vel = sample(durations, coeffs, 1, fine)
    flow = vel[:, 1:2] * np.column_stack([np.cos(pos[:, 0]), np.sin(pos[:, 0])])
    count = (len(times) - 2) // 2                      # the last, shorter interval is added below
    area = (flow[0:2 * count:2] + 4.0 * flow[1:2 * count:2] + flow[2:2 * count + 1:2]) * fine / 3.0
    place = np.vstack([[0.0, 0.0], np.cumsum(area, axis=0)]) + start[:2]
    rest = np.arange(2 * count, len(times) - 1)
    end = place[-1] + sum(0.5 * (flow[k] + flow[k + 1]) * (times[k + 1] - times[k]) for k in rest)
    keep = np.arange(0, count + 1, int(round(STEP / (2 * fine))))
    return (np.vstack([place[keep], end]), np.concatenate([times[2 * keep], times[-1:]]))


class Map:
    """Obstacles of one trial: the points themselves and the planner's 0.1 m distance grids."""

    def __init__(self, path):
        points = np.fromfile(path, np.float32).reshape(-1, 3).astype(float)
        self.tree = cKDTree(points)
        self.low = cKDTree(points[points[:, 2] < BASE_HEIGHT][:, :2])
        shape = np.ceil(SIZE / CELL - 1e-9).astype(int)
        index = np.floor((points + [SIZE[0] / 2, SIZE[1] / 2, 0.0]) / CELL).astype(int)
        flat = np.zeros(shape[:2], bool)
        inside = np.all((index[:, :2] >= 0) & (index[:, :2] < shape[:2]), axis=1)
        chosen = index[inside & (points[:, 2] < BASE_HEIGHT)]
        flat[chosen[:, 0], chosen[:, 1]] = True
        full = np.zeros(shape, bool)
        chosen = index[inside & (index[:, 2] >= 0) & (index[:, 2] < shape[2])]
        full[chosen[:, 0], chosen[:, 1], chosen[:, 2]] = True
        self.grid2, self.grid3 = self.field(flat), self.field(full)

    @staticmethod
    def field(occupied):
        dist = CELL * distance_transform_edt(~occupied)
        depth = CELL * distance_transform_edt(occupied)
        dist = np.where(depth > 0, CELL - depth, dist)
        origin = [-SIZE[0] / 2, -SIZE[1] / 2, 0.0]
        axes = [origin[k] + CELL * (np.arange(n) + 0.5) for k, n in enumerate(dist.shape)]
        call = RegularGridInterpolator(axes, dist)
        low = np.array([a[0] for a in axes])
        high = np.array([a[-1] for a in axes])
        return lambda p: call(np.clip(p, low, high))


def check(trial_map, start, goal, path):
    origin, durations, coeffs = load(path)
    place, times = base_path(origin, durations, coeffs)
    _, vel = sample(durations, coeffs, 1, STEP)
    _, acc = sample(durations, coeffs, 2, STEP)
    _, pos = sample(durations, coeffs, 0, STEP)
    size = min(len(place), len(pos))
    last = pos[-1]
    pos, place = pos[:size], place[:size]
    base = np.column_stack([place, pos[:, 0]])
    arm = arm_spheres(base, pos[:, 2:])
    out = {"duration": durations.sum(), "length": np.abs(np.trapz(np.abs(vel[:, 1]), dx=STEP))}
    out["start_error"] = max(np.abs(origin[:2] - start[:2]).max(), np.abs(pos[0, 2:] - start[3:]).max())
    end_xy, _ = base_path(origin, durations, coeffs)
    out["goal_xy"] = np.linalg.norm(end_xy[-1] - goal[:2])
    out["goal_yaw"] = abs((last[0] - goal[2] + np.pi) % (2 * np.pi) - np.pi)
    out["goal_joints"] = np.abs(last[2:] - goal[3:]).max()
    jumps = []
    for order in range(3):
        ends = [evaluate(coeffs[k], np.array([durations[k]]), order)[0] for k in range(len(coeffs) - 1)]
        begins = [evaluate(coeffs[k + 1], np.zeros(1), order)[0] for k in range(len(coeffs) - 1)]
        jumps.append(np.abs(np.array(ends) - np.array(begins)).max() if ends else 0.0)
    out["jump"] = max(jumps)
    out["vel_ratio"] = (np.abs(vel).max(axis=0) / LIMITS_VEL).max()
    out["acc_ratio"] = (np.abs(acc).max(axis=0) / LIMITS_ACC).max()
    out["joint_ratio"] = (np.abs(pos[:, 2:]).max(axis=0) / LIMITS_POS).max()
    out["end_speed"] = max(np.abs(vel[0]).max(), np.abs(vel[-1]).max())
    points = arm.reshape(-1, 3)
    radii = np.tile(RADII, len(arm))
    low = points[:, 2] < SIZE[2]                       # the planner's grid ends at 1.6 m
    out["base_grid"] = trial_map.grid2(base[:, :2]).min()
    out["base_points"] = trial_map.low.query(base[:, :2])[0].min()
    grid = np.where(low, trial_map.grid3(points), np.inf)
    out["arm_grid"] = grid.reshape(-1, 12).min(axis=0)
    out["arm_grid_ratio"] = (grid / radii).min()
    out["arm_paper_ratio"] = (grid / np.tile(RADII_PAPER, len(arm))).min()
    out["arm_points"] = (trial_map.tree.query(points)[0] - radii).min()
    out["self"] = min((np.linalg.norm(arm[:, i] - arm[:, j], axis=1) - RADII[i] - RADII[j]).min()
                      for i, j in PAIRS)
    out["arm_base"] = (arm[:, 1:, 2] - RADII[1:] - BASE_HEIGHT - 0.016).min()
    return out


def printed_minima(folder):
    """The base distances that the planner printed, to validate this checker (one per path)."""
    found, block = {}, []
    with open(os.path.join(folder, "node.log"), encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = re.sub(r"\x1b\[[0-9;]*m", "", line)
            block += [float(v) for v in re.findall(r"chassis min distance: ([0-9.]+)", line)]
            trial = re.search(r"\[trial\] (\d+) (\w+) succ", line)
            if trial:
                found[(int(trial.group(1)), trial.group(2))] = block
                block = []
    return found


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", nargs="+", help="output folder of run_bench.py")
    parser.add_argument("--csv", help="write one line per trajectory")
    args = parser.parse_args()
    lines = []
    for folder in args.folder:
        ends = {}
        with open(os.path.join(folder, "trials.csv"), newline="") as handle:
            for row in csv.reader(handle):
                ends[(int(row[0]), row[1])] = (np.array(row[5:15], float), np.array(row[15:25], float))
        printed = printed_minima(folder)
        results = {}
        for name in sorted(glob.glob(os.path.join(folder, "map_*.f32"))):
            trial = int(re.search(r"map_(\d+)", name).group(1))
            files = sorted(glob.glob(os.path.join(folder, "traj_%d_*.txt" % trial)))
            if not files:
                continue
            trial_map = Map(name)
            for path in files:
                method = os.path.basename(path)[:-4].split("_")[2]
                result = check(trial_map, *ends[(trial, method)], path)
                values = printed.get((trial, method), [])
                result["printed"] = min((abs(v - result["base_grid"]) for v in values), default=np.nan)
                results.setdefault(method, []).append(result)
                lines.append([os.path.basename(folder.rstrip("/")), trial, method] +
                             ["%.5f" % result[k] for k in sorted(result) if k != "arm_grid"])
        for method, items in results.items():
            report(os.path.basename(folder.rstrip("/")), method, items)
    if args.csv and lines:
        keys = sorted(k for k in result if k != "arm_grid")
        with open(args.csv, "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow(["run", "trial", "method"] + keys)
            writer.writerows(lines)
    return 0


def report(run, method, items):
    def column(key):
        return np.array([item[key] for item in items])

    count = len(items)

    def share(mask):
        return "%d/%d (%.1f %%)" % (mask.sum(), count, 100.0 * mask.mean())

    limits = (column("vel_ratio") <= 1.02) & (column("acc_ratio") <= 1.02) & (column("joint_ratio") <= 1.02)
    base_free = column("base_grid") >= 0.98 * BASE_RADIUS
    arm_free = column("arm_grid_ratio") >= 0.99
    print("-- %s, %s: %d trajectories, mean duration %.2f s, mean base path %.2f m"
          % (run, method, count, column("duration").mean(), column("length").mean()))
    print("   goal: position error max %.4f m, yaw max %.1e rad, joints max %.1e rad; start error max %.1e"
          % (column("goal_xy").max(), column("goal_yaw").max(), column("goal_joints").max(),
             column("start_error").max()))
    print("   largest jump of position, speed or acceleration between pieces %.1e; speed at both ends %.1e"
          % (column("jump").max(), column("end_speed").max()))
    print("   largest use of the limits: speed %.3f, acceleration %.3f, joint range %.3f; inside 102 %%: %s"
          % (column("vel_ratio").max(), column("acc_ratio").max(), column("joint_ratio").max(), share(limits)))
    print("   base clear of obstacles (planner's grid, 98 %% of 0.40 m): %s; nearest obstacle point %.3f m"
          % (share(base_free), column("base_points").min()))
    print("   arm clear of obstacles (planner's grid, 99 %% of the radii): %s; with the radii of the paper: %s"
          % (share(arm_free), share(column("arm_paper_ratio") >= 0.99)))
    print("   arm spheres against the obstacle points: free %s, deeper than 1 cm %s, 2 cm %s, 5 cm %s"
          % (share(column("arm_points") >= 0), share(column("arm_points") < -0.01),
             share(column("arm_points") < -0.02), share(column("arm_points") < -0.05)))
    print("   arm against itself: overlap over 1 cm in %s; arm lower than the base top by over 1 cm in %s"
          % (share(column("self") < -0.01), share(column("arm_base") < -0.01)))
    print("   checker against the distance printed by the planner: median difference %.4f m"
          % np.nanmedian(column("printed")))
    print("   all checks passed (limits, base, arm on the planner's grid): %s"
          % share(limits & base_free & arm_free))


if __name__ == "__main__":
    sys.exit(main())

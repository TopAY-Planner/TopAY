#!/usr/bin/env python3
"""Run one of the authors' benchmark launch files without a display and summarise it.

Example: run_bench.py benchmark_tables --trials 100 --dist 3 8 --out out
"""
import argparse
import csv
import os
import re
import signal
import subprocess
import sys
import time

METHODS = ("TopAY", "JPSOnly", "Sequential")
COLOUR = re.compile(r"\x1b\[[0-9;]*m")


def goal_command():
    """The message of the authors' start.sh: any goal starts the benchmark."""
    return ["rostopic", "pub", "-1", "/move_base_simple/goal", "geometry_msgs/PoseStamped",
            "{pose: {orientation: {w: 1.0}}}"]


def tail_text(path, size=20000):
    with open(path, "rb") as handle:
        handle.seek(0, os.SEEK_END)
        handle.seek(max(0, handle.tell() - size))
        return handle.read().decode("utf-8", "replace")


def wait_for(path, text, process, limit):
    """Wait until the log contains text; False if the process ends or the limit passes."""
    start = time.time()
    while time.time() - start < limit:
        if text in tail_text(path):
            return True
        if process.poll() is not None:
            return False
        time.sleep(1.0)
    return False


def wait_subscriber(process, limit=60):
    start = time.time()
    while time.time() - start < limit and process.poll() is None:
        info = subprocess.run(["rostopic", "info", "/move_base_simple/goal"],
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, check=False)
        if b"/planner_node" in info.stdout:
            return True
        time.sleep(1.0)
    return False


def launch(args, out):
    """Start the launch file, send the goal, wait for the authors' summary, stop. Return ok."""
    log = os.path.join(out, "node.log")
    env = dict(os.environ, TOPAY_DUMP_DIR=out, TOPAY_DUMP_EVERY=str(args.every))
    here = os.path.dirname(os.path.abspath(__file__))
    command = ["roslaunch", os.path.join(here, "bench.launch"), "file:=" + args.file,
               "stat_num:=%d" % args.trials, "dist_min:=%g" % args.dist[0],
               "dist_max:=%g" % args.dist[1], "sim_time:=" + str(args.slow > 1).lower()]
    with open(log, "wb") as handle:
        process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, env=env)
        clock = None
        if args.slow > 1:
            clock = subprocess.Popen([sys.executable, os.path.join(here, "slow_clock.py"), str(args.slow)])
        ok = wait_subscriber(process)
        if ok:
            subprocess.run(goal_command(), stdout=subprocess.DEVNULL, check=False)
            ok = wait_for(log, "Comparison:\tNum:", process, args.limit)
        if clock is not None:
            clock.terminate()
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=60)
        except subprocess.TimeoutExpired:
            process.kill()
    return ok


def mean(values):
    return sum(values) / len(values) if values else float("nan")


def read_trials(out):
    rows = {}
    with open(os.path.join(out, "trials.csv"), newline="") as handle:
        for row in csv.reader(handle):
            rows.setdefault(row[1], {})[int(row[0])] = (row[2] == "1", float(row[3]), float(row[4]))
    return rows


def stages(out):
    """Stage times from the authors' own messages, per method, and the use of the OMPL fallback."""
    result = {m: {"topo": [], "paths": [], "stage1": [], "stage2": [], "ompl": 0} for m in METHODS}
    block = {"topo": [], "paths": [], "stage1": [], "stage2": [], "ompl": 0}
    patterns = {"topo": re.compile(r"\[Topo\]: total time: (\d+(?:\.\d+)?(?:e[+-]?\d+)?),"),
                "paths": re.compile(r"\[Threads\] Starting (\d+) threads"),
                "stage1": re.compile(r"First stage finished in (\d+(?:\.\d+)?(?:e[+-]?\d+)?) ms"),
                "stage2": re.compile(r"Second stage (?:done|failed)\. finished in (\d+(?:\.\d+)?(?:e[+-]?\d+)?) ms")}
    with open(os.path.join(out, "node.log"), encoding="utf-8", errors="replace") as handle:
        for line in handle:
            line = COLOUR.sub("", line)
            for key, pattern in patterns.items():
                for match in pattern.finditer(line):
                    block[key].append(float(match.group(1)))
            if "Begin OMPL planning" in line:
                block["ompl"] += 1
            found = re.search(r"\[trial\] \d+ (\w+) succ", line)
            if found:
                target = result[found.group(1)]
                for key in ("topo", "paths", "stage1", "stage2"):
                    target[key] += block[key]
                target["ompl"] += block["ompl"]
                block = {"topo": [], "paths": [], "stage1": [], "stage2": [], "ompl": 0}
    return result


def summarise(out):
    """Success rate over all trials; T.P. and T.D. where all methods succeed, as in the paper."""
    rows = read_trials(out)
    methods = [m for m in METHODS if m in rows]
    trials = sorted(set.intersection(*(set(rows[m]) for m in methods)))
    common = [t for t in trials if all(rows[m][t][0] for m in methods)]
    summary = {}
    times = stages(out)
    print("method      S.R. (%%)          T.P. (ms)  T.D. (s)  [T.P. and T.D. over %d common successes]"
          % len(common))
    for method in methods:
        good = sum(rows[method][t][0] for t in trials)
        summary[method] = {"n": len(trials), "sr": 100.0 * good / len(trials),
                           "tp": 1000.0 * mean([rows[method][t][1] for t in common]),
                           "td": mean([rows[method][t][2] for t in common])}
        line = summary[method]
        print("%-10s %5.1f (%d/%d)  %9.1f  %8.2f" % (method, line["sr"], good, len(trials),
                                                     line["tp"], line["td"]))
    for method in methods:
        info = times[method]
        print("  stages of %-10s topological search %.1f ms, %.2f paths in parallel, "
              "first stage %.1f ms, second stage %.1f ms per path; OMPL fallback in %d trials"
              % (method, 1000.0 * mean(info["topo"]), mean(info["paths"]), mean(info["stage1"]),
                 mean(info["stage2"]), info["ompl"]))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", choices=("benchmark_tables", "benchmark_cuboids",
                                         "ablation_tables", "ablation_cuboids"))
    parser.add_argument("--trials", type=int, default=100)
    parser.add_argument("--dist", type=float, nargs=2, default=(3.0, 8.0), metavar=("MIN", "MAX"))
    parser.add_argument("--every", type=int, default=1, help="keep map and trajectory of every n-th trial")
    parser.add_argument("--limit", type=float, default=7200.0, help="time limit in seconds")
    parser.add_argument("--slow", type=float, default=1.0,
                        help="run the ROS clock this many times slower than real time")
    parser.add_argument("--out", required=True)
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    if os.path.exists(os.path.join(args.out, "trials.csv")):
        sys.exit("%s already holds a run" % args.out)
    begin = time.time()
    print("== %s, %d trials, start-goal distance %g to %g m" % (args.file, args.trials, *args.dist),
          flush=True)
    ok = launch(args, args.out)
    print("wall time %.0f s, load average %.1f %.1f %.1f" % (time.time() - begin, *os.getloadavg()))
    text = COLOUR.sub("", tail_text(os.path.join(args.out, "node.log")))
    for line in text.splitlines():
        if re.match(r"(MOMA|NONTOPO|SEQ|Comparison):", line):
            print("authors' summary | " + line)
    if not os.path.exists(os.path.join(args.out, "trials.csv")):
        sys.exit("[bench] no trial finished; end of the log:\n" + text[-2000:])
    summarise(args.out)
    print("[bench] " + ("complete" if ok else "NOT complete"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())

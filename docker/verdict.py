#!/usr/bin/env python3
"""Judge the default demo and print one result line.

1. Self-test of the container; it alone decides the result. The run must agree with our own rows of
   400 problems per scene (Table II, "Small", 3 to 8 m, 2 CPUs), within the sampling error of a short
   run, and the independent check of the trajectories must pass. The limits are one-sided, so a
   faster computer may do better. Each of the four limits is exceeded by chance in at most 0.25 % of
   the runs, together about 1 %. They were fixed on 2026-12-23, before the first run with them.
     success rate: predictive (beta-binomial) distribution, given the 400-problem row
     mean duration: SIGMAS standard errors above our mean (from a bootstrap; the durations are skewed)
   Trajectories: every one at its goal (2 cm), and all but at most one per scene within the limits
   (2 % margin) and with the base clear of obstacles (2 % margin).
2. Comparison with Table II of the paper, printed as information. Its limits were chosen before the
   first counted run: success at least 90 % (Cuboids) and 75 % (Tables), duration within 15 %.

Planning times are printed by run_bench.py and not judged: they depend on the CPU.
"""
import csv
import math
import os
import re
import sys

# scene: success rate (%), duration (s), lowest success rate (%) of the comparison with the paper
PAPER = {"cuboids": (98.0, 11.4, 90.0), "tables": (87.5, 12.4, 75.0)}
# scene: problems, successes, mean and standard deviation of the durations (s) in our own rows
OURS = {"cuboids": (400, 382, 12.487, 3.680), "tables": (400, 326, 14.341, 5.303)}
CHANCE = 0.0025
SIGMAS = 3.04


def lowest_successes(count, total, good):
    """Smallest number of successes in count problems that is not below the CHANCE quantile."""
    a, b = good + 0.5, total - good + 0.5
    log = math.lgamma
    below = 0.0
    for k in range(count + 1):
        below += math.exp(log(count + 1) - log(k + 1) - log(count - k + 1) + log(k + a)
                          + log(count - k + b) - log(count + a + b) + log(a + b) - log(a) - log(b))
        if below > CHANCE:
            return k
    return count


def read_scene(folder, scene):
    with open(os.path.join(folder, scene, "trials.csv"), newline="") as handle:
        rows = list(csv.reader(handle))
    return len(rows), [float(r[4]) for r in rows if r[2] == "1"]


def check_trajectories(folder):
    with open(os.path.join(folder, "check.txt"), encoding="utf-8") as handle:
        text = handle.read()
    errors = [float(v) for v in re.findall(r"position error max ([0-9.]+) m", text)]
    shares = re.findall(r"(?:inside 102 %|98 % of 0\.40 m\)): (\d+)/(\d+)", text)
    return (len(errors) == 2 and max(errors) <= 0.02 and len(shares) == 4
            and all(int(b) - int(a) <= 1 for a, b in shares))


def word(ok):
    return "ok" if ok else "NOT ok"


def main():
    folder = sys.argv[1]
    scenes = {scene: read_scene(folder, scene) for scene in PAPER}

    print("[demo] Comparison with the paper (Table II, 3 to 8 m; information only):")
    for scene, (paper_rate, paper_time, lowest) in PAPER.items():
        count, good = scenes[scene]
        rate = 100.0 * len(good) / count
        duration = sum(good) / max(1, len(good))
        ok = rate >= lowest and abs(duration / paper_time - 1.0) <= 0.15
        print("[demo]   %-7s success %.1f %% (paper %.1f, at least %.0f), duration %.2f s (paper %.1f, "
              "within 15 %%): %s" % (scene, rate, paper_rate, lowest, duration, paper_time, word(ok)))

    print("[demo] Self-test of the container (against our own 400 problems per scene):")
    passed = True
    for scene, (total, solved, mean, spread) in OURS.items():
        count, good = scenes[scene]
        duration = sum(good) / max(1, len(good))
        lowest = lowest_successes(count, total, solved)
        longest = mean + SIGMAS * spread * math.sqrt(total / (count * solved) + 1.0 / solved)
        ok = len(good) >= lowest and 0.0 < duration <= longest
        passed = passed and ok
        print("[demo]   %-7s success %d of %d (ours %.1f %%, at least %d), duration %.2f s (ours %.1f, at "
              "most %.2f): %s" % (scene, len(good), count, 100.0 * solved / total, lowest, duration, mean,
                                  longest, word(ok)))
    ok = check_trajectories(folder)
    passed = passed and ok
    print("[demo]   goals, limits and base clearance of all trajectories: " + word(ok))
    print("[demo] Note: the planner has wall-clock time budgets. On a slower or loaded computer the success "
          "rate can drop, and the self-test can fail, although the container is in order.")
    print("[demo] RESULT: " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())

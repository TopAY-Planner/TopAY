---
venue: ICRA
year: 2026
repo: TopAY-Planner__TopAY
url: https://github.com/TopAY-Planner/TopAY
commit: 0ab289c
paper: "TopAY: Efficient Trajectory Planning for Differential Drive Mobile Manipulators via Topological Paths Search and Arc Length-Yaw Parameterization"
languages: C++
ros: ROS 1 Noetic
upstream_docker: Dockerfile works
replication_files: "docker/Dockerfile.demo, docker/run_demo.sh, docker/bench.sh, docker/run_bench.py, docker/bench.launch, docker/slow_clock.py, docker/check_trajectories.py, docker/check_feasible.py, docker/verdict.py, docker/per_trial_record.patch"
base_image: "the authors' image (osrf/ros:noetic-desktop-full, pinned by digest)"
gpu_required: "no"
data: "synthetic (random rooms made by the authors' generator, as in the paper)"
demo: "the authors' benchmark launch files in both scenes (60 problems each), then an independent check of every trajectory"
run_command: "docker build -t topay . && docker build -f docker/Dockerfile.demo -t topay:demo . && docker run --rm topay:demo"
result: partial
result_detail: "Table I order reproduced (400 random problems per row, paper 1000; 2 CPUs): success TopAY/JPSOnly/Sequential 92.8/84.2/94.8 % in Cuboids, 79.2/76.5/81.5 % in Tables (paper 94.4/88.1/95.1 and 92.5/88.4/92.2), TopAY 2.7 and 2.5 times faster than Sequential (paper 3.6 and 4.4). Table II TopAY success 95.5/90.8/83.0 % in Cuboids and 81.5/57.8/38.5 % in Tables (paper 98.0/98.2/97.0 and 87.5/74.1/61.8): 5 of 6 more than 5 points low, mostly from wall-clock budgets on slow CPUs (3 times slower ROS clock: 93.3 % Cuboids large, 65.3 % and 86.7 % Tables large and small). Trajectory durations 4 to 16 % longer. Arm too close to obstacles in 16 % of 619 accepted trajectories. REMANI not released. Default demo (60 per scene): container self-test against our own rows, PASS in 7 of 7 runs (introduced 2026-12-23 after an earlier demo that judged by the paper failed 1 of 2 runs)"
fixes: "none needed to build; start.sh replaced (not executable, stray character breaks its YAML message); write permission for env/map.pcd to run as non-root; optional per-trial record patched into the image copy"
image_size: 6.3 GB
build_minutes: 12
work_minutes: 200
date: "2026-12-23"
---

## Summary

Partial. All four benchmark launch files of the release run without a display or a GPU. We ran TopAY for every cell of
Tables I and II with 400 random problems per row (paper: 1000), on 2 CPUs of a shared machine.

- **Ablation (Table I): the order of the methods is reproduced.** TopAY succeeds more often than JPSOnly and about as often
  as Sequential, and it is about 2.5 times faster than Sequential (paper: 3.6 and 4.4 times, on 12 cores).
- **Comparison (Table II): five of six success rates are more than 5 points below the paper**, and the gap grows with the
  distance. The planner has wall-clock time budgets, and our CPUs are too slow for them. With the ROS clock three times
  slower, so that the budgets last longer, three rows that we repeated came within 4 points of the paper, and their planning
  times were at or below the paper's.
- **REMANI**, the baseline of Table II, is not in the release, so the comparison between the two planners was not tested.
- **The accepted trajectories are not always free of arm collisions.** In 101 of 619 checked TopAY trajectories (16 %) the
  arm comes closer to an obstacle than the planner's own limit. In 74 of the 101 an obstacle point lies inside a sphere of
  the arm model. The code prints this distance, but the line that would reject the trajectory is commented out.

### Table II, TopAY

| Scene | Distance | S.R. paper | here | T.D. paper | here | T.P. paper | here |
|---|---|---|---|---|---|---|---|
| Cuboids | 3 to 8 m | 98.0 % | 95.5 % | 11.4 s | 12.5 s | 225 ms | 505 ms |
| Cuboids | 8 to 15 m | 98.2 % | 90.8 % | 18.1 s | 19.0 s | 383 ms | 967 ms |
| Cuboids | 15 to 30 m | 97.0 % | 83.0 % | 25.5 s | 26.5 s | 581 ms | 1447 ms |
| Tables | 3 to 8 m | 87.5 % | 81.5 % | 12.4 s | 14.3 s | 226 ms | 522 ms |
| Tables | 8 to 15 m | 74.1 % | 57.8 % | 20.0 s | 22.4 s | 418 ms | 1002 ms |
| Tables | 15 to 30 m | 61.8 % | 38.5 % | 28.6 s | 30.2 s | 795 ms | 1628 ms |

S.R. is the success rate, T.P. the planning time and T.D. the duration of the trajectory. T.P. and T.D. are means over
the successes.

### Table I, ablation

| Scene | Method | S.R. paper | here | T.D. paper | here | T.P. paper | here |
|---|---|---|---|---|---|---|---|
| Cuboids | TopAY | 94.4 % | 92.8 % | 13.2 s | 12.3 s | 218 ms | 477 ms |
| Cuboids | JPSOnly | 88.1 % | 84.2 % | 13.7 s | 12.6 s | 226 ms | 372 ms |
| Cuboids | Sequential | 95.1 % | 94.8 % | 13.0 s | 11.8 s | 783 ms | 1266 ms |
| Tables | TopAY | 92.5 % | 79.2 % | 15.6 s | 14.6 s | 312 ms | 499 ms |
| Tables | JPSOnly | 88.4 % | 76.5 % | 15.6 s | 14.5 s | 295 ms | 403 ms |
| Tables | Sequential | 92.2 % | 81.5 % | 15.3 s | 14.3 s | 1363 ms | 1230 ms |

As in the paper, T.P. and T.D. count only the problems that all three methods solve (327 and 277 of 400).

- The three methods get the same 400 problems, so the differences are paired. TopAY against JPSOnly: 43 problems solved only
  by TopAY and 9 only by JPSOnly in Cuboids, 30 against 19 in Tables. The second difference is within chance.
- In the paper TopAY takes about as long as JPSOnly. Here it takes 24 to 28 % longer: it optimises 3 to 4 paths at once, and
  2 CPUs cannot run them side by side.

### With a slower clock (exploratory, 150 problems per row)

| Row of Table II | S.R. paper | 2 CPUs | clock 3 times slower | T.P. paper | clock 3 times slower | T.D. paper | clock 3 times slower |
|---|---|---|---|---|---|---|---|
| Cuboids, 15 to 30 m | 97.0 % | 83.0 % | 93.3 % | 581 ms | 574 ms | 25.5 s | 26.8 s |
| Tables, 15 to 30 m | 61.8 % | 38.5 % | 65.3 % | 795 ms | 585 ms | 28.6 s | 33.4 s |
| Tables, 3 to 8 m | 87.5 % | 81.5 % | 86.7 % | 226 ms | 199 ms | 12.4 s | 14.8 s |

The planner reads its budgets from the ROS clock: 0.2 s for the arm path, 1.0 s for the optimisation, 0.01 s for the base
paths. Slowing that clock gives the budgets of a faster computer. This supports CPU speed as the main cause of the lower
success rates. It does not explain the durations in Tables, which stay 17 to 20 % above the paper.

## Repository

- ROS 1 catkin workspace: planner, map, map generator, robot simulator and a simulated lidar.
- The planner searches several base paths, samples an arm path along each, optimises all of them in parallel threads and keeps
  the shortest. If all fail, it falls back to an OMPL planner for 1 s.
- `benchmark_tables` and `benchmark_cuboids` give Table II; `ablation_*` give Table I. The files are set to 1000 trials and,
  for Table II, to 3 to 8 m only. The other two distances need a change of `startgoal_dist_range`.
- In these modes the planner makes its own maps. The lidar node needs a display and stops without one; nothing depends on it.
- Not in the release: REMANI, the scripts for Fig. 5, and data from the real robot (Fig. 4).
- The printed summary labels the trajectory duration as "Path Length ... ms" and gives planning times in seconds as "ms".

## Steps

1. Read the paper (arXiv 2507.02761v2; tables also from the page image) and the source.
2. Built the authors' Dockerfile unchanged: works, 6.5 minutes on 2 cores, 5.2 GB. It takes CasADi from its main branch, 3.8.2
   on this day, so a later build may differ. `catkin_make` works.
3. Started `benchmark_tables.launch rviz:=false` as in the README. `./start.sh` then fails: `Permission denied` (mode 644), and with
   `bash start.sh`: `rostopic: error: Argument error: mapping values are not allowed here`. A character of a shell prompt (`─╯`) was
   pasted after `header:`. Without it the benchmark starts.
4. Wrote the pass criteria (below), then a runner, a patch that records each trial, and an independent checker.
5. A run as a non-root user failed: `random_map`, a required node, writes `env/map.pcd` in its own package. Opened that folder in
   the image. The first default demo also failed to start, because our user's home folder was the root-owned workspace; renamed the user.
6. Pilot runs (52 problems, not counted), then fixed the number of trials at 400 per row, and ran the eight rows, one at a time.
7. Checked the stored trajectories. Then ran the three rows with a slower clock, and the default demo twice.

Criteria, written before the first counted run (one uncounted run of the unmodified launch file was known):

| Criterion | Result |
|---|---|
| C1: success rate not more than 5 points below the paper in all six cells of Table II | FAIL (1 of 6) |
| C2: trajectory duration within 10 % of the paper in all six cells | FAIL (4 of 6) |
| C3: Table I, both scenes: TopAY above JPSOnly, not more than 3 points below Sequential, and faster than Sequential | PASS |
| C4: at least 99 % of the accepted trajectories reach the goal (2 cm), respect the limits (2 %) and keep the base clear (2 %) | PASS (all) |
| C5: arm clear of obstacles in at least 95 % of the accepted trajectories | FAIL (84 %) |

## Result

### Check of the trajectories

Every fourth problem was stored with its map: 619 TopAY trajectories. The checker uses none of the planner's code. Its base
clearance agrees with the value that the planner prints (median difference below 0.1 mm).

- **Goal:** position error at most 1.0 cm, which is the planner's own tolerance; yaw and joints within 0.01 rad.
- **Limits:** speed, acceleration and joint range at most 1.0 % over, again the planner's tolerance.
- **Continuity:** position, speed and acceleration are continuous between the pieces.
- **Base:** always clear of obstacles.
- **Arm:** in 101 of 619 (16 %) at least one sphere of the arm model is nearer to an obstacle than 99 % of its radius, on the
  planner's own distance grid. In 22 (4 %) it is nearer than 80 % of the radius, and in 10 nearer than half.

**Is it real contact, or only the margin?** The planner's distances are taken between the centres of 0.1 m cells and
interpolated, so a ratio just below 1 does not prove contact, and a ratio above 1 does not exclude it. We therefore also used the
obstacle points of the map, which the generator places inside the obstacles:

- In 74 of the 101 trajectories at least one obstacle point lies inside a sphere of the arm model; in 50 of them deeper than 2 cm,
  in 7 deeper than 5 cm. In the other 27 no point is inside.
- In 182 of the 518 trajectories that pass on the grid, a point is also inside a sphere, at most 6.1 cm deep. This comes from the
  size of the cells, not from the commented-out line.
- The spheres are a simplified model of the arm. We did not test the real shape of the robot.

**Is the last point intended?** The paper gives smaller radii than the code for six of the twelve spheres (4 and 3.5 cm, not
5.5 cm). With those, 82 trajectories (13 %) are still too close. In `printConstraintsSituations()` (`moma_traj_opt.h`, line 1196),
`// feasible = false;` is commented out for the arm, while the same line is active for the base. This function decides whether a
trajectory is accepted. What we found around it:

- The line is commented out since the file was first published (commit f64b1c8); neither the history nor a comment gives a reason.
- `checkFeasible()` in the same file has the same test with the line active (line 1045), but nothing calls it.
- `safeCallback()` in `planner.cpp` checks the arm again and asks for a new plan, but only with `local_mode: true`. All released
  settings have `false`, so in the benchmarks nothing checks the arm after the optimisation.
- The start, the goal and the sampled arm paths are checked, and the optimiser has a penalty for the arm (with a margin of 10 %).

The paper counts a plan as failed if it is not collision-free. We do not know whether its numbers were made with this line active.

**What the line costs.** We made it active in a copy inside a throwaway image and ran 200 random problems with and without it
(Cuboids, 3 to 8 m, same image otherwise, one run after the other, on 2026-12-23):

| Line 1196 | S.R. | Accepted trajectories with the arm below 99 % of a radius | T.D. |
|---|---|---|---|
| commented out (as released) | 95.0 % (190/200) | 31 of 190 | 12.4 s |
| active | 85.0 % (170/200) | 0 of 170 | 12.5 s |

The problems of the two runs are different (`fixed_sequence: true` did not give the same ones). The difference is larger than
chance (Fisher test, p = 0.001). The planner was not tuned for this line, and the cost was measured in this one cell only.

### Why plans fail

| Cause in the failed TopAY plans | Cuboids 3-8 / 8-15 / 15-30 m | Tables 3-8 / 8-15 / 15-30 m |
|---|---|---|
| No base path found; returns without the fallback | 3 / 4 / 7 | 29 / 57 / 82 |
| Fallback finds no path in 1 s | 0 / 5 / 9 | 30 / 89 / 152 |
| Fallback path, but the optimised trajectory is rejected or times out | 15 / 28 / 52 | 15 / 23 / 12 |

These problems are almost never impossible for the base: in 97 to 100 % of the stored maps a disc of 0.40 m can get from start to goal.

### Default demo

The first version of the demo judged a run of 60 problems per scene by the paper, with limits set before the first counted run:

| Run (first version) | Cuboids S.R. (at least 90 %) | Cuboids T.D. | Tables S.R. (at least 75 %) | Tables T.D. | Result |
|---|---|---|---|---|---|
| 1 | 96.7 % | 12.2 s | 78.3 % | 13.8 s | PASS |
| 2 | 95.0 % | 11.5 s | 81.7 % | 14.7 s | FAIL |

T.D. had to be within 15 % of the paper's 11.4 and 12.4 s, so at most 14.3 s in Tables. Our own 400-problem row has 14.3 s, so that
demo would fail about every second time, although nothing is wrong with the container.

**Changed on 2026-12-23, after the failed run.** The demo now separates two questions. The limits of the comparison with the paper
and the criteria C1 to C5 above did not change.

1. *Does the container work as in our runs?* This self-test alone decides `[demo] RESULT`. It compares the run with our own
   400-problem rows. The tolerance was derived from the sampling error of 60 problems and written down before the first run with it.
   Each of the four limits is exceeded by chance in at most 0.25 % of the runs. They are one-sided, so a faster computer may do better:
   - success: at least 51 of 60 in Cuboids and 39 of 60 in Tables (beta-binomial, with the error of our own rows);
   - mean duration: at most 14.07 and 16.81 s (3.04 standard errors; bootstrap, because the durations are skewed);
   - goals, limits and base clearance as before.
2. *Does it agree with the paper?* The old limits, printed as information with `ok` or `NOT ok`.

All runs of the new version, on an image built again from the files of this folder:

| Run | Cuboids S.R. | Cuboids T.D. | Tables S.R. | Tables T.D. | Self-test | Old limits of the paper: Cuboids / Tables |
|---|---|---|---|---|---|---|
| 1 | 54/60 | 12.14 s | 50/60 | 14.21 s | PASS | ok / ok |
| 2 | 52/60 | 12.06 s | 45/60 | 13.15 s | PASS | NOT ok / ok |
| 3 | 55/60 | 12.35 s | 46/60 | 13.45 s | PASS | ok / ok |
| 4 | 56/60 | 12.65 s | 50/60 | 14.27 s | PASS | ok / NOT ok |
| 5 | 59/60 | 12.70 s | 44/60 | 15.95 s | PASS | ok / NOT ok |
| 6 | 56/60 | 11.31 s | 46/60 | 12.93 s | PASS | ok / ok |
| 7 | 55/60 | 12.45 s | 43/60 | 12.12 s | PASS | ok / NOT ok |

All seven runs pass. With the old rule, four of them would have failed. The success rates of the seven runs together, 92.1 % (387/420)
in Cuboids and 77.1 % (324/420) in Tables, are lower than our rows (95.5 and 81.5 %). This may be chance (Fisher test, p = 0.06 and
0.14) or the wall-clock budgets on a shared computer; the load was similar in both cases (about 10 to 13 here), so we cannot tell. If
the lower rates are the true ones, the self-test fails by chance in about 3 % of the runs, not 1 %. The demo prints a note. Example (run 1):

```
[demo] Comparison with the paper (Table II, 3 to 8 m; information only):
[demo]   cuboids success 90.0 % (paper 98.0, at least 90), duration 12.14 s (paper 11.4, within 15 %): ok
[demo]   tables  success 83.3 % (paper 87.5, at least 75), duration 14.21 s (paper 12.4, within 15 %): ok
[demo] Self-test of the container (against our own 400 problems per scene):
[demo]   cuboids success 54 of 60 (ours 95.5 %, at least 51), duration 12.14 s (ours 12.5, at most 14.07): ok
[demo]   tables  success 50 of 60 (ours 81.5 %, at least 39), duration 14.21 s (ours 14.3, at most 16.81): ok
[demo]   goals, limits and base clearance of all trajectories: ok
[demo] Note: the planner has wall-clock time budgets. On a slower or loaded computer the success rate can drop, and the self-test can fail, although the container is in order.
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/TopAY-Planner__TopAY.git
cd TopAY-Planner__TopAY
docker build -t topay .
docker build -f docker/Dockerfile.demo -t topay:demo .
docker run --rm topay:demo
```

One row of the tables (example: Table II, Tables, 8 to 15 m), and its check:

```
mkdir -p out
docker run --rm -v "$PWD/out:/out" --user "$(id -u):$(id -g)" -e HOME=/tmp topay:demo \
  docker/bench.sh benchmark_tables --trials 400 --every 4 --dist 8 15 --out /out/tables_medium
docker run --rm -v "$PWD/out:/out" topay:demo python3 docker/check_trajectories.py /out/tables_medium
```

- Table I: `ablation_cuboids --dist 3 8` and `ablation_tables --dist 3 1000`, the distances of the authors' files.
- Slower clock: add `--slow 3`.
- A stored map takes about 3 MB.

## Limitations / notes

- 2 CPUs of an i7-11700KF, shared with other jobs (load 7 to 25 during the runs). The paper used an i7-12700. Absolute times
  are only indicative.
- During part of the Cuboids ablation we also ran the trajectory checker, on one more CPU.
- 400 problems instead of 1000: the standard error of a success rate is 1 to 2.5 points.
- The maps are random and unseeded, as in the release, so a new run gives slightly different numbers.
- The released ablation uses 3 to 8 m in Cuboids but no upper limit in Tables. The paper does not mention a limit. This may be
  why our durations in Cuboids are shorter than in Table I; we did not test it.
- Not tested: the interactive mode (`run_all.launch`), the lidar map, the MPC controller and the real robot.
- `fixed_sequence: true` did not repeat the same problems in our two runs, so we did not use it for paired comparisons.
- The images were removed once by a cleanup of the host after the runs, and were built again from the same files for the demo.

## Reviewer note (2026-12-23)

This note was written before the self-test of the demo and the test of line 1196 were added.

- All rows of both tables, the slower-clock rows, the paired counts (43 against 9, 30 against 19) and the arm distances (101, 22 and 10 of 619; 82 with the paper's radii) were computed again from the raw CSV files with a separate script. They agree.
- The commented-out line 1196 of `moma_traj_opt.h` and the stray character in `start.sh` were seen in the source.
- The criteria are dated 12:58, before the counted runs. They were written after one uncounted run of the unmodified launch file, as the file itself says.
- The slower clock is evidence for the CPU as the cause of the low success rates, but not a proof: it also changes the time the optimiser gets, so it is not the same as a faster computer.

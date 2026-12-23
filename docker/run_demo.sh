#!/bin/bash
# Default demo: one short run of the authors' benchmark in both scenes of the paper (Table II,
# "Small"), then an independent check of every trajectory. verdict.py prints a comparison with the
# paper (information) and a self-test of the container against our own longer runs; the self-test
# decides the last line, "[demo] RESULT". On a slower or loaded computer the success rate can drop,
# because the planner has wall-clock time budgets.
#   TRIALS   planning problems per scene (default 60; the paper uses 1000)
#   OUT_DIR  folder for logs, maps and trajectories (default: a new temporary folder)
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /home/topay/devel/setup.bash
here="$(cd "$(dirname "$0")" && pwd)"
trials="${TRIALS:-60}"
out="${OUT_DIR:-$(mktemp -d)}"

for scene in cuboids tables; do
    python3 "$here/run_bench.py" "benchmark_$scene" --trials "$trials" --dist 3 8 --out "$out/$scene"
done
python3 "$here/check_trajectories.py" "$out/cuboids" "$out/tables" | tee "$out/check.txt"
python3 "$here/verdict.py" "$out"

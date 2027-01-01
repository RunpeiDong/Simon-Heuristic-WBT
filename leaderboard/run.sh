#!/bin/bash
# Evaluates a program on the motions of the public Motion Tracking Leaderboard with the leaderboard's own evaluator. Linux.
#   EVALUATOR=third_party/sim2real leaderboard/run.sh CONTROLLER NAME [SPLITS...]
# KIND=mimicnow for the folder of MimicNow, WORKERS=12, LIMIT=3 for the first motions of each split only, DATASETS=FOLDER for a repaired copy of the motions. README.md says how to set up the evaluator.
set -euo pipefail
here=$(dirname "$(realpath "$0")"); home=$(dirname "$here"); evaluator=$(realpath "${EVALUATOR:-$home/third_party/sim2real}"); python=$evaluator/.venv/bin/python
program=$(realpath "$1"); name=$2; shift 2; [ $# -gt 0 ] || set -- locomotion manipulation ground dance
run=$home/runs/leaderboard/$name; kind=${KIND:-program}; workers=${WORKERS:-12}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
datasets=$(realpath "${DATASETS:-$evaluator/datasets/motiondecode}")
cmp "$here/heuristic_hero_s.py" "$evaluator/sim2real/rl_policy/observations/heuristic_hero_s.py" || { echo "install the observation term first, see README.md"; exit 1; }
[ ! -e "$run" ] || { echo "$run exists"; exit 1; }
mkdir -p "$run"
"$python" "$here/make_robot.py" "$evaluator/g1-mode_13_15.xml" "$home/robots/unitree_g1" "$run/robot"
cd "$evaluator"
"$python" "$here/make_deploy.py" "$name" "$kind" "$program" "$home" "$run/robot" "$run/deploy"
[ "$kind" != program ] || CBWBT_ROBOT=$run/robot PYTHONPATH=$home "$python" -c "import sys; from gtrack.trackers import make; make('program:' + sys.argv[1])" "$program"  # compile once
config=$run/deploy/$name/policy.yaml
if [ "${LIMIT:-0}" -gt 0 ]; then
  for s in "$@"; do
    "$python" scripts/tracking_experiment/run_tracking_metrics_eval.py --motions-root "$datasets/$s" --motion-list "$datasets/$s/motion-list.txt" \
      --num-motions "$LIMIT" --output-dir "$run/out/$s" --max-workers "$workers" --seeds 0 --initial-pause-s 0.0 --policy "$name=$config"
  done
else
  "$python" scripts/tracking_experiment/run_motiondecode_eval.py --datasets-root "$datasets" --splits "$@" --policy "$name=$config" --output-dir "$run/out" --max-workers "$workers"
fi
PYTHONPATH=$evaluator/scripts/tracking_experiment "$python" "$here/world_metrics.py" "$run/out"

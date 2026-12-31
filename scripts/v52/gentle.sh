#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out=logs/sim/v52
exec 9>"$out/queue.lock"
flock -n 9
trap 'echo "$(date -Is) failed at line $LINENO"' ERR
grep -q 'completed' "$out/firststep_queue.log"
parent=$out/guided2/checkpoints/model_599.pt
test -f "$parent"
test ! -e "$out/gentle"
echo "$(date -Is) gentle from $parent"
bash scripts/v52/run.sh train.py gentle gentle --updates 360 --save 120 --seed 86 --lr 1.2e-5 --resume "$parent" > "$out/gentle.log" 2>&1
models=(v5 v51 "$parent" "$out"/firststep/checkpoints/model_{720,839}.pt "$out"/gentle/checkpoints/model_{720,840,959}.pt)
for lag in 0 2; do
    echo "$(date -Is) paired evaluation lag $lag"
    bash scripts/v52/run.sh evaluate.py "gentle_eval$lag" "${models[@]}" --seed 4621 --reps 64 --delay "$lag" > "$out/gentle_eval$lag.log" 2>&1
done
echo "$(date -Is) completed"

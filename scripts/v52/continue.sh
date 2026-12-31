#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out=logs/sim/v52
exec 9>"$out/queue.lock"
flock -n 9
trap 'echo "$(date -Is) failed at line $LINENO"' ERR
grep -q 'completed' "$out/queue.log"
run() { bash scripts/v52/run.sh "$@"; }
echo "$(date -Is) guided 1-240"
run train.py guided1 guided --updates 240 --save 120 --seed 84 --lr 1.2e-5 > "$out/guided1.log" 2>&1
cp1=$out/guided1/checkpoints/model_239.pt
echo "$(date -Is) first evaluation"
run evaluate.py guided_first v5 v51 "$out/guided1/checkpoints/model_120.pt" "$cp1" --seed 887 --reps 64 --delay 2 > "$out/guided_first.log" 2>&1
echo "$(date -Is) guided 241-600"
run train.py guided2 guided --updates 360 --save 120 --seed 85 --lr 1.2e-5 --resume "$cp1" > "$out/guided2.log" 2>&1
echo "$(date -Is) final evaluation"
models=(v5 v51 "$cp1" "$out"/guided2/checkpoints/model_{360,480,599}.pt)
for lag in 0 2; do
    run evaluate.py "guided_final$lag" "${models[@]}" --seed 1043 --reps 64 --delay "$lag" > "$out/guided_final$lag.log" 2>&1
done
echo "$(date -Is) completed"

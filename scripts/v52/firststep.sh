#!/usr/bin/env bash
# One targeted branch from a guided checkpoint, paired with its parent and the deployed models.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=logs/sim/v52
exec 9>"$out/queue.lock"
flock -n 9
trap 'echo "$(date -Is) failed at line $LINENO"' ERR
grep -q 'completed' "$out/continue.log"
parent=${1:?Specify guided checkpoint}
test -f "$parent"
index=${parent##*/model_}
index=${index%.pt}
test ! -e "$out/firststep"
echo "$(date -Is) firststep from $parent"
bash scripts/v52/run.sh train.py firststep firststep --updates 240 --save 120 --seed 86 --lr 1.2e-5 --resume "$parent" > "$out/firststep.log" 2>&1
models=(v5 v51 "$parent" "$out/firststep/checkpoints/model_$((((index+1)/120+1)*120)).pt" "$out/firststep/checkpoints/model_$((index+240)).pt")
for lag in 0 2; do
    echo "$(date -Is) firststep evaluation lag $lag"
    bash scripts/v52/run.sh evaluate.py "firststep_eval$lag" "${models[@]}" --seed 2369 --reps 64 --delay "$lag" > "$out/firststep_eval$lag.log" 2>&1
done
echo "$(date -Is) completed"

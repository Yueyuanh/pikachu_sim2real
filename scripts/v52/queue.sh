#!/usr/bin/env bash
# Serial to leave headroom for the desktop on the 8 GiB laptop.
set -euo pipefail
cd "$(dirname "$0")/../.."
out=logs/sim/v52
exec 9>"$out/queue.lock"
flock -n 9
trap 'echo "$(date -Is) failed at line $LINENO"' ERR
while systemctl --user is-active --quiet pikachu-v52-control; do sleep 5; done
grep -q '"phase": "trained"' "$out/control/status.json"
actors=(v5 v51 "$out/control/checkpoints/model_119.pt")
for name in full sampling compact; do
    echo "$(date -Is) $name"
    if ! grep -qs '"phase": "trained"' "$out/$name/status.json"; then
        bash scripts/v52/run.sh train.py "$name" "$name" > "$out/$name.log" 2>&1
    fi
    actors+=("$out/$name/checkpoints/model_119.pt")
done
echo "$(date -Is) paired evaluation"
bash scripts/v52/run.sh evaluate.py pilots "${actors[@]}" --seed 713 --reps 64 > "$out/pilots.log" 2>&1
echo "$(date -Is) completed"

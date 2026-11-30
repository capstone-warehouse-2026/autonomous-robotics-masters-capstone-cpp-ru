#!/usr/bin/env bash
# Full evaluation matrix of method B: every split x condition x {without shield, with shield}, all checkpoints.
# Checkpoints = the three training seeds (domain randomization) and the ablation run; output in data/g4/eval/.
#   cd ml/control && ./eval_matrix.sh && python3 analyze.py ../../data/g4/eval > ../../data/g4/eval/summary.md
# Conditions beyond the training randomization (delay 0..2, gains 0.8..1.2, odometry noise <= 0.02) are stress
# tests: delay 4 (200 ms), gain 0.6, odometry noise 0.05.
set -euo pipefail
MODELS=../../data/g4/models
OUT=../../data/g4/eval
CKPTS="$MODELS/seed_0/best_model.zip $MODELS/seed_1/best_model.zip $MODELS/seed_2/best_model.zip $MODELS/seed_0_no_dr/best_model.zip"
mkdir -p "$OUT"
declare -A CONDITIONS=(
  [nominal]="" [m08]="--mismatch 0.8" [m12]="--mismatch 1.2" [m06]="--mismatch 0.6"
  [delay4]="--delay 4" [odom05]="--odom-noise 0.05" [dr]="--randomize"
)
for split in test ood hard; do
  for name in "${!CONDITIONS[@]}"; do
    for shield in noshield shield; do
      target="$OUT/${split}_${name}_${shield}.csv"
      [ -s "$target" ] && continue  # resumable: a finished file (written only at the end of its run) is kept
      flag=""; [ "$shield" = shield ] && flag="--shield"
      # shellcheck disable=SC2086
      python3 evaluate.py $CKPTS --split "$split" ${CONDITIONS[$name]} $flag --out "$target"
    done
  done
done
echo "done: $(ls "$OUT"/*.csv | wc -l) files in $OUT"

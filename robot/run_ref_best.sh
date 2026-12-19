#!/bin/bash
# Dec 7 02:40, from the log fit (13k frames): direction 285, scale x2.25 in config.yaml, slope 0.9 deg cancelled.
cd ~/ballbalancer_v3_test
python3 ref_balance.py --seconds 60 --scale 1.3 --ki 0.0005 --deadzone 0 --roll-bias -0.8 --pitch-bias -0.4 --max-tilt 6 --rot-deg 285 --boost 1.5 --log "stage7/best_$(date +%m%d_%H%M%S).csv" "$@" | grep -v "INFO\|WARN"

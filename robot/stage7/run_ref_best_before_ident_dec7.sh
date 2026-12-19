#!/bin/bash
# Best so far (Dec 7 02:10, run I): their Ballbot controller, x3 servo scale in config.yaml, rot 240.
cd ~/ballbalancer
python3 ref_balance.py --seconds 60 --scale 1.0 --ki 0.0005 --deadzone 0 --roll-bias 0 --pitch-bias 0 --max-tilt 6 --rot-deg 240 --log "stage7/best_$(date +%m%d_%H%M%S).csv" "$@" | grep -v "INFO\|WARN"

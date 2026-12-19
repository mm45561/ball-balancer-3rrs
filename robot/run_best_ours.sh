#!/bin/bash
# Dec 7 23:48, run D: OUR controller with the log-fit calibration. 85% in view, mean 10.6 mm, max 37 mm after 3 s.
cd ~/ballbalancer_v3_test
python3 servo_center.py && python3 ball_balance_final.py --mode hold --seconds 60 --kp 0.08 --ki 0.04 --kd 0.05 --max-tilt 6 --rot-deg 285 --roll-bias -0.8 --pitch-bias -0.4 --stiction-deg 2.5 --log "stage7/ours_$(date +%m%d_%H%M%S).csv" "$@" | grep -v "INFO\|WARN"

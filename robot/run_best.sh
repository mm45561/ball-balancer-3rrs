#!/bin/bash
cd ~/ballbalancer_v3_test
python3 ball_balance_final.py --mode drop --seconds 60 --kp 0.08 --ki 0.02 --kd 0.05 --max-tilt 8 --rot-deg 50 --roll-bias -1.3 --pitch-bias -1.3 --stiction-deg 5.0 --log "stage7/run_$(date +%m%d_%H%M%S).csv" "$@"

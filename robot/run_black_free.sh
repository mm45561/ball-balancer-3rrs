#!/bin/bash
# Dec 8: BLACK ball (25 mm, 4 g, 3D printed). Free mode: throw or drop the ball anywhere. Usage: bash run_black_free.sh [seconds]
cd ~/ballbalancer_v3_test
bash run_best_ours.sh --mode free --seconds "${1:-60}" --stiction-deg 1.0 --log "stage7/black_free_$(date +%m%d_%H%M%S).csv"

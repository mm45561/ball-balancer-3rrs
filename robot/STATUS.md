=== START HERE (Dec 9 01:30) ===
Best state: black ball, free mode, slew_deg_per_s=80 (was 20; old config: stage7/config_before_slew80_dec9.yaml). 3 free runs, no I2C errors. Speed report: python3 speed_report.py stage7/slew80_*.csv. Run: bash run_best_ours.sh --mode free --seconds 60 --stiction-deg 1.0 --log stage7/x.csv

# START HERE - Dec 8 23:00 FINAL STATE (black ball 25 mm, 4 g)
- Demo: bash run_black_free.sh 60   (throw or drop the ball anywhere for 60 s)
- Controller: ball_balance_final.py with the unstick rule (drift version: UNSTICK_DRIFT_MM 2, WILD 12, STILL 5, MIN_DIST 4). Backups in stage7/ball_balance_final_before_*.py
- Hard test (7 tests, 15 s each, logs stage7/hard1..7_*.csv): ball stayed on the plate in all 7 (in view 90-100%).
  10 cm centre: caught, back to 2 mm in 6 s | 10 cm arm 5: caught (6.7 mm) | 10 cm arm 6 and arm 4: stays on plate, wobbles 10-20 mm
  15 cm centre: bounced across the plate, settled in 5.3 s at 1-2 mm | roll in from edge: weakest (21 mm mean) | toss: 4.6 mm
- Free test 90 s: ball in view 77%, calm periods 4.6-5.8 mm. Hold: 1.5-4 mm.
- Open: wobble of 10-20 mm near arms 4 and 6; a ball resting at the edge is slow to come back.
# START HERE - Dec 8 22:40 BLACK BALL (25 mm, 4 g, 3D printed)
- Detector set to black: hsv_lower [0,0,0], hsv_upper [179,255,60] (pink backup: stage7/config_pink_before_black_dec8.yaml; frozen pink copy: ~/ballbalancer_PINK_frozen_dec8).
- Demo command: bash run_black_free.sh 60   (free mode, throw or drop the ball anywhere for 60 s)
- Added unstick rule in ball_balance_final.py (extra tilt towards the centre when the ball rests away from it): UNSTICK_STILL_MM 5, UNSTICK_MIN_DIST_MM 4.
- Results: hold 1.5-4 mm; drops from 10 cm caught 2 of 2 (mean 4.5 and 6.5 mm); 2 cm caught 2 of 2; 5 cm caught 1 of 2 (the other landed at the edge and stayed at 44 mm); free test 60 s: ball in view 89%, ended 1.4 mm from the centre.
- Open: a ball resting near the edge is not always pushed back; the ball often rests 5-10 mm from the centre.
# START HERE - Dec 8 02:15
- Best: bash run_best_ours.sh (our controller, hold mode). Ball placed/moved by hand: stays on plate, 100% in view, 3.7-8.8 mm. Direction verified OK.
- Added mode free: control starts at once, no radius filter, I2C failures skipped (backup: stage7/ball_balance_final_before_free_dec8.py).
- OPEN PROBLEM: a DROPPED ball is not caught (in view only 14-15% in free2/free3). Stronger gains (kp 0.14 kd 0.08 tilt 8) did NOT help.
- Next: find what the ball does after landing (falls off which side? bounces?). Analyse stage7/free3_1208_005854.csv. Test drops gradually: 1 cm, 3 cm, 10 cm over the centre.
- Camera sees almost the whole 98 mm plate (blind strip about 1 mm top, 6-7 mm bottom).

## Dec 8 2026, 00:02: FAIR TEST (no touch, 30 s): run_best_ours.sh -> 100% in view, mean 3.7 mm, max 5.3 mm (stiction 2.5); stiction 2.0 -> 100%, 3.5 mm, settled 6.8 s. TARGET REACHED.

## START HERE (newest): Dec 7 2026, 02:55
- BEST: `bash run_ref_best.sh` = ref_balance.py (Ballbot PID as is) + scale 1.3, rot 285, bias -0.8/-0.4, cap 6, boost 1.5. Last run: 92% in view, mean 23.5 mm, ball never stuck. Without boost: 83%, 19.7 mm, but sticks at 12-14 mm.
- From the log fit (13k frames, 3 subsets agree): direction rot 285 (240 was 45 deg off -> ball orbits at ~19 mm), real tilt = 0.44 x nominal -> config.yaml us_per_servo_deg 25.0 (x2.25), plate slope 0.9 deg towards -153 (cancelled by the bias), delay 0.08 s. Tilt response is close to linear.
- Servo limits widened to +/-330 us (1168-1828), swept slowly with no contact (user checked).
- ref_balance.py additions: --deadzone, no derivative kick, I2C glitch skip, --boost (stiction).
- Remaining limit: the pink ball's stiction (needs about 1.5-2 deg to start). A hard smooth ball is the next big step.
- Backups: stage7/config_before_ident_dec7.yaml, run_ref_best_before_ident_dec7.sh, ref_balance_before_boost_dec7.py. Full copy: ~/ballbalancer_dec7_final.

## START HERE (newest): Dec 7 2026, 02:15
- BEST: `bash run_ref_best.sh` (ref_balance.py = I-M-Robotics-Lab Ballbot PID copied as is, run I: 84% in view, mean 23.1 mm, ball held within 5 mm for several seconds).
- config.yaml `us_per_servo_deg: 33.33` (x3). Phone showed the plate tilts only about 1/3 of the command (3 deg -> about 1), same as Nov 2. x3 fixed it (x2.2 too weak, ball stuck). Backups: stage7/config_before_x3_dec7.yaml (11.11), stage7/config_x3_dec7.yaml (33.33).
- Direction after the Dec 7 mechanical rebuild: `--rot-deg 240` (the user saw the low side go DOWN with 60, i.e. reversed).
- Max tilt 4 deg: at x3 the saved +/-222 us limits clamp above about 4 deg.
- ki 0.005 too strong (oscillates, clamps 50+). ki 0.0005 best. Bias -1/+1 not better.
- The pink ball tends to stop around (-20, +15) mm: probably a small plate slope. Next: try bias towards +x/-y gently, or ki 0.0015.
- Our own controller: ball_balance_final.py, run_best.sh (old settings, before x3 and rot 240: do not use as is). Full backup of Dec 6 state: ~/ballbalancer_OURS_dec6.

## START HERE (newest): Dec 6 2026

Best balance so far: run_best.sh (drop, 60 s). Ball stays on the plate 30+ s, mean distance 15-20 mm, in view 80-89%. It does NOT settle at the centre.

Changes today:
- Hardware: 12 V accident on Nov 22 burnt the PCA9685 capacitor, replaced with 1000 uF 35 V. Servos survived. Supply must be 6.0 V with a 4 A limit (1 A starved the servos).
- config.yaml: hsv_lower [155,80,80] / hsv_upper [179,255,255] (daylight); exposure_us 10000, analogue_gain 3.2 (no flicker bands); camera moved to centre the plate, plate_center_px [315.9, 190.3]; directions back to +1 (axis_test.py showed -1 pushed the ball the wrong way).
- ball_balance_final.py: new options --rot-deg, --roll-bias, --pitch-bias, --stiction-deg; STICTION_SLOW_MM_S 1000, STICTION_ZONE_MM 3, INTEGRAL_LIMIT_DEG 3; I2C write retried 3 times. Backups in stage7/.
- axis_test.py (open-loop 4-direction test): plate response rotated about +50..60 deg, plate slope about 1 deg towards 215 deg, ball needs about 4.4 deg to start rolling (sticky ball).

Main limit now: the ball. It is sticky (rolling resistance about 0.07). Next: a hard smooth 20-25 mm ball (e.g. glass marble with pink nail polish), then lower --stiction-deg to about 0.5 and retune. Also check the plate near front -40 mm (ball sticks there) and the I2C wiring/ground.

# Ball balancer status

## WHERE WE ARE

### START HERE (newest), stopped Nov 5 2026 about 02:15 Pi time

**State:** plate holding level at 1498 us on channels 4, 5, 6, signal ON, ball off. config.yaml: directions **-1** (filmed, do not flip), camera calibrated with a ruler (centre [342.6, 198.7] px, 3.374 px/mm, angle 64 deg), arms 1276-1720 us, ceiling 222, max_tilt_deg 10, gains in config still the old 0.05/0/0.03 (not used by the final script). All tests pass.

**Next (the user's FINAL INSTRUCTIONS):** hardware steps with `ball_balance_final.py` (defaults kp 0.12, kd 0.055, ki 0.12), the user's "go" at each physical step, adjust gains without asking between steps:
1. `python3 ball_balance_final.py --mode hold --seconds 20 --log stage7/hw1_placed10.csv`, ball placed about 10 mm out, hands away (starts when still 1 s).
2. `--mode release --seconds 20`, ball held 25 mm out, then let go. Target: within 5 mm in under 2 s.
3. `--mode hold --seconds 20`, ball at the centre, the user nudges it.
4. `--mode drop --seconds 20` from 2, 5, then 10 cm. Target: 10 cm drop settled in under 3 s.
5. `--mode hold --seconds 70`. Target: within 3 mm for 60 s.
Save the final gains to config.yaml only when all three targets are met. Check the simulator first after any code change: `python3 ball_balance_final.py --simulate`.


### Nov 4-5 2026, Pi time: balance runs, then limits widened to +/-20 servo deg at the user's request

- **Run A, Nov 4 23:46, `stage6/balance_plus.csv`, config directions (+1), Kp 0.05 Ki 0 Kd 0.03, 2 deg limit:** ball swung across the centre for 15 s, did not run away, 15-24 mm average, lost at the view edge 6 times. Fit of ball acceleration against command: a_right about -90 x roll, a_front about -77 x pitch (mm/s^2 per deg), model -122. ~~First direct evidence that direction +1 is correct~~ **RETRACTED after Test C: this fit is confounded.** The controller sets tilt in proportion to position, so any back-and-forth motion (the hand, a dip in the plate) gives this sign whatever the true direction. Cross-coupling +20 to +57, axes about 15-30 deg off. Constant pull about 0.2 deg towards back-left. Underdamped. One run only.
- **Run C, Nov 5 00:16, `stage6/balance_kd05.csv`, Kd 0.05:** ball not in view at all (0 of 841 frames), plate stayed level, tested nothing. Run B (--reverse) not run.
- **Test C, Nov 5 00:23, `stage6/balance_kd05b.csv`, config directions, Kd 0.05:** ball sat still at (+7.4, +1.1) mm for the whole 10 s wait (stuck, never moved 4 mm), control started on the timeout. Clean start, no hand. **The ball ran away in the direction of the commanded tilt on both axes:** pitch -1.1 to -2.0 deg while front went -2 to -33 mm, accelerating at about 100 mm/s^2 the wrong way; roll -1.4 to -2.0 while right went +5 to -11. Left the view at 1.6 s. **Strong evidence that all three directions are reversed** (positive feedback), matching the Nov 2 shake tests. Next: the same run with `--reverse`.
- **Test B, Nov 5 00:26, `stage6/balance_reverse.csv`, `--reverse`, Kp 0.05 Ki 0 Kd 0.03:** found in 840 of 841 frames. Ball STUCK at about (+15, -11.5) mm for the 10 s wait and the first 13.4 s of control (sd 1.1 / 0.5 mm), with commanded roll up to +1.7 and pitch down to -1.1 deg. No runaway. At 13.6 s a nudge (radius jumped to 64 px, likely a finger) sent it towards the centre at about 45 mm/s; it then crossed to right -6 mm and came back towards 0 under negative roll, about 125-150 mm/s^2 per deg, the right sign for `--reverse` on the right/left axis. On front it drifted -3 -> -8 mm against a small pitch, explainable by the roll cross-coupling. Ended at (-0.2, -8.2) mm, still. **Supports reversed directions, not yet proven for front/back.** Main problem now: the ball sticks below about 1.5 deg commanded, so Kp alone can't free it. config.yaml directions still +1.
- **Test B2, Nov 5 00:27, `stage6/balance_reverse_b2.csv`, `--reverse`, Kp 0.08 Ki 0.01 Kd 0.03: inconclusive.** During the wait the ball was found in only 312 of 446 frames with radius 50-61 px (hand in view); control started at 7.9 s on movement. For 0.7 s at roll +2 (saturated) the ball barely moved (right 21 -> 25 mm), then went off to right +43, front -9..-15 mm and was lost at 1.1 s. Radius shrank steadily from 52 to 31 px during this, which a ball rolling on the plate does not do (normally about 55 px), so it was probably lifted or covered by the hand. Not counted as evidence either way.
- **control.max_tilt_deg 2.0 -> 10.0, Nov 5 00:29, the user's choice** (they asked for 20; about 11 deg plate tilt is the most the 1276-1720 us range allows). Backup `stage6_checks/config_before_tilt10_nov5.yaml`.
- **Test B2 again, Nov 5 00:30, `stage6/balance_reverse_b2_tilt10.csv`, `--reverse`, Kp 0.08 Ki 0.01 Kd 0.03, 10 deg limit: clean run, no hand** (radius steady 55-57 px, found 837 of 841). Ball stuck at (-1, +9) mm through the wait and 3 s of control at pitch +1 to +1.5. At 3.2 s it broke free and rolled TOWARDS and through the centre, about 40 mm/s, out to (-18, -19) mm, where the plate (roll -2.4, pitch -1.5 to -2.0) stopped it in about 0.3 s, the right way for `--reverse`. Then STUCK again at (-17.4, -17.4) mm for 10 s (sd 0.5 mm) while the integral raised the command to about -2.4 / -2.3 deg. Tilt never went past 2.6 deg. **With Test C, this points to all three directions being -1.** Blocker now: static friction, the ball stays stuck at about 3 deg commanded.
- **Drop test prepared, Nov 5 00:37, the user's decision:** servo range stays +/-20 (1276-1720 us, ceiling 222), max_tilt_deg 10, directions stay +1 in config with `--reverse` for the run (do NOT save -1 yet), Kp 0.08 Ki 0.01 Kd 0.03, slew 20 deg/s, integral limit 1 deg, level after 0.3 s lost. Config backed up again (`stage6_checks/config_before_droptest_nov5.yaml`, no change). New `balance.py --start-on-detect` (with `--wait-release N` as the longest wait): control starts on the first frame the ball is seen; if it is never seen, the run ends level with no control (backup `stage6_checks/balance_before_detect_nov5.py`, 3 new tests). `test_servo_driver.py` ceiling guard updated 111 -> 222 to match. 134 tests pass. Command: `python3 -u balance.py --seconds 20 --wait-release 60 --start-on-detect --reverse --kp 0.08 --ki 0.01 --kd 0.03 --log stage6/drop_test1.csv`.
- **Drop test 1, Nov 5 00:44, `stage6/drop_test1.csv`, `--reverse`, Kp 0.08 Ki 0.01 Kd 0.03, 10 deg limit, `--start-on-detect`, 20 s:** first seen after 11 s at (+43, +18.5) mm with radius 32 px, so still in the air (on the plate it reads 53-56 px). Landed by 1.5 s at (+38, +19.5) mm and STAYED there 4.7 s (radius 53-54 px, no hand) while the command reached roll +4.2, pitch +2.6 deg, pulses 1545/1540/1404 us. At 6.45 s the radius fell to 39 px and the ball moved to (+8, -4): lifted by hand, then put down at (+11, +14), where it STAYED for 13 s at about roll +1.9, pitch +2.1 deg. Found in 1086 of 1121 frames, never clamped, ended level. **Did not balance: the ball does not roll even at 3-4.7 deg commanded.** A 25 mm ball on a hard flat plate should roll well below 1 deg, so either the real plate tilt is far smaller than commanded (the Nov 2 phone test read about 1 deg for about 4), or the ball or plate surface is very sticky. Next: check that before any more balance runs.
- **tilt_ramp.py cap 3 -> 10 deg, Nov 5 00:47** (new LIMIT_TILT_DEG; MAX_TILT_DEG stays 3 as the --pulses scale; backup `stage6_checks/tilt_ramp_before_10deg_nov5.py`). 134 tests pass.
- **Open-loop ramp, Nov 5 00:48, `stage6/ramp10_30.csv`, heading 30 (towards channel 6 by config), 1 deg/s, ball free at the centre, no feedback:** ball broke away at **1.18 deg commanded** and rolled 35 mm from (+4.7, -4.9) to (+35.6, -21.4), heading 332, 58 deg from the expected 30. The script calls this the expected way, which **fits config +1, against the `--reverse` evidence.** One heading only; a plate slope could bend it. So the plate does tilt and the ball does roll at about 1 deg here, which questions the sticking seen in the closed-loop runs (in the drop test, a wrong sign would pin the ball against the ring at 43 mm). Next: the same ramp at heading 210 to cancel any slope.
- **Visible tilt checks, ball off, Nov 5:** 00:49 `stage6/visible_5deg.csv` 5 deg heading 30, pulses 1544/1544/1410, held 10 s. 00:51 `stage6/visible_10deg.csv` 10 deg heading 30 at 2 deg/s, pulses 1591/1591/1328 (ch6 -170 us, about -15 servo deg), held 10 s, returned level. User says the robot is mechanically and electrically sound; what they saw is pending.
- **Drop tests 2 and 3, Nov 5, `--reverse`, Kp 0.08 Ki 0.01 Kd 0.03, 10 deg, `--start-on-detect`:** test 2 (00:53, `stage6/drop_test2.csv`) never saw the ball in 120 s, no control. Test 3 (01:03, `stage6/drop_test3.csv`): seen after 1.7 s, 20 s of control, ball found in only 670 of 1121 frames (lost up to 2.7 s at a time), never clamped, tilt up to about 4 deg. **Did not balance.** 15.4-17.9 s ball still at (+11, -26) mm under pitch -3.2 / roll +1.3 commanded; then at 17.9 s and 19.0 s it jumped to about 85 mm/s within 0.2 s from rest, far more than the tilt can do, so probably flicked. Direction still not settled: the open-loop ramp at 00:48 fitted +1, Test C and B2 fitted reversed. The user has not yet said which side goes down under a commanded tilt.
- **Drop test 4, Nov 5 01:04, `stage6/drop_test4_plus.csv`, NO --reverse (config +1), Kp 0.08 Ki 0.01 Kd 0.03, 10 deg:** seen at once, 20 s of control, ball found in 930 of 1121 frames (83%, against 60% for drop test 3 with --reverse), never clamped, tilt up to 6.6 deg. Ball swung through the centre many times, up to about 43 mm out, ended at (+0.2, -3.9) mm. Not balanced, strongly underdamped, but it stayed in view and kept coming back. **Closed-loop acceleration fits give the same negative sign (about -50 per deg) for BOTH test 3 and test 4, which confirms that such fits cannot show direction** (tilt follows position). Leaning towards config +1 (this run, plus the 00:48 open-loop ramp), not proven. Decisive next check without a phone: open-loop ramp at heading 210 with the ball, to cancel any plate slope.
- **Drop test 5, Nov 5 01:06, `stage6/drop_test5.csv`, config +1, Kp 0.05 Ki 0.01 Kd 0.06, 10 deg:** WORSE than test 4. Ball found in only 45% of frames, lost 16 times (0.3-0.8 s each), tilt over 6 deg 14% of the time, peak 9.1 deg (test 4: 83%, 3 losses, 6%, 7.3 deg). Doubling Kd made it more violent, likely noise and reappearing-ball spikes in the derivative with a 10 deg limit. Best so far: test 4 gains (Kp 0.08 Ki 0.01 Kd 0.03). Suggested next: test 4 gains with --max-tilt 4 for the run (config stays 10).
- **Drop test 6, Nov 5 01:07, `stage6/drop_test6.csv`, config +1, Kp 0.08 Ki 0.01 Kd 0.03, --max-tilt 4:** found 56% of frames, ball swung up to about 40 mm out and kept leaving the camera view (about +/-45 mm). Not balanced. Trial-and-error gain changes are not converging; next should measure the plant (direction with opposite-heading ramps, real tilt per command, delay) and tune from that.
- **Opposite ramp, Nov 5 01:09, `stage6/ramp10_210.csv`, heading 210, ball free, open loop:** broke away at 1.57 deg commanded, rolled 31 mm at heading 255 (45 deg from 210, "expected way"). Combined with the 00:48 heading-30 ramp (rolled 332): the two opposite commands moved the ball in opposite senses along the commanded axis, so **config directions +1 are supported by a slope-cancelling test.** Fit a = G*(slope + k*command), G = 122 mm/s^2 per deg: slope about 0.1 deg towards 333, **k about +0.12**, i.e. the ball accelerated only about 12% of what the commanded tilt should give (26 and 5 mm/s^2 at 0.6-0.8 deg). Rough: slow rolls, rolling resistance included, tilt was ramping back down during the roll. Conflicts with Test C (+1 ran away), which is unexplained. A weak plate effect would explain the drop tests: a dropped ball arrives fast and the plate cannot stop it inside the +/-45 mm view.
- **Phase 1 run 1, Nov 5 01:14, `stage6/steady3_30b.csv`, heading 30 (pulses at 3 deg 1525/1525/1445, ch6 short), clean start (ball still at (+9.2, -9.1) for 1 s):** ball started moving at 0.25 deg commanded and rolled towards about 180-220 deg, accelerating to about 40 mm/s by 3 deg (about 115 mm/s^2 towards 180), then left the view. **Opposite to heading 30, i.e. reversed** (a shorter ch6 pulse raised the ch6 side), matching the Nov 2 swing test, but contradicting the 00:48 ramp at the same heading from almost the same start point (rolled 332). Ball-only tests at small tilt are not repeatable; the phone reading at 10 deg is now the deciding test.
- **Reference compared, Nov 5 (laptop only, GPL-3.0, read as reference, no code copied): I-M-Robotics-Lab/Ball-Balancing-Robot.** Same family of geometry (base radius 4.0, plate 7.125, arms 4.5/6.2, likely cm). Their controller: error in pixels on a 200 px wide image, PID -> exponential filter on the output (alpha 0.65, about 11 ms) -> tilt = max_theta * tanh(beta * |out|), direction = atan2; kp 0.0063, ki 0.00005, kd 0.006025, beta 0.3. Unit-free ratios: **Kd/Kp about 0.96 s (ours 0.375), Ki/Kp about 0.008 /s (ours 0.125)**: strongly derivative-led, almost no integral. Raw derivative with dt clamped 5-50 ms; no speed estimator. Capture 60 Hz, control 50 Hz. Max tilt from the geometry, soft tanh limit instead of a hard clamp. Ball lost: tilt 0 at once, integral and previous error reset (so a derivative kick on reacquire). No direction flags: signs come from the closed-form kinematics and the camera mount; level set by jogging and capturing a zero pose; target is the image centre. Servos driven as 270 deg over 500-2500 us (7.4 us/deg).
- **Found while comparing: our detector maps image to plate with a rotation only (`plate_x_angle_deg`), no mirror option, while the camera looks UP through the plate, which mirrors the view.** If the true mapping is a reflection, one plate axis is reversed and the other is not, which would give exactly the inconsistent direction results of Nov 4-5 (some tests correct, some opposite, some sideways). The Nov 2 note that the camera put the ball above channel 5 when the user saw it near channel 6 fits this. Not proven. Phase 2 must fit a full 2x2 image-to-plate map (allowing a mirror) from ruler points. Also still unverified: whether the DS3218MG fitted is the 180 or 270 deg version (11.11 vs 7.4 us/deg).
- **Phase 2 camera calibration, Nov 5 about 01:40, ruler points (`stage7/calib_points.json`, camera only):** centre (342.6, 198.7) px steady to 1.8 px; 30 mm towards ch4 (433.0, 256.1), ch5 (262.0, 266.9), ch6 (335.5, 107.9). **Not mirrored** (mirror fit off by 30 mm, rotation fit 1.6 mm rms with the centre free). Similarity fit: 3.374 px/mm, plate_x_angle 64 deg. **config.yaml detector updated** (backup `stage7/config_before_camcal_nov5.yaml`): plate_center_px [338, 233] -> [342.6, 198.7] (old centre was about 10 mm off), px_per_mm 4.585 -> 3.374 (old scale under-reported distances by 26%), plate_x_angle_deg 57 -> 64. Ruler points now map within about 2-4 mm. The ring opening (219.5 px) is about 65 mm radius, not 48. Ball silhouette grows off-centre (53 -> 61-63 px). All earlier mm figures in this file used the old scale and centre. Gains and directions unchanged. 134 tests pass.
- **Plate gain steps, Nov 5, `stage7/step_tilt.py` (waits for a still ball, steps, holds 4 s), new camera calibration:** 01:36 `stage7/step_030.csv` ball still at (-0.2, -1.7), 5 deg towards 30 (1544/1544/1410 us): **ball did not roll, acceleration 0** (free ball 611 mm/s^2). 01:40 `stage7/step_030_10deg.csv` ball still at (-12.6, +10.7), **10 deg** towards 30 (1590/1591/1328 us, ch6 -170 us): **ball did not roll, acceleration 0** (free ball 1223 mm/s^2). Both times the reading shifted about 3-4 mm as the plate moved and came back on levelling, so something moves, but a ball cannot stay still on a real 10 deg slope. **The commanded tilt is not reaching the plate** (or the ball is fixed in place). Controller work stopped until the real plate tilt is measured (ruler at the channel 6 edge: about 12 mm drop expected at 10 deg).
- **Filmed tilt, Nov 5 01:58, `stage7/film_10deg_30.csv`, `stage7/film_tilt.py`, 10 deg towards 30 (ch6), ramp 2 deg/s, user filming from the side, new camera calibration:** ball still at (+7.1, -0.7) mm (not 17). It started rolling at about 0.5 deg commanded (0.23 s into the ramp) and accelerated straight to (-33.7, -29.8) mm, **heading about 221 deg, i.e. 191 deg from the commanded 30: away from channel 6, REVERSED**, leaving the view at 1.2 s (2.4 deg commanded). About 46 mm in 0.93 s from rest, roughly 0.6 of the free-ball acceleration for the mean commanded tilt. So the plate does tilt and the ball does roll. The step_tilt.py runs at 5 and 10 deg where the ball never moved are unexplained; possibly a finger resting on top of the ball, which the camera below cannot see. The tilt actually began at about 01:58:00.9 (script start-up delay). Evidence for reversed directions now: this run, Test C, steady3_30b, the Nov 2 swing test. Waiting for the user video: ch6 side expected to go UP.
- **DIRECTIONS SET TO -1 ON ALL THREE ARMS, Nov 5 about 02:10, confirmed by the user's video frame by frame** (01:58 filmed tilt: commanded down towards ch6, ch6 side went UP, ball rolled straight away from ch6). Backup `stage7/config_before_dir_minus1_nov5.yaml`. `test_tilt_ramp.py` arm-pulse test now follows the configured direction. **Do not flip again.** Why the 01:09 opposite-ramp analysis said +1: both of those balls were already creeping at breakaway (0.09 and 0.57 deg) and both rolled mostly towards the back (332 and 255 deg), so placement creep and a local slope set their path, not the command; the tiny fitted gain (k = 0.12) was the warning sign that the command was not what moved them.
- **Measured plant from the filmed roll (65 frames, fit 0.8 mm rms):** real tilt 0.94 x commanded, delay 0.10 s from command to camera reading, breakaway about 0.3 deg, rolling friction negligible.
- **`ball_balance_final.py` written (Nov 5):** model-based alpha-beta estimator driven by the commanded tilt (coasts through dropouts, re-inits on a 25 mm jump, predicts 0.075 s ahead for the servo lag after 0.025 s camera latency); PID on the predicted state (kp 0.12 deg/mm, kd 0.055 deg/(mm/s), ki 0.12 only within 15 mm and below 25 mm/s, integral limit 1 deg, anti-windup near the cap); stiction minimum 0.45 deg outside a 2 mm deadband for a slow ball; soft tanh limit to the 10 deg cap, 20 deg/s slew, pulses clamped to saved limits; out of view (or beyond 60 mm) keeps pushing back for 0.5 s, then levels; modes hold (starts when still 1 s), release (4 mm move), drop (starts when radius >= 46 px, i.e. landed; small radius = in the air, ignored); metrics and CSV in stage7/. Simulated with the measured plant: all steps caught, settle 0.45-1.9 s, 60 s hold within 0.9 mm; robust to gain 0.7-1.2x, lag 0.05-0.13 s, 10% dropouts, stiction 0.6 deg, slope 0.5 deg. Fails: a 1 deg slope (integral limit), a 250 mm/s landing. `test_ball_balance_final.py` 12 tests; all tests pass. Gains NOT saved to config.yaml (targets not yet met on hardware).
- **Ceiling and limits raised, Nov 5 00:17, the user's explicit request after checking the arms by hand:** `safety.max_offset_us` 111 -> **222**, all three channels **1276-1720 us** (about +/-20 servo deg at the unverified 11.11 us/deg). Backup `stage6_checks/config_before_20deg_nov5.yaml`. Channel 5 swept 1498 -> 1276 -> 1720 -> 1498 at 11.1 us/s, 00:17:18-00:18:48, user: perfect. Channel 6 swept the same, 00:19:15-00:20:45, user: perfect. Channel 4 swept the same, 00:21:09-00:22:39, user went straight on to tests (taken as fine). Signal left on at 1498 us.

### Limits widened to +/-10 servo deg, Nov 4 2026 23:35 Pi time, at the user's request

config.yaml channels 5 and 6 changed from 1442-1554 to **1387-1609 us**, the same as channel 4 (backup `stage6_checks/config_before_widen_nov4.yaml`). Ceiling 111 us unchanged. The user chose to skip the hand clearance check. Supply 6.0 V 4 A, ball off. Sweeps with `servo_test.py CH --hold-others --keep-on`, 11.1 us/s: channel 5 at 23:38, the user reported everything perfect. Channel 6 at 23:39-23:40: user reported smooth both ways, no binding, no contact with camera or base, plate level. Channel 4 at 23:42-23:43: user watched all three by eye, everything perfect. Signal left on at 1498 us. Which way each arm moved the plate was not recorded.

### Post-update check, Nov 4 2026 23:20 Pi time (clock now NTP-synced, Europe/Istanbul)

System packages upgraded (apt full-upgrade, Nov 4 10:10) and rebooted, with the servo supply OFF and the ball off. No servo was commanded. Kernel 6.18.34 -> 6.18.50+rpt-rpi-2712 (old kernel still installed), libcamera 0.7.1 -> 0.7.2, picamera2 0.3.36 -> 0.3.38, rpicam-apps 1.12 -> 1.14, raspi-firmware and rpi-eeprom updated. numpy 2.2.4, OpenCV 4.10.0, PyYAML and smbus2 unchanged. **Nothing broke:** imx708 is detected, rpicam-still works, camera.py gives 640x360 at 56.0 fps, the detector reads saved frames as before (after_run2.jpg right +7.7, front 0.0 mm, r 52 px) and finds nothing on the empty plate. i2cdetect shows 0x40 and 0x70. The PCA9685 is in its power-on state (MODE1 0x11 asleep, prescale 0x1e), so outputs are off, and servo_center.py will jump the plate once the supply is on. 131 tests pass with `python3 -m unittest discover` (pytest is not installed and never was). config.yaml is unchanged since Nov 3 00:49 and matches the values below. The check files are in `stage6_checks/`.

### START HERE, stopped for the night, Pi clock Nov 2 13:36

**Hardware:** plate at 1498 us on all three channels (already there, no ramp needed), then servo outputs turned off, then at the user's request centred again with `servo_center.py`, so the signal is ON and the plate holds at 1498 us while the supply is on. If the supply or outputs go off, the plate drops, and `servo_center.py` jumps it back. Nothing is saved: `config.yaml` is unchanged, with centres 1498 us, limits 1387-1609 / 1442-1554 / 1442-1554 us, directions all +1, Kp 0.05, Ki 0, Kd 0.03, and plate_center_px [338, 233].

**From the user tonight:**
- The horns were re-seated by hand, and the plate is level (phone 0 from all sides) at 1498 us on all three channels. No shim was fitted. This replaces every older trim and slope number in this file.
- Balance run 1 (Kp 0.08, Ki 0.01, Kd 0.03, 2 deg limit, `stage5/run1.csv`) did not balance, because the ball barely rolls (high friction or a dip).
- Shake tests: the ball only ever rolled towards channel 5 when its pulse was long, so the sign may be reversed. Not proven.
- The phone test (`tilt_ramp.py 150`) is still pending. The user must read the phone DURING the 30 s hold, not after.

**Do NOT run `balance.py` again until the sign is proven.**

**Next steps:**
1. Do the phone reading, DURING the 30 s hold. Ball off, phone flat on the plate, head towards channel 5. Run `python3 servo_center.py` first (it jumps), then `python3 tilt_ramp.py 150 --max-tilt 3 --rate 1 --nudge-hold 30 --no-ball --pulses 1554 1442 1554 --log stage5/phone_pull_150c.csv`. Geometry predicts about -4 if the signs are right, +4 if reversed.
2. Try a smooth ball (ping-pong ball). The camera finds only pink at about 25 mm, so check the colour range and px_per_mm for it.
3. Flip the signs if needed. `balance.py --reverse` flips all three for one run only.

**Also on record, for that phone reading:** at 13:28 on the Pi clock, during a hold at 1554 / 1442 / 1554 us (`stage5/phone_pull_150b.csv`), the user sent "0 -->4 -1 --->5 -1 --->6". Read as the phone head towards each channel, that is far less than the about +2 / -4 / +2 or -2 / +4 / -2 the geometry predicts, so the plate may be tilting much less than commanded. That would also explain a ball that barely rolls. If the new reading is small too, check servo power, horn screws, links and ball joints with the supply off, then measure one arm with a ruler: `python3 tilt_ramp.py 150 --max-tilt 3 --rate 1 --nudge-hold 30 --no-ball --pulses 1498 1554 1498 --log stage5/ruler_5.csv`.

**Tools added tonight:** `gain_check.py` (simulated gains), `centre_check.py` (camera only), `direction_test.py`, `tilt_ramp.py` (open-loop tilt, shake, steady hold and `--pulses`). `balance.py` also has `--kp --ki --kd --wait-release --release-mm --center-px --reverse`, all for one run only, and no longer restarts servos already at the centres. Centre [362, 200] was used for run 2 only and is unreliable, because placing the ball by eye varies by about 10 mm. Measure it with a ruler before using it.

**Still open:** the driver reset between 10:57 and 11:26 was never explained, and which wire gave the I2C errors was not identified.

### Detail from tonight, oldest ideas may be superseded by START HERE

- **Read this first, Nov 2 12:33 Pi time:** the user levelled the plate by hand by re-seating the horns, no shim. 1498 us on channels 4, 5 and 6, signal on, plate flat, ball stays still on it. **This replaces every older trim and slope number below (1560/1442/1442, 1420/1552, 3.6 and -4 degrees), and the shim plan.** Keep centres at 1498 us, limits unchanged, save nothing. The ball staying still does not prove level. **Next, with the user's go before each move:** `python3 direction_test.py 4`, then 5, then 6 (+20 us, free ball, returns to 1498), fix any reversed direction in config.yaml, then `python3 balance.py --seconds 15 --max-tilt 1.5`, holding the ball off until the plate has centred.

- **Balance unblocked by the user, Nov 2 Pi time:** the user reports each arm raised by hand with the ball free, ball rolled away from the raised arm, and treats the sign check as passed. direction_test.py on channel 4 was inconclusive twice (ball did not roll) and channels 5 and 6 were not run. No test has tied pulse length to plate motion since the horns were re-seated. First free run will show it. Gains for run 1 given on the command line, config.yaml unchanged at Kp 0.05 Ki 0 Kd 0.03: `python3 -u balance.py --seconds 15 --max-tilt 2 --kp 0.08 --ki 0.01 --kd 0.03 --wait-release 6 --log stage5/run1.csv`. balance.py now keeps a plate already at the centres (no limp, no jump) and can hold it level until the ball is let go. Simulated: phase margin 22-24 deg, gain margin 2.4-4.3x.
- **First free run, Nov 2 12:46 Pi time, `stage5/run1.csv`, Kp 0.08 Ki 0.01 Kd 0.03, 2 deg limit:** ran 15 s, ball seen in all 841 frames, never lost, no clamping, ended level at 1498 us. **Did not balance.** Ball read 3.6 mm from centre during the wait (user aimed for 15 mm), never moved 4 mm, control started on the 6 s timeout. It moved out to about 6.5 mm and stayed there, peak 10.7 mm. About 1 Hz wobble of +/-3 mm on front, not growing, down to about +/-1 mm by the end. In the last 3 s the command averaged roll +1.22, pitch +0.49 deg with the ball almost still, about 1 mm/s. So either friction or a dip holds it past 1.3 deg, or the real tilt is less than commanded. Reversed sign looks unlikely, since positive feedback should have run the ball away, but this closed-loop data does not prove direction. The reading also shifts about 1-2 mm per 20 us with the plate motion. Next: open-loop slow tilt ramp to find where the ball breaks free and which way it goes, and re-check plate_center_px after the horn re-seat.
- **Centre check after horn re-seat, Nov 2 12:59 Pi time, `centre_check.py`:** ball on the true centre by the user's placement reads right +8.80, front -0.50 mm, spread about 0.5 mm, radius 52.1 px. plate_center_px [338, 233] looks off, new value about [362, 200]. Radius was 56.4 px before, so px_per_mm 4.585 may now be about 4.17. Not changed in config.yaml. Earlier centre placements read (0, +5), so placement by eye varies.
- **Second run, Nov 2 13:00 Pi time, `stage5/run2.csv`, centre [362, 200] for that run only: tested nothing.** Ball read within about 0.4 mm of (0, 0) through the wait and all 15 s, not the planned 25 mm off, so it stayed on the centre and control started on the 5 s timeout. Pulses stayed 1495-1501 us. Camera picture `stage5/after_run2.jpg` shows the real ball at the middle of the ring, so the detector had not locked onto something else. Found in 746 of 841 frames with the ball still, circularity about 0.66 against a 0.6 limit, likely glare. Next run needs a camera read of the start position first.
- **Slow tilt test, Nov 2 13:06 Pi time, `tilt_ramp.py 30`, `stage5/ramp_30.csv`, no feedback:** commanded 0 to 2.0 deg down towards channel 6, pulses to 1516 / 1516 / 1462 us, about 1 s at 2 deg. Ball did NOT break away: it moved 0.2 mm. So direction is still not shown. Missed frames were only 1-2 at a time, far below the 0.3 s ball-lost time. Before the re-seat this ball rolled at about 1 deg once released, and in the stuck-ball case it rolled fast after a nudge, so it looks like it sticks when resting and rolls once moving. Whether the plate actually tilted was not observed in this test. Ball and plate materials are still unknown. Balance not expected to work until this is fixed. Do not raise gains for it.
- **Shake test, Nov 2 13:11 Pi time, `stage5/shake_30.csv`:** tilt towards channel 6 up to 3.0 deg commanded with +/-0.4 deg shake at 4 Hz for 3 s, pulses to 1525 / 1525 / 1445 us. Ball stayed within about 1.5 mm, but a finger flick earlier sent it off the plate. Whether the plate really tilts is now the open question. Nudge test `stage5/nudge_270.csv` at 1.5 deg saw no nudge and no movement. Next: `tilt_ramp.py HEADING --max-tilt 2.6 --rate 1 --nudge-hold 20 --no-ball`, ball off, phone on plate, heads towards the arm; expect -2.6 if the sign is right, +2.6 if reversed, about 0 if the plate is not following.
- **Strong shake test, Nov 2 13:12 Pi time, `stage5/shake_30b.csv`:** tilt towards channel 6, 2 +/-1 deg at 4 Hz. **First time the ball rolled under servo motion.** Freed about 0.5-1 s into the shake, went from (+0.6, +0.9) to (-14.4, +0.2) mm, heading 183 deg, 153 deg from the expected 30, so AGAINST config.yaml's direction +1. One run, and a plate slope or shake kick could also do this. The printed NO BREAKAWAY was a script bug, fixed. Next: same test towards channel 5 (heading 150): if the ball goes towards about 330 the signs look reversed, if it goes left again the plate has its own slope. Do not change config.yaml or run balance.py until then.
- **Shake towards channel 5, Nov 2 13:14 Pi time, `stage5/shake_150.csv`:** same 2 +/-1 deg shake, ball stayed within about 1.4 mm, no result. The channel 6 run freed the ball and this one did not, so whether a shake frees it is unreliable. Next: phone on the plate, ball off, `tilt_ramp.py 150 --max-tilt 2.6 --rate 1 --nudge-hold 20 --no-ball --log stage5/phone_150.csv`.
- **Strongest shake inside the limits, Nov 2 13:15 Pi time, `stage5/shake_150b.csv`:** tilt towards channel 5, 1.5 +/-1.5 deg at 4 Hz. Ball rolled from (-0.3, -0.2) to (-15.8, -3.6) mm, heading 192 deg. The script calls this expected, 42 deg from 150, but the channel 6 run also went left, heading 183 deg, when commanded the other way. **Both rolls went left whatever was commanded, so the sign is still not proven.** A plate slope or a kick from the shake could explain both. Next: same shake towards 330 deg, the opposite of channel 5, then decide. No stronger shake is possible inside the saved limits.
- **Shake towards 330 deg, Nov 2 13:15 Pi time, `stage5/shake_330.csv`, 1.5 +/-1.5 deg:** ball rolled 44 mm from (+7.2, +3.4) to (-32.9, +21.9) mm, heading 155 deg, and the user saw it fall off the channel 5 side. This was the opposite of the command, with channel 5's pulse LONG (peak 1552 us). All three rolls: commanded 30 went 183, commanded 150 went 192, commanded 330 went 155, all towards channel 5 or left. Best rough fit: signs reversed plus a small slope down towards channel 5, but not proven, and the 150 run does not fit it well. config.yaml NOT changed. Next: phone test with ball off, `tilt_ramp.py 150 --max-tilt 2.6 --rate 1 --nudge-hold 20 --no-ball --log stage5/phone_150.csv`.
- **Steady tilt tests, Nov 2 13:18 Pi time, shake then steady 2.5 deg:** `stage5/steady_150.csv` towards channel 5: ball never freed, 1.3 mm. `stage5/steady_330.csv` away from channel 5: freed, then during the steady tilt accelerated about 106 mm/s^2 UPHILL by the command, towards channel 5 (heading about 145-155). Best reading: all three directions are reversed, plus possibly a small slope towards channel 5. Not proven: the phone test `stage5/phone_150.csv` ran but the user did not see the phone. config.yaml still +1. `balance.py --reverse` flips all three for one run only, not yet run on hardware.
- **Strong pull, Nov 2 13:20 Pi time, `stage5/pull_150.csv`:** pulses up to 1554 / 1442 / 1554 us, about 4 deg by the geometry, with the shake. Ball stayed within about 1.3 mm. No binding reported. Pattern so far: with channel 5's pulse long the ball rolled towards channel 5 (2 of 2 runs, plus the 30 deg run); with it short the ball nearly always stayed (1 weak roll left in 4 runs). The ball can't settle the sign. Next: phone test at full pulses, ball off: `tilt_ramp.py 150 --max-tilt 3 --rate 1 --nudge-hold 30 --no-ball --pulses 1554 1442 1554 --log stage5/phone_pull_150.csv`.
- **Phone during the hold, Nov 2 13:28 Pi time, `stage5/phone_pull_150b.csv`, 1554 / 1442 / 1554 us for 30 s:** the user read 0 with the phone head towards channel 4, -1 towards 5, -1 towards 6. Geometry predicted about +2, -4, +2 if the signs are right, or -2, +4, -2 if reversed. **So the plate tilted far less than commanded, at most about 1 deg against about 4 deg.** This may be why the ball rarely rolled, rather than high friction. The chip reading back a pulse does not prove a servo or the plate moved. Possible causes, none checked: servo supply or V+ wire, horns loose after re-seating, slack in links or ball joints. Phone good to about 1 deg. Next: check these with supply off, then one channel with a ruler: `tilt_ramp.py 150 --max-tilt 3 --rate 1 --nudge-hold 30 --no-ball --pulses 1498 1554 1498`. Sign still not proven, balance.py stays off.
- **Geometry, from the user, final:** 3-RRS, legs 90/210/330 deg, R_B 40, L1 45, L2 74, R_P 71.39, home arm 23.13 deg, ball-joint plane 91 mm above the shafts. **Ball diameter about 25 mm, measured.** `config.yaml` keeps the arms seen on the hardware (4 back, 5 left, 6 right, 30/150/270 deg), which is the design layout turned 180 deg. The design leg at 90 deg has not been matched to a channel.
- **`kinematics.py` now solves the real geometry** (old files in `stage5/before_geometry/`). About 0.61 plate deg per servo deg near level, 0.60 at 3 deg. The formula L1 cos(home)/R_P gives 0.58, and the difference is the 7.8 deg link lean. +/-56 us gives 3.0-3.5 deg of tilt depending on direction. Correcting the 3.6 deg slope would take about +65 us on channel 5, past its 56 us limit. Tests pass, 84 on the Pi. Not run on the hardware.
- **Measured response is lower than the geometry:** channel 5 over 112 us: geometry 4.05 deg and 7.7 mm at the joint. Measured 2.5-3.0 deg from the noisy swing test and about 5 mm by ruler. Unexplained: us_per_servo_deg is unverified, and slack is possible.
- **Kp 0.05, Kd 0.03, Ki 0 kept, simulation only (`gain_check.py`).** The new mapping makes the real loop about 1.64x stronger than the old code. Phase margin 32-36 deg, gain margin 2.9-5.2x across geometry or 0.65x plate and solid or hollow ball. Settles from (30, -20) mm in 0.9-2.2 s. The ball falls off with the 3.6 deg slope at every gain tried. With Ki 0, 1 deg of slope leaves about 20 mm of error and 0.3 deg about 6 mm. Ki 0.01 removes this, settling in about 9 s for 1 deg.

**Stage 5 (closed loop), not finished. The plate still slopes towards channel 5, and the ball has never been released in the balance loop.**

- **PCA9685 lost power, Nov 2 (Pi clock), cause not found:** centred at 10:57:40 and read back 1498 us, chip awake. At 11:26:22 it was asleep with prescale 0x1e and channels 4-6 at their power-on values, which means a power-on reset, but the Pi had not rebooted (up since 10:47) and showed no throttling. Suspect the PCA9685 VCC or GND wire. The plate goes limp with no error when this happens, so check for it before trusting any run. The 1560 / 1442 / 1442 trim has still not been sent.
- **I2C wiring check, Nov 2 (Pi clock):** with the chip asleep and a marker in its prescale register, a 75 s wiggle test at 11:27 gave 3 I2C errors in a row (11:28:01-03) and no reset. The user then disconnected and reconnected the driver from the Pi, Pi left on. The same test at 11:39 gave 75 good reads, 0 errors, 0 resets. Which wire was at fault was not identified, so the cause is not proven fixed.
- **Phone level at 1498 / 1420 / 1552 us, Nov 2 about 12:08 Pi time:** the user reads -1 from all sides, by hand trimming, up from -4 towards channel 5 at 1498 us. NOT saved, and centring returns to the -4 slope. Geometry predicted about -0.4 here if a longer pulse lowers that side of the plate on channels 5 and 6, and about -7.6 if it raises it. This supports direction -1 on channels 5 and 6, but channel 4 was not tested and config.yaml still says +1, so do NOT run balance.py. Channel 5 is 22 us past its limit, leaving no range for control. A shim is still needed to bring the pulses back to 1498 us. The foot layout relative to the arms is unknown; base is on three feet, about 160 mm across.
- **Held-plate ball test at 1498 / 1420 / 1552 us, Nov 2 12:11 Pi time, `stage5/held1.csv`, one release:** ball rolled towards plate left, past channel 5's side, and left the view on the left. `roll_test.py` fit: acceleration (-111, +9) mm/s^2, downhill 175 deg, about 0.9-1.1 deg. The finger release kicked it about 74 mm/s to the right first, and the front position wobbled about +/-3 mm. Fits a longer pulse lowering channels 5 and 6 sides. Single release, and channels 5 and 6 changed together, so not separately proven. Channel 4 not tested. config.yaml direction still +1, do NOT run balance.py.
- **Shim plan, from the user:** the three feet are identical and symmetric, 120 deg apart. Trial approach: about 5 mm under the foot nearest channel 5 first, adjust by phone readings, and if the slope direction changes, move the shim or use two feet. Centres stay at 1498 us. Which foot is nearest channel 5, and how the feet line up with the arms, is not yet recorded.
- **Pi address:** 192.168.1.103 (`raspberrypi.local`). From the laptop: `ssh -o HostKeyAlias=192.168.1.102 mohamed@192.168.1.103`.
- **Slope:** about 3.6 degrees, downhill towards channel 5, from the roll test at the saved centres. The phone read -3 to -4.
- **Trim 1560 / 1442 / 1442: sent, NOT saved, abandoned without a ball test.** The chip reads 1562 / 1440 / 1440 us. By the geometry it tilts mostly front-back while the measured slope is mostly left-right. All three directions +1 would leave about 6.4 degrees, all -1 about 5.0.
- **The ball sticks to the plate:** it held still on the slope for over 3 minutes, then rolled fast towards channel 5 and fell when nudged. **Clean the plate and ball first.** A ball that stays put does not prove level, so always nudge it.
- **Direction is NOT settled.** `config.yaml` has direction +1, unproven. The gain now comes from the geometry. On channel 5, a longer pulse made the slope worse by phone, roll test and eye. Flipping all three to -1 failed its prediction. Channels 4 and 6 are undetermined. The ruler shows each arm moves its plate edge about 5 mm over 1442-1554 us. **Do not release the ball in `balance.py` until direction is measured for each channel.**
- **Check before any run:** servo supply 6.0 V, 4 A, red and black wires tight, because the V+ wire has come loose. Keep the lighting steady, because the camera exposure is fixed. Keep the phone off the plate during ball runs.

---

## Earlier notes

Updated 2026-11-02 (laptop date; the Pi's clock read Nov 1). **Stages 1-4 are done. Stage 5 (closed loop) is next.**
The circle's direction and real tilt size were never confirmed by eye or phone level, so check
them when closed-loop tests start.

**Servos are on PCA9685 channels 4, 5 and 6. Channel 7 is empty and unused.**
The Pi is at 192.168.1.103 (`raspberrypi.local`), no longer 192.168.1.102.

## Done

- **SSH:** key login from the laptop works (`~/.ssh/id_ed25519`, no passphrase).
- **I2C:** enabled. `i2cdetect -y 1` works without sudo. 0x40 is the PCA9685, and 0x70 is its
  normal all-call address.
- **Camera:** imx708 detected and a test picture taken (`test_picture.jpg`). The ribbon had been
  plugged in reversed. The picture shows a ceiling and wall with no plate in view, so check the
  camera's mounting and aim before Stage 4.
- **Packages:** picamera2, OpenCV, NumPy, PyYAML, smbus2, matplotlib.
- **Scripts:** `ball_detect.py` and `hsv_calibrate.py` (renamed from `pink_calibrate.py`) are
  here, with untouched originals in `original_scripts/`. They haven't been improved yet.
- **Stage 2 code:** `servo_driver.py`, `servo_test.py`, `servo_hold.py`, `servo_off.py`,
  `fake_bus.py`, `test_servo_driver.py`, `config.yaml`. The tests use a simulated bus.

## Settings used

| Setting | Value |
|---|---|
| Servo | DSSERVO DS3218MG, digital, 20 kg-cm, 180 degrees |
| Pulse range | 500-2500 us assumed, unverified because no datasheet was found |
| Supply | 6.0 V, 4 A limit, red to V+, black to GND |
| PWM | 50 Hz set in the chip (prescale 121), output not measured |
| Mechanical | Rods disconnected, no load, plate empty |

## Limits in config.yaml

| Channel | Neutral | Min | Max | Note |
|---|---|---|---|---|
| 4 (back) | 1498 | 1442 | 1554 | Saved Nov 1, 09:39 |
| 5 (left) | 1498 | 1442 | 1554 | Saved Nov 1, 09:39 |
| 6 (right) | 1498 | 1442 | 1554 | Saved Nov 1, 09:39 |

The limits are back to ±56 us (about ±5 degrees) on purpose, because the rods-off range says nothing
about binding with the rods on. Widen them only after a rods-on sweep is confirmed clean.

**Hard ceiling for Stage 3:** `safety.max_offset_us: 111` in `config.yaml`, about ±10 degrees, or
1389-1611 us at neutral 1500. The camera is in the middle of the base, close to the arms and rods.
The driver won't load limits wider than this. Raise it only on the user's explicit request.

Check clearance by hand with the power off before any rods-on motion. First rods-on motion is ±56 us at
20 us/s (about 1.8 deg/s), one channel at a time.

**Level check for these centres:** the plate read -3 degrees and the reference plate -2 degrees, about
1 degree apart, in one phone direction only. The other direction, at 90 degrees, wasn't checked, so
a tilt that way could remain. The user accepted this and saved without any trim steps.

## Test results

Times are from the Pi's clock.

| Date, time | Channel | Test | Observed |
|---|---|---|---|
| Oct 31, 16:49-16:52 | 5 | Sweep ±56 us at about 1 deg/s, twice | Horn moved fast to one side, then repeated "beep, beep, beep". Which run was not established |
| Oct 31, 16:53 | 6 | Same sweep | Not reported separately |
| Oct 31, 16:56-16:58 | 5 | Constant 1500 us for 10 s, then signal off | One sound, no repeated sound, silence at signal off |
| Oct 31, 17:01 | 5 | Sweep ±56 us, signal left on | Repeated "chuk, chuk" clicking. Mark reported as not moving |
| Oct 31, 17:06 | 6 | Same sweep | Reported the same as channel 5, about 2 per second |
| Nov 1, 08:00 | 5 | Constant 1500 us, signal left on | A little sound |
| Nov 1, 08:03 | 5 | Sweep 1400-1600 us at about 5 deg/s | Buzzing. Timing and movement not reported |
| Nov 1, 08:08 | 5 | Sweep 1350-1650 us at about 3.4 deg/s | **Horn clearly moved both ways and returned** |
| Nov 1, 08:11 | 6 | Same sweep | **Moved, quiet at the end, case cool** |
| Nov 1, 08:14 | 5 | Same sweep | Ran after a swap test that was cancelled, no plugs moved. Not reported |
| Nov 1, all | 7 | Several runs, including 1350-1650 us | **Header is empty, so the silence means nothing** |
| Nov 1, 08:31 | 4 | Sweep 1350-1650 us | **Jumped fast at the start (first centring), then moved both ways and returned, quiet at the end** |

The Pi showed no throttling (`0x0`). That only covers the Pi's own power, not the servo supply.

## Resolved

- **"Channel 7 doesn't respond":** the third servo is on channel 4. Channel 7 was never connected.
- **PCA9685 missing from I2C:** fixed by reseating and rechecking its wires.
- **Camera missing:** the ribbon was reversed.
- **Servo supply:** the red wire had come off the V+ terminal, and was reconnected on Nov 1.

## Still open

- **Clicking on the ±56 us sweep:** not proven. The leading theory is the PCA9685's 4.88 us step, which
  gives about 2.3 steps per second at 11.1 us/s, close to the click rate. The ±5 degree sweep may
  also have been too small to see.
- **Channel 5 sound, supply current and case temperature on the 1350-1650 us sweep:** not reported.
  The 1400-1600 us buzz wasn't explained.
- **Actual current draw:** no reading has been reported during any move. The 0.5 A stop level is an
  estimate.

## Next steps

Tell the user before each move and wait for their go. One channel at a time.

**State on Nov 1, about 09:20:** the horns and rods are ON (arm layout: 4 back, 5 left, 6 right). The
horns were attached without knowing the servo centre. `servo_center.py` ran at 08:52, 09:01 and 09:17,
and `servo_trim.py 4 up` at 09:20, with the rods on, believed at the time to be off. The 09:20 step
wasn't saved. The later inspection found nothing broken. The clearance check passed by hand with the power
off: the arms move in separate slots, far from the camera, and nothing binds.

**Rods-on sweeps done, Nov 1:** channels 4, 5 and 6 each ran 1442 -> 1554 -> 1498 us with the other two
holding at centre, and the user reported each working. Channel 4 also went to about 1606 us (`widen 4`)
and its limits stay at 1387-1609 us. The user reported that a longer pulse raises that side of the
plate on all three arms, so `direction` is 1 for each in `config.yaml`.

**Stage 3 software:** `kinematics.py`, `circle_demo.py` and `tilt_check.py` are written. The circle ran on
the hardware at 10:00, 1 degree tilt, with no errors and no clamping, but the user couldn't follow it
by eye. `tilt_check.py` hasn't run on the hardware. The user chose to skip it.

**Stage 4, Nov 1, 10:39, in progress:** `camera.py`, `detector.py`, `ball_detect.py` and `hsv_calibrate.py`
work on the real camera: 640x360, 56.2 fps, delay 23 ms median, ball found in 338 of 338 frames with the ball
still, at about x -4.0, y -6.5 mm. Scale is 4.585 px/mm from the 25 mm ball. x and y are image directions, not
yet matched to the plate. The user chose to keep the camera aim: the ball leaves the frame about 25 mm from
the centre on the image's bottom side.

The yellow disc was a ruler and has been removed. The colour range is now H 160-178, S 150+, V 50+, with a
70 px radius limit, because the wider range merged the hand with the ball. Moving-ball test on Nov 2: 56.1 fps,
delay 24 ms median, ball found in 984 of 1122 frames (88%) with a hand on it, radius mostly 55-60 px. Seen
across x -35 to +37 and y -24 to +35 mm.

**Plate directions, Nov 2:** held readings in image mm were back (+17.3, -9.1), left (-23.5, -4.7) and right
(+8.8, +26.5). Saved `plate_x_angle_deg: 48`, with no mirroring. `ball_detect.py` now prints right and front in
mm. The fit is approximate: back reads about 14 degrees off, left and right about 6-7. The three readings
centre about 4 mm from the ring's centre in the image, so the true plate centre may be offset that much.

**Plate centre, Nov 2, 11:19:** the ball held at the centre, judged by eye from above, read (338, 233) px, steady
to about ±1 mm, radius 56.4 px, found in 338 of 338 frames. `plate_center_px` is now [338, 233], the point the
ball should be held at. The plate mask circle moved with it, so check the mask still fits the ring.

**Ball-lost check, 11:20:** with the ball and hand out of view, the ball was found in 0 of 170 frames, with clean
"ball not found" output and no crash. The saved frame shows faint horizontal bands, probably light flicker at
the 4 ms exposure. **Stage 4 is done.**

**Stage 5 code, Nov 2:** `pid.py`, `balance.py` and `sim_ball.py` are written. 69 tests pass, and a simulated
ball settles from 36 mm to within 1 mm in about 2 s. That simulation assumes a solid ball, ideal mechanics and the
estimated gain. `balance.py` has **not** run on the hardware. Start values: Kp 0.05, Ki 0, Kd 0.03, tilt limit 2 deg.

**Arm check, Nov 2:** each channel was moved alone. The user saw a longer pulse raise channels 4, 5 and 6. Ball
held above each arm read, with the angle at 48 degrees: channel 4 (+5.5, -20.5), channel 5 (-20.7, +8.2) and
channel 6 (+16.5, +11.1) mm. Refit `plate_x_angle_deg` to 57, which leaves errors of about +6, -1 and -5 degrees.
The first sign test saw no ball. In the second, the ball was held still above channel 5's arm according to the
camera, although the user described it as near arm 6, and the controller raised channel 5.

**Hand-held loop checks, Nov 2, tilt limit 1 degree, angle 57:** ball above channel 6: channel 6 highest for all
20 s. Ball above channel 4: channel 4 highest for all 10 s. Ball above channel 5: channel 5 highest for all
20 s, on the earlier 48 degree angle. Plate motion wasn't directly observed during these runs.

**DO NOT RUN `balance.py` WITH THE BALL FREE. Direction problem found, Nov 2.** `roll_test.py` measures the plate's
tilt from the free ball's acceleration. At pulses 4/5/6 = 1503/1503/1488: acceleration right -355, front +97 mm/s^2,
about 2.9 degrees. After a trim meant to raise channel 5's side about 3 degrees, 1488/1532/1459: right -486, front
+103, about 4.0 degrees, same direction. The slope got WORSE, as the user saw by eye. So the mapping from pulses to
real tilt is wrong in sign or size, even though the user saw each arm's tip rise with a longer pulse. A loose V+ wire
also made some earlier ball tests unreliable. It was reconnected on Nov 2. The `direction` values in `config.yaml`
are not proven by these measurements.

**Map runs, recorded with `python3 roll_test.py --wait 2 --seconds 25 --log stage5/mapN.csv`, plus `--offset CH US`:**
map 1, all at 1498 us: acceleration right -440, front +130, total 459 mm/s^2, downhill 164 degrees, about 3.6 degrees.

map 2, channel 4 +40 us: right -237, front +39, total 240.
map 3, channel 5 +40 us: right -538, front +120, total 552.
map 4b, channel 6 +40 us: right -304, front +96, total 318. An earlier map 4 had repeated hand releases and wasn't used.

**Reading the map:** per +40 us, channel 4 changes acceleration by (+203, -91), channel 5 by (-98, -10), channel 6
by (+137, -34), in (right, front). All three act mostly along one line, where three arms 120 degrees apart should
act in three different directions. The map predicted the two earlier positions poorly: (-461, +126) against a
measured (-355, +97), and (-708, +177) against (-486, +103). So either release noise is large, or the plate doesn't
respond as a 3-arm platform should. The calculated trim 1566/1442/1486 is unverified and NOT applied.

**Ruler check, Nov 2:** the plate edge above each arm moved about 5 mm over 1442-1554 us, and the other sides looked
still, so the mechanics look healthy. Which way it went wasn't timed against the pulse.

**Swing test on channel 5, Nov 2:** 1442 us: acceleration (-233, -78). 1554 us: (-479, +113). Raising channel 5 by
112 us changed it by (-246, +191), 311 mm/s^2 at 142 degrees, close to channel 5's arm at 150. **So a longer pulse
sends the ball TOWARDS that arm, the reverse of `direction: 1`.** The 40 us map shows the same for channels 4 and 6,
less cleanly. Effect: 2.78 mm/s^2 per us, about 2.5 degrees of tilt per 112 us (solid ball), roughly 4 servo degrees
per tilt degree. Physical reason not explained: the user saw the arm tips rise with a longer pulse.

**Fix attempt failed, config reverted, Nov 2.** Direction -1 and gain 4 predicted about 230 mm/s^2 at half trim
1513/1449/1537. Measured (-550, -119), total 563. `config.yaml` is back to direction +1, gain 1 (backup:
`stage5/config_before_fix.yaml`). **Direction +1 is NOT proven either.**

**All nine roll runs fitted together:** constant part (-410, +53). Per us: channel 4 (+2.86, -0.65), channel 5
(-1.35, +2.00), channel 6 (-1.24, -0.04). RMS error 108 mm/s^2, against 96 mm/s^2 for a 40 us change on channel 5. **So
the roll test is too noisy, as done with a finger release, to determine direction or size.** The right component
was always negative, -233 to -550, so the plate tilts that way whatever the trim tested, or the release biases it.

The plate is at unsaved 1513/1449/1537 us. Saved centres are still 1498 us.

**Phone readings, Nov 2, total tilt, whole degrees, no direction, at 1442 then 1554 us:** channel 5: -2, -5 (an
earlier run showed about -6 at high, -3 at centre). Channel 4: -2, -2. Channel 6: -4, -4. Centre read -3 to -4. The
readings are only good to about +/-1 degree. Channel 5 agrees with the roll tests and the user's eye: a longer pulse
makes the slope worse. Channels 4 and 6 show no change, although the ruler showed about 5 mm of edge movement. No
direction can be taken from a single total number, so channels 4 and 6 are still undetermined. The plate is back at 1498 us.

**Stuck ball, Nov 2, 13:28-13:32:** with channel 6 at 1442 us, the ball stayed at right +11.8, front +4.7 mm for two
25 s recordings, to about 0.2 mm, then rolled fast towards channel 5 and fell when nudged. So the ball can stick on the
plate, and a ball that stays put does NOT prove level. Sticking may also explain some of the roll test scatter. Clean
the plate and ball before trusting roll tests. Next try from the combined fit, unproven: 1560 / 1442 / 1442 us.

1. **Swing tests on channels 4 and 6,** with `--offset CH -56` and `--offset CH 56`, releasing the ball by lifting an
   upturned cup off it instead of a finger, to remove the finger's bias. Each channel gets low and high.
2. **Then set each channel's direction from measurements,** level, and only then release the ball in the loop.
2. **Only then:** the first release. Ball material is still unknown.
2. **Still open from Stage 3:** gain is an estimate (1 servo degree per tilt degree). The level was
   checked in one phone direction only. `circle_demo.py`'s loop runs about 10% slow, because its
   timing ignores I2C write time.
3. **Widen limits in small steps,** only if the user confirms no binding on each channel, never past
   the ±111 us ceiling. Channels 5 and 6 are 1442-1554 us, channel 4 is 1387-1609 us.

## Still needed from the user

- Ball material. Colour is pink. Diameter is about 25 mm, measured.
- Platform source: BBRobot STL files, own design, or not sure. The answers so far still contained
  template text.
- Which position on the platform each of channels 4, 5 and 6 drives, for Stage 3.

## Turning everything off

```
cd ~/ballbalancer && python3 servo_off.py
```

The PCA9685 stays asleep with outputs off until a script starts it. `servo_test.py --keep-on` and
`servo_hold.py` deliberately leave the signal on after a clean run.

## Dec 9 2026, 02:37 - end of session
- Best settings now: config control.slew_deg_per_s 80 (old config: stage7/config_before_slew80_dec9.yaml), unstick 2.5 deg/s with a 0.8 s window (5.0/0.5 did not help, reverted).
- Old plate: release from the edge (41-54 mm): 4 of 6 reached 10 mm, median 3.6-3.7 s. A moving ball up to about 30 cm/s stays on the plate about 89% (50 of 56). Main cause of the slow return: stick-slip, the ball sits 2-3 s at 10-30 mm off-centre, then breaks away and overshoots. The plate response is weak towards +y and -x (about 60 per deg on roll+, saturates near 1.2 deg on pitch-); cause not found (stop, backlash, friction, or rot-deg).
- NEW PLATE: the detection losses (about 46% in view) were NOT the plate. The plate is fully clear, so the camera sees the room behind it. A wall clock rim merged with the black ball into one blob (circularity 0.38, area about 8050) and was rejected as not round. Proven with live_view.py: the same ball clear of the clock gave circularity 0.90 and was found. The new-plate release tests done so far are invalid for comparison.
- Fix NOT applied yet: (1) a white board at least 30 cm wide, about 15 cm above the plate, not touching the arms; (2) optional detector.py change: after the CLOSE in _mask() add a 21x21 elliptical MORPH_OPEN to drop dark structures thinner than about 6 mm (tested only on synthetic frames and test_detector, not confirmed applied on the Pi).
- rpicam-vid segfaults (exit 139) even with the camera free. Do not use it. Use: python3 live_view.py, then open http://192.168.1.103:8080 in the laptop browser (left = raw frame, right = detector mask with a verdict per blob).
- To do: white board, then repeat the 6 release tests on the new plate and compare with the old plate; demo video; report for the doctor (language and format not chosen yet).

## Dec 14 2026, 00:50 - end of session
- Best run so far: stage7/demo_free_1214_001349.csv, 60 s free mode, kp 0.08 kd 0.05 ki 0.04, tilt cap 6: In view 100%, mean distance 5.7 mm, max distance after 3 s 17.8 mm, peak tilt 3.9 deg, clamped 0. The ball still wobbles +-5-8 mm and is within 5 mm only at the end.
- Older numbers (old plate, Dec 9): a moving ball up to about 30 cm/s stays on the plate about 89%; return from 4-5 cm median 3.6-3.7 s; slew_deg_per_s 80, unstick 2.5/0.8; stick-slip is the main limit.
- The camera can be opened by ONE program only. To watch the camera while balancing use: bash run_best_view.sh with the same arguments as run_best_ours.sh. run_with_view.py wraps ball_balance_final.py and serves http://192.168.1.103:8080 (press F5 at each new run, and if the picture freezes). live_view.py is for the camera alone when the robot is not running.
- Dec 9 finding: detection losses on the new plate came from the room behind the clear plate (a clock rim merged with the black ball into one non-round blob). Fix: a white board about 15 cm above the plate (the Dec 14 camera pictures show a plain light background). Optional: 21x21 MORPH_OPEN in detector.py _mask(), not applied.
- Dec 14 00:10: Errno 121 (I2C, PCA9685 not answering) appeared on two runs, then did not repeat; cause not found. If it returns, check the servo supply and the 4 I2C wires.
- rpicam-vid segfaults (exit 139): do not use it.
- Demo: bash run_best_view.sh --mode free --seconds 60 ; bash run_best_view.sh --mode hold --seconds 20 ; numbers: edge_report.py and speed_report.py.
- To do: report for the doctor (language and format not chosen yet), demo video, compare the new plate with the old one.

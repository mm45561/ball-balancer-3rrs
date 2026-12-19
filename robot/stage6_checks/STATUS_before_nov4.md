# Ball balancer status

## WHERE WE ARE, end of session, Nov 2 2026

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

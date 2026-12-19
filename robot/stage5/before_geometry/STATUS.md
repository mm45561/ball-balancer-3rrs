# Ball balancer status

## WHERE WE ARE, end of session, Nov 2 2026

**Stage 5 (closed loop), not finished. The plate still slopes towards channel 5, and the ball has never been released in the balance loop.**

- **Hardware state:** plate returned to the saved centres (1498 us on channels 4, 5, 6), then all servo outputs turned off and the PCA9685 put to sleep, at 13:38 Pi time. The plate is limp until `servo_center.py` runs.
- **PCA9685 lost power, Nov 2 (Pi clock), cause not found:** centred at 10:57:40 and read back 1498 us, chip awake. At 11:26:22 it was asleep with prescale 0x1e and channels 4-6 at their power-on values, which means a power-on reset, but the Pi had not rebooted (up since 10:47) and showed no throttling. Suspect the PCA9685 VCC or GND wire. The plate goes limp with no error when this happens, so check for it before trusting any run. The 1560 / 1442 / 1442 trim has still not been sent.
- **I2C wiring check, Nov 2 (Pi clock):** with the chip asleep and a marker in its prescale register, a 75 s wiggle test at 11:27 gave 3 I2C errors in a row (11:28:01-03) and no reset. The user then disconnected and reconnected the driver from the Pi, Pi left on. The same test at 11:39 gave 75 good reads, 0 errors, 0 resets. Which wire was at fault was not identified, so the cause is not proven fixed.
- **Pi address:** 192.168.1.103 (`raspberrypi.local`). From the laptop: `ssh -o HostKeyAlias=192.168.1.102 mohamed@192.168.1.103`.
- **Slope:** about 3.6 degrees, downhill towards channel 5, from the roll test at the saved centres. The phone read -3 to -4.
- **Trim to try next, NOT yet run:** 4=1560, 5=1442, 6=1442 us. It was proposed but never sent to the servos. Estimated to leave about 1 degree, from a noisy fit, so unproven. Nothing is saved: centres are still 1498 us.
- **The ball sticks to the plate:** it held still on the slope for over 3 minutes, then rolled fast towards channel 5 and fell when nudged. **Clean the plate and ball first.** A ball that stays put does not prove level, so always nudge it.
- **Direction is NOT settled.** `config.yaml` has direction +1 and gain 1, both unproven. On channel 5, a longer pulse made the slope worse by phone, roll test and eye. Flipping all three to -1 failed its prediction. Channels 4 and 6 are undetermined. The ruler shows each arm moves its plate edge about 5 mm over 1442-1554 us. **Do not release the ball in `balance.py` until direction is measured for each channel.**
- **Check before any run:** servo supply 6.0 V, 4 A, red and black wires tight, because the V+ wire has come loose. Keep the lighting steady, because the camera exposure is fixed. Keep the phone off the plate during ball runs.

**Next steps:**
1. Clean the plate and ball. Supply on, ball off, hands clear, then `python3 servo_center.py`.
2. Finish levelling: move to the 1560 / 1442 / 1442 trim, test with the ball (let go, nudge if it sticks), adjust, and save the centres with `python3 level_step.py save`.
3. Settle each channel's direction with measurements, and correct `config.yaml`.
4. Hand-held check, then go release: `python3 balance.py --seconds 15 --max-tilt 2`, hands ready to catch.
5. Stage 6: tuning tools, setpoint paths and the README.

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

- Ball diameter and material. Colour is pink.
- Platform source: BBRobot STL files, own design, or not sure. The answers so far still contained
  template text.
- Which position on the platform each of channels 4, 5 and 6 drives, for Stage 3.

## Turning everything off

```
cd ~/ballbalancer && python3 servo_off.py
```

The PCA9685 stays asleep with outputs off until a script starts it. `servo_test.py --keep-on` and
`servo_hold.py` deliberately leave the signal on after a clean run.

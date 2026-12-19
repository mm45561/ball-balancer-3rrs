# Technical notes — 3-RRS ball-balancing robot
Mechatronics graduation project. Parameters, derivations, measurements and decisions as of 18 December 2026.

---

## 1. Hardware
- Mechanism: 3-RRS parallel platform (three legs, 120° apart). Each leg: servo hinge (R) → arm → elbow hinge (R) → link → ball joint (S) on the plate.
- Computer: Raspberry Pi 5 (Python 3.13).
- Camera: Raspberry Pi Camera Module 3, mounted UNDER a clear acrylic plate, looking up. 640×360 at 56 fps.
- Servo driver: PCA9685. Servos: DS3218 on channels 4, 5, 6. Servo supply: Hantek bench supply at 6.0 V.
- Ball: black, hollow, 25 mm diameter, 4 g.
- Servo calibration: neutral pulse 1498 µs on all three; pulse limits 1276–1720 µs.

## 2. Geometry
| Symbol | Meaning | Value |
|---|---|---|
| r_b | radius of the servo shaft axes | 40 mm |
| L1 | arm length | 45 mm |
| L2 | link length | 74 mm |
| r_p | radius of the ball joints on the plate | 71.39 mm |
| h | joint height above the shaft axes, plate level | 91 mm |
| θ_home | arm angle above horizontal, plate level | 23.13° |
Leg unit vectors (x = plate right, y = plate front): u4 = (0, −1), u5 = (−0.866, 0.5), u6 = (0.866, 0.5).
Sign convention: roll positive = right side up; pitch positive = front up.

Degrees of freedom (Grübler, spatial): n = 8 bodies, j = 9 joints, Σf = 3·1 + 3·1 + 3·3 = 15
M = 6(n − j − 1) + Σf = 6(8 − 9 − 1) + 15 = 3 → roll, pitch, heave. The project uses roll and pitch; the small parasitic shift/twist is set by the constraints.

## 3. Inverse kinematics (tilt → servo pulses)
1. Plate normal: a = −tan(roll), b = −tan(pitch), n = (a, b, 1)/√(1 + a² + b²). Plate axes from the smallest rotation taking z to n (k = 1/(1 + n_z)):
   e_x = (1 − k n_x², −k n_x n_y, −n_x), e_y = (−k n_x n_y, 1 − k n_y², −n_y).
2. Joint positions: P_i = (c_x, c_y, h) + r_p[(R_z(ψ)u_i)_x e_x + (R_z(ψ)u_i)_y e_y]. Constraint: each joint stays in its leg's vertical plane, d_i = −P_x u_y + P_y u_x = 0 (three equations, unknowns c_x, c_y, ψ), solved iteratively. Parasitic motion < 0.2 mm even at 6° tilt.
3. Arm angle (two-link problem in the leg plane, Δ = ρ − r_b, z = joint height):
   K = (Δ² + z² + L1² − L2²)/(2L1), D = √(Δ² + z²), θ = atan2(z, Δ) − acos(K/D) (outward-arm solution; |K| > D = out of reach).
   Check at level: Δ = 31.39, z = 91, D = 96.26, K = 64.62 → θ = 70.97° − 47.84° = 23.13°.
4. Pulse: p_i = 1498 + s_i · k_µs · (θ_i(roll, pitch) − θ_i(0, 0)), s_i = +1, k_µs = 11.11 µs per servo degree.
   Before the kinematics the command passes two measured corrections: roll −0.8°, pitch −0.4°, then a rotation of 285°.
5. Linear approximation: Δθ_i ≈ 1.63 · (u_ix · roll + u_iy · pitch) (degrees), i.e. about 1.63 servo degrees (≈ 18 µs) per plate degree on the leg in line with the tilt. ∂θ/∂z = (z − L1 sinθ)/(L1(z cosθ − Δ sinθ)) = 1.31°/mm at home.

## 4. Image processing
- HSV threshold for the black ball (V ≤ 60), masked to the plate circle; morphological open/close.
- Contours sorted by area; the largest one with circularity ≥ minimum and enclosing radius ≤ maximum is the ball (centre = minimum enclosing circle).
- Pixels → mm: x_img = (u − c_u)/s, y_img = (c_v − v)/s, s = 3.374 px/mm; rotated by the camera mounting angle α = 64° into plate coordinates.
- Measured on the Pi: about 6.8 ms per frame.

## 5. Estimation and control
- Alpha-beta estimator per axis, driven by the commanded tilt: ẍ = −c·sin(roll), ÿ = −c·sin(pitch), c = 9810·(5/7)·0.94 ≈ 6587 mm/s². Camera latency 25 ms and servo lag 75 ms are compensated by prediction.
- Note: 5/7 is the solid-ball factor; the hollow ball's theory is 3/5 (≈ 12 % difference). 0.94 was calibrated experimentally; not changed.
- PID: kp 0.08, kd 0.05, ki 0.04. Integral only within 30 mm and below 25 mm/s, limited to ±3°.
- Stiction handling (variant A): minimum command (floor) 2.5°; "unstick" push grows 2.5°/s after 0.8 s with the ball still.
- Slew limit 80°/s; tilt cap 6° (--hard-tilt-cap applies the cap to the final vector).
- States: track → recover (ball not seen, 0.5 s) → level.

## 6. MuJoCo digital twin
- Model in MJCF (not URDF: URDF only describes trees; the mechanism is a closed loop). Loop closed with three equality "connect" constraints acting as ball joints. Hollow ball (shellinertia), condim 6 (rolling resistance), timestep 0.5 ms, implicitfast integrator.
- Verification: kinematics vs MuJoCo 0.003° (v3), 0.0000° in 25 poses up to ±8° (v4); hollow-ball acceleration on 3° = 0.986 (v3) / 0.984 (v4) of the theoretical (3/5)g sinθ (303.6 vs 308.0 mm/s²).
- Friction from robot measurements (16 Dec): sticks below ≈2.5°, rolling resistance ≈1° (μ_roll = 12.5 mm × tan1° ≈ 0.22 mm), residual front slope ≈1°.
- Closed loop: a copy of the robot's own controller runs on the twin (arrow keys push the ball). It reproduces the "phantom velocity" seen on the robot (41–46 mm/s while stuck vs 38–49 on the robot) but not the robot's 16 mm error on a free surface, so it was used for understanding, not for tuning.
- v4: real SolidWorks parts as STL meshes, visual only (no contact, no mass). STL positive-space shift undone (SHIFT table), CAD frame rotated 180° about z and raised 9.79 mm, each mesh attached to its moving body. Physics identical to v3 (zero difference in three closed-loop runs).
- Digital shadow: the robot sends each frame (t, x, y, roll, pitch, state) by one-way UDP to the laptop; the twin moves its plate by inverse kinematics and places the ball where the camera saw it. Controller outputs identical with and without sending (2000-step test). Recorded runs can also be replayed.

## 7. Real-robot results
- 16 Dec, hold tests (A + hard tilt cap): mean error 2.9 / 3.5 / 4.6 mm (median 3.5 mm), ball in view 100 %. Stick-push run (60 s): ball never fell, max 50.3 mm.
- 17 Dec, recovery from 17–40 mm (9 clean runs): first entry < 5 mm median 1.27 s (0.57–6.66 s), ball always in view. Back-half starts 0.71 s vs front-half 3.2 s (median) — consistent with the ≈1° front slope. Two runs lost the ball after physical contact (impossible acceleration ≈15 000 mm/s² vs 615 mm/s² maximum from gravity).
- 18 Dec, final comparison, 12 interleaved runs (A vs an experimental integral gate "G"):
  - A: median first entry < 5 mm 1.06185 s; median of per-run mean error after 3 s 2.97307 mm; settled (stays < 5 mm with ≥ 1 s dwell) 4/6; zero falls.
  - G: 1.67845 s; 5.50345 mm; 3/6 → rejected.
- 18 Dec rehearsal: best 90 s stick-push run: ball in view 100 %, pushes up to ≈47 mm, recovered every time.

## 8. Experiments that were tested and rejected (with reason)
- Stiction variants B and C: C kept the ball stuck longer (17.5 s) → A kept.
- Estimator stuck-fix + slope trim (N): median 4.1 mm vs A 3.5 mm → not adopted.
- Measured-velocity integral gate (G): worse (see §7). Analysis: the stored unstick push is not released at breakaway.
- Robust ball detector (inscribed-circle method): on 60 hand-annotated images, 0 false positions vs 2 (≈39 mm) for the original; max error 2.24 mm. But on the Pi it needs 19–22 ms per frame when a hand/stick is near (frame period 18 ms), and one false position (≈48 mm) was found on a black object → rejected; future work.

## 9. Final configuration
Stiction variant A + `--hard-tilt-cap` + the original HSV detector.

## 10. Limitations
- ≈1° residual plate slope and stiction (sticks below ≈2.5°) slow some recoveries.
- The camera sees anything above the clear plate as a dark shape: a black stick or object near the ball can make the detector lose it or shift it.
- Estimator model uses the solid-ball factor 5/7.
- Twin friction, servo stiffness and noise are partly assumed.
- The Pi shut down unexpectedly twice under load; suspected power supply, not confirmed.

## 11. Future work
Faster robust detector (process only the region around the ball), release of the unstick push at measured breakaway, hollow-ball estimator model, slope compensation.

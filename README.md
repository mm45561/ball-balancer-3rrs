<div align="center">

# 3-RRS Ball-Balancing Robot with a MuJoCo Digital Twin

**A camera-guided parallel robot that keeps a ball centred on a tilting plate, with a physics-based digital twin that moves with it in real time.**

*Mechatronics engineering graduation project — mohammed alshujaa*

![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![Raspberry Pi 5](https://img.shields.io/badge/Raspberry%20Pi-5-A22846?logo=raspberrypi&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-vision-5C3EE8?logo=opencv&logoColor=white)
![MuJoCo](https://img.shields.io/badge/MuJoCo-digital%20twin-0B6E8A)
![License: MIT](https://img.shields.io/badge/License-MIT-green)

<img src="media/demo.gif" width="300" alt="The robot recovering the ball after pushes with a stick while the MuJoCo twin on the laptop follows it">

*The robot recovers the ball after pushes with a stick, while the MuJoCo twin on the laptop follows every move.*
[Full video (55 s)](media/demo.mp4)

</div>

---

## Overview

The robot is a **3-RRS parallel mechanism**: three servo-driven legs, 120° apart, tilt a clear acrylic plate. A camera **under** the plate looks up through it and finds the ball. Then the controller works out the tilt that brings the ball back to the centre. Inverse kinematics turns that tilt into three servo angles. The loop runs on a Raspberry Pi 5 at **56 Hz**.

The plate's motion is also streamed to a **MuJoCo digital twin** on a laptop. The twin is a full physics model of the same mechanism, built from the real dimensions and the SolidWorks parts. It can follow the real robot live, replay a recorded run, or balance a simulated ball with the same control code.

### Highlights

- **Vision:** ball detection under a transparent plate, about 6.8 ms per frame on the Pi
- **Estimation:** an alpha-beta estimator that predicts ahead to cover about 25 ms of camera latency and 75 ms of servo lag
- **Control:** PID, plus handling for stiction (static friction), tilt and slew limits, and recovery states
- **Inverse kinematics:** the exact closed-form solution for the 3-RRS mechanism, including the leg-plane constraint
- **Digital twin:** an MJCF model with closed kinematic loops, a hollow-ball model and measured friction. It runs in three modes: live shadow, replay and closed-loop simulation

---

## System architecture

```mermaid
flowchart LR
    CAM["Camera Module 3<br/>640×360 @ 56 fps"] --> DET["Ball detection<br/>HSV threshold + contour"]
    DET --> EST["Alpha-beta estimator<br/>latency compensation"]
    EST --> CTRL["PID + stiction handling<br/>tilt / slew limits"]
    CTRL --> IK["3-RRS inverse kinematics"]
    IK --> PWM["PCA9685<br/>servo pulses"]
    PWM --> PLATE["Plate tilts,<br/>ball rolls"]
    PLATE --> CAM
    CTRL -. "UDP (one-way)" .-> TWIN["MuJoCo digital twin<br/>(laptop)"]
```

| Real robot | Digital twin |
|:---:|:---:|
| <img src="media/robot.jpg" width="300" alt="The robot"> | <img src="media/twin.jpg" width="360" alt="MuJoCo twin"> |

---

## Hardware

| Component | Details |
|---|---|
| Mechanism | 3-RRS parallel platform, legs at 120° |
| Computer | Raspberry Pi 5 |
| Camera | Raspberry Pi Camera Module 3, under a clear acrylic plate, 640×360 at 56 fps |
| Servo driver | PCA9685 (I²C) |
| Servos | 3 × DS3218, 6.0 V bench supply |
| Ball | Black, hollow, 25 mm, 4 g |

**Geometry:** shaft radius 40 mm · arm 45 mm · link 74 mm · plate joint radius 71.39 mm · plate height 91 mm · arm angle at level 23.13°.

---

## How it works

### 1. Vision
The ball is the darkest object above the plate. Each frame is thresholded in HSV (V ≤ 60) and masked to the plate circle. The detector keeps the largest round contour of the right size. Pixel coordinates are then converted to millimetres (3.374 px/mm) and rotated into plate axes (camera mounted at 64°).

### 2. Estimation
The estimator works per axis. It is an alpha-beta filter that uses the commanded tilt as its model input:

$$\ddot x = -c\,\sin(\text{roll}), \qquad \ddot y = -c\,\sin(\text{pitch})$$

The filter predicts where the ball will be after the camera and servo delays. The controller acts on that prediction, not on a frame that is already old.

### 3. Control
- PID gains: $k_p = 0.08$, $k_d = 0.05$, $k_i = 0.04$. The integral is gated: it only runs within 30 mm of the target and below 25 mm/s, and it is limited to ±3°.
- **Stiction handling:** the ball sticks below about 2.5° of tilt, so small commands get a minimum of 2.5°. A ball that stays still is given a slowly growing push.
- Safety: the tilt is capped at 6° and changes by at most 80°/s.

### 4. Inverse kinematics
Each leg is a two-link arm in its own vertical plane. The steps from the commanded roll and pitch to servo angles:
1. Find the plate normal and the plate axes.
2. Place the three ball joints, keeping each one in its leg's plane.
3. Solve each leg in closed form:

$$\theta = \operatorname{atan2}(z,\Delta) - \arccos\!\left(\frac{K}{D}\right), \qquad K = \frac{\Delta^2 + z^2 + L_1^2 - L_2^2}{2L_1}, \quad D = \sqrt{\Delta^2 + z^2}$$

As a rule of thumb, one degree of plate tilt needs about **1.63°** on the servo in line with the tilt (≈ 18 µs of pulse width). The full derivation is in [docs/TECHNICAL_NOTES.md](docs/TECHNICAL_NOTES.md).

### 5. Digital twin (MuJoCo)
- **Model:** written in MJCF. URDF can only describe trees, and this mechanism is a closed loop.
- **Closed loops:** each leg is a branch (servo hinge → knee hinge). The plate is a free body. Three `connect` equality constraints act as the spherical joints. The DOF count is 6 + 6 − 9 = **3**, the same as Grübler's formula.
- **Ball and friction:** the ball is modelled as hollow (`shellinertia`), with `condim 6` for rolling resistance. Friction comes from measurements on the robot.
- **Visuals:** the SolidWorks parts are loaded as STL meshes for looks only.
- **Validation:** the twin's kinematics match the analytic solution within 0.003°. A hollow ball on a 3° slope accelerates at 0.98 of the theoretical value.
- **Live shadow:** the robot sends each frame over one-way UDP, and the twin reproduces the plate pose and the ball position. Sending does not change the controller's output; this was verified over 2000 steps.

<p align="center"><img src="media/twin_viewer.jpg" width="780" alt="MuJoCo viewer: the twin balancing the ball, with the terminal log"></p>

<p align="center"><i>The twin running in the MuJoCo viewer: the robot's control code balances the simulated ball, and the terminal logs the distance from the centre every second (about 2–3 mm), followed by two automatic 180 mm/s pushes.</i></p>
---
## Results (real robot)

Final configuration, from 12 interleaved runs:

| Metric | Result |
|---|---|
| Median time to first reach < 5 mm | **1.06 s** |
| Median mean error after 3 s | **2.97 mm** |
| Runs settled (< 5 mm, ≥ 1 s dwell) | 4 / 6 |
| Falls | **0** |
| Ball in view during the 90 s push test | 100 %, recovered from pushes of up to ≈ 47 mm |
| Vision time per frame | ≈ 6.8 ms |

These experiments were also tested and **rejected on the evidence**:
- A measured-velocity integral gate: the median error was 5.50 mm instead of 2.97 mm.
- A more robust inscribed-circle detector: it took 19–22 ms per frame, which is over the 18 ms frame budget, and it gave one false detection.

---

## Repository structure

```
robot/    Code that runs on the Raspberry Pi: vision, estimator, controller, kinematics, servo output
twin/     MuJoCo digital twin: model builder, closed-loop simulation, live shadow and replay
docs/     Technical notes: kinematics derivation, parameters, experiments
media/    Demo video, GIF and images
```

## Getting started

### Digital twin (any PC)
```bash
cd twin
pip install mujoco numpy
python3 run_twin.py                 # twin alone: the controller balances a simulated ball
                                    # arrow keys push the ball, P = automatic pushes, B = ball back
python3 shadow_twin.py --live       # follow the real robot (listens on UDP 5005)
```

### Robot (Raspberry Pi 5)
```bash
cd robot
bash run_best_view.sh --mode hold --seconds 60 --stiction-variant A --hard-tilt-cap
# add  --mirror <laptop-ip>  to stream the state to the twin
```
While a run is active, the live camera view is at `http://<pi-address>:8080`.

> ⚠️ Servo calibration (neutral pulse, limits, bias) is specific to this build and lives in `robot/config.yaml`. Check it before running on other hardware.

---

## Limitations and future work

- About 1° of residual plate slope, plus stiction below about 2.5°, slows some recoveries.
- The camera sees any dark object above the clear plate. A black stick near the ball can disturb detection.
- The estimator uses the solid-ball factor (5/7). The hollow ball's theoretical factor is 3/5.
- **Next steps:**
  - Detect the ball only in a region around its last position, so the robust detector fits the frame time.
  - Release the stiction push at measured breakaway.
  - Use a hollow-ball estimator model.
  - Add slope compensation.

---

## Acknowledgements

Software development was assisted by **Claude** (Anthropic), used as an AI coding assistant.

## License

Released under the [MIT License](LICENSE).

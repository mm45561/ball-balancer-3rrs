#!/usr/bin/env python3
"""Check Kp and Kd on a simulated ball, through the real geometry. No hardware access.

    python3 gain_check.py                    margins and step runs for config.yaml's gains
    python3 gain_check.py --kp 0.05 --kd 0.03

Commands pass through tilt_to_pulses, the saved limits and the chip's 4.88 us step, then a servo
model, back to a real plate tilt. Scenarios cover what isn't known: the real plate moving less than the
geometry says, solid or hollow ball, ball sticking and the plate not being level.
"""
import argparse
import cmath
import math
import random

import yaml

from balance import Balancer
from kinematics import arm_angles, tilt_to_pulses
from sim_ball import PLATE_LIMIT_MM

DT = 1 / 56
G = 9810
SOLID, HOLLOW = 5 / 7, 3 / 5
PWM_STEP_US = 4.8828
SERVO_RATE_DEG_S = 350
DELAY_S = 0.024
ARM_LAG_S = 0.05


def sim(config, control, start=(30.0, -20.0), seconds=15.0, plant=1.0, ball=SOLID, slope=(0.0, 0.0),
        stick_deg=0.0, roll_deg=0.0, noise=0.3, max_tilt=2.0, seed=1):
    """Return (fell, settle_s, end_mm, rms_late_mm, peak_tilt_deg, clamped_fraction)."""
    kinematics = config["kinematics"]
    geometry, arms = kinematics["geometry"], kinematics["arms"]
    servos = config["servos"]
    us = kinematics["us_per_servo_deg"]
    level = arm_angles(geometry, arms, 0, 0)
    units = {c: (a["x"], a["y"]) for c, a in arms.items()}
    balancer = Balancer(control, max_tilt)
    rng = random.Random(seed)
    x, y = start
    vx = vy = 0.0
    arm = {c: 0.0 for c in arms}         # servo degrees away from level, as the servo has reached
    history = []
    settle, last_out, peak = None, 0.0, 0.0
    clamped = ticks = 0
    late = []
    for tick in range(round(seconds / DT)):
        t = tick * DT
        history.append((t, x, y))
        while len(history) > 1 and history[1][0] <= t - DELAY_S:
            history.pop(0)
        seen = (history[0][1] + rng.gauss(0, noise), history[0][2] + rng.gauss(0, noise))
        roll, pitch = balancer.step(seen, DT)
        pulses = tilt_to_pulses(config, roll, pitch)
        ticks += 1
        for c, pulse in pulses.items():
            limited = min(max(pulse, servos[c]["min_us"]), servos[c]["max_us"])
            clamped += limited != pulse
            pulse = round(limited / PWM_STEP_US) * PWM_STEP_US
            target = (pulse - servos[c]["neutral_us"]) / us
            step = min(DT / (ARM_LAG_S + DT) * (target - arm[c]), SERVO_RATE_DEG_S * DT)
            arm[c] += max(step, -SERVO_RATE_DEG_S * DT)
        # Real tilt from the arm positions, with the geometry's ratio near level.
        real_roll = plant * TILT_PER_SERVO * 2 / 3 * sum(units[c][0] * arm[c] for c in arm)
        real_pitch = plant * TILT_PER_SERVO * 2 / 3 * sum(units[c][1] * arm[c] for c in arm)
        total_roll, total_pitch = real_roll + slope[0], real_pitch + slope[1]
        peak = max(peak, math.hypot(real_roll, real_pitch))
        ax = -ball * G * math.sin(math.radians(total_roll))
        ay = -ball * G * math.sin(math.radians(total_pitch))
        if stick_deg and math.hypot(vx, vy) < 1.0 and math.hypot(total_roll, total_pitch) < stick_deg:
            vx = vy = ax = ay = 0.0
        speed = math.hypot(vx, vy)
        if roll_deg and speed > 0:      # rolling friction, against the motion
            drag = ball * G * math.sin(math.radians(roll_deg))
            ax -= drag * vx / speed
            ay -= drag * vy / speed
            if drag * DT >= speed and math.hypot(total_roll, total_pitch) < roll_deg:
                vx = vy = ax = ay = 0.0
        elif roll_deg and math.hypot(total_roll, total_pitch) < roll_deg:
            ax = ay = 0.0
        vx += ax * DT
        vy += ay * DT
        x += vx * DT
        y += vy * DT
        r = math.hypot(x, y)
        if r > PLATE_LIMIT_MM:
            return True, None, r, None, peak, clamped / (3 * ticks)
        if r > 3:
            last_out = t
        if t > seconds - 5:
            late.append(r)
    settle = last_out if last_out < seconds - DT * 2 else None
    rms = math.sqrt(sum(v * v for v in late) / len(late))
    return False, settle, math.hypot(x, y), rms, peak, clamped / (3 * ticks)


def loop(s, control, plant, ball):
    k = ball * G * math.pi / 180 * plant
    tau = control["derivative_tau_s"]
    lag = 1 / (ARM_LAG_S * s + 1)
    delay = cmath.exp(-s * (DELAY_S + 1.5 * DT))
    return k * lag * delay * (control["kp"] + control["ki"] / s + control["kd"] * s / (tau * s + 1)) / (s * s)


def margins(control, plant, ball):
    """Return (crossover_rad_s, phase_margin_deg, gain_margin_factor) from a frequency sweep."""
    previous, crossover, pm, gm = None, None, None, None
    phase_offset = -360.0 if control["ki"] else 0.0  # an integrator starts the sweep at -270 degrees
    last_phase = None
    w = 0.05
    while w < 150:
        value = loop(1j * w, control, plant, ball)
        phase = math.degrees(cmath.phase(value))
        if last_phase is not None:
            while phase + phase_offset - last_phase > 180:
                phase_offset -= 360
            while phase + phase_offset - last_phase < -180:
                phase_offset += 360
        phase += phase_offset
        last_phase = phase
        magnitude = abs(value)
        if crossover is None and magnitude < 1:
            crossover, pm = w, 180 + phase
        if previous is not None and previous > -180 >= phase and w > 0.3 and gm is None:
            gm = 1 / magnitude
        previous = phase
        w *= 1.005
    return crossover, pm, gm


def report(config, control, label):
    print(f"\n=== {label}: Kp {control['kp']} Kd {control['kd']} Ki {control['ki']}")
    for name, plant, ball in (("geometry, solid", 1.0, SOLID), ("geometry, hollow", 1.0, HOLLOW),
                              ("plate moves 0.65x, solid", 0.65, SOLID), ("0.65x, hollow", 0.65, HOLLOW),
                              ("old 1:1 code on real plate", TILT_PER_SERVO, SOLID)):
        c, p, g = margins(control, plant, ball)
        wn = math.sqrt(ball * G * math.pi / 180 * plant * control["kp"])
        zeta = ball * G * math.pi / 180 * plant * control["kd"] / (2 * wn)
        print(f"  {name:30s} wn {wn:4.2f} rad/s zeta {zeta:4.2f} crossover {c:5.2f} rad/s "
              f"PM {p:5.1f} deg GM {g:5.1f}x")
    cases = [("start (30,-20), level", {}),
             ("0.65x plate", dict(plant=.65)),
             ("hollow ball", dict(ball=HOLLOW)),
             ("hollow, 0.65x", dict(ball=HOLLOW, plant=.65)),
             ("sticks below 0.3 deg", dict(stick_deg=.3)),
             ("1 deg slope left", dict(slope=(-1.0, 0.0))),
             ("1 deg slope, sticks 0.3", dict(slope=(-1.0, 0.0), stick_deg=.3)),
             ("3.6 deg slope (no shim)", dict(slope=(-3.46, 0.99))),
             ("0.3 deg slope (after shim)", dict(slope=(-.29, .08))),
             ("from (0,-24)", dict(start=(0.0, -24.0))),
             ("15 mm off, level", dict(start=(15.0, 0.0))),
             ("15 mm, friction 0.2 deg", dict(start=(15.0, 0.0), roll_deg=.2)),
             ("15 mm, friction 0.5 deg", dict(start=(15.0, 0.0), roll_deg=.5)),
             ("15 mm, friction 1 deg", dict(start=(15.0, 0.0), roll_deg=1.0)),
             ("15 mm, friction 0.5, 0.65x", dict(start=(15.0, 0.0), roll_deg=.5, plant=.65)),
             ("15 mm, friction 0.5, 0.5deg slope", dict(start=(15.0, 0.0), roll_deg=.5, slope=(-.5, 0.0))),
             ("max tilt 1, from (30,-20)", dict(max_tilt=1.0))]
    print(f"  {'case':30s} {'result':8s} {'settle':>7s} {'late rms':>9s} {'peak tilt':>9s} {'clamped':>8s}")
    for name, kwargs in cases:
        fell, settle, end, rms, peak, clamp = sim(config, control, **kwargs)
        if fell:
            print(f"  {name:30s} FELL OFF {'':7s} {'':9s} {peak:7.2f}d {clamp:7.1%}")
        else:
            s = f"{settle:5.1f}s" if settle is not None else "never"
            print(f"  {name:30s} {'ok':8s} {s:>7s} {rms:7.1f}mm {peak:7.2f}d {clamp:7.1%}")


def main():
    global TILT_PER_SERVO
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--config", default="config.yaml")
    parser.add_argument("--kp", type=float)
    parser.add_argument("--kd", type=float)
    parser.add_argument("--ki", type=float)
    args = parser.parse_args()
    with open(args.config) as f:
        config = yaml.safe_load(f)
    kinematics = config["kinematics"]
    level = arm_angles(kinematics["geometry"], kinematics["arms"], 0, 0)
    tilted = arm_angles(kinematics["geometry"], kinematics["arms"], 0, -1)
    TILT_PER_SERVO = 1 / (tilted[4] - level[4])
    print(f"Plate degrees per servo degree near level: {TILT_PER_SERVO:.3f}")
    control = dict(config["control"])
    for key in ("kp", "kd", "ki"):
        if getattr(args, key) is not None:
            control[key] = getattr(args, key)
    report(config, control, "Config" if args.kp is None else "Trial")
    return 0


TILT_PER_SERVO = 0.61

if __name__ == "__main__":
    raise SystemExit(main())

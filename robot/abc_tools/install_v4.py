"""Second-stage installer (v4) for the TEST COPY only. Needs a file already patched by install_abc.py.
Adds three opt-in options (defaults = unchanged behaviour):
    --est-stuck-fix   while the camera sees the ball not moving (< 1 mm for 0.3 s) the estimator stops assuming the
                      commanded tilt accelerates it, and fades the speed only the model believed in
    --slope-trim      a slow trim that learns the table slope (zone 45 mm, < 60 mm/s, 0.015 deg/(mm s), limit 4 deg),
                      kept when the ball is lost, added after the stiction floor and before the soft limit, and kept
                      out of the estimator's command history
    --hard-tilt-cap   after the slew limiter, scale the (roll, pitch) vector so its magnitude never exceeds the cap
    python3 abc_tools/install_v4.py --check | --apply | --rollback [--force]
Works on files patched by install_abc.py with or without the ABC_FEATURES line.
Refuses to run inside ~/ballbalancer (the original project).
"""
import argparse, datetime, hashlib, importlib.util, json, math, os, py_compile, random, shutil, sys, tempfile

TARGET = "ball_balance_final.py"
BACKUP_DIR = "v4_backups"

HUNKS = [
    ("estimator_init",
     "        self.commands = deque()      # (time_sent, roll, pitch)\n        self.t = None                # time the state refers to\n",
     "        self.commands = deque()      # (time_sent, roll, pitch)\n        self.t = None                # time the state refers to\n"
     "        self.recent = deque()        # (t, x, y) recent readings, for the stuck test\n        self.stuck = False\n"),
    ("estimator_accel",
     "    def _accel(self, t):\n        roll, pitch = self._tilt_at(t)",
     "    def _accel(self, t):\n        if EST_STUCK_FIX and self.stuck:\n            return 0.0, 0.0\n        roll, pitch = self._tilt_at(t)"),
    ("estimator_update",
     "        if z is None:\n            if self.ready() and self.t is not None:",
     "        if EST_STUCK_FIX:\n            if z is None:\n                self.recent.clear(); self.stuck = False\n            else:\n"
     "                self.recent.append((t_meas, z[0], z[1]))\n"
     "                while self.recent and self.recent[0][0] < t_meas - STUCK_WINDOW_S:\n                    self.recent.popleft()\n"
     "                xs = [r[1] for r in self.recent]; ys = [r[2] for r in self.recent]\n"
     "                self.stuck = (len(self.recent) >= 8 and self.recent[-1][0] - self.recent[0][0] >= 0.8 * STUCK_WINDOW_S\n"
     "                              and max(xs) - min(xs) < STUCK_RANGE_MM and max(ys) - min(ys) < STUCK_RANGE_MM)\n"
     "                _V4[\"frames\"] += 1\n                _V4[\"stuck\"] += self.stuck\n"
     "        if z is None:\n            if self.ready() and self.t is not None:"),
    ("estimator_correct",
     "        rx = self.ex.correct(z[0], dt)\n        ry = self.ey.correct(z[1], dt)\n        return math.hypot(rx, ry)",
     "        rx = self.ex.correct(z[0], dt)\n        ry = self.ey.correct(z[1], dt)\n"
     "        if EST_STUCK_FIX and self.stuck:\n            self.ex.v *= 0.5\n            self.ey.v *= 0.5\n"
     "        return math.hypot(rx, ry)"),
    ("estimator_restart",
     "    def restart(self):\n        self.ex, self.ey = AxisEstimator(), AxisEstimator()\n        self.t = None",
     "    def restart(self):\n        self.ex, self.ey = AxisEstimator(), AxisEstimator()\n        self.t = None\n"
     "        self.recent.clear(); self.stuck = False"),
    ("controller_init",
     "        self.ix = self.iy = 0.0\n        self.roll = self.pitch = 0.0\n",
     "        self.ix = self.iy = 0.0\n        self.roll = self.pitch = 0.0\n        self.trim_x = self.trim_y = 0.0\n"
     "        _V4[\"ctl\"] = self\n"),
    ("controller_trim",
     "        # Soft limit to the tilt cap, keeping the direction.\n        if mag > 1e-9:",
     "        if SLOPE_TRIM:\n            if getattr(self, 'trim_learn', True) and dist < TRIM_ZONE_MM and speed < TRIM_SLOW_MM_S:\n"
     "                self.trim_x += TRIM_RATE * ex * dt\n                self.trim_y += TRIM_RATE * ey * dt\n"
     "                tm = math.hypot(self.trim_x, self.trim_y)\n"
     "                if tm > TRIM_LIMIT_DEG:\n"
     "                    self.trim_x *= TRIM_LIMIT_DEG / tm\n                    self.trim_y *= TRIM_LIMIT_DEG / tm\n"
     "            roll += self.trim_x\n            pitch += self.trim_y\n            mag = math.hypot(roll, pitch)\n"
     "        # Soft limit to the tilt cap, keeping the direction.\n        if mag > 1e-9:"),
    ("balancer_state",
     '            self.state = "recover" if lost_for > 0 else "track"\n',
     '            self.state = "recover" if lost_for > 0 else "track"\n            self.ctl.trim_learn = z is not None   # learn only from a fresh reading, freeze at the first miss\n'),
    ("hard_cap",
     "            roll, pitch = self.ctl.step_towards(roll_t, pitch_t, dt)\n",
     "            roll, pitch = self.ctl.step_towards(roll_t, pitch_t, dt)\n"
     "            if HARD_TILT_CAP:\n"
     "                m_ = math.hypot(roll, pitch)\n"
     "                if m_ > self.ctl.max_tilt:\n"
     "                    roll, pitch = roll * self.ctl.max_tilt / m_, pitch * self.ctl.max_tilt / m_\n"
     "                    self.ctl.roll, self.ctl.pitch = roll, pitch\n"),
    ("balancer_record",
     "        self.est.record_command(t, roll, pitch)\n        return roll, pitch\n",
     "        if SLOPE_TRIM:\n            self.est.record_command(t, roll - self.ctl.trim_x, pitch - self.ctl.trim_y)\n"
     "        else:\n            self.est.record_command(t, roll, pitch)\n        return roll, pitch\n"),
    ("args",
     '    parser.add_argument("--stiction-variant", choices=("A", "B", "C"), default="A")',
     '    parser.add_argument("--stiction-variant", choices=("A", "B", "C"), default="A")\n'
     '    parser.add_argument("--est-stuck-fix", action="store_true")\n'
     '    parser.add_argument("--slope-trim", action="store_true")\n'
     '    parser.add_argument("--hard-tilt-cap", action="store_true")'),
    ("setup",
     "    _abc_setup(args)",
     "    globals().update(EST_STUCK_FIX=args.est_stuck_fix, SLOPE_TRIM=args.slope_trim, HARD_TILT_CAP=args.hard_tilt_cap)\n"
     "    _v4_setup(args)\n    _abc_setup(args)"),
    ("consts", None,
     "EST_STUCK_FIX = False\nSTUCK_WINDOW_S = 0.30\nSTUCK_RANGE_MM = 1.0\nSLOPE_TRIM = False\nTRIM_RATE = 0.015\n"
     "TRIM_ZONE_MM = 45.0\nTRIM_SLOW_MM_S = 60.0\nTRIM_LIMIT_DEG = 4.0\nHARD_TILT_CAP = False\n"
     "_V4 = dict(frames=0, stuck=0, ctl=None)\n"),
]

RUNTIME = '''

def _v4_setup(args):
    import atexit
    print(f"v4 options: est_stuck_fix={EST_STUCK_FIX} slope_trim={SLOPE_TRIM} hard_tilt_cap={HARD_TILT_CAP}", flush=True)
    def report():
        c = _V4["ctl"]
        parts = []
        if EST_STUCK_FIX:
            parts.append(f"ball seen not moving {100 * _V4['stuck'] / max(1, _V4['frames']):.1f}% of frames")
        if SLOPE_TRIM and c is not None:
            parts.append(f"learned slope trim roll {c.trim_x:+.2f} pitch {c.trim_y:+.2f} deg")
        if parts:
            print("v4: " + ", ".join(parts), flush=True)
    atexit.register(report)
'''


def sha(b):
    return hashlib.sha256(b).hexdigest()


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def build(src):
    import re
    out = src
    for name, old, new in HUNKS:
        if name == "consts":
            m = re.search(r'^STICTION_VARIANT = "A".*$', out, re.M)
            if not m:
                raise ValueError(name)
            out = out.replace(m.group(0), m.group(0) + "\n" + new.rstrip("\n"), 1)
            continue
        n = out.count(old)
        if name == "setup":
            n = out.count(old + "\n")
        if n != 1:
            raise ValueError(name)
        out = out.replace(old, new, 1)
    marker = '\nif __name__ == "__main__":'
    if out.count(marker) != 1:
        raise ValueError("main_guard")
    return out.replace(marker, RUNTIME + marker, 1)


def tests(orig_path, new_path):
    O, N = load(orig_path, "v4_orig"), load(new_path, "v4_new")
    for M in (O, N):
        M.STICTION_MIN_DEG = 2.5
        M.STICTION_VARIANT = "A"
    g = dict(kp=0.08, kd=0.05, ki=0.04)
    dt = 1 / 56
    # 1) defaults identical to the current file
    rng = random.Random(5)
    a, b = O.Balancer(g, 6.0, 80.0), N.Balancer(g, 6.0, 80.0)
    x = y = t = 0.0
    for k in range(6000):
        x = max(-45, min(45, x + rng.gauss(0, 1.5))); y = max(-45, min(45, y + rng.gauss(0, 1.5)))
        z = None if ((k // 300) % 7 == 3 and k % 300 < 60) or rng.random() < 0.03 else (x, y)
        ra, rb = a.step(t, z, dt), b.step(t, z, dt)
        t += dt
        assert ra == rb, f"default behaviour differs at step {k}"
    # 2) phantom velocity removed for a held ball, untouched for a rolling ball
    def held(fix):
        N.EST_STUCK_FIX = fix
        e = N.Estimator(); r = random.Random(1); tt = 0.0
        for _ in range(112):
            e.record_command(tt, 0.0, 2.36); e.update(tt, (r.gauss(0, 0.15), 12 + r.gauss(0, 0.15))); tt += dt
        return e.predict(tt, N.SERVO_LAG_S)[3]
    assert held(False) < -20 and abs(held(True)) < 3, "stuck-fix test"
    def rolling(fix):
        N.EST_STUCK_FIX = fix
        e = N.Estimator(); tt = 0.0; yy = 20.0; v = 0.0; acc = -N.G_ROLL * N.PLATE_GAIN * math.sin(math.radians(2.0))
        for _ in range(56):
            e.record_command(tt, 0.0, 2.0); e.update(tt, (0.0, yy)); tt += dt
            if tt > N.SERVO_LAG_S:
                v += acc * dt; yy += v * dt
        return e.predict(tt, N.SERVO_LAG_S)
    assert rolling(False) == rolling(True), "stuck-fix changes a rolling ball"
    N.EST_STUCK_FIX = False
    # 3) trim learns a constant offset in the right direction and survives a ball loss
    N.SLOPE_TRIM = True
    N.EST_STUCK_FIX = True       # a held ball: without the fix the phantom speed (> 60 mm/s) pauses the learning
    bal = N.Balancer(g, 6.0, 80.0); tt = 0.0
    for _ in range(300):
        bal.step(tt, (0.0, 10.0), dt); tt += dt
    ty = bal.ctl.trim_y
    for _ in range(60):
        bal.step(tt, None, dt); tt += dt
    assert ty > 0.3 and bal.ctl.trim_y == ty, f"trim test ({ty:.3f})"
    # issue 4: the first missing frame must already freeze the trim
    bal = N.Balancer(g, 6.0, 80.0); tt = 0.0
    for _ in range(200):
        bal.step(tt, (0.0, 10.0), dt); tt += dt
    before = (bal.ctl.trim_x, bal.ctl.trim_y)
    bal.step(tt, None, dt)
    assert (bal.ctl.trim_x, bal.ctl.trim_y) == before, "trim learned on a missing frame"
    # issue 3: the trim VECTOR stays within TRIM_LIMIT_DEG (diagonal offset, long time, fast learning)
    old_rate = N.TRIM_RATE; N.TRIM_RATE = 0.5
    bal = N.Balancer(g, 6.0, 80.0); tt = 0.0
    for _ in range(600):
        bal.step(tt, (20.0, 20.0), dt); tt += dt
        assert math.hypot(bal.ctl.trim_x, bal.ctl.trim_y) <= N.TRIM_LIMIT_DEG + 1e-9, "trim vector above limit"
    N.TRIM_RATE = old_rate
    N.SLOPE_TRIM = False
    N.EST_STUCK_FIX = False
    # issue 2: with --hard-tilt-cap the command after slew never exceeds the cap
    N.HARD_TILT_CAP = True
    bal = N.Balancer(g, 6.0, 80.0)
    bal.ctl.roll = bal.ctl.pitch = 6 / math.sqrt(2)
    tt = 0.0
    for _ in range(40):
        bal.step(tt, (0.0, 0.0), dt); tt += dt            # make the estimator ready
    bal.ctl.roll = bal.ctl.pitch = 6 / math.sqrt(2)
    o_target = bal.ctl.target
    bal.ctl.target = lambda *a: (6.0, 0.0)
    for _ in range(30):
        r, q = bal.step(tt, (0.0, 0.0), dt); tt += dt
        assert math.hypot(r, q) <= 6.0 + 1e-9, f"tilt {math.hypot(r, q):.3f} above cap"
    bal.ctl.target = o_target
    N.HARD_TILT_CAP = False


def main():
    p = argparse.ArgumentParser()
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true"); g.add_argument("--apply", action="store_true")
    g.add_argument("--rollback", action="store_true")
    p.add_argument("--force", action="store_true")
    a = p.parse_args()
    here = os.getcwd()
    if os.path.realpath(here) == os.path.realpath(os.path.expanduser("~/ballbalancer")):
        sys.exit("STOP: this is the original project. Run it inside ~/ballbalancer_v3_test.")
    target = os.path.join(here, TARGET)
    if a.rollback:
        idx = os.path.join(here, BACKUP_DIR, "index.json")
        if not os.path.exists(idx):
            sys.exit("No v4 backup. Nothing restored.")
        last = json.load(open(idx))[-1]
        cur = open(target, "rb").read()
        if sha(cur) == last["sha256"]:
            print("Already at the backup."); return
        if sha(cur) != last["patched_sha256"] and not a.force:
            sys.exit("STOP: file changed after v4 install. Use --rollback --force (current file is saved first).")
        keep = os.path.join(here, BACKUP_DIR, "before_rollback_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".py")
        shutil.copy2(target, keep)
        data = open(os.path.join(here, BACKUP_DIR, last["backup"]), "rb").read()
        if sha(data) != last["sha256"]:
            sys.exit("STOP: backup hash mismatch. Nothing restored.")
        tmp = target + ".tmp"; open(tmp, "wb").write(data); os.replace(tmp, target)
        print("Restored", last["backup"], "| current file saved as", keep); return
    data = open(target, "rb").read(); src = data.decode()
    print("Python", sys.version.split()[0], "| folder", here, "| SHA-256", sha(data))
    if "STICTION_VARIANT" not in src:
        sys.exit("STOP: install_abc.py has not been applied here. Nothing changed.")
    if "EST_STUCK_FIX" in src:
        print("RESULT: v4 already installed."); return
    try:
        new = build(src)
    except ValueError as e:
        print(f"RESULT: NOT compatible, block '{e}' differs. Nothing changed."); sys.exit(2)
    print("RESULT: compatible. Will add --est-stuck-fix, --slope-trim and --hard-tilt-cap.")
    if a.check:
        return
    fd, tmp = tempfile.mkstemp(prefix="bbf_v4_", suffix=".py", dir=here); os.close(fd)
    try:
        open(tmp, "w").write(new)
        py_compile.compile(tmp, doraise=True)
        tests(target, tmp)
        os.makedirs(os.path.join(here, BACKUP_DIR), exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        bname = f"ball_balance_final_{stamp}.py"
        shutil.copy2(target, os.path.join(here, BACKUP_DIR, bname))
        idx = os.path.join(here, BACKUP_DIR, "index.json")
        entries = json.load(open(idx)) if os.path.exists(idx) else []
        entries.append(dict(backup=bname, sha256=sha(data), patched_sha256=sha(new.encode()), time=stamp))
        json.dump(entries, open(idx, "w"), indent=1)
        os.replace(tmp, target)
        print("Patched. v4 tests passed. Backup:", os.path.join(BACKUP_DIR, bname))
    except Exception as exc:
        print(f"STOP: {type(exc).__name__}: {exc}. {TARGET} was NOT changed."); sys.exit(1)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


if __name__ == "__main__":
    main()

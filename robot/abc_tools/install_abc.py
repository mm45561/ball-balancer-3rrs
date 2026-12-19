"""Safer installer for the A/B/C stiction variants and two opt-in fixes, for the robot's ball_balance_final.py.

    python3 install_abc.py --check      read only: reports what matches, writes nothing
    python3 install_abc.py --apply      tests a patched copy first, then replaces the file (backup kept)
    python3 install_abc.py --rollback   restores the newest backup and verifies its SHA-256

Run it inside ~/ballbalancer. It never opens the camera or the I2C bus: the tests import the controller module,
whose hardware imports happen only inside run_hardware().
Added options (all default to the original behaviour):
    --stiction-variant A|B|C   A original, B floor only below 40 mm/s, C = B and never over a braking command
    --unstick-reset            clear the unstick push and its history when tracking is lost and the plate levels
    --vector-slew              limit the change of the 2D tilt vector instead of each axis separately
    --input-guard              an invalid sensor dt drops that reading and the command keeps moving with the
                               loop's monotonic clock; non-finite readings are dropped
Options whose code block does not match are NOT added, so asking for them stops the program.
--rollback refuses if the file changed after installation (use --force; the current file is saved first).
With --log, a run also writes <log>_config.txt (arguments, constants, config.yaml copy and hash) and
<log>_diag.csv (each command stage: raw PID, after floor, after tanh, after unstick, after slew).
"""
import argparse, datetime, hashlib, importlib.util, json, math, os, py_compile, random, re, shutil, sys, tempfile

TARGET = "ball_balance_final.py"
BACKUP_DIR = "abc_backups"

H_STICTION_OLD = """        if dist > STICTION_ZONE_MM and speed < STICTION_SLOW_MM_S and mag < STICTION_MIN_DEG:
            roll, pitch = STICTION_MIN_DEG * ex / dist, STICTION_MIN_DEG * ey / dist
            mag = STICTION_MIN_DEG
"""
H_STICTION_NEW = """        slow_limit = STICTION_SLOW_MM_S if STICTION_VARIANT == "A" else STICTION_SLOW_B_MM_S
        braking = (ex * roll + ey * pitch) < 0.0
        floor_ok = dist > STICTION_ZONE_MM and speed < slow_limit and mag < STICTION_MIN_DEG
        blocked = floor_ok and STICTION_VARIANT == "C" and braking
        if blocked:
            floor_ok = False
        self.flags = dict(raw=(roll, pitch), braking=braking, floor=floor_ok, blocked=blocked)
        if floor_ok:
            roll, pitch = STICTION_MIN_DEG * ex / dist, STICTION_MIN_DEG * ey / dist
            mag = STICTION_MIN_DEG
"""
H_LEVEL_OLD = """            self.state = "level"
            roll, pitch = self.ctl.step_towards(0.0, 0.0, dt)
"""
H_LEVEL_NEW = """            self.state = "level"
            if UNSTICK_RESET and hasattr(self, "push"):
                self.push = 0.0
                self.hist.clear()
            roll, pitch = self.ctl.step_towards(0.0, 0.0, dt)
"""
H_SLEW_OLD = """    def step_towards(self, roll_t, pitch_t, dt):
        s = self.slew * dt
"""
H_SLEW_NEW = """    def step_towards(self, roll_t, pitch_t, dt):
        s = self.slew * dt
        if VECTOR_SLEW:
            dr, dp = roll_t - self.roll, pitch_t - self.pitch
            step = math.hypot(dr, dp)
            if step <= s:
                self.roll, self.pitch = roll_t, pitch_t
            else:
                self.roll += dr * s / step
                self.pitch += dp * s / step
            return self.roll, self.pitch
"""
H_GUARD_OLD = """    def step(self, t, z, dt):
"""
H_GUARD_NEW = """    def step(self, t, z, dt):
        if INPUT_GUARD:
            dt, z = _abc_guard_inputs(self, t, z, dt)
"""
CONSTS = """
STICTION_SLOW_B_MM_S = 40.0       # variants B and C
STICTION_VARIANT = "A"            # A original, B speed-limited floor, C speed-limited and braking-aware
UNSTICK_RESET = False
VECTOR_SLEW = False
INPUT_GUARD = False
DIAG = None
ABC_FEATURES = ()                 # filled in by install_abc.py with the fixes actually installed"""

SETUP = """
{i}globals().update(STICTION_VARIANT=args.stiction_variant, UNSTICK_RESET=args.unstick_reset,
{i}                 VECTOR_SLEW=args.vector_slew, INPUT_GUARD=args.input_guard)
{i}_abc_setup(args)"""

RUNTIME = '''

# ---------------------------------------------------------------- added by install_abc.py
_ABC_NOMINAL_DT_S = 1 / 56
_ABC_MAX_FALLBACK_DT_S = 0.1


def _abc_guard_inputs(bal, t, z, dt):
    """Valid inputs pass unchanged. An unusable sensor dt drops that frame's reading and moves the command with
    the loop's monotonic clock t (capped), so leveling continues. A non-finite reading is dropped."""
    last = getattr(bal, "_abc_guard_t", None)
    t_ok = isinstance(t, (int, float)) and math.isfinite(t)
    if t_ok:
        bal._abc_guard_t = t
    if z is not None and not (math.isfinite(z[0]) and math.isfinite(z[1])):
        z = None
    if isinstance(dt, (int, float)) and math.isfinite(dt) and dt > 0.0:
        return dt, z
    wall = t - last if (t_ok and last is not None) else float("nan")
    return (min(wall, _ABC_MAX_FALLBACK_DT_S) if (math.isfinite(wall) and wall > 0.0) else _ABC_NOMINAL_DT_S), None


def _abc_setup(args):
    wanted = [n for n, on in (("unstick_reset", args.unstick_reset), ("vector_slew", args.vector_slew),
                              ("input_guard", args.input_guard)) if on]
    missing = [n for n in wanted if n not in ABC_FEATURES]
    if missing:
        raise SystemExit(f"Refusing to run: requested {missing} but this file only has {list(ABC_FEATURES)}")
    import atexit, hashlib as _h, json as _j
    eff = dict(vars(args))
    eff.update({k: globals()[k] for k in ("STICTION_SLOW_MM_S", "STICTION_SLOW_B_MM_S", "STICTION_ZONE_MM",
                                           "STICTION_MIN_DEG", "UNSTICK_RESET", "VECTOR_SLEW", "INPUT_GUARD")
                if k in globals()})
    eff.update({k: globals()[k] for k in globals() if k.startswith(("UNSTICK_", "KI_", "INTEGRAL_", "RECOVER_",
                                                                     "SERVO_LAG", "CAMERA_LAT", "G_ROLL", "PLATE_GAIN"))})
    cfg_path = getattr(args, "config", "config.yaml")
    try:
        raw = open(cfg_path, "rb").read()
        eff["config_file"] = cfg_path
        eff["config_sha256"] = _h.sha256(raw).hexdigest()
        eff["config_text"] = raw.decode("utf-8", "replace")
    except OSError as exc:
        eff["config_file_error"] = str(exc)
    eff["note"] = "tilt cap in run_hardware = min(--max-tilt or control.max_tilt_deg, control.max_tilt_deg)"
    print("Effective settings:", _j.dumps({k: v for k, v in eff.items() if k != "config_text"}, default=str), flush=True)
    log = getattr(args, "log", None)
    if not log:
        return
    open(log.replace(".csv", "_config.txt"), "w").write(_j.dumps(eff, indent=1, default=str) + "\\n")
    rows = []
    globals()["DIAG"] = rows
    cur = {}
    o_target, o_step = Controller.target, Controller.step_towards
    o_unstick = getattr(Balancer, "unstick", None)

    def target(self, x, y, vx, vy, dt):
        out = o_target(self, x, y, vx, vy, dt)
        f = getattr(self, "flags", {})
        cur.clear()
        cur.update(x=x, y=y, vx=vx, vy=vy, raw=f.get("raw", out), floor=int(f.get("floor", False)),
                   braking=int(f.get("braking", False)), blocked=int(f.get("blocked", False)), tanh=out, unstick=out)
        return out

    def unstick(self, *a):
        out = o_unstick(self, *a)
        cur["unstick"] = out
        cur["push"] = getattr(self, "push", 0.0)
        return out

    def step_towards(self, rt, pt, dt):
        out = o_step(self, rt, pt, dt)
        if cur:
            rows.append((round(time.monotonic(), 4), round(cur["x"], 2), round(cur["y"], 2), round(cur["vx"], 1),
                         round(cur["vy"], 1), *(round(v, 3) for v in cur["raw"]), *(round(v, 3) for v in cur["tanh"]),
                         *(round(v, 3) for v in cur["unstick"]), round(cur.get("push", 0.0), 3),
                         *(round(v, 3) for v in out), cur["braking"], cur["floor"], cur["blocked"]))
            cur.clear()
        return out

    Controller.target, Controller.step_towards = target, step_towards
    if o_unstick is not None:
        Balancer.unstick = unstick

    def report():
        n = max(1, len(rows))
        fl = sum(r[-2] for r in rows)
        ov = sum(r[-2] and r[-3] for r in rows)
        bl = sum(r[-1] for r in rows)
        print(f"Variant {STICTION_VARIANT}: control steps {len(rows)}, floor {100*fl/n:.1f}%, "
              f"braking replaced {100*ov/n:.1f}%, floor blocked {100*bl/n:.1f}%", flush=True)
        with open(log.replace(".csv", "_diag.csv"), "w") as f:
            f.write("mono_s,pred_x,pred_y,pred_vx,pred_vy,pid_roll,pid_pitch,tanh_roll,tanh_pitch,unstick_roll,"
                    "unstick_pitch,push,slew_roll,slew_pitch,braking,floor,blocked\\n")
            for r in rows:
                f.write(",".join(str(v) for v in r) + "\\n")
    atexit.register(report)
'''


def sha(data):
    return hashlib.sha256(data).hexdigest()


def load_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def inspect(src):
    """Return dict of feature -> bool (does the expected text occur exactly once)."""
    found = dict(stiction=src.count(H_STICTION_OLD) == 1, level=src.count(H_LEVEL_OLD) == 1,
                 slew=src.count(H_SLEW_OLD) == 1, guard=src.count(H_GUARD_OLD) == 1)
    found["slow_const"] = re.search(r"^STICTION_SLOW_MM_S = ([0-9.]+).*$", src, re.M) is not None
    found["arg_line"] = re.search(r'^(\s*)parser\.add_argument\("--stiction-deg".*$', src, re.M) is not None
    found["set_line"] = re.search(r"^(\s*)globals\(\)\['STICTION_MIN_DEG'\] = args\.stiction_deg\s*$", src, re.M) is not None
    found["import_time"] = re.search(r"^import time", src, re.M) is not None
    found["import_math"] = re.search(r"^import math", src, re.M) is not None
    found["already"] = "STICTION_VARIANT" in src
    return found


def build(src, found):
    m = re.search(r"^STICTION_SLOW_MM_S = ([0-9.]+).*$", src, re.M)
    out = src.replace(m.group(0), m.group(0) + CONSTS, 1)
    out = out.replace(H_STICTION_OLD, H_STICTION_NEW)
    added = ["--stiction-variant"]
    if found["level"]:
        out = out.replace(H_LEVEL_OLD, H_LEVEL_NEW)
    if found["slew"]:
        out = out.replace(H_SLEW_OLD, H_SLEW_NEW)
    if found["guard"]:
        out = out.replace(H_GUARD_OLD, H_GUARD_NEW)
    arg = re.search(r'^(\s*)parser\.add_argument\("--stiction-deg".*$', out, re.M)
    i = arg.group(1)
    extra = [f'{i}parser.add_argument("--stiction-variant", choices=("A", "B", "C"), default="A")']
    features = []
    for key, flag in (("level", "--unstick-reset"), ("slew", "--vector-slew"), ("guard", "--input-guard")):
        if found[key]:
            extra.append(f'{i}parser.add_argument("{flag}", action="store_true")')
            added.append(flag)
            features.append(flag[2:].replace("-", "_"))
        else:
            # not installed: no option, and the setup default is False, so argparse rejects the flag
            extra.append(f'{i}parser.set_defaults({flag[2:].replace("-", "_")}=False)')
    out = out.replace("ABC_FEATURES = ()", f"ABC_FEATURES = {tuple(features)!r}", 1)
    out = out.replace(arg.group(0), arg.group(0) + "\n" + "\n".join(extra), 1)
    st = re.search(r"^(\s*)globals\(\)\['STICTION_MIN_DEG'\] = args\.stiction_deg\s*$", out, re.M)
    out = out.replace(st.group(0), st.group(0) + SETUP.format(i=st.group(1)), 1)
    marker = '\nif __name__ == "__main__":'
    if out.count(marker) != 1:
        raise RuntimeError("main guard not found")
    out = out.replace(marker, RUNTIME + marker, 1)
    return out, added


def behaviour_tests(orig_path, new_path, found):
    """Raise AssertionError on any failure. No hardware."""
    O = load_module(orig_path, "abc_orig")
    N = load_module(new_path, "abc_new")
    for M in (O, N):
        M.STICTION_MIN_DEG = 2.5
    g = dict(kp=0.08, kd=0.05, ki=0.04)
    dt = 1 / 56
    # 1) defaults: identical to the original on a long random sequence with short and long losses
    rng = random.Random(7)
    a, b = O.Balancer(g, 6.0, 80.0), N.Balancer(g, 6.0, 80.0)
    x = y = t = 0.0
    for k in range(6000):
        x = max(-45, min(45, x + rng.gauss(0, 1.5)))
        y = max(-45, min(45, y + rng.gauss(0, 1.5)))
        z = None if ((k // 300) % 7 == 3 and k % 300 < 60) or rng.random() < 0.03 else (x, y)
        ra, rb = a.step(t, z, dt), b.step(t, z, dt)
        t += dt
        assert ra == rb, f"default behaviour differs at step {k}: {ra} vs {rb}"

    def ctl(v):
        N.STICTION_VARIANT = v
        return N.Controller(0.08, 0.05, 0.0, 6.0, 80.0)
    # 2) signs
    assert ctl("A").target(10, 0, 0, 0, dt)[0] > 2.0 and ctl("C").target(10, 0, 0, 0, dt)[0] > 2.0
    assert ctl("A").target(10, 0, -30, 0, dt)[0] > 2.0 and ctl("B").target(10, 0, -30, 0, dt)[0] > 2.0
    assert abs(ctl("C").target(10, 0, -30, 0, dt)[0] + 6 * math.tanh(0.7 / 6)) < 1e-6
    assert ctl("A").target(0, 0, 0, 0, dt) == (0.0, 0.0)
    N.STICTION_VARIANT = "A"
    # 3) unstick reset
    if found["level"] and hasattr(N.Balancer(g, 6.0, 80.0), "push"):
        for reset in (False, True):
            N.UNSTICK_RESET = reset
            bal = N.Balancer(g, 6.0, 80.0)
            t = 0.0
            for _ in range(90):
                bal.step(t, (10.0, 0.0), dt); t += dt
            for _ in range(40):
                bal.step(t, None, dt); t += dt
            assert (bal.push == 0.0) == reset, "unstick reset test failed"
        N.UNSTICK_RESET = False
    # 4) vector slew
    if found["slew"]:
        N.VECTOR_SLEW = True
        c = N.Controller(0.08, 0.05, 0.0, 6.0, 80.0)
        c.roll = c.pitch = 6 / math.sqrt(2)
        assert max(math.hypot(*c.step_towards(6.0, 0.0, dt)) for _ in range(20)) <= 6.0 + 1e-9
        N.VECTOR_SLEW = False
    # 5) input guard
    if found["guard"]:
        N.INPUT_GUARD = True
        bal = N.Balancer(g, 6.0, 80.0)
        t = 0.0
        for _ in range(30):
            bal.step(t, (10.0, 0.0), dt); t += dt
        before = (bal.ctl.roll, bal.ctl.pitch)
        r, q = bal.step(t, (10.0, 0.0), -0.1)
        assert math.hypot(r - before[0], q - before[1]) <= 80 * dt * math.sqrt(2) + 1e-9, "guard jump"
        for _ in range(112):
            t += dt
            r, q = bal.step(t, None, 0.0)
        assert bal.state == "level" and math.hypot(r, q) < 1e-9, "guard does not level with bad timestamps"
        N.INPUT_GUARD = False
    # 6) every declared feature must really be wired in
    for name, text in (("unstick_reset", "UNSTICK_RESET and"), ("vector_slew", "if VECTOR_SLEW:"),
                       ("input_guard", "_abc_guard_inputs(self")):
        src_new = open(new_path).read()
        assert (name in N.ABC_FEATURES) == (text in src_new), f"feature {name} declared/installed mismatch"


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--check", action="store_true")
    g.add_argument("--apply", action="store_true")
    g.add_argument("--rollback", action="store_true")
    p.add_argument("--force", action="store_true", help="with --rollback: restore even if the file changed after install")
    a = p.parse_args()
    here = os.getcwd()
    target = os.path.join(here, TARGET)
    print("Python", sys.version.split()[0], "| folder", here)
    if a.rollback:
        index = os.path.join(here, BACKUP_DIR, "index.json")
        if not os.path.exists(index):
            sys.exit("No backup index. Nothing restored.")
        entries = json.load(open(index))
        last = entries[-1]
        current = open(target, "rb").read()
        if sha(current) == last["sha256"]:
            print("The file already equals the backup. Nothing to do.")
            return
        if sha(current) != last.get("patched_sha256") and not a.force:
            sys.exit("STOP: ball_balance_final.py changed after installation (hash differs from the installed one). "
                     "Nothing restored. Re-run with --rollback --force to restore anyway; the current file is saved first.")
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        keep = os.path.join(here, BACKUP_DIR, f"before_rollback_{stamp}.py")
        shutil.copy2(target, keep)
        if sha(open(keep, "rb").read()) != sha(current):
            sys.exit("STOP: could not save the current file. Nothing restored.")
        print("Current file saved as", keep)
        data = open(os.path.join(here, BACKUP_DIR, last["backup"]), "rb").read()
        if sha(data) != last["sha256"]:
            sys.exit("STOP: backup hash does not match the index. Nothing restored.")
        tmp = target + ".rollback_tmp"
        open(tmp, "wb").write(data)
        os.replace(tmp, target)
        if sha(open(target, "rb").read()) != last["sha256"]:
            sys.exit("STOP: restored file hash mismatch.")
        print("Restored", last["backup"], "SHA-256", last["sha256"])
        return
    if not os.path.exists(target):
        sys.exit(f"STOP: {TARGET} not found in {here}.")
    data = open(target, "rb").read()
    src = data.decode("utf-8")
    found = inspect(src)
    if "\r\n" in src:
        print("note: Windows line endings (CRLF) in this file; text blocks will not match. Convert with dos2unix first.")
    mode = re.search(r'parser\.add_argument\("--mode", choices=\(([^)]*)\)', src)
    print("Controller SHA-256:", sha(data))
    print("--mode choices:", mode.group(1) if mode else "not found")
    m = re.search(r"^STICTION_SLOW_MM_S = ([0-9.]+)", src, re.M)
    print("STICTION_SLOW_MM_S in this file:", m.group(1) if m else "not found")
    for k, v in found.items():
        print(f"  {k:12s} {'yes' if v else 'NO'}")
    for name in ("patch_abc.py", "compare_runs.py", "clean_metrics.py", "ball_balance_final_before_abc.py"):
        if os.path.exists(os.path.join(here, name)):
            print("  note: existing", name, "(not touched by this installer)")
    required = ("stiction", "slow_const", "arg_line", "set_line", "import_time", "import_math")
    missing = [k for k in required if not found[k]]
    if found["already"]:
        print("RESULT: already patched (STICTION_VARIANT present). Nothing to do.")
        return
    if missing:
        print("RESULT: NOT compatible, missing", missing, "- send me ball_balance_final.py. Nothing changed.")
        sys.exit(2)
    print("RESULT: compatible. Optional fixes that WILL be installed:",
          [f for f, k in (("--unstick-reset", "level"), ("--vector-slew", "slew"), ("--input-guard", "guard")) if found[k]])
    absent = [f for f, k in (("--unstick-reset", "level"), ("--vector-slew", "slew"), ("--input-guard", "guard")) if not found[k]]
    if absent:
        print("  NOT installable here (code differs), these options will not exist:", absent)
    if a.check:
        return
    fd, tmp = tempfile.mkstemp(prefix="bbf_abc_", suffix=".py", dir=here)
    os.close(fd)
    try:
        new, added = build(src, found)
        open(tmp, "w").write(new)
        py_compile.compile(tmp, doraise=True)
        behaviour_tests(target, tmp, found)
        os.makedirs(os.path.join(here, BACKUP_DIR), exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        bname = f"ball_balance_final_{stamp}.py"
        shutil.copy2(target, os.path.join(here, BACKUP_DIR, bname))
        if sha(open(os.path.join(here, BACKUP_DIR, bname), "rb").read()) != sha(data):
            raise RuntimeError("backup copy differs from the original")
        index = os.path.join(here, BACKUP_DIR, "index.json")
        entries = json.load(open(index)) if os.path.exists(index) else []
        entries.append(dict(backup=bname, sha256=sha(data), patched_sha256=sha(new.encode()), time=stamp))
        json.dump(entries, open(index, "w"), indent=1)
        os.replace(tmp, target)
        print("Patched. Tests passed. Added options:", " ".join(added))
        print("Backup:", os.path.join(BACKUP_DIR, bname), "| rollback: python3 abc_tools/install_abc.py --rollback")
    except Exception as exc:
        print(f"STOP: {type(exc).__name__}: {exc}. {TARGET} was NOT changed.")
        sys.exit(1)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)
        cache = os.path.join(here, "__pycache__")
        if os.path.isdir(cache):
            for f in os.listdir(cache):
                if f.startswith("bbf_abc_"):
                    os.remove(os.path.join(cache, f))


if __name__ == "__main__":
    main()

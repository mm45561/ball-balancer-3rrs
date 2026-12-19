"""Adds --mirror HOST[:PORT] to the TEST COPY's ball_balance_final.py (needs install_abc.py already applied).
With --mirror, every control step sends one small UDP text line (time, ball x, y, roll, pitch, state) to the laptop.
It is one-way: the robot never reads anything back. Without --mirror nothing changes.
    python3 abc_tools/install_mirror.py --check | --apply | --rollback [--force]
"""
import argparse, datetime, hashlib, importlib.util, json, math, os, py_compile, random, re, shutil, socket, sys, tempfile

TARGET = "ball_balance_final.py"
BACKUP_DIR = "mirror_backups"

RUNTIME = '''

def _mirror_setup(args):
    target = getattr(args, "mirror", None)
    if not target:
        return
    import socket as _socket
    host, _, port = target.partition(":")
    port = int(port or 5005)
    sock = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)
    sock.setblocking(False)
    o_step = Balancer.step

    def step(self, t, z, dt):
        out = o_step(self, t, z, dt)
        try:
            zx = "" if z is None else "%.2f" % z[0]
            zy = "" if z is None else "%.2f" % z[1]
            sock.sendto(("%.4f,%s,%s,%.4f,%.4f,%s" % (t, zx, zy, out[0], out[1], self.state)).encode(), (host, port))
        except Exception:
            pass                      # the display must never disturb the control loop
        return out

    Balancer.step = step
    print(f"mirror: sending state to {host}:{port} (one-way UDP, display only)", flush=True)
'''


def sha(b):
    return hashlib.sha256(b).hexdigest()


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def build(src):
    arg = re.search(r'^(\s*)parser\.add_argument\("--stiction-variant".*$', src, re.M)
    setup = re.search(r"^(\s*)_abc_setup\(args\)\s*$", src, re.M)
    marker = '\nif __name__ == "__main__":'
    if not arg:
        raise ValueError("stiction-variant argument")
    if not setup:
        raise ValueError("_abc_setup call")
    if src.count(marker) != 1:
        raise ValueError("main guard")
    out = src.replace(arg.group(0), arg.group(0) + "\n" + arg.group(1) +
                      'parser.add_argument("--mirror", default=None, help="HOST[:PORT] laptop for the digital shadow")', 1)
    setup = re.search(r"^(\s*)_abc_setup\(args\)\s*$", out, re.M)
    out = out.replace(setup.group(0), setup.group(1) + "_mirror_setup(args)\n" + setup.group(0), 1)
    return out.replace(marker, RUNTIME + marker, 1)


def tests(orig_path, new_path):
    O, N = load(orig_path, "mir_orig"), load(new_path, "mir_new")
    for M in (O, N):
        M.STICTION_MIN_DEG = 2.5
    g = dict(kp=0.08, kd=0.05, ki=0.04)
    dt = 1 / 56
    # receiver on localhost
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); rx.bind(("127.0.0.1", 0)); rx.settimeout(1.0)
    port = rx.getsockname()[1]

    class Args:
        mirror = f"127.0.0.1:{port}"
    plain = O.Balancer(g, 6.0, 80.0)
    N._mirror_setup(Args())
    mirrored = N.Balancer(g, 6.0, 80.0)
    rng = random.Random(3); x = y = t = 0.0; got = 0
    for k in range(2000):
        x = max(-45, min(45, x + rng.gauss(0, 1.5))); y = max(-45, min(45, y + rng.gauss(0, 1.5)))
        z = None if rng.random() < 0.05 else (x, y)
        a, b = plain.step(t, z, dt), mirrored.step(t, z, dt)
        assert a == b, f"mirror changed the control output at step {k}"
        t += dt
        rx.setblocking(False)                 # read as we go, like the laptop does at 56 Hz
        while True:
            try:
                rx.recvfrom(256); got += 1
            except (BlockingIOError, socket.timeout):
                break
    rx.settimeout(0.5)
    while True:
        try:
            rx.recvfrom(256); got += 1
        except socket.timeout:
            break
    assert got > 1500, f"only {got} of 2000 mirror messages received"
    # an unreachable mirror address must not raise
    class Bad:
        mirror = "203.0.113.1:9"
    N2 = load(new_path, "mir_new2"); N2.STICTION_MIN_DEG = 2.5
    N2._mirror_setup(Bad()); bal = N2.Balancer(g, 6.0, 80.0)
    for _ in range(50):
        bal.step(0.0, (1.0, 1.0), dt)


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
            sys.exit("No mirror backup. Nothing restored.")
        last = json.load(open(idx))[-1]
        cur = open(target, "rb").read()
        if sha(cur) == last["sha256"]:
            print("Already at the backup."); return
        if sha(cur) != last["patched_sha256"] and not a.force:
            sys.exit("STOP: file changed after the mirror install. Use --rollback --force (current file is saved first).")
        keep = os.path.join(here, BACKUP_DIR, "before_rollback_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".py")
        shutil.copy2(target, keep)
        data = open(os.path.join(here, BACKUP_DIR, last["backup"]), "rb").read()
        if sha(data) != last["sha256"]:
            sys.exit("STOP: backup hash mismatch. Nothing restored.")
        tmp = target + ".tmp"; open(tmp, "wb").write(data); os.replace(tmp, target)
        print("Restored", last["backup"], "| current file saved as", keep); return
    data = open(target, "rb").read(); src = data.decode()
    print("Python", sys.version.split()[0], "| folder", here, "| SHA-256", sha(data))
    if "_mirror_setup" in src:
        print("RESULT: mirror already installed."); return
    try:
        new = build(src)
    except ValueError as e:
        print(f"RESULT: NOT compatible ({e} not found). Nothing changed."); sys.exit(2)
    print("RESULT: compatible. Will add --mirror.")
    if a.check:
        return
    fd, tmp = tempfile.mkstemp(prefix="bbf_mir_", suffix=".py", dir=here); os.close(fd)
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
        print("Patched. mirror tests passed. Backup:", os.path.join(BACKUP_DIR, bname))
    except Exception as exc:
        print(f"STOP: {type(exc).__name__}: {exc}. {TARGET} was NOT changed."); sys.exit(1)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


if __name__ == "__main__":
    main()

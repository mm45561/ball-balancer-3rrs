"""Read-only inventory. Never imports the project, runs shell scripts or touches the bus."""
import argparse
import ast
import hashlib
import re
from pathlib import Path

REFERENCE = "5ecafa92f377d5165c370d9495fdbf9b283f40acae762136b2cd0d9073f86b69"


def inspect(root):
    main = root / "ball_balance_final.py"
    if not main.is_file():
        raise SystemExit("No ball_balance_final.py in this folder")
    data = main.read_bytes()
    digest = hashlib.sha256(data).hexdigest()
    print("Controller SHA256:", digest)
    print("Exact Dec 8 file:", digest == REFERENCE)
    print("Different bytes may include line-ending or comment changes.")
    print("Python constants and argument declarations (static only)")
    tree = ast.parse(data.decode("utf-8-sig"))
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            if node.targets[0].id.startswith(("G_ROLL","STICTION_", "UNSTICK_", "KI_ZONE", "VIEW_RADIUS", "RECOVER_", "DEFAULTS")):
                print(" ", ast.unparse(node))
    for node in ast.walk(tree):
        if isinstance(node,ast.Call) and getattr(node.func, "attr","")=="add_argument" and node.args:
            if getattr(node.args[0],"value",None) in ("--mode","--stiction-variant","--max-tilt","--stiction-deg"):
                print(" ",ast.unparse(node))
    for filename in ("camera.py","detector.py","servo_driver.py","servo_trim.py","kinematics.py","run_with_view.py"):
        print(filename, "present" if (root/filename).is_file() else "missing")
    for name in ("patch_abc.py","clean_metrics.py","compare_runs.py","ball_balance_final_before_abc.py"):
        if (root/name).exists():
            print("Existing file at risk of overwrite:",name)
    cfg=root/"config.yaml"
    if cfg.is_file():
        print("Selected config.yaml lines (before any overrides):")
        for line in cfg.read_text(encoding="utf-8-sig").splitlines():
            text=line.partition("#")[0].strip()
            if re.search(r"\b(?:direction|neutral_us|us_per_servo_deg|plate_height_mm|hsv_lower|hsv_upper|px_per_mm|max_tilt_deg|slew_deg_per_s|frequency_hz)\s*:", text):
                print(" ",text)
    else:
        print("Missing config.yaml")
    for name in ("run_best_view.sh","run_best_ours.sh"):
        path=root/name
        if not path.is_file():
            print(name, "missing")
            continue
        text=path.read_text(encoding="utf8")
        print(name, "contains literal $@:", "$@" in text)
        for k,v in re.findall(r"(--(?:k[pid]|stiction-deg|max-tilt|rot-deg|roll-bias|pitch-bias|mode|stiction-variant))(?:\s+|=)([-+.0-9a-zA-Z_]+)",text):
            print(" ",k,v)
    print("Static inventory only. Runtime overrides, argument forwarding and hardware compatibility are unverified.")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory",type=Path,nargs="?",default=Path.home()/"ballbalancer")
    inspect(p.parse_args().directory)

"""Offline comparison of December-format CSV files. No controller imports.
Usage: python3 compare_checked.py stage7/abc_*.csv
Accepts folders, literal glob expressions and expanded filenames.
"""
import argparse
import csv
import glob
import json
import math
import statistics as stats
import sys
from pathlib import Path


def load(path):
    rows=[]
    with path.open(encoding="utf-8-sig",newline="") as source:
        reader=csv.DictReader(source)
        required={"phase","t_s","found","right_mm","front_mm"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError("not a primary December run log")
        for r in reader:
            if r["phase"]!="run":
                continue
            t=float(r["t_s"])
            if not math.isfinite(t) or (rows and t<=rows[-1][0]):
                raise ValueError("non-increasing or invalid time at line %d"%reader.line_num)
            if r["found"] not in ("0","1"):
                raise ValueError("invalid found flag at line %d"%reader.line_num)
            xy=None
            if r["found"]=="1":
                x,y=float(r["right_mm"]),float(r["front_mm"])
                if not math.isfinite(math.hypot(x,y)):
                    raise ValueError("invalid position at line %d"%reader.line_num)
                xy=(x,y)
            rows.append((t,xy))
    if not rows:
        raise ValueError("no run frames")
    return rows


def metrics(rows,max_gap=0.060):
    """Primary settling is counted only before the first >=0.5 s signal loss.
    Sub-0.5 s misses also break a dwell. No assumptions about manual replacement.
    """
    start=rows[0][0]
    lost_at=entered=settle=None
    distances=[]
    long_losses=gaps=0
    last=None
    for t,xy in rows:
        if last is not None and t-last>max_gap+1e-9:
            gaps+=1
            entered=None
            if t-last>=0.5 and lost_at is None:
                lost_at=last
        last=t
        if xy is None:
            entered=None
            if lost_at is None:
                lost_at=t
            continue
        if lost_at is not None:
            if t-lost_at>=0.5-1e-9:
                long_losses+=1
            lost_at=None
        dist=math.hypot(*xy)
        distances.append(dist)
        if dist>=5:
            entered=None
        elif entered is None:
            entered=t
        elif settle is None and not long_losses and t-entered>=1.-1e-9:
            settle=entered-start
    if lost_at is not None and last-lost_at>=0.5-1e-9:
        long_losses+=1
    n=len(distances)
    return dict(run_s=last-start,frames=len(rows),found_pct=100*n/len(rows),
        loss_events=long_losses,gaps=gaps,settle_1s=settle,
        mean_mm=stats.mean(distances) if n else None,
        rms_mm=math.sqrt(stats.mean(x*x for x in distances)) if n else None,
        p95_mm=sorted(distances)[math.ceil(.95*n)-1] if n else None,
        within5_pct=100*sum(d<5 for d in distances)/n if n else None)


def analyse(path,max_gap):
    out=metrics(load(path),max_gap)
    cfg=path.with_name(path.stem+"_config.txt")
    diag=path.with_name(path.stem+"_diag.csv")
    out["variant"]="?"
    if cfg.exists():
        out["variant"]=json.loads(cfg.read_text(encoding="utf-8-sig")).get("stiction_variant","?")
    out["diag_steps"]=0
    out["floor_pct"]=out["override_pct"]=out["blocked_pct"]=None
    if diag.exists():
        with diag.open(encoding="utf-8-sig",newline="") as f:
            rr=list(csv.DictReader(f))
        if rr:
            for name,key in (("floor_pct",lambda r:r["floor"]=="1"),
                    ("override_pct",lambda r:r["floor"]==r["braking"]=="1"),
                    ("blocked_pct",lambda r:r["blocked"]=="1")):
                out[name]=100*sum(map(key,rr))/len(rr)
            out["diag_steps"]=len(rr)
    return dict(file=path.name,**out)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs",nargs="+")
    parser.add_argument("--max-gap",type=float,default=.060)
    args=parser.parse_args()
    if not 0<args.max_gap<.5:
        parser.error("max gap must be between 0 and 0.5 s")
    files=set()
    for arg in args.logs:
        p=Path(arg).expanduser()
        matches=p.glob("abc_*.csv") if p.is_dir() else [p] if p.is_file() else map(Path,glob.glob(str(p)))
        files.update(f.resolve() for f in matches if f.is_file() and not f.name.lower().endswith("_diag.csv"))
    if not files:
        parser.error("no primary files")
    writer=None
    errors=0
    for file in sorted(files):
        try:
            row=analyse(file,args.max_gap)
        except (OSError,ValueError,KeyError,TypeError,AttributeError) as err:
            print(file.name,err,file=sys.stderr)
            errors+=1
            continue
        if writer is None:
            writer=csv.DictWriter(sys.stdout,fieldnames=row.keys(),lineterminator="\n")
            writer.writeheader()
        writer.writerow({k:round(v,4) if isinstance(v,float) else v for k,v in row.items()})
    return int(errors>0)


if __name__=="__main__":
    sys.exit(main())

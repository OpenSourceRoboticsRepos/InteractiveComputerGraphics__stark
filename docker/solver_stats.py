#!/usr/bin/env python3
"""Table of per-scene solver statistics from STARK's YAML logs (latest log per scene folder)."""
import glob, os, sys
import yaml

root = sys.argv[1]
rows = []
for y in sorted(glob.glob(os.path.join(root, "**", "*.yaml"), recursive=True)):
    try:
        d = yaml.safe_load(open(y))
    except Exception as e:  # noqa
        continue
    acc = d.get("accumulators", {}) or {}
    tim = d.get("timers", {}) or {}
    ts = int(acc.get("time_steps", 0) or 0)
    nw = int(acc.get("newton_iterations", 0) or 0)
    cg = int(acc.get("cg_iterations", 0) or 0)
    total = sum(v.get("total", 0.0) for v in tim.values() if isinstance(v, dict))
    simt = (d.get("statistics", {}) or {}).get("dt", {}).get("total", float("nan"))
    rows.append((os.path.basename(y).split("__")[0], simt, ts, nw, nw / max(ts, 1), cg / max(nw, 1), total, 1000 * total / max(ts, 1)))
print(f"{'scene':<34} {'sim_t[s]':>8} {'steps':>6} {'newton':>7} {'newt/step':>9} {'CG/newt':>8} {'solve[s]':>9} {'ms/step':>8}")
for r in rows:
    print(f"{r[0]:<34} {r[1]:>8.2f} {r[2]:>6} {r[3]:>7} {r[4]:>9.2f} {r[5]:>8.1f} {r[6]:>9.2f} {r[7]:>8.2f}")

"""How far did the car stay from the path it was following? (tracking error, from a recorded run)
For every control tick, the distance from the car (rear axle) to the most recent recorded plan (plans.jsonl keeps every
10th tick), ignoring ticks while retreating/escaping. Prints median / 95th percentile / max, overall and above 2 m/s.
usage: python3 tools/tracking.py runs/<run> [runs/<run> ...]"""
import csv, json, math, sys

def seg_dist(px, py, ax, ay, bx, by):
    dx, dy = bx - ax, by - ay
    L = dx * dx + dy * dy
    t = 0 if L == 0 else max(0, min(1, ((px - ax) * dx + (py - ay) * dy) / L))
    return math.hypot(px - ax - t * dx, py - ay - t * dy)

def pct(v, q): return sorted(v)[min(len(v) - 1, int(q * len(v)))] if v else float("nan")

for run in sys.argv[1:]:
    plans = [json.loads(l) for l in open(run + "/plans.jsonl")]
    rows = list(csv.reader(open(run + "/trace.csv")))
    hdr, rows = rows[0], rows[1:]
    errs, fast = [], []
    k = 0
    for r in rows:
        t, x, y, speed, label = float(r[0]), float(r[1]), float(r[2]), float(r[4]), r[-1]
        while k + 1 < len(plans) and plans[k + 1]["t"] <= t: k += 1
        if label in ("retreat", "escape") or not plans or plans[k]["t"] > t: continue
        p = plans[k]["path"]
        if len(p) < 2: continue
        d = min(seg_dist(x, y, p[i][0], p[i][1], p[i + 1][0], p[i + 1][1]) for i in range(len(p) - 1))
        errs.append(d)
        if abs(speed) > 2.0: fast.append(d)
    print(f"{run.split('/')[-1]:32s} all: median {pct(errs,.5):.2f} p95 {pct(errs,.95):.2f} max {max(errs):.2f} m | above 2 m/s: median {pct(fast,.5):.2f} p95 {pct(fast,.95):.2f} max {max(fast) if fast else 0:.2f} m")

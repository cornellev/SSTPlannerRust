"""One summary line for a fake-sim run (used by tools/bench.sh)."""
import csv, math, re, sys
drive, trace, sim, label, course, i = sys.argv[1:7]
log = open(drive).read()
res = open(sim).read().strip().splitlines()[-1].replace("fake_sim: ", "")
outcome = "GOAL" if res.startswith("GOAL") else ("CRASH" if res.startswith("COLLISION") else ("TIMEOUT" if "TIMEOUT" in res else "UNFINISHED"))
try:
    r = list(csv.DictReader(open(trace)))
    d = sum(math.hypot(float(b["x"]) - float(a["x"]), float(b["y"]) - float(a["y"])) for a, b in zip(r, r[1:]))
    t = float(r[-1]["t"]); avg = d / max(t, 1e-3)
except Exception:
    t, avg = 0.0, 0.0
ret = len(re.findall(r"^retreat: stuck", log, re.M))
esc = len(re.findall(r"^escape:", log, re.M))
rec = len(re.findall(r"^commitment: committed path now blocked", log, re.M))
m = re.search(r"COLLISION at \(([-0-9.]+), ([-0-9.]+)\)", res)
where = f" at ({m.group(1)},{m.group(2)})" if m else ""
print(f"{label}\t{course}\t{i}\t{outcome}{where}\t{t:.1f}s\t{avg:.2f}m/s\tretreats={ret}\tescapes={esc}\trecommits={rec}")

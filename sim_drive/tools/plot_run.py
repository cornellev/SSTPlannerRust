"""Draw a recorded sim_drive run: our lidar map, the car's drive, raw lidar hits, the final plan,
and (optionally) the true obstacle boxes, so you can see whether the map matches the world.

usage: python tools/plot_run.py runs/<run id> [truth obstacles: tools/minicar_env_obstacles.json or courses/<name>.json] [out.png]
"""
import csv, json, math, sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.patches import Polygon, Rectangle

run = sys.argv[1].rstrip("/")
truth = sys.argv[2] if len(sys.argv) > 2 else None
out = sys.argv[3] if len(sys.argv) > 3 else run + "/run.png"

meta = json.load(open(run + "/map.json"))
with open(run + "/map.pgm", "rb") as f:
    assert f.readline().strip() == b"P5"
    w, h = map(int, f.readline().split()); f.readline()
    img = np.frombuffer(f.read(), dtype=np.uint8).reshape(h, w)
x0, y0, res = meta["origin_x"], meta["origin_y"], meta["resolution"]

fig, ax = plt.subplots(figsize=(9, 8.5))
ax.imshow(img, cmap="gray", vmin=0, vmax=255, extent=(x0, x0 + w * res, y0, y0 + h * res), origin="upper", interpolation="nearest")

if truth:
    for b in json.load(open(truth))["boxes"]:
        cs, sn = math.cos(b["rot"]), math.sin(b["rot"]); hx, hy = b["sx"] / 2, b["sy"] / 2
        corners = [(b["x"] + cs * a - sn * d, b["y"] + sn * a + cs * d) for a, d in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))]
        ax.add_patch(Polygon(corners, fill=False, ec="red", lw=1.0))

# raw lidar hits (every 10th scan), faint
for line in open(run + "/scans.jsonl"):
    s = json.loads(line)
    if s["hits"]:
        hx, hy = zip(*s["hits"])
        ax.plot(hx, hy, ".", ms=1.5, color="tab:orange", alpha=0.35)

rows = list(csv.DictReader(open(run + "/trace.csv")))
xs = np.array([float(r["x"]) for r in rows]); ys = np.array([float(r["y"]) for r in rows])
v = np.array([float(r["speed"]) for r in rows])
pts = np.stack([xs, ys], 1).reshape(-1, 1, 2)
lc = LineCollection(np.concatenate([pts[:-1], pts[1:]], 1), cmap="viridis", lw=3)
lc.set_array(np.abs(v[:-1])); ax.add_collection(lc)
fig.colorbar(lc, ax=ax, shrink=0.7, label="car speed (m/s)")
# car body outlines every 0.5 s (big car if the truth file says so, else the minicar)
big = bool(truth) and json.load(open(truth)).get("car") == "big-car"
L, W, ra = (2.6924, 1.2446, -0.75) if big else (0.297, 0.206, -0.093454)
for r in rows[::5]:
    x, y, yaw = float(r["x"]), float(r["y"]), float(r["yaw"]); c, s = math.cos(yaw), math.sin(yaw)
    bx = -L / 2 - ra
    corners = [(bx, -W / 2), (bx + L, -W / 2), (bx + L, W / 2), (bx, W / 2)]
    ax.add_patch(Polygon([(x + c * a - s * b, y + s * a + c * b) for a, b in corners], fill=False, ec="tab:blue", lw=0.6))
for r in rows:
    if r["safety"] == "brake":
        ax.plot(float(r["x"]), float(r["y"]), "rx", ms=5)

plans = [json.loads(l) for l in open(run + "/plans.jsonl")]
if plans:
    p = np.array(plans[len(plans) // 2]["path"])
    if len(p):
        ax.plot(p[:, 0], p[:, 1], "--", color="magenta", lw=1.2, label=f"plan at t={plans[len(plans)//2]['t']:.1f}s")

ax.plot([], [], "s", mfc="none", mec="red", label="true obstacles" if truth else "_")
ax.plot([], [], ".", color="tab:orange", label="lidar hits")
ax.plot([], [], "rx", label="safety brake")
ax.set_aspect("equal"); ax.legend(loc="lower right", fontsize=8)
ax.set_title(f"{run.split('/')[-1]}: our map (black lethal, grey unknown), drive, lidar hits")
plt.savefig(out, dpi=110, bbox_inches="tight")
print("wrote", out)

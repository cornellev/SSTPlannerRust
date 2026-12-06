"""Draw a course file: obstacles, start, goal.   usage: python3 tools/plot_course.py courses/road.json [out.png]"""
import json, math, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
c = json.load(open(sys.argv[1])); out = sys.argv[2] if len(sys.argv) > 2 else sys.argv[1].replace(".json", ".png")
x0, y0, x1, y1 = c["bounds"]
fig, ax = plt.subplots(figsize=(min(16, 1.0 * (x1 - x0)), min(10, 1.0 * (y1 - y0)) + 0.8))
for b in c["boxes"]:
    cs, sn = math.cos(b["rot"]), math.sin(b["rot"]); hx, hy = b["sx"] / 2, b["sy"] / 2
    ax.add_patch(Polygon([(b["x"] + cs * a - sn * d, b["y"] + sn * a + cs * d) for a, d in ((-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy))], color="#e8833a"))
sx, sy, syaw = c["start"]
ax.plot(sx, sy, "go", ms=9, label="start"); ax.arrow(sx, sy, 0.5 * math.cos(syaw), 0.5 * math.sin(syaw), color="g", width=0.03)
ax.plot(*c["goal"], "k*", ms=15, label="goal")
ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_aspect("equal"); ax.grid(alpha=.3); ax.legend(loc="upper right")
ax.set_title(f"course '{c['name']}': {len(c['boxes'])} obstacles")
plt.savefig(out, dpi=90, bbox_inches="tight"); print("wrote", out)

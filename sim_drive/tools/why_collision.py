"""Where did a recorded run hit something? Compares the car's body, the plan, and the true obstacles near the end.
usage: python3 tools/why_collision.py runs/<run> courses/<course>.json"""
import csv, json, math, sys
R, course = sys.argv[1], json.load(open(sys.argv[2]))
big = course.get("car") == "big-car"
L, W, ra = (2.6924, 1.2446, -0.75) if big else (0.297, 0.206, -0.093454)
obbs = [(b["x"], b["y"], b["sx"] / 2, b["sy"] / 2, b["rot"]) for b in course["boxes"]]
def inside(px, py):
    for cx, cy, hx, hy, r in obbs:
        c, s = math.cos(r), math.sin(r); dx, dy = px - cx, py - cy
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        d = math.hypot(max(abs(lx) - hx, 0), max(abs(ly) - hy, 0))
        if d < 1e9: yield d, (round(cx, 2), round(cy, 2))
def body_gap(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw); x0 = -L / 2 - ra; best = (9, None)
    for i in range(13):
        for j in range(7):
            fx, fy = x0 + L * i / 12, -W / 2 + W * j / 6
            for d, o in inside(x + c * fx - s * fy, y + s * fx + c * fy):
                if d < best[0]: best = (d, o)
    return best
rows = list(csv.DictReader(open(R + "/trace.csv"))); plans = [json.loads(l) for l in open(R + "/plans.jsonl")]
end = float(rows[-1]["t"])
for t in (end - 2.0, end - 1.0, end - 0.5, end):
    r = min(rows, key=lambda r: abs(float(r["t"]) - t)); x, y, yaw = float(r["x"]), float(r["y"]), float(r["yaw"])
    p = min(plans, key=lambda p: abs(p["t"] - t)); pl = p["path"]
    off = min(math.hypot(q[0] - x, q[1] - y) for q in pl) if pl else float("nan")
    g, o = body_gap(x, y, yaw)
    pg = min(body_gap(q[0], q[1], yaw)[0] for q in pl[:30:3]) if pl else float("nan")
    print(f"t={float(r['t']):6.2f} car ({x:6.2f},{y:6.2f}) yaw {yaw:+.2f} v={float(r['speed']):4.2f} cmd {float(r['cmd_speed']):+.2f}/{float(r['cmd_steer']):+.2f} {r['safety']:6s}"
          f" | body gap {g:.2f} m to {o} | off plan {off:.2f} m | plan's nearby body gap {pg:.2f} m (plan t={p['t']:.1f})")

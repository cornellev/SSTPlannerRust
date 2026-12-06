"""Generate evaluation courses for sim_drive (sized for the onboarding minicar: 0.30 x 0.21 m, 1 m/s).

Each course is one JSON file:
  name, bounds [x0, y0, x1, y1] (outer limit of the world), start [x, y, yaw], goal [x, y], goal_tolerance,
  boxes: [{x, y, sx, sy, rot}]  (centre, size along x/y before rotation, rotation in rad; all obstacles are boxes)
The `boxes` list uses the same format as minicar_env_obstacles.json, so tools/plot_run.py can draw it as the truth.

usage: python3 tools/make_course.py [seed]      -> writes courses/rooms.json, courses/road.json (minicar)
                                                  and courses/big_rooms.json, courses/big_road.json (big car)
Each file also says which car it is for ("car": "minicar" | "big-car") and how tall its obstacles are ("height", m):
the minicar's lidar scans at 0.19 m, the big car's at 1.5 m (above its roof), so obstacles must reach that high.
"""
import json, math, os, random, sys

seed = int(sys.argv[1]) if len(sys.argv) > 1 else 1
here = os.path.dirname(os.path.abspath(__file__))
out_dir = os.path.join(here, "..", "courses")
os.makedirs(out_dir, exist_ok=True)

CONE = 0.1  # cone footprint (m)


def box(x, y, sx, sy, rot=0.0):
    return {"x": round(x, 3), "y": round(y, 3), "sx": round(sx, 3), "sy": round(sy, 3), "rot": round(rot, 4)}


def wall(x0, y0, x1, y1, t=0.1):
    """Axis-aligned wall from (x0, y0) to (x1, y1), t thick."""
    return box((x0 + x1) / 2, (y0 + y1) / 2, max(abs(x1 - x0), t), max(abs(y1 - y0), t))


def far_from(x, y, points, d):
    return all(math.hypot(x - px, y - py) >= d for px, py in points)


# ---------------------------------------------------------------------------------------------------------------
# ROOMS: 12 x 8 m, three rooms side by side. Doors alternate bottom / top so the route has to snake through.
# ---------------------------------------------------------------------------------------------------------------
def rooms(rng):
    W, H, door = 12.0, 8.0, 0.7
    boxes = [wall(0, 0, W, 0), wall(0, H, W, H), wall(0, 0, 0, H), wall(W, 0, W, H)]
    # wall at x = 4 with a door near the top, wall at x = 8 with a door near the bottom
    d1 = (5.8, 5.8 + door)
    d2 = (1.4, 1.4 + door)
    boxes += [wall(4, 0, 4, d1[0]), wall(4, d1[1], 4, H)]
    boxes += [wall(8, 0, 8, d2[0]), wall(8, d2[1], 8, H)]
    # a half wall in the middle room to make it a U-turn: from the bottom wall up to y = 4.5, leaving the top open
    boxes += [wall(6, 0, 6, 4.5)]
    start, goal = (1.0, 1.0, 0.0), (11.0, 7.0)
    keep_clear = [(start[0], start[1]), goal, (4, sum(d1) / 2), (8, sum(d2) / 2), (6, 5.3)]
    # random clutter: cones and small crates inside the rooms, away from doors, start and goal
    n = 0
    while n < 16:
        x, y = rng.uniform(0.6, W - 0.6), rng.uniform(0.6, H - 0.6)
        if min(abs(x - 4), abs(x - 8), abs(x - 6) if y < 5 else 9) < 0.6 or not far_from(x, y, keep_clear, 1.1):
            continue
        if rng.random() < 0.5:
            boxes.append(box(x, y, CONE, CONE))
        else:
            boxes.append(box(x, y, rng.uniform(0.2, 0.5), rng.uniform(0.15, 0.3), rng.uniform(0, math.pi)))
        keep_clear.append((x, y))  # don't stack clutter into walls
        n += 1
    return {"name": "rooms", "bounds": [-0.5, -0.5, W + 0.5, H + 0.5], "start": list(start), "goal": list(goal),
            "goal_tolerance": 0.2, "boxes": boxes}


# ---------------------------------------------------------------------------------------------------------------
# ROAD: a curvy road, cones every 0.3 m along both edges, random obstacles on the road that always leave a gap.
# ---------------------------------------------------------------------------------------------------------------
def road(rng):
    length, half = 20.0, 0.7          # road length along x, half width (1.4 m road)

    # centreline y(x) = A1 sin(k1 x) + A2 sin(k2 x). Its sharpest bend is at most A1 k1² + A2 k2² = 0.68 /m, i.e. a
    # radius of at least ~1.5 m: wide enough that the inner cone row never folds over itself and the car can turn.
    A1, k1, A2, k2 = 1.8, 2 * math.pi / 12.0, 0.3, 2 * math.pi / 8.0

    def centre(s):                    # centreline y and slope dy/dx at x = s
        return A1 * math.sin(k1 * s) + A2 * math.sin(k2 * s), A1 * k1 * math.cos(k1 * s) + A2 * k2 * math.cos(k2 * s)

    boxes, pts = [], []
    # walk the centreline in small steps; on each edge, drop a cone whenever that edge has gone 0.3 m since its last one
    last = {-1: None, 1: None}
    s = 0.0
    while s <= length:
        y, dy = centre(s)
        n = math.hypot(1, dy)
        nx, ny = -dy / n, 1 / n                    # left normal
        for side in (-1, 1):
            ex, ey = s + side * (half + 0.05) * nx, y + side * (half + 0.05) * ny
            if last[side] is None or math.hypot(ex - last[side][0], ey - last[side][1]) >= 0.3:
                boxes.append(box(ex, ey, CONE, CONE))
                last[side] = (ex, ey)
        pts.append((s, y, nx, ny, math.atan2(dy, 1)))
        s += 0.01
    # close both ends with a row of cones across the road (behind the start, past the goal), so the road is a
    # corridor: the planner doesn't know about roads and would otherwise happily drive around the outside
    for s_end in (0.0, length):
        y, dy = centre(s_end)
        n = math.hypot(1, dy)
        nx, ny = -dy / n, 1 / n
        for k in range(-3, 4):
            off = k * 0.2
            boxes.append(box(s_end + off * nx, y + off * ny, CONE, CONE))
    # obstacles on the road every ~2.2 m of x: on one side, leaving at least 0.6 m free on the other
    x = 2.5
    while x < length - 2.5:
        i = min(range(len(pts)), key=lambda k: abs(pts[k][0] - x))
        px, py, nx, ny, yaw = pts[i]
        side = rng.choice((-1, 1))
        if rng.random() < 0.5:
            off = rng.uniform(0.25, 0.45)          # a cone: a free gap of half + off - 0.05 >= 0.9 m on the other side
            boxes.append(box(px + side * off * nx, py + side * off * ny, CONE, CONE))
        else:
            w = rng.uniform(0.3, 0.5)              # a crate across part of the road: from the edge inwards by w
            off = half - w / 2
            boxes.append(box(px + side * off * nx, py + side * off * ny, 0.2, w, yaw))
        x += rng.uniform(1.6, 2.6)
    y0, dy0 = centre(0.4)
    y1, _ = centre(length - 0.5)
    ys = [p[1] for p in pts]
    return {"name": "road", "bounds": [-1.0, min(ys) - 1.5, length + 1.0, max(ys) + 1.5],
            "start": [0.4, y0, math.atan2(dy0, 1)], "goal": [length - 0.5, y1], "goal_tolerance": 0.25, "boxes": boxes}


# ---------------------------------------------------------------------------------------------------------------
# BIG CAR versions (2.69 x 1.24 m car, turning radius ~3 m): same ideas, sized for the full car.
# ---------------------------------------------------------------------------------------------------------------
POST = 0.4  # a traffic post / tall cone, 0.4 m square


def big_rooms(rng):
    W, H, door = 80.0, 50.0, 5.0
    boxes = [wall(0, 0, W, 0, 0.3), wall(0, H, W, H, 0.3), wall(0, 0, 0, H, 0.3), wall(W, 0, W, H, 0.3)]
    d1, d2 = (36.0, 36.0 + door), (8.0, 8.0 + door)
    boxes += [wall(27, 0, 27, d1[0], 0.3), wall(27, d1[1], 27, H, 0.3)]
    boxes += [wall(54, 0, 54, d2[0], 0.3), wall(54, d2[1], 54, H, 0.3)]
    boxes += [wall(40, 0, 40, 30, 0.3)]                        # half wall: U-turn in the middle room
    start, goal = (5.0, 5.0, 0.0), (75.0, 45.0)
    keep_clear = [(start[0], start[1]), goal, (27, sum(d1) / 2), (54, sum(d2) / 2), (40, 33)]
    n = 0
    while n < 22:
        x, y = rng.uniform(3, W - 3), rng.uniform(3, H - 3)
        if min(abs(x - 27), abs(x - 54), abs(x - 40) if y < 32 else 99) < 4 or not far_from(x, y, keep_clear, 7):
            continue
        if rng.random() < 0.4:
            boxes.append(box(x, y, POST, POST))
        else:
            boxes.append(box(x, y, rng.uniform(1.0, 3.0), rng.uniform(0.8, 2.0), rng.uniform(0, math.pi)))
        keep_clear.append((x, y))
        n += 1
    return {"name": "big_rooms", "car": "big-car", "height": 2.0, "bounds": [-2, -2, W + 2, H + 2],
            "start": list(start), "goal": list(goal), "goal_tolerance": 1.0, "boxes": boxes}


def big_road(rng):
    length, half = 120.0, 3.5                                   # 7 m wide road
    # sharpest bend A1 k1² + A2 k2² ~= 0.094 /m -> radius >= ~10.6 m (the car turns in ~3 m; the inner post row needs >> 3.5 m)
    A1, k1, A2, k2 = 8.0, 2 * math.pi / 70.0, 1.2, 2 * math.pi / 40.0

    def centre(s):
        return A1 * math.sin(k1 * s) + A2 * math.sin(k2 * s), A1 * k1 * math.cos(k1 * s) + A2 * k2 * math.cos(k2 * s)

    boxes, pts, last = [], [], {-1: None, 1: None}
    s = 0.0
    while s <= length:
        y, dy = centre(s)
        n = math.hypot(1, dy)
        nx, ny = -dy / n, 1 / n
        for side in (-1, 1):
            ex, ey = s + side * (half + 0.2) * nx, y + side * (half + 0.2) * ny
            if last[side] is None or math.hypot(ex - last[side][0], ey - last[side][1]) >= 1.5:
                boxes.append(box(ex, ey, POST, POST))
                last[side] = (ex, ey)
        pts.append((s, y, nx, ny, math.atan2(dy, 1)))
        s += 0.05
    for s_end in (0.0, length):                                 # close both ends
        y, dy = centre(s_end)
        n = math.hypot(1, dy)
        nx, ny = -dy / n, 1 / n
        for k in range(-3, 4):
            boxes.append(box(s_end + k * 1.1 * nx, y + k * 1.1 * ny, POST, POST))
    # obstacles every ~15 m: a post, or a crate from one edge inwards, always leaving >= 3.5 m to get past
    x = 15.0
    while x < length - 15.0:
        i = min(range(len(pts)), key=lambda k: abs(pts[k][0] - x))
        px, py, nx, ny, yaw = pts[i]
        side = rng.choice((-1, 1))
        if rng.random() < 0.4:
            off = rng.uniform(0.5, 2.0)
            boxes.append(box(px + side * off * nx, py + side * off * ny, POST, POST))
        else:
            w = rng.uniform(1.5, 3.0)
            off = half - w / 2
            boxes.append(box(px + side * off * nx, py + side * off * ny, 1.2, w, yaw))
        x += rng.uniform(10.0, 20.0)
    y0, dy0 = centre(3.0)
    y1, _ = centre(length - 4.0)
    ys = [p[1] for p in pts]
    return {"name": "big_road", "car": "big-car", "height": 2.0, "bounds": [-6.0, min(ys) - 8.0, length + 6.0, max(ys) + 8.0],
            "start": [3.0, y0, math.atan2(dy0, 1)], "goal": [length - 4.0, y1], "goal_tolerance": 1.0, "boxes": boxes}


def big_cones(rng):
    """A basic cone obstacle course for the big car: a 10 m wide lane between rows of cones (every 2 m), a slalom of
    five cones alternating 0.8 m left/right of the centre line (the car must weave), a 3.5 m gate, and a small cluster before the goal."""
    L, half, CONE_B = 62.0, 5.0, 0.3
    boxes = []
    x = 0.0
    while x <= L:                                                   # lane edges
        boxes += [box(x, -half, CONE_B, CONE_B), box(x, half, CONE_B, CONE_B)]
        x += 2.0
    for k in range(-2, 3):                                          # close both ends
        boxes += [box(-0.5, 2.0 * k, CONE_B, CONE_B), box(L + 0.5, 2.0 * k, CONE_B, CONE_B)]
    for i, sx in enumerate((12.0, 19.0, 26.0, 33.0, 40.0)):         # slalom
        sy = 0.8 if i % 2 == 0 else -0.8          # close to the centre line: the car has to weave
        boxes.append(box(sx + rng.uniform(-0.5, 0.5), sy + rng.uniform(-0.3, 0.3), CONE_B, CONE_B))
    boxes += [box(48.0, -1.75 - 0.15, CONE_B, CONE_B), box(48.0, 1.75 + 0.15, CONE_B, CONE_B)]   # gate, 3.5 m clear
    boxes += [box(48.0, -half + 1.0, CONE_B, CONE_B), box(48.0, half - 1.0, CONE_B, CONE_B)]      # gate wings
    for _ in range(3):                                              # small cluster, leaving a way through
        boxes.append(box(rng.uniform(53, 56), rng.choice((-1, 1)) * rng.uniform(1.5, 3.0), CONE_B, CONE_B))
    # 2 m, not a real cone's 0.7 m: the sim car's 2D lidar is 1.5 m up (above its roof) and scans over anything lower
    return {"name": "big_cones", "car": "big-car", "height": 2.0, "bounds": [-3.0, -half - 3.0, L + 3.0, half + 3.0],
            "start": [3.0, 0.0, 0.0], "goal": [59.0, 0.0], "goal_tolerance": 1.0, "boxes": boxes}


rng = random.Random(seed)
courses = [rooms(rng), road(rng)]
for c in courses:
    c.setdefault("car", "minicar"); c.setdefault("height", 0.2)
courses += [big_rooms(rng), big_road(rng), big_cones(rng)]
for course in courses:
    path = os.path.join(out_dir, course["name"] + ".json")
    with open(path, "w") as f:
        json.dump(course, f, indent=1)
    print(f"wrote {path}: {len(course['boxes'])} boxes, start {course['start'][:2]}, goal {course['goal']}")

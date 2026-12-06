"""Tiny client for the ev-sim MCP server (streamable HTTP at http://localhost:3000/mcp), and a course builder.

usage: python3 tools/sim_mcp.py build courses/rooms.json [env id]   -> creates the environment in the running sim
       python3 tools/sim_mcp.py run courses/rooms.json [run id]     -> creates a saved run on that environment
       python3 tools/sim_mcp.py call <tool> '<json args>'            -> call any MCP tool, print the result
Coordinates: sim x = planner x, sim z = -planner y, rotationY = planner angle (counter-clockwise from +x).
"""
import json, sys, urllib.request

URL = "http://localhost:3000/mcp"
_id = 0


def call(tool, args):
    """Call one MCP tool and return its parsed result (raises on a tool error)."""
    global _id
    _id += 1
    body = json.dumps({"jsonrpc": "2.0", "id": _id, "method": "tools/call", "params": {"name": tool, "arguments": args}}).encode()
    req = urllib.request.Request(URL, body, {"Content-Type": "application/json", "Accept": "application/json, text/event-stream"})
    raw = urllib.request.urlopen(req, timeout=60).read().decode()
    line = next((l[6:] for l in raw.splitlines() if l.startswith("data: ")), raw)
    msg = json.loads(line)
    if "error" in msg:
        raise RuntimeError(f"{tool}: {msg['error']}")
    res = msg["result"]
    text = "".join(c.get("text", "") for c in res.get("content", []))
    if res.get("isError"):
        raise RuntimeError(f"{tool}: {text}")
    try:
        return json.loads(text)
    except ValueError:
        return text


def build(course_path, env_id=None):
    c = json.load(open(course_path))
    env_id = env_id or "eval-" + c["name"]
    name = "Eval: " + c["name"]
    print(call("environment_create", {"id": env_id, "name": name, "templateId": "blank"}) and f"created {env_id}")
    x0, y0, x1, y1 = c["bounds"]
    call("environment_add_drive_area", {"environmentId": env_id, "id": "pavement",
                                        "cornerA": {"x": x0, "z": -y0}, "cornerB": {"x": x1, "z": -y1}})
    for i, b in enumerate(c["boxes"]):
        # obstacles must reach the lidar's scan height: the course says how tall ("height"); walls a bit taller
        h = c.get("height", 0.2)
        wall = max(b["sx"], b["sy"]) > (5.0 if c.get("car") == "big-car" else 1.0)
        call("environment_add_primitive", {"environmentId": env_id, "shape": "box", "x": b["x"], "z": -b["y"],
                                           "rotationY": b["rot"], "size": {"x": b["sx"], "y": 1.5 * h if wall else h, "z": b["sy"]},
                                           "color": "#a3a3a3" if wall else "#ff8c1a"})
        if (i + 1) % 50 == 0:
            print(f"  {i + 1}/{len(c['boxes'])} obstacles")
    gx, gy = c["goal"]
    big = c.get("car") == "big-car"
    call("environment_add_primitive", {"environmentId": env_id, "shape": "sphere", "x": gx, "z": -gy, "y": 4.0 if big else 0.5,
                                       "size": {"x": 0.5 if big else 0.1, "y": 0.5 if big else 0.1, "z": 0.5 if big else 0.1},
                                       "color": "#ff0000", "name": "goal marker"})
    v = call("environment_validate", {"environmentId": env_id})
    print(f"built {env_id}: {len(c['boxes'])} obstacles; validate:", json.dumps(v)[:400])


def make_run(course_path, run_id=None, env_id=None):
    """A saved run for a course: a copy of the `onboarding` run (protobuf interface, external controller) on the
    course's environment, with the car at the course start. Big-car courses also swap in the big car and give it
    its own sensors: a level 2D `lidar` 1.5 m up at the body centre (above the 1.4 m roof), 30 m, 1 deg."""
    import math
    c = json.load(open(course_path))
    run_id = run_id or "eval-" + c["name"].replace("_", "-")
    env_id = env_id or "eval-" + c["name"]
    big = c.get("car") == "big-car"
    try:
        call("run_manifest_duplicate", {"manifestId": "onboarding", "newManifestId": run_id, "name": "Eval: " + c["name"]})
    except RuntimeError as e:
        print("  (duplicate:", str(e)[:120], ")")
    m = call("run_manifest_get", {"manifestId": run_id})["manifest"]
    rev = m.get("revision")
    sx, sy, yaw = c["start"]
    ahead = 0.75 if big else 0.093454                     # base_link is this far ahead of the rear axle
    bx, by = sx + ahead * math.cos(yaw), sy + ahead * math.sin(yaw)
    m["environment"] = {"id": env_id, "expectedHash": None}
    v = m["initialState"]["vehicles"][0]
    v["type"] = "big-car" if big else "minicar"
    v["pose"]["position"] = {"x": round(bx, 4), "y": 0, "z": round(-by, 4)}
    v["pose"]["rotation"] = {"x": 0, "y": round(yaw, 6), "z": 0, "order": "XYZ"}
    if big:
        # brake-v1 needs the minicar's contact-dynamics plugin; the big car uses the default plant
        (m.get("controls") or {}).pop("zeroSpeedResponse", None)
        rig = m["sensorRig"]
        rig.pop("inheritance", None)                       # explicit sensors, not the big car's own (3D lidar, camera)
        sensors = []
        for sen in rig["sensors"]:
            sen = dict(sen); sen.pop("inheritedFrom", None)
            if sen["id"] == "lidar":
                sen["pose"] = {"position": {"x": 0, "y": 0, "z": 1.5}, "rotation": {"x": 0, "y": 0, "z": 0, "order": "XYZ"}}
                sen["calibration"] = dict(sen["calibration"], range=30, azimuth={"startDeg": -180, "endDeg": 180, "stepDeg": 1})
            elif sen["id"] == "imu":
                sen["pose"] = {"position": {"x": 0, "y": 0, "z": 0.5}, "rotation": {"x": 0, "y": 0, "z": 0, "order": "XYZ"}}
            elif sen["id"] == "odo":
                sen["pose"] = {"position": {"x": 0, "y": 0, "z": 0.25}, "rotation": {"x": 0, "y": 0, "z": 0, "order": "XYZ"}}
                sen["calibration"] = dict(sen["calibration"], wheelRadius=0.25, trackWidth=1.1)
            sensors.append(sen)
        rig["sensors"] = sensors
    out = call("run_manifest_update", {"manifestId": run_id, "expectedRevision": rev, "manifest": m})
    val = call("run_manifest_validate", {"manifestId": run_id})
    issues = val.get("issues") or val.get("errors") or []
    print(f"run {run_id}: env {env_id}, car {v['type']}, start ({bx:.2f}, {by:.2f}) yaw {yaw:.2f} | update ok {out.get('ok')} | validate ok {val.get('ok')} {issues if issues else ''}")


if __name__ == "__main__":
    if sys.argv[1] == "build":
        build(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
    elif sys.argv[1] == "run":
        make_run(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
    else:
        print(json.dumps(call(sys.argv[2], json.loads(sys.argv[3]) if len(sys.argv) > 3 else {}), indent=1)[:4000])

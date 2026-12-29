# SST planner on the car: team handoff

This is everything the team needs to run the SST planner on the car: what it does and doesn't do, what each
subteam has to provide, how to start it, how to test it safely, and where it is still weak.

Short version: **`car_drive` plans the path and the speeds. It does not steer the car.** A controls node has to
follow the path it publishes.

---

## 1. What runs where

```
 lidar stack ──occupancy_grid/global──┐
                                      ▼
 localisation ──vehicle/state──▶  car_drive (SST planner)  ──local_path──▶  controls node ──▶ steering, throttle, brake
                                      ▲
 mission / command line ──goal────────┘
```

| piece | owner | job |
|---|---|---|
| lidar stack (`virtual-rgbd-sensor`, `zenoh_protobuf`) | lidar | builds the world map of obstacles |
| localisation | localisation | where the car is: rear-axle pose, speed, steering |
| **`car_drive`** | planner (Andre) | **where to drive and how fast**: plans around obstacles, slows for corners, stops for safety, backs up when stuck |
| controls node | controls | **how to steer and use the pedals** to follow that path |

### What the planner does

- **SST** (the `sst_planner` crate) grows a tree of drivable motions for the car's bicycle model and keeps the best
  route to the goal, replanning as the map changes.
- **Commitment:** the car drives about 2 s of fixed path while SST keeps improving the route ahead. If a new map
  blocks the committed part, it cuts it short and replans while driving.
- **Speed optimizer:** the fastest speed along the path that still corners within the car's limits, stops at the end,
  and can always stop inside space the lidar has seen free.
- **Safety checks**, every tick: unknown space counts as an obstacle. If the path ahead can't be proven clear at its
  speed, it slows down, and if no speed works, it brakes. Near obstacles the margin grows with speed.
- **Stuck rules:** if it is stuck (braked, too close, no route), it backs up along its own track and replans.
- **Shortcuts:** loops and wiggles in the path are replaced by straight lines where the known free space allows.

### What the planner does not do

- **It does not steer or drive the car.** It sends no actuator commands. The repo also has a steering controller
  (`mpc.rs`, see section 7). It drove the simulator, but on the car it only feeds the safety check's prediction of
  where the car will be.
- It does not plan reversing manoeuvres (no three-point turns). Reversing only happens when it backs up to get unstuck.
- It does not handle moving obstacles.

---

## 2. Topics (cev-interfaces, `planning.proto`, commit 96c8774)

Units are SI and angles are radians. World frame: x east, y north, heading counter-clockwise from +x.

| | topic | message | details |
|---|---|---|---|
| in | `cev/sensors/lidar/occupancy_grid/global` | `OccupancyGrid` | nav2 costs. Only **254** (lethal) counts as an obstacle, **255** is unknown, 0–253 are free (the planner adds the car's size itself) |
| in | `cev/vehicle/state` | `VehicleState` | **rear-axle** pose in the **same world frame as the map**, speed (negative in reverse), front-wheel angle |
| in | `cev/planning/goal` | `Goal` | target position and tolerance. Heading is ignored. Or use `--goal x,y` |
| out | `cev/planning/local_path` | `Path` | **what to drive now**: starts at the car, points 5 cm apart, each with pose, `speed_mps`, `steering_rad` and `time_s`. Sent on every new vehicle state |
| out | `cev/planning/global_path` | `Path` | the whole current plan to the goal, twice a second. For display only |
| out | `cev/planning/status` | `PlannerStatus` | `FOLLOW`, `REPLAN` (no route to the goal yet, driving slowly), `STOP` + reason, `DONE` |

`occupancy_grid/diff` is not used. The full grid arrives with each diff anyway (both at 1 Hz), and `car_drive`
compares consecutive grids itself, so a dropped diff can't break its map.

---

## 3. The contract with the controls node

The controls node only has to **track** `local_path`. Planning, obstacle avoidance and speed choice are already done.

Every `local_path`:
- **is drivable as-is.** Each point comes from the car's own model with its steering angle, steering rate,
  acceleration and cornering limits.
- **carries the speed to drive** at every point, already slowed for corners, stops and safety.
- **carries the planned steering angle** at every point, which works well as feed-forward.

Rules:

| what you see in `local_path` | what to do |
|---|---|
| normal path, positive speeds | follow it and drive each point's `speed_mps` |
| **all speeds 0** | **brake now** (the safety check could not prove the path ahead clear) |
| negative speeds | reverse along the path (it is backing up to get unstuck) |
| a single point with speed 0 | hold still (waiting for data, or at the goal) |
| **no new path for 0.5 s** | **brake** (planner crashed, stuck, or messages lost) |

Any standard tracker works: pure pursuit plus a speed loop, Stanley, or MPC. Using each point's `steering_rad` as
feed-forward and adding a correction for sideways and heading error tracks best. That's what our reference
controller does (section 7).

---

## 4. What each subteam needs to do before driving

**Controls**
- A node that follows `local_path` by the rules in section 3. This is the critical path: without it nothing moves.
  If you don't have a tracker yet, the reference controller in section 7 can be turned into one.
- Keep its own "no path" timeout at 0.5 s or less.

**Localisation**
- Publish `cev/vehicle/state`: the **rear axle** (not the body centre), in the **same world frame the lidar stack
  builds its map in**, with speed and steering.

**Lidar**
- Run `zenoh_protobuf` from `virtual-rgbd-sensor` **origin/main** (commit 697c667 or later). The older
  `zenoh_wrapper` publishes on other topics in its own format, and `car_drive` can't read that.
- Check that a **0.7 m cone** shows up as lethal (254) in the global grid from 5–10 m away.
- The map covers **±50 m** around its origin (`config.yaml`). The whole course must fit inside it: outside, everything
  is unknown and the car stays parked.

**Car team**
- Measure the car: length, width, wheelbase, rear axle to back bumper, max steering angle and rate, max acceleration,
  and **max braking**. They become command-line flags (section 5). Until then the planner uses the simulator car's
  values. Braking matters most: it sets every stopping distance.
- Measure, roughly, the **delay** from a new path to the car reacting. It sets `--delay`.

**Planner (Andre)**
- Push the code (branch `CEVTest`), build `car_drive` on the car, and plug in the measured numbers.

---

## 5. Build and start

```bash
cd SSTPlannerRust/sim_drive
cargo build --release --bin car_drive      # Rust 1.85+, internet on the first build (it fetches cev-interfaces and zenoh)

./target/release/car_drive --max-speed 2 --goal 20,0 --delay 0.15 \
    --length 2.69 --width 1.24 --wheelbase 1.245 --rear-overhang 0.60 \
    --max-steer 0.6 --max-steer-rate 1.5 --max-accel 3.5 --max-brake 6.0
```

**The car numbers above are the simulator car's. Replace them with the measured ones.** At start-up `car_drive`
prints the car it is using, and warns if any value is still the simulator's.

| flag | unit | meaning | default |
|---|---|---|---|
| `--max-speed` | m/s | top speed (warns above 5) | 5 |
| `--goal x,y`, `--goal-tol` | m | goal in world coordinates, and how close counts | from `cev/planning/goal`, 1.0 |
| `--delay` | s | time from a published path to the car reacting | 0.15 |
| `--length`, `--width` | m | body, bumper to bumper and side to side, without mirrors | 2.69, 1.24 |
| `--wheelbase` | m | front axle to rear axle | 1.245 |
| `--rear-overhang` | m | rear axle to the back of the body | 0.60 |
| `--max-steer` | rad | largest front-wheel angle (0.6 rad = 34°) | 0.6 |
| `--max-steer-rate` | rad/s | how fast the front wheels can turn | 1.5 |
| `--max-accel`, `--max-brake` | m/s² | hardest acceleration and braking | 3.5, 6.0 |
| `--area x0,y0,x1,y1`, `--margin` | m | planning window (default: box around car and goal + 15 m) | |

Zenoh uses peer mode with the default config, like the lidar stack. To use a router instead, set
`CEV_ZENOH_ENDPOINT=tcp/<ip>:7447`.

Ctrl-C stops it. Before exiting it publishes one stopped path and a `STOP` status.

---

## 6. Test procedure

1. **E-stop in hand**, someone watching the controls, a clear runout past the course.
2. **Frame check.** Car parked, goal 5 m straight ahead. `global_path` must start at the rear axle and point forward.
   If not, the pose and the map aren't in the same frame.
3. **Stop checks**, car held or on blocks:
   - kill the state publisher: a stopped path within 0.5 s, status "vehicle/state is stale"
   - kill the lidar stack: stopped within 5 s, status "occupancy grid is stale"
4. **Cone check.** One cone 5–10 m ahead appears as lethal in the grid.
5. **2 m/s** on the course. It waits about 2 s after the goal arrives while SST plans. That's normal.
6. **3 m/s, then 5 m/s**, only if the previous run tracked the path and braked where expected.

During runs, watch the once-a-second log line: `slowed / braked / retreats / escapes`. Many brakes at a standstill
usually mean the lidar can't see the space near the car (it ignores returns within 1.5 m).

---

## 7. Reference controller (the simulator's controls)

In the simulator `sim_drive` was perception, planner and controls in one program. The controls part is plain Rust
with no Zenoh, so the controls team can reuse it:

| file | what it does |
|---|---|
| `SSTPlannerRust/src/mpc.rs` | steering MPC: looks 1.5 s ahead and picks the steering that keeps sideways, heading and steering errors small (explained at the top of the file) |
| `sim_drive/src/pursuit.rs` | the path's steering as feed-forward plus offset and heading correction, and the speed to drive from the path; also classic pure pursuit |
| `SSTPlannerRust/src/delay.rs` | delay compensation: predicts where the car will be when a command takes effect |

How the simulator used them each tick:
1. predict the car's pose `--delay` seconds ahead
2. steering = MPC on the path from that pose, clamped to what the car can do at its speed
3. speed = the path's speed near the car, cut by the safety checks
4. send (speed, steering) to the car

These are a reference, not part of the planner's contract. Any tracker that follows section 3 is fine.

---

## 8. Test results so far

| test | result |
|---|---|
| browser simulator, cone course, 5 m/s | goal reached, median 2 cm from the planned path |
| `car_drive` over the real topics against a simulated car stack (200 ms lag, 20% of paths dropped), cones / road / rooms, today's build | goal reached 15/15 at 5 m/s top speed: cones about 16 s, road 31–42 s, rooms 42–75 s |
| offline simulator, cone course, 5 m/s, 10 runs | 10/10 goal, median 16 s, one retreat every five runs |

**None of this has run on hardware yet.** The first car test is the first real one.

---

## 9. Weak spots

**High: measure before driving**
- **Car numbers are the simulator's until passed in.** Wrong braking means wrong stopping distances.
  Pass the measured flags and check the start-up line.
- **The car's command delay is unknown.** In the browser simulator a wrong delay (0.25 s against a real 0.07 s)
  caused most of the tracking error. Start at 0.15, measure, then set it.

**Medium: known behaviour to expect**
- **Unknown space is planned as free.** Early on it can head for a gap it hasn't seen. When the cones appear it
  replans, and sometimes it brakes in front of the gap and backs up. That's recovery, not a fault.
- **Forward-only planning.** To turn around it drives a loop. In tight spaces it backs up along its own track
  instead. No three-point turns. Lay the course out so it never has to turn around.
- **Unexpected stops throw it off the path.** If the car stops without being told to (controller timeout, lost
  messages), the plan keeps going ahead of it and the car merges back from up to a metre off. Re-anchoring the plan
  after such a stop is not built yet.
- **A retreat can stall.** If it wants to back up but reversing would enter unknown space, it waits (once for 28 s
  in the simulator). If it sits in STOP for more than 10 s, stop it, move the car to open space, and restart.

**Low**
- **The map updates once a second**, so a new obstacle reaches the planner up to 1 s late: 5 m or more at 5 m/s.
  The safety check still stops at the edge of known free space. No moving obstacles in the course.
- **Lidar blind zone and map size:** returns within 1.5 m are ignored, and the map covers ±50 m.
- **Runs vary.** SST is randomised, so runs on the same course take different lines. In the hardest simulator
  course at high speed, about 1 run in 10 slid into a wall under heavy lag. Stay at 5 m/s or below.

---

## 10. More detail

- `sim_drive/RUN_ON_CAR.md`: the same commands and checks, in more depth
- `sim_drive/src/bin/car_drive.rs`: the car program (topics, stop rules)
- `sim_drive/src/driver.rs`: the shared planner/safety loop used by both the simulator and the car
- Planner questions: Andre

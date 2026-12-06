# Running the SST planner on the car (`car_drive`)

`car_drive` is the same driver as `sim_drive` (SST planner, commitment, speed optimizer, safety checks,
retreat/escape; all in `src/driver.rs`), connected to the car's topics instead of the simulator.
**It only publishes paths.** The controls node follows `cev/planning/local_path`.

## Topics (cev-interfaces, planning.proto from PR #5, rev 96c8774)

| direction | topic | message | notes |
|---|---|---|---|
| in | `cev/sensors/lidar/occupancy_grid/global` | `OccupancyGrid` | from `virtual-rgbd-sensor`'s `zenoh_protobuf` (origin/main), 1 Hz. Only 254 (lethal) is an obstacle; 255 is unknown; 0–253 are free (our planner adds the car's footprint and margin itself, so nav2's inflation would count the car twice) |
| in | `cev/vehicle/state` | `VehicleState` | rear-axle pose in the **same world frame as the grid**, speed (negative = reverse), steering |
| in | `cev/planning/goal` | `Goal` | position + tolerance; heading is ignored. Or pass `--goal x,y` instead |
| out | `cev/planning/local_path` | `Path` | what to drive now, starting at the car, points 5 cm apart, speeds already safety-checked. Published on every new vehicle state |
| out | `cev/planning/global_path` | `Path` | the whole current plan (2 Hz), for display |
| out | `cev/planning/status` | `PlannerStatus` | FOLLOW / REPLAN (no route to the goal yet, crawling) / STOP (+ reason) / DONE |

`occupancy_grid/diff` is not used: the full grid arrives together with each diff (both at 1 Hz), and
`car_drive` compares consecutive grids itself, so a dropped diff can't corrupt its map.

**What the controller must do with `local_path`:** follow it, and drive each point's `speed_mps`.
- All speeds 0 means brake now. This happens when the safety check can't prove the path ahead is clear.
- Negative speeds mean reverse (retreat or escape).
- A single point with speed 0 means hold still (waiting, or at the goal).
- If no new `local_path` arrives for about 0.5 s, the controller should brake. `car_drive` publishes at the vehicle-state rate.

## Build & start

```bash
cd SSTPlannerRust/sim_drive
cargo build --release --bin car_drive        # first build downloads cev-interfaces + zenoh
./target/release/car_drive --max-speed 2 --goal 20,0 --delay 0.15 \
    --length 2.69 --width 1.24 --wheelbase 1.245 --rear-overhang 0.60 \
    --max-steer 0.6 --max-steer-rate 1.5 --max-accel 3.5 --max-brake 6.0
# (those car numbers are the SIMULATOR car's: replace them with the measured ones)
# leave out --goal to wait for cev/planning/goal
```

The car's numbers (all optional; anything left out keeps the simulator car's value, and the start-up line warns):

| flag | unit | what |
|---|---|---|
| `--length`, `--width` | m | body, bumper to bumper and side to side, without mirrors |
| `--wheelbase` | m | front axle to rear axle |
| `--rear-overhang` | m | rear axle to the back of the body |
| `--max-steer` | rad | largest front-wheel angle (0.6 = 34°) |
| `--max-steer-rate` | rad/s | how fast the front wheels can turn |
| `--max-accel`, `--max-brake` | m/s² | hardest acceleration and braking (braking sets every stopping distance) |

Options:
- `--max-speed 5`: top speed in m/s (5 by default). It prints a warning above 5.
- `--goal x,y` and `--goal-tol 1.0`: the goal in world coordinates, in metres.
- `--area x0,y0,x1,y1`: the planning window. By default it's the box around the car and the goal plus `--margin 15` m on every side. The edge of the window counts as a wall, and anything outside it is ignored. Use `--area` if the course is big or awkwardly shaped.
- `--delay 0.15`: how long from a published path to the car acting on it, in seconds (default 0.15). Used for delay compensation and stopping distances. In the browser sim a wrong value (0.25 against a real 0.07) caused most of the tracking error, so measure it on the car.
- Zenoh: by default it uses peer mode with the default config, the same as the lidar stack. Set `CEV_ZENOH_ENDPOINT=tcp/<ip>:7447` to connect as a client of a router instead.

Ctrl-C stops it. Before exiting it publishes one last stopped path and a STOP status.

## Safety checklist (first outing)

1. **E-stop in hand, someone at the controls**, and a clear runout past the course.
2. Start with `--max-speed 2`, then 3, then 5.
3. Check the frames before driving. Put the car somewhere known, run `car_drive` with a goal 5 m straight ahead, and watch `global_path` in the viewer. It should start at the rear axle and point the right way. If it doesn't, the pose or the grid isn't in the frame we assume: the world frame, x east, y north, heading counter-clockwise from +x.
4. Check the stop rules with the car on blocks or held. Kill the state publisher and `car_drive` should publish a stopped path within 0.5 s, with STOP "vehicle/state is stale". Kill the lidar stack and it should stop within 5 s ("occupancy grid is stale").
5. The car waits about 2 s after a goal arrives while SST plans. That's expected.
6. Watch the 1 Hz log line: `slowed / braked / retreats / escapes`. Many brakes at standstill usually mean the lidar can't see the ground near the car. The disc around the car (about 2.2 m from the body centre) counts as known, and the lidar stack ignores returns within 1.5 m.

## Things that differ from the simulator (risks)

- **Stay inside the lidar stack's map:** `global_width/height: 100`, origin -50,-50 in its `config.yaml`, which is ±50 m around the world origin. Outside it everything is unknown, so the safety check keeps the car parked. Lay the course out within that box, or make the map bigger. A bigger map costs more: we copy the grid at 1 Hz.

- **Speed control is the controls node's job.** In the sim, our MPC steered and set the speed. Here we only publish speeds along the path, so how well the car tracks them depends on that controller. The planner plans with 0.5 m of margin and the safety check uses 0.1 m.
- **Delay:** the safety checks predict where the car will be after `--delay`. If the real delay (path, then controller, then actuators) is longer, raise `--delay`.
- **Cone height:** traffic cones are about 0.7 m tall. Before driving, put one cone 5–10 m in front of the car and check that it shows up as lethal (254) in `occupancy_grid/global`. In the simulator, cones lower than the 2D lidar's mounting height were invisible and the car stayed parked: it was blind, and the safety check did its job.
- **Lidar blind zone:** the stack ignores returns within 1.5 m (`min_distance`). Cones closer than that never get marked. The planner sees them from further away first, so this only matters if something appears right next to the car.
- **The map is 1 Hz,** so new obstacles reach the planner up to 1 s late, plus the lidar stack's own latency. At 5 m/s that's 5 m or more. The safety check stops at the edge of *known* free space, so unknown space is safe. But a cone the lidar sees late is seen late.

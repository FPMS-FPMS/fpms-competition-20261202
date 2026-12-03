# fpms_rover2 — the autonomy stack

ROS 2 **Humble** only. Domain 20.

    bash ~/fpms_brain/reanchor.sh        # must print ANCHOR OK; rover in the box
    cd ~/fpms_rover2
    python3 run_mission.py               # pre-flight only, drives nothing
    python3 run_mission.py --plan        # + solve and print the route
    python3 run_mission.py --run         # drive it
    python3 test/test_stack.py           # 55 checks, no hardware needed

## What it does

Drive from HOME to a fixed coordinate, around an obstacle that may be
anywhere, spray it, and come back along the same path with every sign
flipped.

    TURN 1   one strong rotation
    MOVE 1   straight, past the obstacle
    TURN 2   one strong rotation, onto the bearing to the target
    MOVE 2   straight, stopping 462 mm short
    CONFIRM  the camera must see it before the pump runs
    SPRAY    3000 ms through waterd
    RETURN   the outbound legs, reversed, + made −

## Layout

| file | what it owns | imports ROS? |
|---|---|---|
| `geometry.py` | body + arena dimensions, angles. One source of truth. | no |
| `planner.py` | shortest two-turn route, obstacle anywhere | no |
| `estimator.py` | scan matching, sensor fusion, pose | no |
| `safety.py` | corridor, floor, turn and estop guards | no |
| `motion.py` | strong turn, straight drive | no |
| `mission.py` | the sequence | no |
| `ros_node.py` | **the only file that imports rclpy** | yes |

Everything above `ros_node.py` is pure Python, which is why a collision can
be a regression test instead of a comment. `test/test_stack.py` runs on a
laptop with no robot.

## What each sensor is used for, and why only that

| sensor | used for | measured |
|---|---|---|
| LiDAR rotation | **the** heading source | 0.09° on a 1.05° bin |
| LiDAR position | *nothing* | invented ~800 mm of error here |
| LiDAR range to one cluster | leg distance, landmark fix | M2 to 9 mm from 205 mm |
| IMU gyro | **gate only** — stops a scan match aliasing | under-reads ~4×, scale learned online |
| Wheel encoders | distance, per-direction scale | 0.75–1.35 real mm per wheel mm |
| Camera | **veto only** on spraying, bearing cross-check | ±30° FOV, no range |

No yaw source on this rover has ever survived a measurement — the fused yaw
under-read 1.60× *and* was sign-inverted, and odometry theta was once frozen
at exactly 0.0 across 139° of real turning. That is why the gyro is a gate
and not an answer.

## Why Nav2's planner is not here

Nav2's A* was kept in the old build and worked. It is dropped here because
the route shape is *fixed at two legs*, so a dense grid path has to be
reduced to two corners anyway — and the reduction step was where the
`STATUS_ABORTED` goal-in-inflation failures lived. `planner.solve()` searches
the one free parameter a two-leg path has (the elbow) and returns the
shortest that clears. Nav2 can still be run alongside for costmap
visualisation; if it is, give it the **footprint polygon** from
`geometry.footprint_m()`, never `robot_radius`.

## Three things that will bite

1. **`/estop` latches true forever** and looks exactly like a flat battery.
   `ros2 topic echo /estop --once` — any output at all means latched.
   `sudo systemctl restart fpms-cored.service`. Check this *before* touching
   turn tuning.
2. **The forward arc drops ~33% of its returns.** Any "confirm over N scans"
   logic must use a rolling window. Consecutive is defeatable and reads as
   protected while doing nothing.
3. **An obstacle within 320 mm of the target cannot be told apart from the
   target** and is dropped from planning. `solve()` says so out loud when it
   happens. The drive-time floor guard is what covers that case.

## Ground truth that must not be re-derived

- M2 is `(842.5, 1357.5)`, M1 is `(412.5, 1357.5)`. Verified to 9 mm. An
  apparent ~255 mm offset measured from 940 mm is a range artefact.
- Body: front 200, back 120, left 130, right 130 mm from the scanner.
- Turn rates, duty → deg/s: 50 → 77.8, 42 → 36.0, 36 → 12.0. Below 30 the
  wheels do not start.

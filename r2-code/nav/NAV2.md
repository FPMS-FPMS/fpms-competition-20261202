# NAV2 — live LiDAR localisation and replanning navigation

Built 2026-08-24 on top of `INTERNATIONALS_ROVER2.py` (md5 `8dc5b4c3`). The
golden build is **not modified**; NAV2 is inserted as an additive block and
every golden code path is still present and still reachable.

**Status: deployed, validated without motion, NOT yet driven.** The motion
calibration in §5 has not been run. Until it is, the LiDAR mount yaw and the
turn sign are assumed, not measured.

---

## 1. What was actually wrong

The handoff hypothesised sparse LiDAR (11–12 points). That is false, and the
direction it points in is a dead end.

**The LiDAR is excellent.** The raw frame carries ~255 returns over a full
360°, ~10 Hz, with a **3 mm median frame-to-frame drift** (p90 15 mm). The
"11–12 points" figure is `S["points"]`, the *arena-filtered obstacle* count
(`scan_points`, golden.py:532) — not what the matcher sees.

The real faults, both structural:

**a. The turn matcher has no translation term.** `lidar_rotation()`
(golden.py:4886) searches for the single angular shift aligning the current
360-bin vector to a latched reference. A skid-steer turn on this chassis also
*moves the body*, and body motion changes ranges in a way no rotation can
explain. The residual exceeds `TURN_V5_MAX_RESID` (450) and the match is
vetoed — the observed `residual 631 > 450` and `ratio 0.75 > 0.70`. Each veto
falls back to the gyro (golden.py:5289), recorded on this rover as wrong in
both scale (~1.6×) and sign. That is "did not turn enough, then overshot by a
lot".

**b. Position is never measured at all.** `_p5_odom["x"]`/`["y"]` are only
ever integrated from `get_motion_data()` (golden.py:1094) and are **never**
assigned from any LiDAR quantity anywhere in the 5 587-line file. Worse,
`_simple_home` returns by replaying `_sr_meta` in reverse, so outbound error
is *reproduced* rather than corrected. That is "it hit the obstacle coming
back".

No amount of turn tuning fixes (b). It needs position feedback.

---

## 2. What NAV2 does

Scan-to-**map** matching. Translation is a free parameter, so chassis motion
is measured rather than vetoed, and x, y and theta are all observed.

A likelihood field (Gaussian of distance-to-nearest-map-point, precomputed by
a distance transform) is scored under the transformed scan; a three-stage
coarse-to-fine search over (x, y, theta) finds the pose. Then, every step:

1. measure the pose from the LiDAR
2. rebuild the costmap from the **live** scan, placed by that measured pose
3. replan the whole path to the goal
4. commit to **one short pulse** of motion
5. stop, settle, measure again

The path is a consequence of what the rover can see now, not a script decided
before it set off.

### Why pulses

This chassis has no usable slow speed. golden.py:5046 records the measured
cliff: **duty 24 → ~205 mm/s, duty 22 → ~21 mm/s** — 10× for two counts,
because the deadzone sits at ~22. "Slow" cannot come from lowering duty; it
comes from driving above the deadzone briefly and stopping. Pulsing also makes
measurement honest — the scan is only trustworthy stationary.

Effective speed ≈ 40–60 mm/s.

---

## 3. Measured performance (all real hardware, no motion)

| Property | Result |
|---|---|
| Repeatability, 1σ | **1.1 mm x, 0.7 mm y, 0.00°** |
| Live endpoint repeatability | ~1.5 mm over three consecutive fixes |
| Recovery from a bad prior | ±280 mm, ±20° → converges to <2 mm |
| Global relocalisation | ±700 mm, ±90° window → correct pose |
| Discrimination | 100 mm error scores 65% of truth; 200 mm → 30%; 10° → 44% |
| **Robustness to scene change** | localising a fresh scan against a **25-min-old map**, after an object ~430 mm away was removed (9 bearings moved up to 696 mm): **6 mm error**, inlier 0.973 |
| Fix time | 55 ms |
| Map | 254 points, 2.6 m radius (phase6 caps range at `MAX_LIDAR_MM`) |

### Closed-loop simulation

Ray-cast synthetic scans from the real map, driving a chassis deliberately
mismodelled — **65% of assumed speed, 75% of assumed turn rate, +1.5°/pulse
veer**, plus noise. Open loop cannot survive that.

| Case | Result |
|---|---|
| Short hop (sign check) | arrived, estimator error 3 mm |
| Across the arena (needs a real turn) | arrived, 3 mm |
| HOME → M2 | arrived, 1 mm |
| M2 → HOME (the leg that fails today) | arrived, 3 mm |
| HOME → M2 around an unplanned obstacle | arrived, 7 mm |
| **Same leg, open loop (phase6's method)** | **299–334 mm from the goal** |

---

## 4. Geometry findings

**M1 (90, 1110) is not a legal robot pose.** x = 90 puts the centre 90 mm from
the x = 0 wall, but `ROBOT_RADIUS` is 115. The rover physically cannot centre
on M1 without overhanging the arena edge by 25 mm. NAV2 relocates to
(112, 1088), 32 mm away, and says so. phase6 drives at it regardless.

**M2 (880, 1075) is legal but only just** — 5 mm inside the x = 1000 wall.
Walls therefore get a smaller inflation (`WALL_CLEAR_MM = ROBOT_R`) than
measured obstacles (`INFLATE_MM = ROBOT_R + 35`): the arena edge is exact
geometry and carries no error, an obstacle position is inferred from a scan
and does. A goal that is legal as a *coordinate* is never lost to grid-cell
rounding.

**An object sat in the HOME→M2 corridor at (867–935, 578–624) at 21:27 and
was gone by 21:50.** If that is the obstacle the rover kept hitting, it has
moved. NAV2 replans around whatever is actually there each step, so it does
not need to know in advance.

---

## 5. NOT YET DONE — needs the operator

Nothing below has been run. All of it moves the rover.

1. **Put the rover in the start box.** The map is anchored on the assertion
   "the rover is at HOME facing +Y". That assertion is currently *unverified* —
   the previous session left it at roughly (687, 254). phase6 makes the same
   assertion implicitly on every restart and never checks it; NAV2 at least
   says so in the endpoint response.

2. **`POST /api/nav2/calib`** — the only way to resolve two unknowns:
   - **the LiDAR mount yaw.** The scan contract says bin 0 is straight ahead
     (golden.py:5462). *Nothing has ever checked that against the direction
     the chassis actually travels.* If the sensor is mounted rotated, every
     heading command inherits the error. Driving forward and measuring which
     way the rover went is the only honest test.
   - **the turn sign.** `sign_ok: false` in the response would mean a +1 pulse
     turns theta negative and every turn is backwards.

   It also measures mm/ms, deg/ms, and `centre_shift_mm` — how far the sensor
   moves during a turn that should be in place, i.e. the LiDAR's offset from
   the turning centre.

3. Then a short `goto`, then the full M2 round trip.

---

## 6. Using it

Read-only, safe at any time:
```bash
curl -s localhost:8085/api/nav2/status
curl -sX POST localhost:8085/api/nav2/map -H 'Content-Type: application/json' -d '{}'
curl -s localhost:8085/api/nav2/pose
curl -s 'localhost:8085/api/nav2/pose?wide=1'      # global relocalisation
curl -s 'localhost:8085/api/nav2/plan?target=m2'   # path preview, no motion
```

Motion. **Every one of these needs `confirm: "area-clear"` in the body** —
the operator rule expressed where it cannot be forgotten:
```bash
curl -sX POST localhost:8085/api/nav2/calib -H 'Content-Type: application/json' \
     -d '{"confirm":"area-clear","forward_ms":200,"turn_ms":250}'

curl -sX POST localhost:8085/api/nav2/goto -H 'Content-Type: application/json' \
     -d '{"confirm":"area-clear","target":"m2","step_mm":60}'

curl -sX POST localhost:8085/api/nav2/stop
```

`goto` also accepts `x`/`y`, `step_mm` (20–120) and `max_steps`. It honours
`stop_requested`, so the dashboard STOP button works on it too.

The measured pose is written into `_p5_odom`, so the existing dashboard map
shows where the rover **actually is** rather than where dead reckoning guessed.

---

## 7. Files and reverting

```
~/nav/tools/fpms_localise.py    likelihood-field scan-to-map matching
~/nav/tools/fpms_nav2.py        costmap, A*, goal resolution, step controller
~/nav/tools/nav2_block.py       the block inserted into phase6
~/nav/tools/patch_nav2.py       generator; verifies golden md5 and refuses otherwise
~/nav/tools/deploy_nav2.sh      deploy with automatic rollback
~/nav/tools/test_localise.py    offline localiser validation (no motion)
~/nav/tools/test_nav2_sim.py    closed-loop simulation (no motion)
~/nav/tools/lidar_capture.py    capture raw frames from the MQTT republish
~/nav/data/*.jsonl              captured scans
~/fpms_phase6_nav2.py           the generated build (md5 changes with the block)
```

Revert to golden in one command:
```bash
sudo systemctl stop fpms-phase6 && cp ~/INTERNATIONALS_ROVER2.py ~/fpms_phase6_run.py && sudo systemctl start fpms-phase6
```

`patch_nav2.py` refuses to run unless the base is exactly `8dc5b4c3`, checks
the result compiles, and verifies no definition landed after `app.run()` —
this file has been bitten by that before (`_mission_queue`).

---

## 8. Honest limits

- **Not yet driven.** Every motion number in §3 comes from simulation or from
  a stationary rover. The mount yaw and turn sign are assumed.
- The simulation used world == map, so it does **not** exercise shadowing or
  map growth. The 25-minute staleness test is real, but it was taken from one
  vantage point.
- Map growth (`grow_map`) is on and gated at inlier ≥ 0.75. It has never run
  during real motion. If a fix is confidently wrong, the map absorbs bad
  points permanently — that is the classic silent SLAM failure. Watch
  `map_points` in `/api/nav2/status`; if it climbs fast, turn growth off.
- The map is a 2.6 m radius view because phase6 drops longer returns at parse
  time. Enough here; it would not be in a large hall.
- `stop_bot()` still returns before the code that zeroes the motors
  (golden.py:1291) and there is still **no hardware motor stop**. NAV2 works
  around this by bounding every pulse by duration, so a pulse ends on its own
  even if nothing tells it to.

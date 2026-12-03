# Rover 2 — handover report for future agents

Written 2026-11-13 by the "WORKING R2" Claude session, after the operator said: *"It's perfect… Rover 2 has been
AMAZING."* **Updated 2026-11-15** (refill pump fixed in software, M2 aim closed-loop, M1 aim by what it sees, curved way
home). This is the state that earned that, how it works, what broke on the way, and how each problem was fixed.
Read it before touching Rover 2. The detailed trap log lives in memory: `~/.claude/projects/-home-aryan/memory/rover2-known-traps.md`.

---

## 1. Current state (proven on the rover, 2026-11-15)

| Thing | State | Proof |
|---|---|---|
| **M2** (green tree) | Around the obstacle, leg 2 re-aimed from the live pose, **final aim closed on a FRESH live pose** (re-turns while >2° off, re-aims after the move in), stops ~200 mm off, sprays 3 s, **curved reverse home onto the HOME axis** | 11-15 17:54 + 17:58: caught a −4.5° and a −2.8° error, "AT SPRAY" −0.6° / −0.7°; home 2–53 mm all day |
| **M1** (potted plant) | Turn on the spot, straight, one curve, stop 400 mm short; **aim = camera if it names the plant > LiDAR cluster > position + 8° right**; 80 mm creep, spray, reverse home | 11-15: camera-named aim hit (16:36), position+8° hit (17:34, "perfect"); home 13–33 mm |
| **Refill** | Turn 90° left, 293 mm to the bowl, **kick-start pump** (fw v8.8), back out exactly what it drove, square the leg, turn back, close onto HOME | 11-15 auto-refills 16:01, 17:18, 17:55 all "ran, water came in"; ends 3–27 mm on HOME |
| **Auto-refill** | Starts by itself after every 3rd spray; never pumps less than 1 s at full power; retries once if the pump pin was never seen ON | Every 3rd spray all day 11-15 |
| **Boot** | Boots from eMMC, joins FPMS_Net, dashboard connects, tube to lowest, self-heal watching | Reboot test 2026-11-11; self-heal clock fix 11-13 (re-check on next boot) |
| **Email video** | Every mission email links a video of Rover 1's full dashboard, streamed to SkyWatch (not kept on the laptop) | M2 20:36 + M1 20:47 + R1 M3 20:40 streamed; report carried the link |

**Saved:** rover git tag **`ROVER2-SAVE-20261115`** (commit `d2ee20e`; repo root is `~` on the rover; previous: `ROVER2-SAVE-20261113`). Backup folder `~/Rover2-SAVE-20261113`
on the laptop, plus a copy on `/mnt/fpms-store/rover-saves/`. SkyWatch is on git `~/fpms-skywatch`, deployed worker version `ae3f0c3c` or later.

---

## 2. System map

**Rover 2**: Orange Pi 5B, Ubuntu + ROS 2 **Humble**, **domain 20**. Reach it with `ssh ubuntu@192.168.137.18` (key auth).
Root filesystem on **eMMC** (`/dev/mmcblk0p2`); the SD card is only a fallback. The board has **no RTC**: the clock jumps ~19 h at boot sync.
**Rover 1** is a different machine (`ubuntu@192.168.137.60`, domain 21), owned by another Claude session ("CURRENT R1"). **Only fix Rover 2.**

**Network**: rovers use **FPMS_Net only** (laptop hotspot on `ap0`, channel 1, 2.4 GHz). The laptop's own Wi-Fi must be
**RUCHNIK_EXT on channel 1 (2.4 GHz)**. On the 5 GHz network, FPMS_Net starves, because the QCA6174 cannot host a 5 GHz AP.

**Laptop pieces:**
- **Cortex** (operator dashboard), backend at `/usr/local/lib/fpms/cortex/backend`, staging in `~/fpms-dev/cortex-rover/backend`.
  - Rover 2 logic lives in `panel_mission.py`: mission start, STOP, sensor dispatch, auto-refill, and the spray count in `~/.local/state/fpms/r2_spray_count.json`.
  - API: `POST localhost:8770/api/action {"panel":"mission","action":"start","params":{"mode":"go|m1|refill|firewall"}}`.
  - Other actions: `stop`, `autorefill {on}`, `shutdown {confirm:"SHUTDOWN"}`.
  - Mission logs: `~/.local/state/fpms-missions/<date>-<time>-<mode>.log`.
  - Restart with `systemctl --user restart fpms-cortex-backend`. Only do it when no mission is running, and tell the Rover 1 session first, because it shares Cortex.
- **Preflight**: `python3 ~/fpms-dev/cortex-rover/tools/r2_preflight.py` (26 checks).
- **Run recorder**: `~/fpms-replays/run_recorder.py` (user service `fpms-run-recorder`). It films Cortex's Map tab during any mission and streams it to SkyWatch.
- **SkyWatch** (Cloudflare Worker, free plan, no R2): `~/fpms-skywatch/edge/worker`. Deploy with `npx wrangler deploy` (uses `wrangler.toml`).
  The Rover 2 uplink `agent/r2_uplink.py` (service `fpms-r2-uplink`) sends live state and mission reports, which become emails.

**Key rover services**:

| Service | Job |
|---|---|
| `fpms-lidar-ros` | LiDAR `/scan_lidar` |
| `fpms-stm32-bridge` | Motor board, `/odom`, servos `/servo_s1..s4` |
| `fpms-pose` | **Live pose** |
| `fpms-waterd` | Water ESP32, HTTP on `:8087` |
| `fpms-water-level` | Level estimator, `:8088` |
| `fpms-dashboard` | `:8095`, camera at `/api/camera`, frame at `/api/camera/frame.jpg` |
| `fpms-handshake` | Laptop link |
| `fpms-selfheal` | Restarts silent nodes, as root |
| `fpms-arm-low` | Tube to lowest at boot |
| `fpms-wifi-watchdog` | Fixes the Wi-Fi |

---

## 3. Code map (all on the rover unless noted)

| What | Where | Entry |
|---|---|---|
| M2 mission | `~/m2-flawless/fpms_rover2/` → `scripts/m2_run.py` (outbound runs `run_mission.py` → `fpms_rover2/mission.py`; way home = `retrace_live` in `m2_run.py`) | `~/run-m2step` (plan) / `--go` |
| M2 geometry | `~/m2-flawless/fpms_rover2/fpms_rover2/geometry.py` → `ZONES["M2"] = (815.5, 1370.5)`, HOME `(842.5,157.5)` h90 | |
| Turning / guard | `…/fpms_rover2/motion.py` `StrongTurn.by(…, force=)`, `safety.py` `turn_is_safe` (60 mm body floor) | |
| M1 mission | `~/fpms_rover2/scripts/m1_run.py`, planner `scripts/scurve.py` (`plan_aim`, `CLEAR_MM`, `follow`) | `~/run-m1` (plan) / `--go` |
| M1 venue settings | `~/.fpms_m1_venue` (env, loaded by `~/run-m1`): `M1_X=487 M1_Y=2075 M1_CREEP_MM=80 M1_CLEAR_MM=300 M1_CAM_WFRAC=0 M1_HOME_FWD_MM=0` | |
| Refill | `~/fpms_rover2/scripts/water_refill.py` | `~/run-refill` (pre-flight only) / `--go` |
| Live pose | `~/fpms_rover2/scripts/fpms_pose.py` + `fpms_pose_core.py` → `/fpms/pose/status` (JSON), `/fpms/pose/arena` | reset: `/fpms/pose/reset` `"home"` |
| Self-heal | `~/fpms_rover2/scripts/fpms_selfheal.py` (log `/var/log/fpms-selfheal.log`) | `fpms-selfheal.service` |
| Water firmware | `~/water/pio_water/src/main.cpp` **v8.8** (radio OFF; refill KICK-START; spray soft start; `DEEPSLEEP:<s>`), daemon `~/water/waterd.py` (refill ≤ 8 s = ONE continuous burst) | build `~/water/pio_water/dobuild.sh`; flash: stop `fpms-waterd`, `pio run -t upload --upload-port /dev/serial/by-id/usb-Espressif_…`, start it. Bins `~/water/firmware-v8.*.bin` |
| M1 sensing | `~/fpms_rover2/scripts/m1_sense.py` (LiDAR cluster aims; camera "tall green column" logged only), test `test_m1_sense.py`; frames saved `~/m1_frames/` | |
| Sensor zones (ESP32) | laptop `~/fpms-sensors/zone2/` (config.py holds the Wi-Fi password — never copy it into saves) | |
| Footage (laptop) | `~/fpms-replays/run_recorder.py` (`SkyStream`) + SkyWatch `src/footage.ts` (`FootageStore` DO), `src/r2.ts` (email) | `GET /watch/<id>` |

Handy read-only checks:

```bash
ssh ubuntu@192.168.137.18 'source /opt/ros/humble/setup.bash; export ROS_DOMAIN_ID=20 FASTRTPS_DEFAULT_PROFILES_FILE=/etc/fpms/fastdds_udp_only.xml;
  timeout 8 ros2 topic echo --once --full-length /fpms/pose/status | head -c 300'          # where it thinks it is
ssh ubuntu@192.168.137.18 '~/run-m1; ~/run-m2step; ~/run-refill'                           # plans only, never move
ssh ubuntu@192.168.137.18 'cd ~/fpms_rover2 && python3 scripts/whats_close.py'             # body gaps (needs ROS env)
curl -s http://192.168.137.18:8087/status                                                   # water board
```

---

## 4. How each mission works now (and the constants that matter)

**M2:**
1. Plan a 2-turn route from HOME around the obstacle the LiDAR sees.
2. Turn 1 and leg 1 run on wheels and gyro.
3. **Leg 2 is re-aimed from the live pose at the planned stop** (`LEG2_LIVE`; it is skipped if the live answer is >35° or >300 mm from plan).
4. FINAL: turn to the M2 coordinate with **`force=True`** plus `M2_AIM_BIAS_DEG=-2` (operator: 2° more right). Then **check the aim on a
   FRESH live pose** (`_fresh_live_pose`: a fix made after the rover stopped, ~1.2 s) and re-turn while >`FINAL_AIM_TOL_DEG` 2° off
   (3 tries). Close to `M2_STOP_MM=200` (`FINAL_MAX_MM=350`, `FINAL_MAX_TURN_DEG=60`), check again and re-aim if >3° (≤20°).
   Every run logs `AT SPRAY: M2 … off the aim`.
5. Spray 3 s.
6. Back out the FINAL move, then UNDOCK 150 mm straight back.
7. Way home:
   - If the LiDAR sees a clear straight line to HOME (corridor 220 mm), reverse straight home.
   - Otherwise **one smooth reverse through a single rounded corner** (`SMOOTH_HOME`, r=300, `SMOOTH_FINAL_MM=0`), and since 11-15
     **`HOOK_HOME`**: the last ~180 mm curves onto the HOME axis (arc r250) so it arrives nearly straight; used only if the LiDAR says
     the hook path is no closer to anything than the old one (−10 mm). Elbow corner may use 85 % of the short tree leg.
   - If that fails, fall back to the stop-and-turn legs.
   - Way-home turns are **forced** (`FORCE_HOME_TURNS`). A refused turn backs out 100 mm and retries, up to 3 times.
8. Square up to +90°.
9. M2 waits up to 8 s for the first live pose.

**M1:**
1. Plan from HOME: the smallest left turn whose straight line clears obstacles by `CLEAR_MM` (venue 300, +15 margin), then one gentle curve until M1 is dead ahead.
2. Re-plan after the turn from the live pose ("the line is planned to THAT").
3. Stop 400 mm short and aim, in this order: (a) the YOLO camera NAMES the plant → centre on it (16:36: −21° from the pose, it hit);
   (b) else a **LiDAR cluster** within ±12° / the right range of M1 (`m1_sense.py`, 15:56: the white pot at −6°); (c) else the
   live-pose bearing **+ `M1_POSE_AIM_BIAS_DEG=-8`** (more right; 17:34 hit). The "green column" camera check is LOG ONLY (it found
   the moss balls).
4. Creep 80 mm (fixed), spray 3 s, back out.
5. Reverse along the same path, bending the last 500 mm onto real HOME, then square up.

**Refill:**
1. Turn 90° left (gyro).
2. Raise the arm (S4 → 180), drive forward 293 mm, lower the arm (S4 → 0).
3. Pump: a refill the operator presses pumps **4 s** (`MANUAL_REFILL_S`); an auto refill pumps back the counted sprays (`FPMS_REFILL_ML` from Cortex)
   but **never less than `MIN_PUMP_S` 1.0 s at full power**, plus `RAMP_S` 1.05 s for the firmware's kicks; if the board's pump pin
   was never seen ON it pumps once more (`PUMP_TRIES` 2). The 60 s `pump_reset` (DEEPSLEEP) is OFF by default (`FPMS_PUMP_RESET=1`).
4. **Back out exactly the measured approach.**
5. 6b: square that leg on the live pose. Correct only beyond 40 mm.
6. Turn 90° right to face forward. Ignore a live heading fix more than 6° from the gyro.
7. 7b: closed loop onto HOME. On HOME within 30 mm; re-correct only beyond 40 mm.
8. Prime the spray line for 500 ms.

**Cortex rules (laptop):**
- Auto-refill after `SPRAYS_PER_TANK=3` sprays (Firewall counts 2). A mission start is refused at 3 of 3 until the refill runs.
- The level strip is untrusted, so the spray count decides.
- Zone scheduling: zone 2 → Rover 2; zone 3 → Rover 1; zone 1 → Rover 1, unless it is refilling, empty, has AUTO off or is unreachable (then Rover 2).

---

## 5. Issues met and how they were solved (newest first)

| # | Symptom | Root cause | Fix (tag) |
|---|---|---|---|
| 11-15 a | **M2 sprays a bit LEFT, recurring** (11-13, 11-15 17:41) | The FINAL aim was **open loop**: StrongTurn trusted its own measurement (17:41: 36° at x0.18 of calibration) and `live_pose()` accepts a reading up to **2 s old** while fpms_pose takes no fixes ~0.8 s after a pivot → the post-turn read could be the PRE-turn pose | Closed loop on a **fresh** live pose + re-aim after the move in + `AT SPRAY` log (`d2ee20e`). A −2° bias alone did not fix it |
| 11-15 b | **Refill pump silent** (pin ON, no flow), "barely ran", hum | Hard pump starts (1.5 s pulses = 2–3 inrushes per refill) left the pump unable to start on the next run; likely its 9 V supply sagging under water load | Firmware **v8.8 kick-start** (3 × 200 ms full-power kicks, then continuous) + one burst per refill. Proven 16:01, 17:18, 17:55. The 60 s DEEPSLEEP (v8.6) worked once then failed — off by default. v8.7 soft start made it worse for a weak supply |
| 11-15 c | Auto-refill "pump didn't trigger" | Sized itself 0.6 s (19 ml); the 0.4 s soft start ate it → ~0.2 s, unheard; pin never sampled ON (ST every 500 ms) | `MIN_PUMP_S` 1.0 s at full power + `RAMP_S` on top + retry if pin never ON (`21ef778`). **Not the GPIO** |
| 11-15 d | M1 sprays left when nothing detects the plant | The live pose at M1 is off by up to ~20° (camera found the plant −21° from it) | Aim order camera > LiDAR > pose + 8° right (`636315a`, `7caed5c`, `61d8a5b`) |
| 11-15 e | M2 return: turned in place 35° at HOME, stuttered and went 51 mm wide | The last stretch ran straight at 126°; the elbow fillet was cut to ~150 mm radius (45 % of a short leg) | `HOOK_HOME` + elbow uses 85 % of the tree leg (`d9cc35b`): arrival 10–27° off instead of 35°, return ~7 s instead of 12 |
| 11-15 f | The level strip cannot tell a fill from a silent pump | Filled = −14 raw, silent = +2 raw | Only the operator's ears (and the pin) judge a refill — never the strip |
| 1 | Email video uploads all failed at chunk 0 | Cloudflare answers Python's default User-Agent with **403 "error 1010"** | Recorder sends `user-agent: fpms-run-recorder/1.0` (any laptop→workers.dev Python call needs a UA) |
| 2 | New SkyWatch storage code never ran live ("not found") | The **HUB Durable Object never picked up new code** after deploy: the uplink's `/ingest` every 1 s keeps it alive | Put footage in a **new DO class** `FootageStore` (migration v2). New DO code = new class. |
| 3 | M2 refused at HOME "no scan fix" while the pose was fine | Waited only 3 s for the first pose message (DDS discovery) | Wait 8 s |
| 4 | Refill end bounced 23 fwd → 24 back → 53 fwd; once ~115 mm off | Moves < 40 mm are under the drive's cut floor and **coast** to ~2× | Correct only beyond 40 mm; on HOME within 30 (REFILL-4S-20261113 + later commit) |
| 5 | M2 often 3–21° off the tree; sometimes jammed beside the obstacle; operator "why M2 not working" | Outbound legs were **open loop** (wheels+gyro); carpet slip | **Leg 2 re-aimed from the live pose at the planned stop** (M2-LEG2-LIVE-20261113) |
| 6 | M2 stalled 549 / 741 mm from HOME: "too close to turn" | The way-home turn guard refused at 32–58 mm; backing out ran **parallel** to the obstacle | Way-home turns **forced** (M2-FORCE-HOME-20261113), back-off retries kept |
| 7 | Two-corner "arrive facing forward" return went nearly out of bounds | Pure pursuit reversing through two close corners swung 77 mm off line | Reverted to **one** rounded corner (SMOOTH_FINAL_MM=0) |
| 8 | M2 sprayed 16.7° off the tree | FINAL aim turn refused by the 60 mm guard | FINAL aim `force=True`; trust up to 60° (M2-NEVER-MISS-20261112) |
| 9 | M1 return stopped 53 mm from the obstacle | Reversing, the **back corner swings wider** than the nose; the plan only had 255 mm | Planner clearance from the venue: `M1_CLEAR_MM=300` (**not** `M1_NEED_MM`, which the planner ignores) (M1-CLEAR300-20261112) |
| 10 | Ends of runs 40–60 mm off the HOME mark; refill ended 155 mm out | The live-pose frame **drifted ~50 mm** behind the physical mark over an evening | Rover on the mark → `/fpms/pose/reset "home"` (re-anchor). Don't add offsets. |
| 11 | Refill body out of bounds back+right | Fixed `BACK = FORWARD + 25` | Back out the **measured** approach + 6b leg square-up (REFILL-SQUARE-LEG-20261112) |
| 12 | Refill turned 23° out of bounds at the end | Live pose had aliased during the turn; its heading fix was trusted | Ignore a live heading fix >6° from the gyro turn |
| 13 | Refill pump silent right after the ESP32 "deep restart" | The deep restart before pumping (never proven useful) | Deep restart off (`FPMS_DEEPRST=1` re-enables) |
| 14 | Refill pumped 0 s with the tank empty | The level model said 98% (strip untrusted) | Operator-pressed refill always pumps (now 4 s) |
| 15 | Self-heal restarted the bridge + LiDAR at every boot ("silent for 69188 s") | `time.time()` + no RTC: clock jumps ~19 h | `time.monotonic()` (SELFHEAL-MONO-20261113) — re-check on next boot |
| 16 | Silent pumps (both) 10-29…11-11 | Water ESP32 latch, radio running full-time since fw v8 | Firmware **v8.5 radio OFF** + replug; hasn't recurred |
| 17 | Wi-Fi gaps / no lease at boot | Laptop on 5 GHz; watchdog slow | Laptop on 2.4 GHz RUCHNIK_EXT; watchdog restarts netplan after 20 s with no IPv4 |
| 18 | (Rover 1 finding, may apply) 2.4 GHz jammed by a USB 3.0 hub | SuperSpeed radiates ~2.4 GHz | Rover 2's hub is linked at 5000M with nothing on it — **operator to decide** whether to turn the SuperSpeed side off |

Arm: servo **S4 does not physically move**, though the board accepts the commands (bridge logs "3/3 writes"). The tube reaches
the water only because it is parked low. Check the plug is in S4; that's hardware, not code.

---

## 6. Procedures

1. **Before saying "ready":** run the plans (`~/run-m1`, `~/run-m2step`, `~/run-refill`) from HOME and read the numbers.
   A plan much wider than usual (M1 45° vs ~30°) means something new is in view; say so.
2. **Run a mission:** start it through the Cortex API, and stream the log with a Monitor on `~/.local/state/fpms-missions/`.
   Narrate the key lines: plan, LEG 2 LIVE, FINAL, SPRAY, smooth home, DONE.
3. **Rover off HOME / frame drifted:** ask the operator to put it on the mark, then `/fpms/pose/reset "home"` (keep it still ~3 s).
4. **Stuck beside the obstacle:** ask the operator to carry it home. If you must drive, state the exact moves first, and name the
   script `*m2_run.py` so the Cortex STOP pattern kills it. Never improvise a multi-waypoint return with a stale elbow (it swung ~180°).
5. **Changing rover code:** back up (`cp x x.preNAME`), patch, `python3 -c "import ast; ast.parse(open(f).read())"`.
   Run `~/m2-flawless/fpms_rover2/tests/test_m2_final.py` for M2. Dry-run the plan. Commit with `git add -f` for files under
   `m2-flawless` (it's in .gitignore but tracked). Tag the working state.
6. **Save:** tag `ROVER2-SAVE-<date>`, `git bundle create … --all`, tar the code, copy to `~/Rover2-SAVE-<date>` and fpms-store.
7. **Turn off:** Cortex `shutdown {confirm:"SHUTDOWN"}`. If ssh times out, run `ssh … 'sync; sudo -n systemctl poweroff'`.
   The operator must switch the battery off; there is no remote power-on.

---

## 7. Operator rules (non-negotiable)

- **"Rather it sprays and ends up proper than refuses because of the obstacle."** Aim and way-home turns are forced; straight drives keep their guards.
- **Show the numbers, verify fully, then tell once.** Watch every run and report it plainly; ask "did it hit?" — the operator sees what logs can't.
- **A rejected tool call can still run.** If a drive call is rejected, send STOP + pkill immediately and say it may have moved.
- Only Rover 2 is ours; coordinate with "CURRENT R1" (SendMessage) before restarting Cortex or touching shared files (the recorder).
- Never `run_recorder.py --test` while a mission runs: it shares Chrome port 9461 and cut a Rover 1 recording to 38 s.
- FPMS_Net only for the rovers; laptop Wi-Fi on 2.4 GHz; never put secrets (Wi-Fi passwords, tokens) in saves or messages.
- Use AskUserQuestion for decisions; don't invent team facts.

Cortex (laptop) on 11-15: Rover 2 page has **"Reset pumps (60 s)"** (water board DEEPSLEEP — a last resort for a silent pump,
`act_pump which=reset`). `panel_mission._r1_cannot()` uses Rover 1's `_wc_due()` (zone 1 → Rover 2 while Rover 1's refill is due).

**Never run a refill pump at HOME** (the tube is not in water — it runs dry). Prove a pump fix only with a real refill at the bowl.

## 8. Open items

0. **On the next power-on: run the pre-flight (`~/.local/bin/r2-preflight`) and the three plans; Rover 2 was shut down 11-15 ~18:05 at
   `ROVER2-SAVE-20261115`.** Then copy this report to the rover (`~/fpms_rover2/ROVER2_AGENT_REPORT.md`) and commit it.
1. Verify the self-heal monotonic fix on the next boot: `/var/log/fpms-selfheal.log` should show no restarts in the first 90 s.
2. Servo S4 (arm) doesn't move — check the plug.
3. USB 3.0 hub SuperSpeed side (possible 2.4 GHz noise) — operator's call.
4. English report emails to blackoppanda374 are refused by Resend until a domain is verified (Spanish to aryan works).
5. M1's camera only sometimes names the plant; the LiDAR finds the pot only sometimes; position + 8° covers the rest (works).
6. M2's arrival at HOME is still 10–27° crooked before the square-up (the hook arc is too short for its turn rate on carpet).
7. Leg 1 of M2 sometimes ends far off (17:41: final aim had to turn 36°); the closed-loop aim now absorbs it.
8. Zone-sensor end-to-end tests (zones 1/2 → dispatch) not run yet: the zone sensors were not powered on 11-15.

# FPMS COMPETITION VERSION - 2026-12-02 (CODE FREEZE)

Operator, after the 20:50-20:52 run: "EVERYTHING WORKED END TO END PERFECTLY ... THIS IS THE COMPETITION VERSION ... NO MORE CHANGES TO CODE EVER".

This private repo is the GitHub copy of that version.
- **The release holds:** both rovers' full git histories (bundles) and Rover 1's byte archives (no .ssh / bash history / bags).
- **Rover 2's byte archive is NOT here.** The 2.6 GB upload would have taken ~1 h at 0.68 MB/s, and the operator stopped it.
  - The complete archive is on fpmspc in `~/fpms-staged/save-20261202-COMPETITION/r2/`.
  - A cleaned copy, ready to upload (no `.ssh`, shell history, Chromium profile, Arduino secret or Wi-Fi configs), is in `r2/github-clean/` (2 parts + SHA256SUMS).
- **A second copy** of the hub/Cortex archive + both bundles is on Rover 2's disk: `~/fpms-competition-backup-20261202/`.

## The run that froze it (all from the zone sensors, EST)
- **20:50:27:** Rover 2 started M2 from the sensor (zone 2's every-5-min repeat).
- **20:51:07:** a zone 1 alert went to Rover 1 (#70). It ran M1 and sprayed, then took the fast HOME (25.2 s, was 36.3 s), ending 22 mm from HOME. #71: HOME ~29 s, 15 mm.
- **20:51:37:** Cortex handed zone 1 to Rover 2, 3 s after Rover 1's spray.
  - Rover 2 ran M1: SPRAY 3000 ms at 20.1 s, `M1 DONE: sprayed True`, back at its start 20 mm / +0.1 deg (33 mm from HOME), 42 s, rc 0.

## What is here
| Folder | What | Source |
|---|---|---|
| `cortex/` | Cortex backend + web + tools as they run on fpmspc. Backups, `__pycache__` and `.bak*` copies are left out; they are in the byte archive. | `/usr/local/lib/fpms/cortex` |
| `cortex/SHA256SUMS-live-tree.txt` | sha256 of EVERY file in the live Cortex tree (423 files, backups included) | |
| `hub/` | `rover` CLI and Cortex launchers (`bin/`), `/usr/local/lib/fpms/*.py`, the `fpms-cortex-backend` user unit | fpmspc |
| `r2-code/` | Rover 2's tracked files at tag `COMPETITION-20261202` (= 24fd419) | Rover 2, git root `/home/ubuntu` |
| `r1-code/` | Rover 1's tracked files at tag `COMPETITION-20261202` (= `R1-COMPETITION-20261202` = bea1ebf, branch live-avoid) | Rover 1 |
| `r1-meta/` | WORKING R1's save README + sha256 of every file in Rover 1's two byte archives | |
| Release `COMPETITION-20261202` | `r2-COMPETITION-20261202.bundle` = Rover 2's whole git history (582 commits, all refs). `fpms_rover1-COMPETITION-20261202.bundle` = Rover 1's (446 commits). Rover 1 byte archives `rover1-home-...tar.gz` (400 MB; no .ssh / bash history / bags) + `rover1-system-...tar.gz`. | |

Key live files (md5, first 8):

| File | md5 |
|---|---|
| `backend/panel_mission.py` | `6bd8b949` |
| `backend/panel_map.py` | `dd51dd80` |
| `backend/panel_zones.py` | `dd8c166b` |
| `web/panel_lidar.js` | `54d84206` |
| `web/panel_community.js` | `75033f82` |
| `tools/r2_preflight.py` | `f724c574` |
| `~/.local/bin/rover` | `f9fcfd30` |

## Cortex rules in this version (tonight's changes)
- **Sensor runs:** every 5 min while a zone stays in alert.
  - Rover 2's M2 repeat stops at 3 of 3 sprays (count only; REFILL or TANK FULL resets it).
  - Rover 1 always sprays.
- **Offline zone node:** its alert counts as none. No rover is sent until the node reports again.
- **Zone 1 hand-over:** zone 1 is Rover 1's first. Rover 2 takes it (once per alert, 5-min M1 sensor timer) when:
  - Rover 1 has sprayed M1 and has been driving HOME for 3 s (`Z1_SPRAY_WAIT_S`); or
  - Rover 1 is refilling (5 s hold), its AUTO is off, or it does not answer.
  - Rover 2 goes and sprays even at 3 of 3 (operator's choice).
- **Rover 2 page buttons:** RESET M2 TIMER clears the 5-min sensor timer. PRE-FLIGHT is a read-only check (~3 s).

## Restore
- **Cortex:**
  1. `tar -xzf hub-cortex-bytes-COMPETITION-20261202.tar.gz -C /` (as root, from the fpmspc save folder), or copy `cortex/` over `/usr/local/lib/fpms/cortex/`.
  2. `systemctl --user restart fpms-cortex-backend`.
  3. Check with `sha256sum -c` against `cortex/SHA256SUMS-live-tree.txt` (run inside the cortex folder).
- **Rover 1:** see `r1-meta/README-r1-save.md` (restore = `git checkout COMPETITION-20261202` on Rover 1, or clone the bundle).
- **Rover 2 code:** on Rover 2, `git checkout COMPETITION-20261202 -- <file>`. From scratch: `git clone r2-COMPETITION-20261202.bundle`.
- **Rover 2 byte-for-byte** (home without bags/toolchains, `/etc/systemd/system/fpms*`, `/usr/local/bin`, `/usr/local/sbin`): `r2-bytes-COMPETITION-20261202.tar.gz` on fpmspc.

Secrets scan before upload:
- Private keys, GitHub/AWS/Google/Slack/OpenAI/Anthropic tokens, `password=` / `psk=` / `secret=` values, a stored sudo password: no hits in these files, in either rover's whole git history, or in Rover 1's uploaded byte archives. The only remaining matches are code variable names and library test vectors (`ecdsa`, `espsecure`).
- The Wi-Fi template's passphrase is a placeholder.

## 2026-12-03: Rover 2 takes its clock from the hub (operator-approved settings change, no mission code)
- **Why:** the 15:55 M2 broke. Rover 2 has no running RTC, so it booted 18 h behind, and its internet time sync landed at 15:55:50, mid-run. Every LiDAR scan then looked 18 h old: "LiDAR silent", MISSION INCOMPLETE.
  - That run ALSO had wheel stalls before the clock jump (95 mm in ~9 s; yesterday 718 mm in 4.5 s). Battery 12.3 V. Physical check pending.
- **Hub:** `chrony` installed (it replaces systemd-timesyncd).
  - `/etc/chrony/conf.d/fpms-net-server.conf` = `hub/etc-chrony/`: serves 192.168.50.0/24, and `local stratum 10` keeps serving without internet.
- **Rover 2:** `/etc/systemd/timesyncd.conf.d/fpms-hub.conf` = `r2-system/etc-timesyncd/`: NTP=192.168.50.1, internet as fallback.
- **Reboot test 16:07:** clock synced from 192.168.50.1 at 12.9 s after boot; the mission/LiDAR/fusion services started at 15.1 s.
  - Not exercised: a cold start after hours powered off. Same mechanism, bigger step, still before 15 s.
- **Undo:**
  - Rover 2: `sudo rm /etc/systemd/timesyncd.conf.d/fpms-hub.conf; sudo systemctl restart systemd-timesyncd`.
  - Hub: `sudo apt-get install systemd-timesyncd` (removes chrony).

## 2026-12-03 16:18:03: Rover 2 NEVER refuses (operator: "no. it should never refuse")
- **Before:** the M2 every-5-min repeat stopped at 3 of 3 sprays ("NOT repeated: Rover 2's tank count is used up").
- **Now:** it repeats every 5 min while zone 2 stays in alert, at ANY count, and sprays. The count and auto-refill are unchanged.
- **File:** `backend/panel_mission.py` 6bd8b949 -> **4473cd74**; backup `.bak-20261203-neverrefuse`. Patch + test in `cortex/patches-20261203/` (test_neverrefuse 9/9).
- **Proven live 16:19-16:21:**
  - zone 1 -> Rover 1 M1;
  - 3 s after its spray, Rover 2 took M1: wheels at full speed, sprayed, back 40 mm / -1.8 deg, rc 0;
  - 16:21:34 Rover 2 repeated M2 on its own.

## 2026-12-03 18:14:12: M2 sensor no-run limit 5 -> 10 min (operator: "for m2, increase no run limit from 5 to 10 minutes")
- **Now:** a SENSOR start of M2 (zone 2), and the while-in-alert repeat, wait 10 min from the last sensor START. M1 (zone 1 hand-over) stays 5 min. Buttons never wait. RESET M2 TIMER clears it.
- **Files:**
  - `backend/panel_mission.py` 4473cd74 -> **5692ddb5** (`ZD_SENSOR_EVERY_MODE = {"go": 600.0}`, `_zd_every()`).
  - `web/panel_lidar.js` 54d84206 -> **81058b43** (button tooltip only).
  - Backups `.bak-20261203-m2ten`.
- **Tests:** test_m2ten 13/13. With M2 set back to 300 s, every5 / offline / m2timer / neverrefuse give results identical to the live file. Not yet exercised by a real zone 2 alert.

## 2026-12-03 18:45: Rover 2 SLEEP - DOZE / DEEP SLEEP / WAKE buttons (operator item 1: "Build both", "Only by a SLEEP button")
- **Rover 2:** `/usr/local/bin/fpms-sleep` + `/usr/local/lib/fpms-sleep/wait_scan.py` (copies in `r2-system/sleep/`), plus `uhubctl` (apt).
  - `run-m1` / `run-m2step` / `run-refill` call `fpms-sleep wake-mission` on `--go`.
  - R2 commit 7b5281e, tag **R2-SLEEP-20261203**.
- **DOZE:** stops what no mission uses (fpms-brain, Foxglove x2, recorder, old executor, teleop, fusion, dashboard, console). CPU to schedutil; camera recognition runs alone. SoC 66 -> 51 C.
- **DEEP:** DOZE + USB power OFF for the LiDAR (hub 2-1 port 2) and camera (port 4), self-heal paused. SoC -> 56-58 C.
- **Wake:** WAKE button, or ANY run (button or sensor). The stopped programs come back after the run. A reboot is always awake.
- **Cortex:** `panel_mission.py` 5692ddb5 -> **af272fde** (act_sleep, a 10 s state poll thread, state()["sleep"]); `web/panel_lidar.js` 81058b43 -> **5d1ae02b** (3 buttons). Backups `.bak-20261203-sleep`. test_sleep 10/10; older tests identical to live.
- **Proven live (operator: "continue with ur tests"):**
  - M2 from DOZE: wheels armed 0.46 s after the start, sprayed, 22 mm from HOME, rc 0.
  - M1 from DEEP: fresh scans 0.9 s after power-on, wheels armed 4.03 s, sprayed, 43 mm / +0.5 deg, rc 0.
  - Both woke fully after the run, with 0 self-heal fixes.
- **Not exercised:** a SENSOR-started run from sleep (zone sensors were unplugged). It uses the same run-* hook as the buttons.

## 2026-12-03 18:56-19:03: Rover 2 Wi-Fi CUT test (operator item 2, "Yes, run it now") - no code changed
Scripts in `r2-system/tests-20261203/`. `wifi_cut.sh` leaves FPMS_Net for 20 s and rejoins by itself, with a safety net.
- **Standing still:** 192.168.50.105 removed for 20 s. Every local ROS topic held its full rate (LiDAR 9-10 Hz, odom 20, IMU 25, pose 2, camera 2). The LiDAR MQTT broker is local. Back 2 s after the reconnect.
- **M2 drive with the cut at +8.5 to +28.5 s:**
  - The warm M2 (its own service) drove, sprayed during the cut, and drove back.
  - It ended 78 mm from HOME ("back home NO", rc 1). Cause: the final step corrects distance along HOME only (63 mm side error); not Wi-Fi.
  - Cortex: exit 255 about 10 s into the cut (shared ssh keep-alive 15 s). It lost the rest of the narration and the spray count (said 2, really 3).
- **Not tested:** a cut during a refill or a cold (non-warm) M1/M2.
- **Battery (item 7, measurement only):** `batt_log.py` runs on Rover 2 for 24 h (`fpms-batt-log`), writing `~/fpms-batt-log-20261203.csv`.

## 2026-12-03 20:30-21:05: Rover 2 NO-STALL + PARK FIX (operator: "it should never refuse to move because of STALLING", "fix the park turn shifting it off home") - tag `R2-SAVE-20261203` = 33e3738
Files in `r2-system/patches-20261203/` (whole files + diffs + the offline tests). On Rover 2 the live package is `~/m2-flawless/fpms_rover2/`.
- **NO-STALL** (`motion.py` e24e6784, commit 6e3ec46). Cause: the 20:24 refill crawled 29 mm in 6 s at duty 26 (11.4 V) and gave up as "stalled".
  - Now a straight leg slower than 35 mm/s after 0.6 s gets +10 duty/s, up to +20, easing off above 70 mm/s.
  - A stall is only called when it doesn't move even at duty 46. The last 60 mm (the bowl stand) never boosts.
- **PARK FIX** (`m1_simple.py` 5676db1b, commits 1906b07 + 33e3738). Cause: the turn in place pivots ahead of the scanner, so a 90 deg park turn moves Rover 2's position 17-113 mm (the 20:41 refill ended 93-99 mm off HOME).
  - After the park turn it measures its live position. More than 40 mm off: a side error by turn, straight, turn back (the two turns' shifts cancel), an error along the heading by a straight move. Up to 2 rounds; never refuses.
  - Used by the drive onto HOME (refill 7c, `--to-home`) and by M1/M2 SIMPLE's park at its start.
  - Offline model (401 arrivals): median 74 / max 180 mm off HOME before, median 24 / max 54 mm after.
- **Driven:** refill 20:40 (6e3ec46): rc 0. M1 20:58 (6e3ec46 + 1906b07): sprayed, back at its start 29 mm, rc 0.
- **NOT exercised on the rover:** the duty boost (no crawl happened) and the park fix (it acts only above 40 mm off). 33e3738 never ran. The operator chose to save without another drive.
- **Undo** on Rover 2: `git checkout COMPETITION-20261202 -- m2-flawless/fpms_rover2/scripts/m1_simple.py m2-flawless/fpms_rover2/fpms_rover2/motion.py`, then `sudo systemctl restart fpms-m1-warm fpms-m2-warm`.
- **Battery:** `r2-system/tests-20261203/fpms-batt-log-20261203.csv` (UTC). 11.80 V at 19:03 EST, 11.30 V at 21:01 EST, after about 10 runs.

## 2026-12-03 21:17: Rover 1 SKIP THE STOP AT HOME + refill speed fix + R1 SLEEP (operator: "when rover 1 is near home after M1, it doesnt wait, it immediately goes to water refill"; after M1 #81 "Sprayed, good: save it") - tag `R1-SAVE-20261203` = 4577d2d
Files: `r1-code/scripts/` (m3_pursuit.py 93464fc9, water_refill_r1.py bb81859f), `r1-code/system/` (fpms-r1-sleep 68407f47 + .service, m3-go 6c7d6c5b, state-20261203/ = every ~/.fpms_*.json), `cortex/backend/panel_map.py` 3bfaa69f, tests in `cortex/patches-20261203/test_skiphome.py` (24/24) and `r1-code/tests-20261203/`. Hub copy: `~/fpms-staged/save-20261203-R1/` (repo bundle, byte copies, R1 system tar, SHA256SUMS).
- **Skip the stop at HOME:** after an M1 that makes the refill due (AUTO on, nothing queued), Cortex sends `HOME --go --then-refill`. m3_pursuit drives the route back but does not square up on HOME. The AUTO refill then runs with `--near-home`: the HOME check is position-only and turn 1 goes to the absolute water heading from whatever heading it arrived with. If the tank reads FULL in the grace period, Cortex drives a plain HOME leg to square up instead.
- **Refill speed fix + TURN CHECK** (WORKING R2's patch): no pose feed = no wait; every refill turn logs raw gyro vs board IMU vs LiDAR.
- **R1 sleep:** DOZE = CPUs capped at 1.2 GHz after 300 s idle, nothing frozen; ~/m3-go wakes it before every leg. M1 #79 from doze: woke in 0.10 s, wheels 0.48 s after the press.
- **Driven:** M1 #80 (21:02): HOME leg 17.4 s (was 35.4 s), straight into the refill. Its spray was SILENT: the spray switch board's LED stayed dark even with 3V3 on its old signal wire. The operator replaced the signal wires. M1 #81 (21:15): wheels 0.55 s, M1 364 mm, sprayed 6.57 s, HOME 16.4 s, refill 7 mm from HOME, face-forward +0.5 deg, final HOME 1 mm.
- **NOT exercised:** a zone-sensor start with the skip (both proofs used the Cortex button); the TANK FULL square-up fallback (offline only); the refill pump (the tank sensor is stuck ~480 = PUMP NOT VERIFIED). After the face-forward turn the LiDAR still says ~14 deg more than the gyro.
- **Undo:** `SKIP_HOME_STOP = False` in panel_map.py, then `systemctl --user restart fpms-cortex-backend` (both rovers idle). On Rover 1: `git checkout COMPETITION-20261202 -- scripts/m3_pursuit.py scripts/water_refill_r1.py`.

## 2026-12-04 16:18: Rover 2 M2 sprays the TREE (not a person) and parks ON HOME - tag `R2-M2-AIM-HOME-20261204` = ce16911 (operator: "Yes, on the tree - save it")
Files in `r2-system/patches-20261204/` (whole files, diffs, offline tests, the failed 16:06 and the proving 16:18 run logs).
- **The failure (operator: "the last r2 failed! why??", "it also sprayed too much right of the zone"):** the 16:06 sensor M2 sprayed about 37 deg right of the tree and ended 62 mm beside HOME (rc 1). The 15:46 and 15:56 runs ended 48 and 57 mm off.
- **AIM** (`mission.py` e63dbe86, commit ce16911):
  - Cause: a person stood about 25 cm from M2 (the camera named them). The FINAL tree lock took any cluster within 300 mm of M2's coordinate. The person (253-265 mm off) won whenever the tree's own cluster didn't, so it turned 25 deg onto them.
  - Now the FINAL approach only takes a cluster within 150 mm (`M2_FINAL_TREE_TOL`). The real tree measured 49 and 99 mm off. With nothing that close, it sprays on the pose aim it already checked. M1 SIMPLE's pot lock keeps 300.
- **HOME** (`m2_run.py` 7edd0d42, commit 003c8b0):
  - Cause: the last rear turn near HOME moves the pose (the turn pivots ahead of the scanner), and the square-up fixes only the heading.
  - Now, after the square-up, if the live pose is more than 40 mm off: forward 80 mm for room, angle 35 deg toward HOME's line, drive, square up, reverse straight onto HOME. Up to 2 rounds.
- **Proving run 16:18 (M2 button), rc 0, 77 s:** the person was beside M2 again and nothing was within 150 mm, so it sprayed on the pose aim (-1.8 deg). The operator saw it hit the tree. It parked 54 mm off, the park fix drove it back on, and it finished 34 mm from HOME ("back home YES").
- **Not exercised:** the new gate actually taking the tree (offline only), a second park-fix round, the M1/refill park fix (33e3738), the no-stall boost.
- **Undo** on Rover 2: `git checkout R2-SAVE-20261203 -- m2-flawless/fpms_rover2/scripts/m2_run.py m2-flawless/fpms_rover2/fpms_rover2/mission.py`, then `sudo systemctl restart fpms-m1-warm fpms-m2-warm`.

## 2026-12-04 16:3x: Rover 1 M1 NEVER REFUSES on a dead odom_node (operator: "M1 Failed to start! ... make sure it NEVER refuses again", "build the raw gyro fallback too", after M1 #86 "Good, save it") - tag `R1-SAVE-20261204` = ff2bbba
- **Cause of M1 #82-#85 (15:40-15:53, zone 1):** `odom_node` segfaulted (exit -11) 2 s after boot (also on 1 earlier boot of 12) and had no respawn. `/odom` had 0 publishers, so every M1 refused its first turn ("NO FUSED HEADING on /odom - refusing to turn"). The boot check didn't test /odom and said READY.
- **Fix:**
  - `r1-code/launch/rover1_x1.launch.py` 9d49a693: odom_node respawn (2 s). Proven: kill -SEGV -> back in 2.2 s, data in 6.6 s.
  - `r1-code/system/fpms-boot-ready` 3b1048c8: also checks /odom.
  - `r1-code/scripts/m3_pursuit.py` 75658d34: RAW-GYRO FALLBACK. With no /odom a turn waits only while odom_node can still be respawning (8 s after its last sample), then turns on the integrated raw gyro. Micro turns use it too. A dead gyro with /odom alive also turns now. The only refusal left: neither sensor.
- **Simulator** (`r1-code/tests-20261204/`, gyro at the real 10 Hz):
  - old code with /odom dead = refused (today); new code: -31 -> -30.7, +90 -> +89.9, -120 -> -125.2;
  - a respawn after 4.5 s waits, then the normal turn;
  - /odom alive, the HOME finish and the refill sims are unchanged.
- **Driven:** M1 #86 (16:29:54, zone 1 sensor): wheels 0.64 s after the alert, M1 313 mm, sprayed 6.56 s, HOME 12.8 s straight into the refill, 13 mm from HOME; turns -0.5 / +0.8 / +1.9 deg.
- **NOT exercised on the rover:** a gyro-only turn (simulator only). The refill pump is still not verified by the tank sensor.
- **Undo** on Rover 1: `git checkout R1-SAVE-20261203 -- launch/rover1_x1.launch.py scripts/m3_pursuit.py system/fpms-boot-ready`, copy fpms-boot-ready to /usr/local/bin, restart the warm units (idle) and the ROS stack.

## 2026-12-04 17:4x: Rover 2 REFILL "never fails" (operator: "make sure rover water refill for r2 is good and never fails") - commit 655cae7, NOT yet driven
Files: `r2-system/patches-20261204/water_refill.py` (8f3a3834) + diff + the failed 15:43 log.
- **15:43 failure:** after the +102 deg turn the live pose put the water spot -20.3 deg off the nose. The 20 deg gate called the pose wrong, so it drove 433 mm on that line and stopped 150 mm beside the spot. It did not pump (never dry), exit 1. Then the face-forward turn was refused (something 60 mm beside it), exit 1 again.
- **Now:**
  - After the turn, a 20-45 deg miss is corrected when a second fresh scan fix agrees.
  - At the water, more than 60 mm from the spot: back out 250 mm, re-aim on the live pose, drive in again, face the saved heading, square the distance. Up to 2 tries. It still pumps only within 80 mm.
  - A refused face-forward turn hands over to M1 SIMPLE's drive onto HOME instead of exit 1.
- **Earlier refill failures, for the record:** 11-28 forward stop at the bowl stand (fixed 12-02 by the saved water spot); 12-03 stall (fixed by NO-STALL 6e3ec46); 11-29 bridge/servo services down (pre-flight).
- **Not driven yet** (operator: "Not now"). The next refill is the test.

## 2026-12-04 18:1x: SkyWatch live Rover 2 feed back + one-tap REFILL PUMP 2 s button (operator)
- **SkyWatch "no live data":** the page's Rover 2 feed had stopped on 11-27 20:03, when FPMS_Net moved from the Acer to fpmspc. The Acer's uplink could no longer reach Rover 2. The rebuilt uplink on fpmspc (`~/dev/fpms-skywatch-uplink/r2_uplink.py`) was never started, and it sent the token in the wrong place.
  - Fix: the deployed worker checks the `x-skywatch-token` header, so the uplink now sends it there. It also sends the `type:"rover"` online heartbeat every 20 s, which drives the page's rover on/off banner.
  - It now runs as the user service `fpms-r2-uplink` (enabled at boot). The token stays in `uplink.env` (not in this repo). Files: `hub/patches-20261204/`.
- **Cortex Rover 2 page:** new **REFILL PUMP 2 s** button next to ▶ REFILL. It asks "Is the refill tube in the water?" first, then runs the existing `pump` action (`which: refill, secs: 2`), with no driving. It is disabled while a mission runs. This is a web-page change only, so no Cortex restart was needed. Diff: `hub/patches-20261204/pump-button-20261204.diff`. **Not pressed yet.**

## 2026-12-04 18:4x: FPMS Hub rebuilt on fpmspc + Rover 2 DEEP sleep camera fix
- **FPMS Hub** (operator: "FPMS Hub stopped working" -> "Rebuild it on this Pi"). The old phone server lived on the Acer, which no longer runs FPMS_Net.
  - New `~/fpms-hub/server.mjs` (node, no packages; user service `fpms-hub`, starts at boot) at `http://192.168.50.1:8780/hub/` (FPMS_Net) and `http://<fpmspc home Wi-Fi IP>:8780/hub/`.
  - PIN login: the PIN is in `~/.config/fpms-hub/pin` on the hub, never in this repo. A 30-day cookie; 5 wrong PINs lock that address for 60 s.
  - Cortex (127.0.0.1 only) is reached with Host/Origin rewritten. Requests with a foreign Origin are refused.
  - A small script in the page sends rover addresses (192.168.50.x ports 9090/8095/8088) through `/hub/px/`, so the R2 tab works from home Wi-Fi too. No internet tunnel.
  - Tested from the hub, from Rover 2 and over home Wi-Fi: login, page, actions, R2 rosbridge, R2 water status, and the page script's rewrites. **Not yet opened on a phone.**
  - Files: `hub/patches-20261204/fpms-hub/`.
- **Rover 2 DEEP sleep** (operator: "deep sleep button not working"): R2 commit 8288f44, `fpms-sleep` d637a09a.
  - Cause: after the camera's port was switched off, the kernel kept the camera listed, and `fpms-rover-agent` re-opening it powered the port back on (55 s into DEEP). The LiDAR port stayed off.
  - Fix: DEEP now releases the camera (`authorized`=0) before cutting power, and wake takes it back.
  - Tested without driving: 60 s and 90 s untouched = off; WAKE = camera back in 6.9 s; DEEP through the Cortex action = ok.
  - Not exercised: a mission started from this DEEP.
  - Trap: `lsusb` or `uhubctl -l` status reads on R2 during DEEP also power the camera back on. Don't use them as checks.

## 2026-12-04 18:43: full byte save of both rovers = release **SAVE-20261204**
https://github.com/FPMS-FPMS/fpms-competition-20261202/releases/tag/SAVE-20261204 has 11 files.
- Uploaded sizes match the local files. Downloaded back: the R2 bundle, R1 bundle and R1 system tar pass sha256.
- Rover 2: bundle up to 8288f44; byte archive (2 parts) taken 18:13.
- Rover 1: tag R1-SAVE-20261204b = d3db998; the watchdog fix 0587858 is a separate file.
- Release notes explain what is in each file, how to join and check the parts, and what was left out (keys, histories, Wi-Fi configs).
- The full hub byte archive stays on the hub (`~/fpms-staged/save-20261204-ALL/hub/`). So do R1's full private home copy and the R2 uncleaned archive.

## 2026-12-04 19:0x: FPMS Hub as an iPhone app (operator: "make it a iOS downloadable app") + new PIN
- On the iPhone, open **`http://192.168.50.1:8780/hub/app`** in Safari (or the hub's home Wi-Fi address), then: Download for iPhone → Settings → Profile Downloaded → Install. The **FPMS Hub** icon appears on the Home Screen and opens Cortex full screen.
  - The profile is a full-screen Web Clip (`com.apple.webClip.managed`) pointing at the address it was downloaded from.
  - The app keeps its own login (enter the PIN once).
  - A native App Store app would need a Mac and an Apple developer account; this needs neither.
- The pages also carry home-screen app tags (manifest, icons, standalone), so Safari "Add to Home Screen" gives the same app.
- Icon: `hub/patches-20261204/fpms-hub/icons/` (drawn by `mkicon.py` in Cortex's colours).
- PIN changed by the operator. It is only in `~/.config/fpms-hub/pin` on the hub, never in this public repo. Old sessions were cleared.
- Checked here: the profile parses (plistlib + xmllint), its URL, icon and full-screen setting; the manifest and icons; old PIN refused, new PIN works; Cortex pages carry the app tags. **Not yet installed on a real iPhone.**

## 2026-12-04 21:1x / PROVEN 2026-12-05: Rover 2 M2 at HOME = a hardcoded RIGHT turn - tag `R2-M2-HOME-RIGHT-20261205` = 6cff2ec
Operator: "when it was home, please HARDCODE it to face home by turning to the right till its perfectly facing forward. HARDCODE IT, and delete all code of it moving randomly at home". Then, after the runs: "Make sure it works. save it".
- **Why:** on 12-04 at 21:01, M2 sprayed fine, but 50 mm from HOME the way home still turned +110° to back in. It ground against something beside it and stalled at -127.5°, 71 mm from HOME (`r2-system/patches-20261204/m2-20261204-2101-home-stall.log`).
- **Change** (`r2-system/patches-20261204/m2_run.py` 0ac81073, diff `m2_run-hardright-20261204.diff`):
  - Within 100 mm of HOME the way home drives no more.
  - `face_forward_right()` turns RIGHT, in steps of at most 150°, until facing +90° within 1.5°.
  - The only left move is a small trim of at most 10°, used when it lands just short of forward, so it never spins a full circle.
  - Deleted: `park_on_home`, both square-ups, and the "forward for room" nudge.
  - "Back home YES" = within 100 mm. The never-strand drive home starts only from more than 150 mm away.
- **Proven:** three sensor-started M2 runs on 12-05, all sprayed and all back home YES:

  | run | turn at HOME | final heading | distance from HOME |
  |---|---|---|---|
  | 11:53 | RIGHT -31.7° | +90.5° | 18 mm |
  | 12:01 | started 70 mm out, no reverse-in; RIGHT -31.3° | +90.7° | 69 mm |
  | 12:12 | started 85 mm out; RIGHT -38.4°, then a +1.9° LEFT trim | +90.0° | 69 mm |

  Logs: `m2-20261205-*-home-right.log`. The 11:50 and 11:58 runs were stopped by the operator.
- **Trade-off:** with the park moves gone, it can now stop up to 100 mm from the HOME mark (69 mm on two runs).
- The 12:01 run took a long way round. A new small object at (768, 962) sat 76 mm from the usual stop spot, so the planner chose the tree's far side: 1400 mm instead of about 920 mm.
- Same day, the spray: the 12-04 21:15 M2 spray was silent with the pump pin ON. No code skips a spray because of the 3/3 count. A 1 s test spray at 21:34 worked after the water board dropped off USB and came back at 21:28. Tag `R2-SPRAY-OK-20261204`.

## 2026-12-05 12:2x-12:37: Rover 2 spray silent -> water firmware v8.11 - tag `R2-WATER-V811-20261205` (operator: "it didnt spray!!", "Fix it in firmware")
- **Symptom (12-04 21:15 and 12-05 12:22):** the board answered `OK spray 1500 pad=1`, so the pump pin was ON, but the pump was silent with water in the tank. No code holds a spray back because of the 3/3 count.
- **Cause:** the resettable fuse (PTC) on the pump's 5 V supply had tripped. The firmware's v8.6 note describes it. It stays tripped until the board loses power, which is why a USB drop at 21:28 on 12-04 brought the spray back.
- **What tripped it:** since v8.9 (11-16) the spray pump started with 3 hard 200 ms kicks on every spray and on every 5-minute keep-prime, so dozens of power surges an hour.
- **v8.11 (`r2-system/patches-20261205/water-v8.11/`):**
  - The spray pump is back on the v8.7 gentle 0.4 s soft start, counted inside the asked spray time. The refill pump keeps its kicks.
  - The board talks on BOTH of its USB-C ports. Cutting port 7-1's power to cool the fuse brought the board back on its native USB port (303a:1001) instead of the CH343 serial port, and the v8.10 serial-only build was silent there. v8.11 writes every line to the serial port AND the native USB (never blocking) and reads commands from both.
- **Checked:** flashed at 12:36 over the native port; the board reported `ID FPMS-WATER-S3 v8.11`; a 1 s test spray at 12:37 sprayed (operator).
- **Not yet known:** no mission has used v8.11 yet, so it isn't proven that the soft start stops the fuse trips.
- **Rollback:** `water/firmware-v8.10-uart-20261122.bin` on the rover.

## 2026-12-04 21:1x / uploaded 2026-12-05 15:30: full byte save of both rovers = release **SAVE-20261204b**
https://github.com/FPMS-FPMS/fpms-competition-20261202/releases/tag/SAVE-20261204b has 13 files. All uploaded sizes match the local files.
- Rover 2: `r2-SAVE-20261204b.bundle` (history up to 6cff2ec) and `r2-R2-M2-HOME-RIGHT-20261205.bundle` (the same plus the tags `R2-SPRAY-OK-20261204` and `R2-M2-HOME-RIGHT-20261205`).
  - Rover 2's byte archive is here too this time, cleaned: `r2-bytes-clean-SAVE-20261204b.tar.gz.part-00` + `part-01` (2.6 GB). Join with `cat`, then check with `SHA256SUMS-r2`.
- Rover 1: `r1-fpms_rover1-SAVE-20261204b.bundle` (HEAD 0587858), `r1-fpms_rover1-R1-SAVE-20261204c.bundle` (tag R1-SAVE-20261204c = db68fb1, deep sleep), `r1-home` / `r1-system` archives, `r1-git-state.txt`, `README-r1.md`, `SHA256SUMS-r1`.
- `SHA256SUMS-later-tags` covers the two bundles made after the main copy.
- Not in this release: Rover 2's water firmware v8.11 (tag R2-WATER-V811-20261205, 5e06d05). It is in this repo under `r2-system/patches-20261205/water-v8.11/`.
- Left out of every file: .ssh keys, shell history, the Chromium profile, the Arduino secret, Wi-Fi configs.

# Rover 1: THE PERFECT WATER REFILL (operator 2026-11-22 ~16:35: "Perfect. That's one perfect water refill. Save it NOW")

Run step by step on 2026-11-22. Each step used the refill's OWN functions (water_refill_r1.py), driven by the scripts in
this folder. Every true angle was measured by scan matching the LiDAR before and after (scan_rot.py, on the laptop).

## Steps

| # | Step | Command (on Rover 1) | Result |
|---|------|----------------------|--------|
| 0 | Rover 1 square on the HOME mark; pose reset; board IMU set to 0 | `python3 reset_home.py`, then `ros2 service call /reset_odom std_srvs/srv/Empty` | IMU yaw 0.00 |
| 1 | Turn RIGHT at board spin **50** (not 60) | `checked_turn.py -72 50`, then `checked_turn.py -7.2 50` | true -71.7 then -6.5 = **78.2 deg right of square** ("perfect angle"); IMU -70.2 / -6.0 |
| 2 | Arm UP (60) | Cortex arm preset `up` | - |
| 3 | Measure the bowl (depth camera) | `measure_bowl_now.py` | near rim 316-317 mm ahead of the LiDAR, 63-75 mm right of the centre line, 124 mm tall |
| 4 | Forward to the bowl: approach_stereo, stop face 230, encoder cap, 0.12 m/s | `drive_bowl.py` | moved **100 mm** (stopped by the 60 mm encoder cap at 66 mm + 34 mm coast; the camera lost the rim at 289 mm); near rim ~217 mm ("perfect") |
| 5 | Arm DOWN (0) | Cortex arm preset `down` | - |
| 6 | Pump | `/fpms/pump/cmd "REFILL 1000"` (3 kicks + 1 s) | tank FULL (the flow was weak - check the refill pump's fresh wiring) |
| 7 | Back straight out, arm left DOWN | `back_out.py 100` (asks 100 - 12.5 = 88) | moved **135 mm**; heading held +0.7 |
| 8 | Turn to the board IMU's 0 at spin 50 | `checked_turn.py to0 50` | true **2.7 deg right of square** ("perfect"); IMU -3.4 |

## Lessons

- **Spin 60 (128 deg/s) under-reads ~12%.** The old "80" turned a true 90. Spin 50 (91 deg/s) is within ~2%.
- **Refill pump wiring.** "pin on, pump silent" plus a SILENT raw GPIO4 test means the wiring: fixed twice (11-21 and
  11-22), each time after the pump board was handled.
- **The pose node is not a heading reference.** It read 95.2 for square on HOME and over-read a 72 turn by 4 deg. The
  old refill turns to an ABSOLUTE heading from it.
- **Back-out coast is ~47 mm, not 25.**
- **Calibration scripts must zero the board at EVERY exit.** Rover 1's board latches.
- **Known false alarm.** checked_turn's wheel watchdog stopped step 8 at the end-of-turn braking. Its heading-based check
  replaces it (to do).

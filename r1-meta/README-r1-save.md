# Rover 1 - COMPETITION version (2026-12-02)

Operator, ~20:53: "EVERYTHING WORKED END TO END PERFECTLY ... THIS IS THE COMPETITION VERSION ...
NO MORE CHANGES TO CODE EVER".

## The code
- Commit **bea1ebf** on Rover 1 (`~/ros2_ws/src/fpms_rover1`, branch `live-avoid`).
- Tags **COMPETITION-20261202** and **R1-COMPETITION-20261202** (same commit). The previous save was R1-SENSOR-MISSION-20261202 = 790b2d6.
- `scripts/m3_pursuit.py` 38ca3f88, `m3_pursuit_warm.py` 4cd41f48, `m3_warm_go.py` b3314f3c (md5, first 8 characters).

## Proven by
- **#70** (20:51:08, zone 1 sensor):
  - wheels 0.56 s after the alert
  - M1 reached 322 mm; sprayed 6.6 s
  - **HOME 25.2 s** (36.3 s before fast HOME), 22 mm / 3.4 deg from HOME
- **#71** (20:56:39, zone 1 sensor): M1 reached 300 mm; sprayed; HOME ~29 s, 15 mm.
  - This run overlapped the byte copy below (wheels 1.02 s after the alert), so its timing is not representative.

## Live configuration that MUST be present (all inside the save)
- `~/.fpms_fast_home` exists (empty file) = the fast HOME surveys + no settle wait.
- Services `fpms-m3-warm` AND `fpms-m3-warm-home` are enabled and running.
- The state files `~/.fpms_*.json` are also committed in the repo under `system/state-20261202-competition/`, with restore steps.

## Files here
| file | what |
|---|---|
| `fpms_rover1-COMPETITION-20261202.bundle` | the whole git repo, all branches + tags (`git clone` it; clone-checked) |
| `rover1-home-COMPETITION-20261202.tar.gz` | byte copy of Rover 1 `/home/ubuntu` (9610 entries, 709 MB unpacked) |
| `rover1-system-COMPETITION-20261202.tar.gz` | `/etc/fpms`, `/usr/local/bin`, `/usr/local/sbin`, `/etc/systemd/system/fpms-*`, udev rules |
| `rover1-home-files.sha256`, `rover1-system-files.sha256` | sha256 of every file inside the tars |
| `SHA256SUMS` | sha256 of the files above |

**Left OUT of the home tar, on purpose:**
- credentials: `~/.ssh`, `~/.bash_history`
- caches: `~/.cache`, `__pycache__`
- runtime sockets: `~/.m3warm*`
- old raw data: `~/bags` (1.28 GB of ROS bags), `~/.ros/log`

A secrets scan of both tars found:
- no keys and no Wi-Fi credentials
- library test vectors only in `.local` (`ecdsa`, `espsecure`)

The live hashes of the key files on Rover 1 matched this copy at 21:1x.
Not a disk image: the OS and ROS install are not in here.

## Restore
1. `git clone fpms_rover1-COMPETITION-20261202.bundle fpms_rover1 && git -C fpms_rover1 checkout COMPETITION-20261202`
2. Put it at `~/ros2_ws/src/fpms_rover1`.
3. Follow `system/state-20261202-competition/README.md` (state files + system files + both warm services).

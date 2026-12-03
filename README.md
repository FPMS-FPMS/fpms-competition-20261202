# FPMS COMPETITION VERSION - 2026-12-02 (CODE FREEZE)

Operator, after the 20:50-20:52 run: "EVERYTHING WORKED END TO END PERFECTLY ... THIS IS THE COMPETITION VERSION ... NO MORE CHANGES TO CODE EVER".

This private repo is the GitHub copy of that version.
- **The release holds:** both rovers' full git histories (bundles), Rover 1's byte archives, and a CLEANED byte archive of Rover 2 in 2 parts.
- **Cleaned = left out:** `.ssh` (private keys), shell history, the Chromium profile, the Arduino CLI secret, Wi-Fi configs.
- **The complete archives** (with those files) stay offline on fpmspc in `~/fpms-staged/save-20261202-COMPETITION/`.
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
| Release `COMPETITION-20261202` | `r2-COMPETITION-20261202.bundle` = Rover 2's whole git history (582 commits, all refs). `fpms_rover1-COMPETITION-20261202.bundle` = Rover 1's (446 commits). Rover 1 byte archives `rover1-home-...tar.gz` (400 MB; no .ssh / bash history / bags) + `rover1-system-...tar.gz`. Rover 2 cleaned byte archive `r2-bytes-clean-...tar.gz.part-00` + `part-01` + `r2-bytes-clean-SHA256SUMS.txt`. Rejoin: `cat part-00 part-01 > r2-bytes-clean-COMPETITION-20261202.tar.gz`, then `sha256sum -c`. | |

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
- Private keys, GitHub/AWS/Google/Slack/OpenAI/Anthropic tokens, `password=` / `psk=` / `secret=` values, a stored sudo password: no hits in these files, in either rover's whole git history, or in the uploaded byte archives (after the exclusions above). The only remaining matches are code variable names and library test vectors (`ecdsa`, `espsecure`).
- The Wi-Fi template's passphrase is a placeholder.

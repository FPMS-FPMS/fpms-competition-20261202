#!/usr/bin/env python3
"""ROVER 1 WARM MISSION (roadmap step 1, operator 2026-12-02: "Warm mission, like R2").

A cold M1/M3 start spent ~5.3 s on the rover before the route was planned: ROS setup 0.70 s, Python + this code 0.35 s,
node + first pose/scan + lock + camera check 1.86 s, the 2.0 s standing-still obstacle survey 2.19 s, plan 0.14 s
(timed dry run 12-02). This process does all of that BEFORE the press: it imports m3_pursuit, makes the Pursuit node,
keeps it fed, and waits on a Unix socket. ~/m3-go (m3_warm_go.py) hands it the mission's arguments; it runs m3_pursuit's
own main() on the ready node, and the start survey replays the scans already received (m3_pursuit._buffered_frames:
only when the rover stood still and the newest scan is fresh). Output streams back to the caller.

ONE MISSION PER PROCESS: after the run it exits and systemd (fpms-m3-warm.service) starts a fresh one, so no state of
one run can leak into the next - exactly like a cold start.

SAFETY - it must never escape a STOP:
  * its command line contains "m3_pursuit", so robot-power off (pgrep -f "m3[-_]pursuit", comm python3) and fpms-estop
    (pkill -9 -f 'python3 .*m3[-_]pursuit') kill it exactly like a cold drive; /fpms/stop reaches the same node;
  * if the caller goes away (Cortex's ssh killed, Wi-Fi drop) it SIGTERMs itself -> m3_pursuit's own stop handler zeroes
    the wheels and exits, the same as a cold run whose ssh dies;
  * it only ever runs M1/M3 --go legs (dry runs only with the test flag); everything else stays cold;
  * it refuses (exit 99 to the caller, nothing started) when the pose or scan is stale - the caller then runs cold.
Files: ~/.m3warm/sock (0600), ready (heartbeat json, idle + fresh only), busy, off (exists = warm disabled).

--home (2026-12-02, operator after the #69 collision: "rover 1 needs to start getting home faster"): a SECOND instance,
fpms-m3-warm-home.service, that takes only HOME --go legs, in ~/.m3warm-home. The M1/M3 instance is busy (and then
restarting, ~4-6 s) exactly when Cortex sends HOME, 1 s after the spray - so HOME ran cold (~2.3 s start + a 2 s survey
standing at the tree). This one stands ready all through the M1/M3 leg, and its start survey replays the scans taken
while the rover stood still spraying. Same one-mission-per-process rule, same STOP paths (its command line contains
m3_pursuit too); every busy check (~/m3-go, fpms-boot-ready, fpms-wifi-gwwatch) also reads ~/.m3warm-home/busy.
"""
import json
import os
import signal
import socket
import sys
import threading
import time
import traceback

HOME_MODE = '--home' in sys.argv[1:]
D = os.path.expanduser('~/.m3warm-home' if HOME_MODE else '~/.m3warm')
ZONES_OK = ('HOME',) if HOME_MODE else ('M1', 'M3')
SOCK, READY, BUSY = os.path.join(D, 'sock'), os.path.join(D, 'ready'), os.path.join(D, 'busy')
FRESH_S = 1.0          # pose + scan must be newer than this to take a go
MIN_BUF_S = 2.6        # scans buffered before it says ready (the start survey replays OBS_SECONDS = 2.0 s)
RC_TAG = '__M3WARM_RC__'


def log(msg):
    print('m3-warm: %s' % msg, flush=True)


def _rm(p):
    try:
        os.unlink(p)
    except OSError:
        pass


def _write(p, obj):
    tmp = p + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(obj, f)
    os.replace(tmp, p)


def main():
    t_boot = time.time()
    os.makedirs(D, mode=0o700, exist_ok=True)
    for p in (SOCK, READY, BUSY):
        _rm(p)
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import rclpy
    import m3_pursuit as m
    # 2026-12-02: a mission's FIRST camera_locate imported cv2 - 0.37-0.42 s AFTER the go, on every warm mission (each
    # is a fresh process). Import the mission's lazy modules here, before the go.
    t_i = time.time()
    for mod in ('numpy', 'cv2', 'simple_planner', 'std_srvs.srv', 'heapq', 'collections', 'subprocess', 'warnings'):
        try:
            __import__(mod)
        except Exception as e:                           # noqa: BLE001 - a missing one is imported later, as before
            log('pre-import %s failed: %s' % (mod, e))
    log('mission modules pre-imported in %.2f s' % (time.time() - t_i))
    rclpy.init()
    n = m.Pursuit()
    t_w = time.time()
    while time.time() - t_w < 60.0 and not (n.ap is not None and n.sc is not None
                                            and len(n._sc_buf) > 0
                                            and time.time() - n._sc_buf[0][0] >= MIN_BUF_S):
        time.sleep(0.1)
    if n.ap is None or n.sc is None:
        log('no pose or scan feed after 60 s - exiting (systemd starts a fresh one)')
        return 1
    m._WARM['n'] = n
    m._WARM['buffered'] = True
    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(SOCK)
    os.chmod(SOCK, 0o600)
    srv.listen(1)

    def fresh():
        buf = n._sc_buf
        return n.ap is not None and len(buf) > 0 and time.time() - buf[-1][0] < FRESH_S

    idle = {'on': True}

    def heartbeat():
        while idle['on']:
            try:
                if fresh():
                    _write(READY, {'pid': os.getpid(), 't': time.time(), 'since': t_boot})
                else:
                    _rm(READY)
            except Exception:                                # noqa: BLE001 - the heartbeat never kills the server
                pass
            time.sleep(0.5)
        _rm(READY)
    threading.Thread(target=heartbeat, daemon=True).start()
    log('READY in %.1f s (pid %d) - waiting for a go on %s' % (time.time() - t_boot, os.getpid(), SOCK))

    conn, _ = srv.accept()
    t_acc = time.time()
    idle['on'] = False
    srv.close()
    _rm(SOCK)
    _rm(READY)
    _write(BUSY, {'pid': os.getpid(), 't': t_acc})

    def reply_rc(rc, why):
        try:
            conn.sendall(('m3-warm: %s\n%s %d\n' % (why, RC_TAG, rc)).encode())
        finally:
            conn.close()

    conn.settimeout(2.0)
    try:
        raw = b''
        while not raw.endswith(b'\n') and len(raw) < 65536:
            d = conn.recv(4096)
            if not d:
                break
            raw += d
        req = json.loads(raw.decode() or '{}')
        argv = [str(a) for a in req.get('argv', [])]
    except Exception as e:                                   # noqa: BLE001
        reply_rc(99, 'bad request (%s) - run cold' % e)
        return 0
    conn.settimeout(None)
    zone = next((a for a in argv if a in ('M1', 'M2', 'M3', 'HOME', 'WATER', 'GOTO')), 'M3')
    dry_ok = bool(req.get('allow_dry')) and os.path.exists(os.path.join(D, 'allow_dry'))
    if zone not in ZONES_OK or ('--go' not in argv and not dry_ok):
        reply_rc(99, 'only %s --go legs run on this warm mission - run cold' % '/'.join(ZONES_OK))
        return 0
    if dry_ok:                                               # test dry runs only: the plan-dump switch
        os.environ.update({k: str(v) for k, v in (req.get('env') or {}).items() if k == 'M3_DUMP_PLAN'})
    if not fresh():
        reply_rc(99, 'pose/scan stale (%s) - run cold' % ('no pose' if n.ap is None else 'scan %.1f s old'
                                                        % (time.time() - n._sc_buf[-1][0])))
        return 0

    done = {'v': False}

    def watch_caller():
        """The caller gone = Cortex STOP killed its ssh, or the link dropped: stop like a cold run does."""
        try:
            while True:
                d = conn.recv(64)
                if not d:
                    break
        except Exception:                                    # noqa: BLE001
            pass
        if not done['v']:
            os.kill(os.getpid(), signal.SIGTERM)             # m3_pursuit's _sig_stop: zero the wheels, exit 3
    sys.stdout.flush()
    sys.stderr.flush()
    os.dup2(conn.fileno(), 1)
    os.dup2(conn.fileno(), 2)
    sys.stdout = os.fdopen(os.dup(1), 'w', buffering=1)
    sys.stderr = os.fdopen(os.dup(2), 'w', buffering=1)
    threading.Thread(target=watch_caller, daemon=True).start()
    t0 = float(req.get('t0') or t_acc)
    print('  [WARM START: go taken %.2f s after ~/m3-go started; node + scans ready for %.0f s]'
          % (t_acc - t0, t_acc - t_boot), flush=True)
    sys.argv = [os.path.expanduser('~/m3-pursuit')] + argv
    rc = 1
    try:
        r = m.main()
        rc = int(r) if isinstance(r, int) else 0
    except SystemExit as e:
        rc = e.code if isinstance(e.code, int) else (0 if e.code is None else 1)
    except Exception:                                        # noqa: BLE001
        traceback.print_exc()
        rc = 1
    done['v'] = True
    try:
        print('%s %d' % (RC_TAG, rc), flush=True)
        sys.stdout.flush()
    except Exception:                                        # noqa: BLE001
        pass
    _rm(BUSY)
    return rc


if __name__ == '__main__':
    try:
        code = main()
    finally:
        _rm(READY)
        _rm(BUSY)
    os._exit(code if isinstance(code, int) else 0)

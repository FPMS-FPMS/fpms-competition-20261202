#!/usr/bin/env python3
"""~/m3-go's warm half (roadmap step 1, 2026-12-02): hand an M1/M3 --go leg to the warm mission (m3_pursuit_warm.py)
and stream its output. No ROS import here - it starts in ~0.05 s.

Exit 99 = NOTHING WAS STARTED, run the cold command (~/m3-go does that): not an M1/M3 --go leg, warm disabled
(~/.m3warm/off), no fresh heartbeat, socket refused, or the warm side said its pose/scan is stale.
Any other exit = the warm mission's own exit code. A connection that ends WITHOUT an exit code means the warm mission
was stopped or killed mid-run (STOP): exit 3, like a cold run's stop handler - never 99, so nothing re-drives.
If this process is killed (Cortex STOP kills the ssh) the socket closes and the warm mission stops its wheels."""
import json
import os
import signal
import socket
import sys
import time

T0 = time.time()
D = os.path.expanduser('~/.m3warm')
# 2026-12-02 FAST HOME: HOME --go legs go to the second warm instance (m3_pursuit_warm.py --home, fpms-m3-warm-home);
# ~/.m3warm/off still disables ALL warm starts, ~/.m3warm-home/off only the HOME one.
DH = os.path.expanduser('~/.m3warm-home')
RC_TAG = b'__M3WARM_RC__ '
COLD = 99


def _drive_running():
    """ONE DRIVE AT A TIME, the warm way too. Cortex's REMOTE_ONE_DRIVE finds a cold drive by `python3 ... m3[-_]pursuit
    ... --go` in /proc cmdline; a BUSY warm mission's cmdline has no --go, so check its busy file (live pid) as well."""
    for d in (D, DH):
        try:
            b = json.load(open(os.path.join(d, 'busy')))
            os.kill(int(b['pid']), 0)
            return int(b['pid'])
        except Exception:                                    # noqa: BLE001 - no busy file / dead pid = not busy
            pass
    me = os.getpid()
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            if open('/proc/%s/comm' % d).read().strip() != 'python3':
                continue
            cmd = open('/proc/%s/cmdline' % d, 'rb').read().replace(b'\0', b' ').decode(errors='replace')
        except OSError:
            continue
        if ('m3-pursuit' in cmd or 'm3_pursuit' in cmd) and ' --go' in cmd and 'm3_pursuit_warm' not in cmd:
            return int(d)
    return None


def main():
    argv = sys.argv[1:]
    if '--go' in argv:
        pid = _drive_running()
        if pid:
            print('REFUSED: a drive is already running on the rover (pid %d)' % pid, flush=True)
            return 9
    zone = next((a for a in argv if a in ('M1', 'M2', 'M3', 'HOME', 'WATER', 'GOTO')), 'M3')
    W = DH if zone == 'HOME' else D                          # which warm instance takes this leg
    allow_dry = os.environ.get('M3WARM_ALLOW_DRY') == '1' and os.path.exists(os.path.join(W, 'allow_dry'))
    if zone not in ('M1', 'M3', 'HOME') or ('--go' not in argv and not allow_dry) \
            or os.path.exists(os.path.join(D, 'off')) or os.path.exists(os.path.join(W, 'off')):
        return COLD
    try:
        hb = json.load(open(os.path.join(W, 'ready')))
        if time.time() - float(hb['t']) > 2.0:
            return COLD
    except Exception:                                        # noqa: BLE001 - no heartbeat = not warm
        return COLD
    s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    s.settimeout(0.5)
    try:
        s.connect(os.path.join(W, 'sock'))
    except OSError:
        return COLD
    s.settimeout(None)

    def bye(signum, frame):
        try:
            s.close()
        finally:
            os._exit(3)
    for sg in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sg, bye)
    env = {k: os.environ[k] for k in ('M3_DUMP_PLAN',) if allow_dry and k in os.environ}   # test runs only
    s.sendall((json.dumps({'argv': argv, 't0': T0, 'allow_dry': allow_dry, 'env': env}) + '\n').encode())
    out = sys.stdout.buffer
    buf, rc = b'', None
    try:
        while True:
            d = s.recv(4096)
            if not d:
                break
            buf += d
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                if line.startswith(RC_TAG):
                    rc = int(line[len(RC_TAG):].strip() or b'1')
                    continue
                out.write(line + b'\n')
                out.flush()
        if buf:
            out.write(buf)
            out.flush()
    except (BrokenPipeError, OSError):                       # our caller (ssh) is gone: close = the warm side stops
        try:
            s.close()
        finally:
            os._exit(3)
    return 3 if rc is None else rc


if __name__ == '__main__':
    sys.exit(main())

#!/usr/bin/env python3
"""Capture raw 360-degree LiDAR frames from the phase6 MQTT republish.

Contract (golden.py:5462): ranges_m is EXACTLY 360 floats, METRES,
index = scanner degree, 0 = straight ahead, increasing CLOCKWISE.
0.0 means "no return".

Writes one JSON object per line to the output path. Read-only: subscribes
to telemetry only, never commands the rover.
"""
import json, sys, time
import paho.mqtt.client as mqtt

TOPIC = "fpms/rover2/telemetry/lidar"
HOST, USER, PASS = "localhost", "fpms", "fpms1234"


def capture(n_frames, out_path, timeout_s=30.0):
    frames = []
    t0 = time.time()

    def on_connect(c, u, f, rc, props=None):
        c.subscribe(TOPIC, qos=0)

    def on_message(c, u, msg):
        try:
            d = json.loads(msg.payload.decode())
        except Exception:
            return
        if d.get("stale"):
            return
        frames.append(d)

    cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                      client_id="fpms-navcap-%d" % int(time.time() % 100000))
    cli.username_pw_set(USER, PASS)
    cli.on_connect = on_connect
    cli.on_message = on_message
    cli.connect(HOST, 1883, 30)
    cli.loop_start()
    while len(frames) < n_frames and (time.time() - t0) < timeout_s:
        time.sleep(0.05)
    cli.loop_stop()
    cli.disconnect()

    with open(out_path, "w") as fh:
        for fr in frames:
            fh.write(json.dumps(fr) + "\n")
    return frames


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 10
    out = sys.argv[2] if len(sys.argv) > 2 else "/tmp/scan.jsonl"
    frames = capture(n, out)
    print("captured %d frames -> %s" % (len(frames), out))
    if not frames:
        print("NO FRAMES - is phase6 running and publishing?")
        return 1
    for i, fr in enumerate(frames[:3]):
        r = fr.get("ranges_m", [])
        nz = [x for x in r if x and x > 0]
        print("frame %d: len=%d nonzero=%d min=%.3f max=%.3f hdg=%s" %
              (i, len(r), len(nz), min(nz) if nz else -1,
               max(nz) if nz else -1, fr.get("heading_deg")))
    # stability across frames: how much does each bearing move?
    if len(frames) >= 2:
        import statistics
        deltas = []
        a, b = frames[0]["ranges_m"], frames[-1]["ranges_m"]
        for i in range(min(len(a), len(b))):
            if a[i] > 0 and b[i] > 0:
                deltas.append(abs(a[i] - b[i]) * 1000.0)
        if deltas:
            print("first-vs-last frame: %d common bearings, "
                  "median drift %.1fmm, p90 %.1fmm, max %.1fmm" %
                  (len(deltas), statistics.median(deltas),
                   sorted(deltas)[int(len(deltas) * 0.9)], max(deltas)))
    return 0


if __name__ == "__main__":
    sys.exit(main())

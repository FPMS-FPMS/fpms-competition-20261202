#!/usr/bin/env python3
"""Hold the live view up permanently, independent of any run.

    nohup python3 scripts/live_view.py >/tmp/live_view.log 2>&1 &

Then http://<rover>:8099 stays open in a browser and shows whatever the
last mission published. Start it once; run missions as often as you like.

It serves the state FILE, so it needs no ROS, no rclpy and no connection to
the mission at all - it cannot slow a run down or fail one.
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from fpms_rover2 import live

if __name__ == "__main__":
    port = int(sys.argv[1]) if len(sys.argv) > 1 else live.PORT
    if not live.start(port):
        print("port %d is busy - is a viewer already running?" % port)
        sys.exit(1)
    print("live view on http://0.0.0.0:%d  (serving %s)"
          % (port, live.STATE_FILE), flush=True)
    while True:
        time.sleep(3600)

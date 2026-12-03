#!/bin/bash
# M1 FULL MISSION: out to the marker, then home. One command.
#
# It is a chain of the two halves that work, not a third implementation of
# either. ~/m1 drives out - lidar-planned turn, then a drive that steers at
# what the scanner SEES of the box - and ~/go-home brings it back, aiming the
# tail and reversing in short straight legs because this chassis turns round
# badly. Keeping them separate means each can still be run and debugged alone.
#
# The wheel lock is why this is sequential and not parallel: only one commander
# may publish /cmd_vel. Each half takes the lock, finishes, releases.
#
#   ~/m1-full             plan both halves, move nothing
#   ~/m1-full --go        drive it
#   ~/m1-full --go M2     a different marker
#
# ~/estop stops it. Killing this script does NOT - the board latches.
# NO `set -u` here: ROS 2's own setup.bash references unbound variables
# (AMENT_TRACE_SETUP_FILES), so sourcing it under -u aborts the script
# before a single line of the mission runs.
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=21

GO=""
ZONE="M1"
EXTRA=""
for a in "$@"; do
  case "$a" in
    --go) GO="--go" ;;
    --anyway) EXTRA="--anyway" ;;
    --anchor) FORCE_ANCHOR=1 ;;
    --here) STAY_HERE=1 ;;
    M1|M2|M3) ZONE="$a" ;;
    *) echo "  usage: m1-full [--go] [--anyway] [--anchor|--here] [M1|M2|M3]"
       exit 2 ;;
  esac
done

# How close to HOME counts as "standing on HOME", and so worth refreshing the
# frame from. Inside this the anchor is an improvement; outside it, an
# invention.
# 25 mm, not 150. A re-anchor ASSERTS the rover is on HOME, so it is only an
# improvement when that is already true to within the noise - after a carry,
# which produces no odometry and leaves slam unaware. At 66 mm it would write
# 66 mm of error into the frame, and slam already knew the right answer.
# Use --anchor after placing the rover on HOME by hand.
ANCHOR_IF_MM=${ANCHOR_IF_MM:-25}
FORCE_ANCHOR=${FORCE_ANCHOR:-}
STAY_HERE=${STAY_HERE:-}

echo "=============================================================="
echo "  M1 FULL MISSION  ->  $ZONE  ->  HOME        $([ -n "$GO" ] && echo DRIVING || echo '(plan only)')"
echo "=============================================================="

# THE MISSION MUST RUN FROM WHEREVER THE ROVER STANDS.
#
# This used to re-anchor unconditionally, and a re-anchor does not MEASURE
# where the rover is - it ASSERTS that it is on HOME and rewrites the frame to
# say so. Start 60 mm away and that 60 mm goes straight into the arena frame;
# every marker then sits 60 mm from where the rover believes it is, and the
# error accumulates over runs until "reverse toward HOME" points at open mat.
# That is exactly how a working return came to drive the wrong way.
#
# slam already tracks the rover continuously, so the live pose is the answer
# whenever the frame is sound. So: refresh the anchor only when the rover
# really IS on HOME, and otherwise trust the pose it already has.
#
#   --anchor    force the re-anchor (use it when you have just placed the
#               rover on HOME by hand, or carried it - a carry produces no
#               odometry, so slam has not noticed and the pose is stale)
#   --here      never re-anchor, whatever the pose says
if [ -n "$GO" ]; then
  echo
  echo "--- 0/2  where am I? ---"
  POSE=$(python3 - <<'PYEOF' 2>/dev/null
import json, math, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped
Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
               history=HistoryPolicy.KEEP_LAST)
try:
    tf = json.load(open('/home/ubuntu/.fpms_arena_tf.json'))
    hx, hy = tf['home_arena'][0], tf['home_arena'][1]
    hh = float(tf.get('home_heading_deg', 90.0))
except Exception:
    hx, hy, hh = 223.0, 316.0, 90.0
rclpy.init()
n = Node('whereami')
g = []
n.create_subscription(PoseStamped, '/rover/arena_pose',
                      lambda m: g.append(m), Q)
t0 = time.time()
while time.time()-t0 < 6.0 and len(g) < 40:
    rclpy.spin_once(n, timeout_sec=0.1)
if not g:
    print('NOPOSE 0 0 0 0')
else:
    m = g[-1]
    o = m.pose.orientation
    h = math.degrees(math.atan2(2*(o.w*o.z+o.x*o.y),
                                1.0-2*(o.y*o.y+o.z*o.z)))
    x, y = m.pose.position.x, m.pose.position.y
    print('OK %.0f %.0f %.1f %.0f' % (x, y, h, math.hypot(x-hx, y-hy)))
rclpy.shutdown()
PYEOF
)
  set -- $POSE
  PSTATE="$1"; PX="$2"; PY="$3"; PH="$4"; POFF="$5"
  if [ "$PSTATE" != "OK" ]; then
    echo "  NO POSE on /rover/arena_pose - is slam up? not driving."
    exit 1
  fi
  echo "  slam says ($PX, $PY) heading $PH  -  $POFF mm from HOME"

  DO_ANCHOR=0
  if [ -n "$FORCE_ANCHOR" ]; then
    DO_ANCHOR=1
    echo "  --anchor given: refreshing the frame on HOME"
  elif [ -n "$STAY_HERE" ]; then
    echo "  --here given: keeping the frame as it is"
  elif [ "$POFF" -le "$ANCHOR_IF_MM" ]; then
    DO_ANCHOR=1
    echo "  within $ANCHOR_IF_MM mm of HOME: refreshing the frame"
  else
    echo "  $POFF mm from HOME, so NOT re-anchoring - a re-anchor would"
    echo "  assert the rover is on HOME and bake that error into the frame."
    echo "  Driving to $ZONE from where it actually stands."
  fi

  if [ "$DO_ANCHOR" = "1" ]; then
    OUT=$(bash ~/reset_pose.sh 2>&1)
    if ! echo "$OUT" | grep -q '"ok": true'; then
      echo "  RE-ANCHOR FAILED - not driving:"
      echo "$OUT" | tail -2 | sed 's/^/    /'
      echo "  (if it fails twice, the MAP is the problem: run ~/home-reset)"
      exit 1
    fi
    echo "$OUT" | python3 -c "
import json,sys
for l in sys.stdin:
    l=l.strip()
    if l.startswith('{'):
        d=json.loads(l)
        print('  anchored at %s heading %s, mask live %s'
              % (d['home'], d['home_heading_deg'], d['filter_live']))
"
  fi
fi

echo
echo "--- 1/2  out to $ZONE ---"
python3 ~/m1 "$ZONE" $GO $EXTRA
OUT_RC=$?
# COME HOME EITHER WAY. This used to refuse the return whenever the outbound
# exited non-zero - and on 2026-10-14 the outbound reported failure while the
# rover was sitting PERFECTLY at M1, because the arrival is judged against the
# arena frame and the frame had drifted. The operator was left with a rover
# parked at the marker and a mission that would not fetch it.
#
# Getting back to HOME is also how the rover returns to a KNOWN state, so it is
# exactly what should happen when the outbound is uncertain, not the thing to
# skip. The outbound result is reported either way and carried into the exit
# code at the end.
if [ -n "$GO" ] && [ $OUT_RC -ne 0 ]; then
  echo
  echo "  outbound did not confirm arrival (exit $OUT_RC) - bringing it home"
  echo "  anyway, so it ends on HOME rather than stranded."
fi

echo
echo "--- 2/2  home ---"
python3 ~/go-home $GO
HOME_RC=$?

echo
echo "=============================================================="
if [ -z "$GO" ]; then
  echo "  PLAN ONLY - nothing moved. add --go to drive."
elif [ $HOME_RC -eq 0 ] && [ $OUT_RC -eq 0 ]; then
  echo "  FULL MISSION COMPLETE: out to $ZONE and back on HOME."
elif [ $HOME_RC -eq 0 ]; then
  echo "  HOME. The outbound did not confirm arrival at $ZONE (exit $OUT_RC),"
  echo "  so check where it actually got to - but it is back on HOME."
else
  echo "  reached $ZONE, but the return did not finish (exit $HOME_RC)."
  echo "  ~/go-home retries it from wherever it stands."
fi
echo "=============================================================="
exit $HOME_RC

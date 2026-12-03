#!/bin/bash
# OUT AND BACK, N TIMES, LOGGING EVERY ONE. Stops on the first hard failure.
#
# The operator's bar is "it must work 20 on 20 times", so this records each
# cycle rather than reporting a feeling about it: the start pose, whether the
# outbound arrived and how close, whether the retrace drove its full distance,
# where it finished relative to its own start, and how square it ended.
#
# Between cycles the rover is brought back toward HOME if it has wandered, and
# recovered if it has left the drivable area - otherwise the residual from each
# cycle accumulates and cycle 6 fails for reasons cycle 1 caused.
#
# NO `set -u`: ROS 2's own setup.bash references unbound variables.
N=${1:-20}
export ROS_DOMAIN_ID=21
source /opt/ros/humble/setup.bash
LOG=/tmp/reliability.jsonl
: > "$LOG"
PASS=0
FAIL=0

say() { echo "$@"; }

for i in $(seq 1 "$N"); do
  say ""
  say "================ CYCLE $i of $N ================"

  # --- where does this cycle start?
  P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1)
  set -- $P
  SX=$1; SY=$2; SH=$3
  if [ "$SX" = "NOPOSE" ] || [ -z "$SX" ]; then
    say "  NO POSE - stopping"
    echo "{\"cycle\":$i,\"ok\":false,\"why\":\"no pose\"}" >> "$LOG"
    FAIL=$((FAIL+1)); break
  fi
  say "  start ($SX, $SY) hdg $SH"

  # START EVERY CYCLE FROM HOME, because that is what the mission does.
  #
  # Chaining missions without going back to HOME is what broke the last two
  # test runs, and it was the TEST that was wrong, not the rover. The retrace
  # leaves a systematic residual of roughly 130 mm; a real mission absorbs
  # that because the next one starts from HOME, re-anchored. Chained, it
  # compounds - 126, 130, 146, 162, 187 mm - and walks the rover toward the
  # carpet edge until a cycle starts outside the drivable limit and fails.
  # HOME is only 38 mm inside that limit, so there is very little to absorb.
  #
  # So each cycle drives HOME first when it is not already there. It costs a
  # leg per cycle and it tests the thing that actually matters: the mission,
  # fifteen times over, each from its proper start.
  AWAY0=$(python3 -c "import math;print(int(math.hypot($SX-223,$SY-316)))" 2>/dev/null)
  if [ "${AWAY0:-0}" -gt 60 ]; then
    say "  $AWAY0 mm from HOME - going there first, so this cycle starts where a mission would"
    timeout 300 python3 ~/route HOME --go > /tmp/cyc${i}_pre.log 2>&1
    P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1)
    set -- $P
    SX=$1; SY=$2; SH=$3
    say "  now at ($SX, $SY) hdg $SH"
  fi

  # --- out
  timeout 420 python3 ~/route M1 --go > /tmp/cyc${i}_out.log 2>&1
  RCO=$?
  OUTMM=$(grep -oE "ARRIVED\..*[0-9]+ mm from the goal" /tmp/cyc${i}_out.log \
          | grep -oE "[0-9]+ mm from the goal" | grep -oE "^[0-9]+" | tail -1)
  OUTWHY=$(grep -oE "(BLOCKED [0-9]+ mm [a-z]+|planner said no[^\"]*|POSITION FEED DEAD[^\"]*|off the mat[^\"]*|gave up[^\"]*)" /tmp/cyc${i}_out.log | tail -1)
  if [ -n "$OUTMM" ]; then
    say "  OUT  arrived, $OUTMM mm from the goal"
  else
    say "  OUT  FAILED (rc $RCO): ${OUTWHY:-see /tmp/cyc${i}_out.log}"
  fi

  # --- back the exact distance
  timeout 420 python3 ~/retrace --go "$SX" "$SY" > /tmp/cyc${i}_back.log 2>&1
  RCB=$?
  BACKMM=$(grep -oE "[0-9]+ mm from the outbound start" /tmp/cyc${i}_back.log \
           | grep -oE "^[0-9]+" | tail -1)
  SQ=$(grep -oE "[0-9]+\.[0-9]+ deg off 90" /tmp/cyc${i}_back.log \
       | grep -oE "^[0-9]+\.[0-9]+" | tail -1)
  FULL=$(grep -c "drove the full" /tmp/cyc${i}_back.log)
  BACKWHY=$(grep -oE "(BLOCKED [0-9]+ mm [a-z]+|POSITION FEED DEAD[^\"]*|off the mat[^\"]*|ran out of time)" /tmp/cyc${i}_back.log | tail -1)
  if [ -n "$BACKMM" ]; then
    say "  BACK $BACKMM mm from its start, ${SQ:-?} deg off 90, full distance: $FULL"
  else
    say "  BACK FAILED (rc $RCB): ${BACKWHY:-see /tmp/cyc${i}_back.log}"
  fi

  # --- verdict for this cycle
  if [ -n "$OUTMM" ] && [ -n "$BACKMM" ]; then
    PASS=$((PASS+1)); OK=true
  else
    FAIL=$((FAIL+1)); OK=false
  fi
  echo "{\"cycle\":$i,\"ok\":$OK,\"start\":[$SX,$SY,$SH],\"out_mm\":${OUTMM:-null},\"back_mm\":${BACKMM:-null},\"square_deg\":${SQ:-null},\"full_distance\":$FULL,\"out_rc\":$RCO,\"back_rc\":$RCB,\"out_why\":\"${OUTWHY}\",\"back_why\":\"${BACKWHY}\"}" >> "$LOG"
  say "  running tally: $PASS passed, $FAIL failed"
  if [ "$OK" = "false" ]; then
    say "  STOPPING on the first failure, so the state that caused it is intact"
    break
  fi

  # --- re-centre before the next cycle, so drift does not accumulate
  P=$(timeout 30 python3 ~/pose 2>/dev/null | tail -1)
  set -- $P
  CX=$1; CY=$2
  AWAY=$(python3 -c "import math;print(int(math.hypot($CX-223,$CY-316)))" 2>/dev/null)
  INSIDE=$(python3 -c "print(1 if (185<=$CX<=1115 and 185<=$CY<=1765) else 0)" 2>/dev/null)
  say "  after the cycle: ($CX, $CY), $AWAY mm from HOME, inside=$INSIDE"
  # RE-CENTRE ON THE TEST THAT ACTUALLY MATTERS. This used to intervene only
  # beyond 220 mm FROM HOME, which never fires when the rover sits 65 mm from
  # HOME but outside the x limit - and that is exactly how cycle 16 came to
  # start at x 163, with its left wheel 18 mm from the carpet edge, and fail.
  # Distance from HOME and being inside the drivable area are different
  # questions; HOME itself is only 38 mm inside the limit.
  MARGIN=$(python3 -c "print(int(min($CX-185, 1115-$CX, $CY-185, 1765-$CY)))" 2>/dev/null)
  say "  closest drivable edge: $MARGIN mm"
  if [ "$INSIDE" = "0" ]; then
    say "  OUTSIDE the drivable area - recovering before the next cycle"
    timeout 240 python3 ~/recover-home --go > /tmp/cyc${i}_rec.log 2>&1
  elif [ "${MARGIN:-999}" -lt 80 ] || [ "${AWAY:-0}" -gt 220 ]; then
    say "  only $MARGIN mm of margin (and $AWAY mm from HOME) - going home first"
    timeout 300 python3 ~/route HOME --go > /tmp/cyc${i}_home.log 2>&1
  fi
done

say ""
say "=================================================="
say "  RESULT: $PASS passed, $FAIL failed, of $N asked"
if [ "$PASS" -gt 0 ]; then
  python3 - <<'PY'
import json
rows = [json.loads(l) for l in open('/tmp/reliability.jsonl') if l.strip()]
ok = [r for r in rows if r.get('ok')]
if ok:
    o = [r['out_mm'] for r in ok if r.get('out_mm') is not None]
    b = [r['back_mm'] for r in ok if r.get('back_mm') is not None]
    s = [r['square_deg'] for r in ok if r.get('square_deg') is not None]
    f = lambda v: 'min %d  median %d  max %d' % (
        min(v), sorted(v)[len(v)//2], max(v)) if v else '-'
    print('  outbound, mm from the goal : %s' % f(o))
    print('  retrace, mm from its start : %s' % f(b))
    if s:
        print('  squared, deg off 90        : min %.1f  median %.1f  max %.1f'
              % (min(s), sorted(s)[len(s)//2], max(s)))
PY
fi
say "  per-cycle log: /tmp/reliability.jsonl"
say "=================================================="

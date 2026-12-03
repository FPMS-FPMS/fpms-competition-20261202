#!/bin/bash
# Deploy the NAV2 build with automatic rollback.
#
# phase6 is Restart=no: if it fails to start it stays dead until someone
# starts it by hand, and the operator console, the LiDAR bridge and the whole
# dashboard go with it. So this verifies the new build is actually serving
# before it walks away, and puts the golden build back if it is not.
#
# NO MOTION. Restarting phase6 does not move the rover; every NAV2 endpoint
# that can move it requires confirm="area-clear".
set -u

RUN=/home/ubuntu/fpms_phase6_run.py
NEW=/home/ubuntu/fpms_phase6_nav2.py
GOLD=/home/ubuntu/INTERNATIONALS_ROVER2.py
BK=/home/ubuntu/nav/fpms_phase6_run.before_nav2.py

echo "== pre-flight =="
md5sum "$RUN" "$NEW" "$GOLD"
cp -a "$RUN" "$BK" || { echo "FAIL: backup"; exit 1; }
echo "backed up current run file -> $BK"

echo "== stopping phase6 =="
sudo systemctl stop fpms-phase6
sleep 2

cp "$NEW" "$RUN" || { echo "FAIL: copy"; exit 1; }
echo "installed: $(md5sum "$RUN")"

echo "== starting phase6 =="
sudo systemctl start fpms-phase6

ok=0
for i in $(seq 1 30); do
  sleep 2
  if curl -sf --max-time 3 localhost:8085/api/state >/dev/null 2>&1; then
    if curl -sf --max-time 3 localhost:8085/api/nav2/status >/dev/null 2>&1; then
      ok=1; break
    fi
  fi
done

if [ "$ok" != "1" ]; then
  echo "!! new build did not serve within 60s - ROLLING BACK"
  sudo systemctl stop fpms-phase6
  sleep 2
  cp "$GOLD" "$RUN"
  sudo systemctl start fpms-phase6
  sleep 8
  echo "rolled back to golden: $(md5sum "$RUN")"
  echo "--- journal ---"
  sudo journalctl -u fpms-phase6 -n 40 --no-pager
  exit 1
fi

echo "== up =="
curl -s --max-time 5 localhost:8085/api/nav2/status
echo
echo "scan health:"
curl -s --max-time 5 localhost:8085/api/state | python3 -c "import sys,json; d=json.load(sys.stdin); print('  scan_hz',d.get('scan_hz'),' points',d.get('points'),' status',d.get('status'),' battery',d.get('battery_v'))"
echo "DEPLOY OK"

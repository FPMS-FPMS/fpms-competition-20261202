#!/bin/bash
# Keep Rover 2 on FPMS_Net for as long as it is powered.
#
# wpa_supplicant (netplan-wpa-wlan0) re-associates on its own when the AP comes
# back - usually. This is the backstop for when it does not: every 15 s ping
# the ground station (192.168.137.1, the FPMS_Net AP). After 4 misses in a row,
# escalate one step at a time and log each: wpa_cli reconnect -> restart the
# netplan wpa unit -> networkctl reconfigure wlan0. Never gives up.
LAPTOP=192.168.137.1
FAILS=0; STEP=0
logger -t fpms-wifi "watchdog up - keeping wlan0 on FPMS_Net"
while true; do
  if ping -c1 -W2 "$LAPTOP" >/dev/null 2>&1; then
    [ "$FAILS" -ge 4 ] && logger -t fpms-wifi "ground station reachable again"
    FAILS=0; STEP=0
  else
    FAILS=$((FAILS+1))
    if [ "$FAILS" -ge 4 ]; then
      case "$STEP" in
        0) logger -t fpms-wifi "ground station unreachable ${FAILS}x - wpa_cli reconnect"
           wpa_cli -i wlan0 reconnect >/dev/null 2>&1 ;;
        1) logger -t fpms-wifi "still unreachable - restarting netplan-wpa-wlan0"
           systemctl restart netplan-wpa-wlan0.service ;;
        *) logger -t fpms-wifi "still unreachable - networkctl reconfigure wlan0"
           networkctl reconfigure wlan0 ;;
      esac
      STEP=$(( STEP < 2 ? STEP+1 : 2 )); FAILS=0
      sleep 20
    fi
  fi
  sleep 15
done

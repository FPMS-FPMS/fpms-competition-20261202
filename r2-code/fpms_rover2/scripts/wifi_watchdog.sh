#!/bin/bash
# Keep Rover 2 on FPMS_Net for as long as it is powered.
#
# wpa_supplicant (netplan-wpa-wlan0) re-associates on its own when the AP comes
# back - usually. This is the backstop for when it does not: every 15 s ping
# the ground station (192.168.137.1, the FPMS_Net AP). After 4 misses in a row,
# escalate one step at a time and log each: wpa_cli reconnect -> restart the
# netplan wpa unit -> networkctl reconfigure wlan0. Never gives up.
#
# 2026-11-11 reboot test: wlan0 had carrier at 9 s but NO IPv4 until 138 s - the first association never got a
# DHCP lease, wpa_cli reconnect (55 s) did not help, only restarting netplan-wpa-wlan0 (135 s) did. And the ROS
# handshake, started at 10 s with no network, stayed undiscoverable from the laptop ("WAITING"). So:
#  * carrier but no IPv4 for NOIP_S -> restart netplan-wpa-wlan0 straight away (checked every 5 s);
#  * the first time the ground station answers after any trouble, restart the DDS units that talk to the
#    laptop (fpms-handshake), because a participant created without the interface is never discovered.
LAPTOP=192.168.137.1
NOIP_S=20
FAILS=0; STEP=0; NOIP=0; TROUBLE=0; HEALED_DDS=0
DDS_UNITS="fpms-handshake"
logger -t fpms-wifi "watchdog up - keeping wlan0 on FPMS_Net"
while true; do
  if ! ip -4 -o addr show dev wlan0 scope global 2>/dev/null | grep -q inet; then
    NOIP=$((NOIP+5)); TROUBLE=1
    if [ "$NOIP" -ge "$NOIP_S" ]; then
      logger -t fpms-wifi "wlan0 has no IPv4 for ${NOIP}s - restarting netplan-wpa-wlan0"
      systemctl restart netplan-wpa-wlan0.service
      NOIP=0; sleep 15
    fi
    sleep 5; continue
  fi
  NOIP=0
  if ping -c1 -W2 "$LAPTOP" >/dev/null 2>&1; then
    [ "$FAILS" -ge 4 ] && logger -t fpms-wifi "ground station reachable again"
    if [ "$TROUBLE" = 1 ] && [ "$HEALED_DDS" = 0 ]; then
      logger -t fpms-wifi "network is up after trouble - restarting $DDS_UNITS so the laptop can discover it"
      systemctl restart $DDS_UNITS; HEALED_DDS=1
    fi
    FAILS=0; STEP=0; TROUBLE=0
  else
    FAILS=$((FAILS+1)); TROUBLE=1; HEALED_DDS=0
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

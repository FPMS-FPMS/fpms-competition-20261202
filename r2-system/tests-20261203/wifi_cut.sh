#!/bin/bash
# 2026-12-03 Wi-Fi cut test (operator: "Yes, run it now"): Rover 2 ONLY leaves FPMS_Net for $1 s, then rejoins by
# itself. Safety net if the address does not come back: restart its wpa_supplicant, then netplan apply.
S=${1:-20}; L=/tmp/fpms-wifi-cut.log
say() { echo "$(date +%T.%3N) $*" >> $L; logger -t fpms-wifi-cut -- "$*"; }
say "CUT: leaving FPMS_Net for $S s"; wpa_cli -i wlan0 disconnect >/dev/null
sleep "$S"
say "RECONNECT"; wpa_cli -i wlan0 reconnect >/dev/null
for i in $(seq 1 60); do ip -4 -o addr show wlan0 | grep -q "192.168.50." && break; sleep 1; done
if ip -4 -o addr show wlan0 | grep -q "192.168.50."; then say "address back ${i} s after reconnect"; exit 0; fi
say "NO address after 60 s - restarting netplan-wpa-wlan0"; systemctl restart netplan-wpa-wlan0.service; sleep 40
ip -4 -o addr show wlan0 | grep -q "192.168.50." && { say "back after the wpa restart"; exit 0; }
say "still none - netplan apply"; netplan apply; sleep 30; say "after netplan apply: $(ip -4 -o addr show wlan0 | awk '{print $4}')"

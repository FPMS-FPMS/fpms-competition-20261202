#!/usr/bin/env bash
# Hands-on pin diagnostics for the water board, via waterd.
#   pintest.sh pulse <gpio> [secs]   repeatedly pulse one pin so you can
#                                    reseat/wiggle a wire and watch
#   pintest.sh sweep                 step through every safe GPIO, printing
#                                    each one as it fires
W=http://127.0.0.1:8087
send() { curl -sX POST --max-time 8 "$W/cmd?c=$(echo "$1" | sed "s/ /%20/g")" >/dev/null 2>&1; }

case "${1:-}" in
  pulse)
    GP=${2:-4}; SECS=${3:-90}
    echo "pulsing GPIO $GP for ${SECS}s -- 1s on, 1s off"
    END=$(( $(date +%s) + SECS ))
    while [ $(date +%s) -lt $END ]; do
      send "PIN TEST $GP 1000"
      sleep 2
    done
    echo done
    ;;
  sweep)
    echo "Sweeping. Each pin is HIGH for 2s, then 2s idle."
    echo "Say which number was showing when the pump ran."
    n=0
    for GP in 4 5 6 8 9 10 11 12 13 14 15 16 17 18 21 1 2 7 38 39 40 41 42 47; do
      n=$((n+1))
      printf "  [%2d]  GPIO %-2s  ... " "$n" "$GP"
      send "PIN TEST $GP 2000"
      sleep 2.3
      echo "off"
      sleep 2
    done
    echo "sweep complete"
    ;;
  *) sed -n "2,8p" "$0" ;;
esac

#!/usr/bin/env bash
# Flash the FPMS water firmware onto the ESP32-S3.
#
# The board must already be in ROM download mode:
#   hold BOOT, tap RESET, release BOOT
# Confirm with:  lsusb | grep -i espressif   ->  you want 303a:1001
#
# After flashing, tap RESET once to leave download mode.

set -u

BUILD_DIR="/home/ubuntu/water/pio_water/.pio/build/water"
PY=/usr/bin/python3

echo "=== looking for build artifacts ==="
for f in firmware.bin bootloader.bin partitions.bin; do
    if [ ! -f "$BUILD_DIR/$f" ]; then
        echo "MISSING: $BUILD_DIR/$f"
        echo "The firmware has not been built. Run:"
        echo "  cd /home/ubuntu/water/pio_water && /home/ubuntu/.local/bin/pio run"
        exit 1
    fi
    printf '  %-18s %s bytes\n' "$f" "$(stat -c%s "$BUILD_DIR/$f")"
done

# boot_app0 lives in the framework package, not the build dir
BOOT_APP0=$(find /home/ubuntu/.platformio/packages/framework-arduinoespressif32 \
              -name boot_app0.bin 2>/dev/null | head -1)
if [ -z "$BOOT_APP0" ]; then
    echo "WARNING: boot_app0.bin not found; flashing without it."
fi

echo
echo "=== waiting for a board in download mode ==="
# Detect via lsusb: the ROM bootloader / USB-Serial-JTAG enumerates as
# 303a:1001, the running TinyUSB app firmware as 303a:4001. Checking the
# descriptor is instant; probing with esptool takes ~30 s per failed port.
PORT=""
for i in $(seq 1 30); do
    if lsusb 2>/dev/null | grep -qi "303a:1001"; then
        sleep 1
        for p in /dev/ttyACM0 /dev/ttyACM1 /dev/ttyACM2; do
            # Never touch ttyUSB0 (motor board) or ttyUSB1 (LiDAR).
            [ -e "$p" ] && PORT="$p" && break
        done
        [ -n "$PORT" ] && break
    fi
    printf "."
    sleep 1
done
echo

if [ -z "$PORT" ]; then
    cat <<'MSG'
No ESP32-S3 in download mode was seen.

Put it in download mode by hand:
  1. hold BOOT
  2. tap RESET (or EN)
  3. release BOOT

Then check:  lsusb | grep -i espressif
You want 303a:1001, not 303a:4001.
MSG
    exit 1
fi

echo "found board on $PORT"
echo
echo "=== flashing ==="

ARGS=(--chip esp32s3 --port "$PORT" --baud 460800
      --before default_reset --after hard_reset
      write_flash -z --flash_mode dio --flash_freq 80m --flash_size 4MB
      0x0     "$BUILD_DIR/bootloader.bin"
      0x8000  "$BUILD_DIR/partitions.bin")
[ -n "$BOOT_APP0" ] && ARGS+=(0xe000 "$BOOT_APP0")
ARGS+=(0x10000 "$BUILD_DIR/firmware.bin")

$PY -m esptool "${ARGS[@]}"
rc=$?

echo
if [ $rc -eq 0 ]; then
    cat <<'MSG'
=== flashed OK ===

Tap RESET once, then verify:
  python3 /home/ubuntu/water/watertool.py find
  python3 /home/ubuntu/water/watertool.py mon 10
MSG
else
    echo "=== flash FAILED (rc=$rc) ==="
    echo "Re-enter download mode (hold BOOT, tap RESET, release BOOT) and retry."
fi
exit $rc

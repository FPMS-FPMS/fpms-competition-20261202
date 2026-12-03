#!/usr/bin/env python3
"""Power-cycle the USB port the water ESP32 is on (what unplug/replug does), with the hub's
PORT_POWER feature - the uhubctl method, libusb through ctypes. Needs root.
2026-10-29: after a pump spike the pump driver latches (pin ON, pump silent); a reset or a
reflash does not clear it, only removing power does.

    sudo python3 ~/water/usb_power_cycle.py [off_seconds]
"""
import ctypes
import os
import re
import sys
import time

DEV = "/dev/serial/by-id/usb-Espressif_USB_JTAG_serial_debug_unit_AC:27:6E:A4:E3:1C-if00"
CLEAR_FEATURE, SET_FEATURE, PORT_POWER, RT_OTHER_CLASS = 1, 3, 8, 0x23


def esp_port():
    """(bus, port) of the root-hub port the ESP32 hangs off, e.g. (7, 1) for '7-1'."""
    tty = os.path.basename(os.path.realpath(DEV))
    p = os.path.realpath("/sys/class/tty/%s/device" % tty)
    name = os.path.basename(os.path.dirname(p))
    m = re.match(r"^(\d+)-(\d+)$", name)
    if not m:
        raise SystemExit("water ESP32 is not directly on a root-hub port (%s)" % name)
    return int(m.group(1)), int(m.group(2))


def power_cycle(bus, port, off_s=2.0):
    lib = ctypes.CDLL("libusb-1.0.so.0")
    lib.libusb_get_device_list.restype = ctypes.c_ssize_t
    lib.libusb_get_bus_number.argtypes = [ctypes.c_void_p]
    lib.libusb_get_device_address.argtypes = [ctypes.c_void_p]
    lib.libusb_open.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
    ct = lib.libusb_control_transfer
    ct.argtypes = [ctypes.c_void_p, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_uint16,
                   ctypes.c_uint16, ctypes.c_void_p, ctypes.c_uint16, ctypes.c_uint]
    ctx = ctypes.c_void_p()
    if lib.libusb_init(ctypes.byref(ctx)) != 0:
        raise SystemExit("libusb_init failed")
    lst = ctypes.POINTER(ctypes.c_void_p)()
    n = lib.libusb_get_device_list(ctx, ctypes.byref(lst))
    hub = None
    for i in range(n):
        d = lst[i]
        if lib.libusb_get_bus_number(d) == bus and lib.libusb_get_device_address(d) == 1:
            hub = d
            break
    if hub is None:
        raise SystemExit("root hub of bus %d not found" % bus)
    h = ctypes.c_void_p()
    r = lib.libusb_open(hub, ctypes.byref(h))
    if r != 0:
        raise SystemExit("cannot open root hub %d (libusb %d) - run as root" % (bus, r))
    r1 = ct(h, RT_OTHER_CLASS, CLEAR_FEATURE, PORT_POWER, port, None, 0, 1000)
    print("port %d-%d power OFF -> %d" % (bus, port, r1), flush=True)
    time.sleep(off_s)
    r2 = ct(h, RT_OTHER_CLASS, SET_FEATURE, PORT_POWER, port, None, 0, 1000)
    print("port %d-%d power ON  -> %d" % (bus, port, r2), flush=True)
    lib.libusb_close(h)
    lib.libusb_free_device_list(lst, 1)
    lib.libusb_exit(ctx)
    return r1 == 0 and r2 == 0


if __name__ == "__main__":
    b, p = esp_port()
    sys.exit(0 if power_cycle(b, p, float(sys.argv[1]) if len(sys.argv) > 1 else 2.0) else 1)

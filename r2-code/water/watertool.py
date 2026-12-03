#!/usr/bin/env python3
"""
watertool.py -- Pi-side console for the FPMS water ESP32-S3.

Talks the line protocol the firmware exposes on /dev/serial/by-path/<...>.
Used for calibration and manual testing. The long-running supervisor that
enforces the fault-stop is waterd.py, not this.

  watertool.py find                 locate the water board by ID? handshake
  watertool.py mon [secs]           stream status lines
  watertool.py raw [secs]           print raw ADC only, one per line
  watertool.py cmd "<command>"      send one command, print the replies
  watertool.py calfull              capture the FULL reference (sensor in water)
  watertool.py caldry               capture the DRY reference (sensor in air)
  watertool.py show                 show stored calibration
"""
import os, sys, time, glob, serial

BAUD = 115200
# Cache of the last port that answered, so back-to-back invocations do not
# each pay a full rescan -- and do not race each other while the CDC port
# is still settling after the previous close.
PORT_HINT_FILE = "/home/ubuntu/water/water_port"


def candidate_ports():
    """Plausible ports for the water board, safest naming scheme first.

    /dev/ttyUSB* is EXCLUDED deliberately. On this rover those are the
    Yahboom motor board and the D500 LiDAR. Probing writes "ID?" to a port,
    and writing an unexpected string to the motor board is not something a
    calibration tool should ever be able to do by accident. The water board
    is a native-USB CDC device and always appears as ttyACM*.
    """
    import os
    seen, out = set(), []
    for pat in ("/dev/serial/by-id/*Espressif*", "/dev/serial/by-id/*JTAG*",
                "/dev/ttyACM*"):
        for p in sorted(glob.glob(pat)):
            try:
                real = os.path.realpath(p)
            except OSError:
                continue
            if real in seen or not real.startswith("/dev/ttyACM"):
                continue
            seen.add(real)
            out.append(p)
    return out


def open_port(port, timeout=0.3):
    """Open a port the way the ESP32-S3's hardware USB-CDC needs.

    Two things matter here. DTR must be asserted -- HWCDC treats DTR as
    "a terminal is attached" and discards output when it is low, which
    presents as a totally silent board. And RTS must be left low, because
    on a UART-bridge board RTS drives EN and would hold the chip in reset.
    """
    s = serial.Serial()
    s.port = port
    s.baudrate = BAUD
    s.timeout = timeout
    s.dtr = True
    s.rts = False
    s.open()
    try:
        s.dtr = True
        s.rts = False
    except Exception:
        pass
    return s


def readline_safe(s):
    """readline() that tolerates the transient USB-CDC read error.

    Right after enumeration the kernel can report the port readable while
    returning nothing, which pyserial raises on. That is not a real fault.
    """
    try:
        return s.readline()
    except serial.SerialException:
        time.sleep(0.1)
        return b""


def probe(port, timeout=4.0):
    """Return the ID string if this port is the water board, else None."""
    try:
        s = open_port(port)
    except Exception:
        return None
    try:
        time.sleep(1.5)                 # let any reset-on-open settle
        try:
            s.reset_input_buffer()
        except Exception:
            pass
        deadline = time.time() + timeout
        while time.time() < deadline:
            s.write(b"ID?\n")
            s.flush()
            t2 = time.time() + 0.8
            while time.time() < t2:
                ln = readline_safe(s).decode("utf-8", "replace").strip()
                if ln.startswith("ID ") and "FPMS-WATER" in ln:
                    return ln[3:]
        return None
    finally:
        try:
            s.close()
        except Exception:
            pass


def saved_port():
    try:
        with open(PORT_HINT_FILE) as f:
            p = f.read().strip()
        return p or None
    except OSError:
        return None


def remember_port(p):
    try:
        with open(PORT_HINT_FILE, "w") as f:
            f.write(p + "\n")
    except OSError:
        pass


def find_port(verbose=True, attempts=3):
    """Locate the board. Retries: the CDC port needs a moment between opens."""
    for attempt in range(attempts):
        p = saved_port()
        if p and os.path.exists(p):
            ident = probe(p)
            if ident:
                if verbose:
                    print("found %s  ->  %s" % (p, ident))
                return p
            if verbose and attempt == 0:
                print("cached port did not answer, rescanning")

        for c in candidate_ports():
            if verbose:
                print("probing %s ..." % c, flush=True)
            ident = probe(c)
            if ident:
                if verbose:
                    print("FOUND %s  ->  %s" % (c, ident))
                remember_port(c)
                return c

        if attempt + 1 < attempts:
            time.sleep(1.5)
    return None


class Board:
    def __init__(self, port):
        self.port = port
        self.s = open_port(port)
        time.sleep(1.5)
        try:
            self.s.reset_input_buffer()
        except Exception:
            pass

    def send(self, cmd):
        self.s.write((cmd.strip() + "\n").encode())
        self.s.flush()

    def lines(self, secs):
        end = time.time() + secs
        while time.time() < end:
            ln = readline_safe(self.s).decode("utf-8", "replace").strip()
            if ln:
                yield ln

    def ask(self, cmd, secs=2.0):
        try:
            self.s.reset_input_buffer()
        except Exception:
            pass
        self.send(cmd)
        return list(self.lines(secs))

    def close(self):
        try:
            self.s.close()
        except Exception:
            pass


def parse_st(ln):
    """Parse a 'ST ...' telemetry line into a dict."""
    if not ln.startswith("ST "):
        return None
    d = {"state": ln.split()[1]}
    for tok in ln.split()[2:]:
        if "=" in tok:
            k, v = tok.split("=", 1)
            d[k] = v
    return d


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    act = sys.argv[1]

    if act == "find":
        p = find_port()
        if not p:
            print("NOT FOUND -- no port answered the ID? handshake")
            return 1
        print(p)
        return 0

    port = find_port(verbose=False)
    if not port:
        print("ERROR: water board not found on any serial port", file=sys.stderr)
        return 1

    b = Board(port)
    try:
        if act == "mon":
            secs = float(sys.argv[2]) if len(sys.argv) > 2 else 15
            for ln in b.lines(secs):
                print(ln, flush=True)

        elif act == "raw":
            secs = float(sys.argv[2]) if len(sys.argv) > 2 else 15
            for ln in b.lines(secs):
                d = parse_st(ln)
                if d:
                    print("%s %s" % (d.get("raw"), d.get("lvl")), flush=True)

        elif act == "cmd":
            for ln in b.ask(sys.argv[2], 2.5):
                print(ln)

        elif act in ("calfull", "caldry"):
            which = "FULL" if act == "calfull" else "DRY"
            print("settling 4 s ...")
            time.sleep(4)
            for ln in b.ask("CAL " + which, 2.0):
                print(ln)
            for ln in b.ask("CAL SHOW", 2.0):
                if ln.startswith("CAL "):
                    print(ln)

        elif act == "show":
            for ln in b.ask("CAL SHOW", 2.0):
                if ln.startswith("CAL "):
                    print(ln)

        else:
            print(__doc__)
            return 2
    finally:
        b.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

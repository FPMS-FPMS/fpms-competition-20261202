"""R1ESP IDLE (fpms-sleep): stop the pump firmware at the REPL with BOTH pump pins driven LOW, the radio OFF, the CPU at
80 MHz - and HOLD the serial port open (closing it can pulse the board's reset). On SIGTERM (fpms-wake): Ctrl-D soft
reset = the firmware boots again (main.py drives the pump pins LOW first), then exit."""
import os, signal, sys, time
import serial
PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
s = serial.Serial(PORT, 115200, timeout=0.3)
def rd(t):
    time.sleep(t)
    return s.read(8192).decode(errors='replace')
s.write(b'\r\x03\x03'); out = rd(1.2)
for c in ("from machine import Pin", "p4 = Pin(4, Pin.OUT, value=0); p5 = Pin(5, Pin.OUT, value=0); p21 = Pin(21, Pin.OUT, value=0)",
          "import network", "network.WLAN(network.STA_IF).active(False); network.WLAN(network.AP_IF).active(False)",
          "import machine; machine.freq(80000000)",
          "print('IDLE pins', p4.value(), p5.value(), p21.value(), 'radio', network.WLAN(network.STA_IF).active(), 'MHz', machine.freq() // 1000000)"):
    s.write(c.encode() + b'\r'); out += rd(0.6)
print(out.replace('\r', '')[-400:], flush=True)
def wake(sig, frm):
    s.write(b'\x04'); time.sleep(0.8); s.close(); os._exit(0)
signal.signal(signal.SIGTERM, wake)
open('/tmp/fpms_esp_idle.pid', 'w').write(str(os.getpid()))
while True:
    time.sleep(60)

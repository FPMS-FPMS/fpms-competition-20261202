#!/usr/bin/env python3
"""Rover 1 SPEAKER v2 (2026-11-09): a Jabra SPEAK 410 on USB plays prerecorded clips - no AI, no speech synthesis.

    /fpms/speaker  (std_msgs/String) in:   "<clip>" or "play <clip>"  - a file in ~/sounds (.wav or .mp3; name with or
                                            without the extension); a new clip interrupts the one playing
                                           "queue <clip>"             - play after the current one
                                           "stop"                     - silence now
                                           "volume <0-100>"           - the Jabra's loudness
                                           a trailing " #<id>"        - de-duplicates repeats (rover1-say sends 3)
    /fpms/speaker/state (String) out:      "playing <clip>" | "idle" | "volume N" | "error ..."

v3 - FAST CONTROL + EARS (2026-11-09): the same commands also arrive as UDP on port 8796 (Cortex and rover1-say -
instant, no ROS discovery), and the Jabra's MICROPHONE streams to the laptop (UDP 192.168.137.1:8797, 16 kHz mono,
20 ms packets, first byte 1 while a clip is playing) for the offline voice commands. "mic on" / "mic off".

v2 - NO CLICKS: v1 opened the sound device for every clip (aplay/mpg123 per file) and the Jabra popped as it
switched on and off. Now ONE output stream stays open (silence between clips), every clip is decoded to 48 kHz
stereo first, and gets a 15 ms fade-in/out; an interrupted clip fades out in 25 ms instead of cutting.
"""
import json, os, socket, subprocess, threading, time, wave

import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

SOUNDS = os.path.expanduser("~/sounds")
DEV = "plughw:CARD=USB,DEV=0"
SR, CH = 48000, 2
CHUNK = 960                          # 20 ms
CTL_PORT = 8796
MIC_TO = ("192.168.137.1", 8797)
CFG = os.path.expanduser("~/.fpms_speaker.json")
JABRA_VID, JABRA_PID, JABRA_IF, JABRA_EP = 0x0b0e, 0x0412, 3, 0x81   # 2026-11-20: the call buttons (HID interface)


def decode(path):
    """int16 array (n, 2) at 48 kHz."""
    if path.lower().endswith(".mp3"):
        raw = subprocess.run(["mpg123", "-q", "-s", "-e", "s16", "-r", str(SR), "--stereo", path],
                             capture_output=True, timeout=60).stdout
        x = np.frombuffer(raw, "<i2")
        return x[: len(x) // 2 * 2].reshape(-1, 2).copy()
    with wave.open(path, "rb") as w:
        ch, sw, sr, n = w.getnchannels(), w.getsampwidth(), w.getframerate(), w.getnframes()
        b = w.readframes(n)
    if sw != 2:
        raise ValueError("only 16-bit WAV (got %d-bit)" % (8 * sw))
    x = np.frombuffer(b, "<i2").reshape(-1, ch).astype(np.float32)
    x = x[:, :2] if ch >= 2 else np.repeat(x, 2, axis=1)
    if sr != SR:                                          # linear resample - fine for speech
        t = np.arange(int(len(x) * SR / sr)) * sr / SR
        x = np.stack([np.interp(t, np.arange(len(x)), x[:, c]) for c in range(2)], 1)
    return x.astype(np.int16)


def faded(x, ms_in=15, ms_out=15):
    x = x.astype(np.float32)
    a, b = int(SR * ms_in / 1000), int(SR * ms_out / 1000)
    if len(x) > a + b:
        x[:a] *= np.linspace(0, 1, a)[:, None]
        x[-b:] *= np.linspace(1, 0, b)[:, None]
    return x.astype(np.int16)


class Speaker(Node):
    def __init__(self):
        super().__init__("fpms_speaker")
        self.pub = self.create_publisher(String, "/fpms/speaker/state", 10)
        self.create_subscription(String, "/fpms/speaker", self.on_cmd, 10)
        self.estop_pub = self.create_publisher(Bool, "/fpms/stop", 10)    # "estop" (voice STOP): the drives' fast stop
        self.lock = threading.Lock()
        self.clip, self.pos, self.name, self.queue = None, 0, None, []
        self.pending = 0              # plays still DECODING (mp3 ~0.2 s): they count as busy for "queue"
        self.out = None
        self.last_tok = None
        try:
            self.cfg = json.load(open(CFG))
        except Exception:
            self.cfg = {"mic": True}
        threading.Thread(target=self.writer, daemon=True).start()
        threading.Thread(target=self.udp_ctl, daemon=True).start()
        threading.Thread(target=self.mic, daemon=True).start()
        threading.Thread(target=self.buttons, daemon=True).start()     # 2026-11-20: red = stop listening
        self.say("idle")

    def say(self, s):
        self.pub.publish(String(data=s))
        self.get_logger().info(s)

    def open_out(self):
        return subprocess.Popen(["aplay", "-q", "-D", DEV, "-t", "raw", "-f", "S16_LE", "-r", str(SR), "-c", str(CH),
                                 "--buffer-time=200000", "--period-time=20000"], stdin=subprocess.PIPE,
                                stderr=subprocess.DEVNULL)

    def writer(self):
        silence = np.zeros((CHUNK, 2), np.int16).tobytes()
        while True:
            if self.out is None or self.out.poll() is not None:
                try:
                    self.out = self.open_out()
                except Exception as e:
                    self.say("error: cannot open the speaker (%s)" % e)
                    time.sleep(2.0)
                    continue
            ended = None
            with self.lock:
                if self.clip is not None:
                    data = self.clip[self.pos:self.pos + CHUNK]
                    self.pos += CHUNK
                    if self.pos >= len(self.clip):
                        ended, self.clip, self.name = self.name, None, None
                    if len(data) < CHUNK:
                        data = np.vstack([data, np.zeros((CHUNK - len(data), 2), np.int16)])
                    buf = data.tobytes()
                else:
                    buf = silence
            try:
                self.out.stdin.write(buf)              # blocks at real time: the device sets the pace
                self.out.stdin.flush()
            except Exception:
                try:
                    self.out.kill()
                except Exception:
                    pass
                self.out = None
                time.sleep(1.0)
                continue
            if ended:
                nxt = None
                with self.lock:
                    if self.queue:
                        nxt = self.queue.pop(0)
                if nxt:
                    self.play(nxt, interrupt=False)
                else:
                    self.say("idle")

    def udp_ctl(self):
        sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sk.bind(("0.0.0.0", CTL_PORT))
        while True:
            try:
                data, addr = sk.recvfrom(2048)
                self.on_cmd(String(data=data.decode("utf-8", "replace")))
                with self.lock:
                    st = {"playing": self.name, "queue": list(self.queue), "mic": bool(self.cfg.get("mic"))}
                sk.sendto(json.dumps(st).encode(), addr)
            except Exception as e:
                self.get_logger().warn("udp control: %s" % e)
                time.sleep(0.5)

    def mic(self):
        """The Jabra's microphone -> the laptop's voice recogniser. Byte 0 = 1 while a clip plays (it hears itself)."""
        sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        while True:
            if not self.cfg.get("mic"):
                time.sleep(1.0)
                continue
            try:
                p = subprocess.Popen(["arecord", "-q", "-D", DEV, "-f", "S16_LE", "-r", "16000", "-c", "1", "-t", "raw",
                                      "--buffer-time=200000"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            except Exception:
                time.sleep(2.0)
                continue
            try:
                while self.cfg.get("mic"):
                    b = p.stdout.read(640)
                    if not b:
                        break
                    flag = b"\x01" if self.clip is not None else b"\x00"
                    try:
                        sk.sendto(flag + b, MIC_TO)
                    except OSError:
                        pass
            finally:
                p.kill()
            time.sleep(1.0)

    def _jabra_led(self, dev, offhook):
        """Output report 3 (Telephony LEDs): bit 0 Off-Hook - the green "in a call" light; the Jabra follows it."""
        dev.ctrl_transfer(0x21, 0x09, (2 << 8) | 3, JABRA_IF, bytes([3, 0x01 if offhook else 0x00, 0x00]))
        self.jabra_led = offhook
        self.jabra_quiet = time.time() + 1.0     # the Jabra echoes a light change as a hook report: not a press

    def buttons(self):
        """THE JABRA'S CALL BUTTONS (2026-11-20, operator: "Add a stop listening button on the speaker. Its the red hang
        up button"): RED = stop listening (mic off), GREEN = listen again (mic on). The Jabra reports its hook switch only
        when it changes, so it is held "in a call" (green light) while the mic is on. Raw USB on the HID interface only."""
        try:
            import usb.core
            import usb.util
        except Exception as e:
            self.get_logger().warn("buttons: pyusb missing (%s) - no call buttons" % e)
            return
        self.jabra_led, self.jabra_quiet = None, 0.0
        while True:
            dev = None
            try:
                dev = usb.core.find(idVendor=JABRA_VID, idProduct=JABRA_PID)
                if dev is None:
                    time.sleep(5.0)
                    continue
                usb.util.claim_interface(dev, JABRA_IF)        # interface 3 only - never set_configuration (audio)
                for _ in range(30):                            # reports queued while nobody read them are old presses
                    try:
                        dev.read(JABRA_EP, 16, timeout=100)
                    except usb.core.USBTimeoutError:
                        break
                self._jabra_led(dev, bool(self.cfg.get("mic")))
                self.get_logger().info("buttons: Jabra call buttons ready - RED = stop listening, GREEN = listen again "
                                       "(light %s)" % ("on" if self.jabra_led else "off"))
                while True:
                    try:
                        r = bytes(dev.read(JABRA_EP, 16, timeout=1000))
                    except usb.core.USBTimeoutError:
                        want = bool(self.cfg.get("mic"))
                        if want != self.jabra_led:             # "mic on/off" came from Cortex or voice: move the light
                            self._jabra_led(dev, want)
                        continue
                    if len(r) < 2 or r[0] != 3 or time.time() < self.jabra_quiet:
                        continue
                    hook = r[1] & 1
                    if hook == 0 and self.cfg.get("mic"):      # RED pressed: hung up
                        self.get_logger().info("buttons: RED (hang up) - stop listening")
                        self.on_cmd(String(data="mic off"))
                        self.jabra_led = False
                        self.on_cmd(String(data="listen_off_en"))
                        self.on_cmd(String(data="queue listen_off_es"))
                    elif hook == 1 and not self.cfg.get("mic"):  # GREEN pressed: answered
                        self.get_logger().info("buttons: GREEN (answer) - listening again")
                        self.on_cmd(String(data="mic on"))
                        self.jabra_led = True
                        self.on_cmd(String(data="listen_on_en"))
                        self.on_cmd(String(data="queue listen_on_es"))
            except Exception as e:
                self.get_logger().warn("buttons: %s - retrying in 3 s" % e)
                time.sleep(3.0)
            finally:
                if dev is not None:
                    try:
                        usb.util.release_interface(dev, JABRA_IF)
                        usb.util.dispose_resources(dev)
                    except Exception:
                        pass

    def find(self, name):
        name = name.strip()
        for cand in (name, name + ".wav", name + ".mp3"):
            p = cand if os.path.isabs(cand) else os.path.join(SOUNDS, cand)
            if os.path.isfile(p):
                return p
        return None

    def cut(self):
        """Fade out whatever is playing (25 ms) instead of cutting it."""
        with self.lock:
            if self.clip is not None:
                n = int(SR * 0.025)
                tail = self.clip[self.pos:self.pos + n].astype(np.float32)
                tail *= np.linspace(1, 0, len(tail))[:, None]
                self.clip, self.pos = tail.astype(np.int16), 0
                self.name = None

    def play(self, name, interrupt=True, counted=False):
        try:
            self._play(name, interrupt)
        finally:
            if counted:
                with self.lock:
                    self.pending = max(0, self.pending - 1)

    def _play(self, name, interrupt=True):
        p = self.find(name)
        if not p:
            self.say("error: no clip '%s' in %s" % (name, SOUNDS))
            return
        try:
            x = faded(decode(p))
        except Exception as e:
            self.say("error: cannot read %s (%s)" % (os.path.basename(p), e))
            return
        if interrupt:
            self.cut()
            time.sleep(0.03)
        with self.lock:
            self.clip, self.pos, self.name = x, 0, os.path.basename(p)
        self.say("playing " + os.path.basename(p))

    def on_cmd(self, msg):
        s = msg.data.strip()
        if not s:
            return
        if " #" in s:
            s, tok = s.rsplit(" #", 1)
            if tok == self.last_tok:
                return
            self.last_tok = tok
        w = s.split(None, 1)
        if w[0] == "estop":
            for _ in range(5):
                self.estop_pub.publish(Bool(data=True))
                time.sleep(0.02)
            self.say("ESTOP published on /fpms/stop")
            return
        if w[0] == "stop":
            with self.lock:
                self.queue.clear()
            self.cut()
            self.say("idle")
        elif w[0] == "mic" and len(w) > 1:
            self.cfg["mic"] = w[1] == "on"
            try:
                json.dump(self.cfg, open(CFG, "w"))
            except Exception:
                pass
            self.say("mic %s" % ("on" if self.cfg["mic"] else "off"))
        elif w[0] == "volume" and len(w) > 1:
            v = max(0, min(100, int(float(w[1]))))
            subprocess.run(["amixer", "-q", "-c", "USB", "sset", "PCM", "%d%%" % v, "unmute"])
            self.say("volume %d" % v)
        elif w[0] == "queue" and len(w) > 1:
            with self.lock:
                busy = self.clip is not None or self.pending > 0
                if busy:
                    self.queue.append(w[1])
            if not busy:
                self.play(w[1])
        else:
            with self.lock:
                self.queue.clear()
            with self.lock:
                self.pending += 1     # 2026-11-11: "x" then "queue y" 13 ms later - y cut x off while x was still decoding
            threading.Thread(target=self.play, args=(w[1] if w[0] == "play" and len(w) > 1 else s,),
                             kwargs={"counted": True}, daemon=True).start()


def main():
    rclpy.init()
    n = Speaker()
    try:
        rclpy.spin(n)
    except Exception:
        pass


if __name__ == "__main__":
    main()

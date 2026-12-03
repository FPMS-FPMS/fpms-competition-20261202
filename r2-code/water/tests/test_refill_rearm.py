"""waterd re-arm (2026-10-29): at the bowl the board switched the refill pump off by itself
("full"/"sensor": slosh) and the pump never ran. A fake board replays that; waterd must turn
it back on, at most SELF_STOP_RETRIES times, and a genuinely full tank must still win."""
import importlib.util, os, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
spec = importlib.util.spec_from_file_location("waterd", os.path.join(sys.path[0], "waterd.py"))
W = importlib.util.module_from_spec(spec); spec.loader.exec_module(W)
W.log = lambda *a: None
ok_all = True
def check(n, c, d=""):
    global ok_all; ok_all &= bool(c); print(("PASS " if c else "FAIL ") + n, d)
def run(board_refuses):
    """board_refuses(k) -> True = the k-th ON command is switched off by the board at once"""
    sent, k = [], [0]
    def tx(cmd):
        sent.append(cmd)
        if cmd.startswith("REFILL:"):
            k[0] += 1
            reply = "OK refill off sensor" if board_refuses(k[0]) else "OK refill on 1900"
            threading.Timer(0.05, lambda: W.parse_line(reply)).start()
    W.tx = tx; W.faulted_now = lambda: False; W._clean_level = lambda: (2000, 50)
    W.BOARD_REPLIES[:] = []
    th = threading.Thread(target=W.pumped_loop, args=("REFILL:1900", 98, 2.0, 10)); th.start(); th.join(10)
    return [c for c in sent if c.startswith("REFILL:")], W.REFILL.get("rearms")
ons, re_ = run(lambda k: k == 1)
check("slosh: board stops the 1st ON -> waterd re-arms once and the pump runs", len(ons) == 2 and re_ == 1, "ON sent %d, rearms %s" % (len(ons), re_))
ons, re_ = run(lambda k: k <= 2)
check("two self-stops in a row -> re-armed twice", len(ons) == 3 and re_ == 2, "ON sent %d, rearms %s" % (len(ons), re_))
ons, re_ = run(lambda k: True)
check("really full (board refuses every time) -> gives up after 3 re-arms, no endless loop", re_ == 3 and len(ons) == 4, "ON sent %d, rearms %s" % (len(ons), re_))
ons, re_ = run(lambda k: False)
check("normal pump (board accepts) -> no re-arm", re_ == 0 and len(ons) == 1, "ON sent %d, rearms %s" % (len(ons), re_))
def run_reply(reply_first):
    sent, k = [], [0]
    def tx(cmd):
        sent.append(cmd)
        if cmd.startswith("REFILL:"):
            k[0] += 1
            reply = reply_first if k[0] == 1 else "OK refill on 1900"
            threading.Timer(0.05, lambda: W.parse_line(reply)).start()
    W.tx = tx; W.BOARD_REPLIES[:] = []
    th = threading.Thread(target=W.pumped_loop, args=("REFILL:1900", 98, 2.0, 10)); th.start(); th.join(10)
    return W.REFILL.get("rearms")
check("firmware bug: instant off maxtime -> re-armed", run_reply("OK refill off maxtime") == 1)
check("firmware bug: instant off hostsilent -> re-armed", run_reply("OK refill off hostsilent") == 1)
check("board says FULL: never re-armed, the pump stays off", run_reply("OK refill off full") == 0)
print("ALL PASS" if ok_all else "SOME FAILED"); sys.exit(0 if ok_all else 1)

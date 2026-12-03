#!/usr/bin/env python3
"""2026-12-03 ~16:15 operator (code freeze lifted for this by the operator): "no. it should never refuse" - after Rover 2's
sensors went ON with zone 2 in alert and the M2 every-5-min repeat said "NOT repeated: Rover 2's tank count is used up
(3 of 3) - REFILL or TANK FULL". Rover 2 now repeats M2 at ANY tank count and sprays (the operator's 12-02 choice for
the zone 1 hand-over was the same: "Always go and spray"). The count still counts and the auto-refill still refills.
Removed: (1) _level_repeat's tank gate, (2) the queued-repeat drop at start, (3) the RESET M2 TIMER "used up" text.
usage: patch_neverrefuse.py MISSION_IN MISSION_OUT   (base: panel_mission 6bd8b949)"""
import sys

si, so = sys.argv[1:3]
s = open(si).read()


def rep(old, new):
    global s
    c = s.count(old)
    if c != 1:
        sys.exit("ANCHOR count %d != 1: %r" % (c, old[:110]))
    s = s.replace(old, new)


rep('''            # 2026-12-02 ~18:12 operator "repeat only while it has water": Rover 2's mission always fires its pump, so
            # the REPEAT stops at SPRAYS_PER_TANK until a refill / TANK FULL (a NEW alert still gets its first run)
            if AUTO.sprays >= SPRAYS_PER_TANK:
                if self.__dict__.get("level_dry_ep") != (name, self.alert_since.get(name), AUTO.sprays):
                    self.level_dry_ep = (name, self.alert_since.get(name), AUTO.sprays)
                    self._ev("%s still in ALERT - %s NOT repeated: Rover 2's tank count is used up (%d of %d) - REFILL "
                             "or TANK FULL on the Rover 2 page, then it repeats again" % (name, ZONE_LABEL[mode],
                                                                                       AUTO.sprays, SPRAYS_PER_TANK))
                continue
''', '''            # 2026-12-02 ~18:12 the REPEAT stopped at SPRAYS_PER_TANK ("repeat only while it has water").
            # 2026-12-03 ~16:15 operator: "it should never refuse" - it repeats at ANY tank count and sprays.
''')
rep('''            if AUTO.sprays >= SPRAYS_PER_TANK:
                m_ = self.queue.pop(0)
                reps.discard(m_)
                self.queued_at.pop(m_, None); self.retry_at.pop(m_, None); self.q_src.pop(m_, None); self.tries.pop(m_, None)
                self._ev("%s repeat dropped: Rover 2's tank count is used up (%d of %d) - REFILL or TANK FULL on the "
                         "Rover 2 page, then it repeats again" % (ZONE_LABEL[m_], AUTO.sprays, SPRAYS_PER_TANK))
                return
''', '''            # 2026-12-03 operator "it should never refuse": no tank-count drop here any more (the settle wait stays)
''')
rep('''        elif mode == "go" and AUTO.sprays >= SPRAYS_PER_TANK and live:
            nxt = ("zone %s is in alert but the tank count is used up (%d of %d) - REFILL or TANK FULL and %s starts"
                   % (zone[0], AUTO.sprays, SPRAYS_PER_TANK, lab))
''', '')
open(so, "w").write(s)
print("patched ->", so)

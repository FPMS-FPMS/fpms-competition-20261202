"""Numbers the rover measures about itself, kept between runs.

WHY PERSIST ANYTHING
--------------------
These are properties of THIS pack on THIS floor today - the turn speed
factor, the coast after the wheels stop, the real millimetres per wheel
millimetre. They are stable within a session and meaningless between
sessions, so they are a hint, never an authority: every one of them is
re-measured on the first opportunity of every run and the stored value is
overwritten.

They are persisted because the alternative is paying for the lesson twice.
Run 193's MOVE 1 asked for 518mm and delivered 421 - 97mm short - because
the coast compensation started at a hardcoded 150mm when the real coast is
53mm. The leg finished beside the obstacle instead of past it, and TURN 2
then aborted at 57mm of body clearance. One number, learned on the first
leg of every run and thrown away at the end of it, cost the whole mission.

EVERY VALUE IS BOUNDED. A stored file is not trusted an inch further than a
fresh measurement would be: anything outside its band is discarded and the
conservative default used instead. A corrupt or hand-edited file can make
the rover cautious. It cannot make it reckless.
"""
import json
import os


PATH = os.path.expanduser("~/.fpms_rover2_learned.json")

# name -> (default, low, high)
BOUNDS = {
    "speed":     (1.00, 0.15, 2.50),   # turn rate vs static calibration
    "fwd_lead":  (50.0,  0.0, 300.0),  # coast after the duty stops, forward
    "rev_lead":  (50.0,  0.0, 300.0),  # ...and in reverse. They differ.
    "fwd_scale": (1.00, 0.75, 1.35),   # real mm per wheel mm, forward
    "rev_scale": (1.00, 0.75, 1.35),   # ...and in reverse. NEVER share these:
                                       # a scale measured on one motion and
                                       # applied open-loop to the other
                                       # overshot a reverse by ~300mm.
}


def load():
    """Stored values, each clamped to its band, defaults for anything odd."""
    out = {k: v[0] for k, v in BOUNDS.items()}
    try:
        with open(PATH) as f:
            raw = json.load(f)
    except Exception:
        return out
    for k, (default, lo, hi) in BOUNDS.items():
        try:
            v = float(raw[k])
        except (KeyError, TypeError, ValueError):
            continue
        if lo <= v <= hi:
            out[k] = v
    return out


def save(values):
    """MERGE the given keys into the file. Best effort.

    READ-MODIFY-WRITE, NOT REPLACE. Two objects learn different things -
    StrongTurn learns the speed factor, StraightDrive learns the coasts and
    the odometry scales - and each used to hold its own copy of the whole
    store from when it was constructed, then write all of it back. So
    whichever saved last silently clobbered the other's learning with values
    that were already stale.

    Run 197 is the evidence: the reverse learned a 57mm coast on RETURN 1,
    and the file still said 53 at the end of the run, because the square-up
    turn that followed wrote its own copy over the top. The learning was
    real, measured, and thrown away by the bookkeeping. (It also happened to
    discard a bad reverse scale, which is not a defence - a mechanism that
    loses good data and bad data at random is not a safety feature.)

    Never let a read-only filesystem end a mission.
    """
    keep = load()
    for k, (default, lo, hi) in BOUNDS.items():
        if k in values:
            keep[k] = round(max(lo, min(hi, float(values[k]))), 4)
    try:
        tmp = PATH + ".tmp"
        with open(tmp, "w") as f:
            json.dump(keep, f, indent=1, sort_keys=True)
        os.replace(tmp, PATH)          # atomic; a killed run cannot truncate it
    except Exception:
        pass
    return keep


def describe(values):
    return "  ".join("%s x%.3f" % (k, v) if "scale" in k or k == "speed"
                     else "%s %.0fmm" % (k, v)
                     for k, v in sorted(values.items()))

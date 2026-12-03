# retired

**plan_to_detector.py** - the marker DETECTOR, replaced 2026-10-11 by
`plan_xy.py` and preprogrammed coordinates in `~/.fpms_zones.json`.

It looked for three objects in a row with 300-700 mm gaps. Nothing in that rule
required them to be ON THE CARPET, so with the mat cleared it locked onto room
furniture and planned to a goal ~2 m off the field - the row it found measured
617/557 mm, a perfectly convincing shape, in completely the wrong place. The
keepout mask caught it by returning no path.

Kept for reference. Do not put it back on the path: having it in the home
directory meant it could be run by mistake.

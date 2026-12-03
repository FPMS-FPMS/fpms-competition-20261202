#!/usr/bin/env python3
"""Pure pose-comparison logic for the FPMS Rover 1 pose watchdog.

NO ROS HERE, ON PURPOSE. This module is imported by pose_watchdog.py (which
does the rclpy plumbing) AND by test_pose_compare.py (which runs offline with
plain python3 on any machine, no ROS). Keeping the decision in one pure
function is what lets the watchdog's logic be unit-tested at all - the ROS
node around it cannot be, on the ground station, because rclpy lives in a
container.

THE PRINCIPLE
The LiDAR pose is ground truth when its confidence is adequate. The fused
pose is dead-reckoning-heavy and can drift or, worse, INVERT - the exact
failure that just happened: the map said forward while the rover went
backward (odom yaw ran backwards; see odom_node.py att_yaw_sign). So we
compare fused against LiDAR and, when the LiDAR is trustworthy and the two
disagree enough, we shout. We do NOT shout when the LiDAR score is poor:
crying wolf on a bad LiDAR fix is how a watchdog gets ignored.

UNITS AT THIS BOUNDARY
A pose is (x_metres, y_metres, yaw_degrees). The /fpms/* topics are in
METRES (REP-103), and we report the disagreement in MILLIMETRES because the
arena frame, the thresholds and every note on this rover are in mm.
"""

import math

# --- thresholds (the knobs the watchdog exposes as ROS params) -------------

# Position disagreement, millimetres. 80 mm is well under the 170 mm the
# rover's own body reaches from the scanner, and comfortably above the LiDAR
# fix's own scatter (it reported 37 then 84 mm from the same box in one run,
# per lidar_pose.py), so a steady 80 mm gap is real drift, not fit noise.
DISAGREE_MM = 80.0

# Heading disagreement, degrees. 8 deg is far larger than the settled LiDAR
# heading jitter and far smaller than the ~180 deg of an inverted/mirrored
# pose, so it catches a real heading flip without tripping on wobble.
DISAGREE_DEG = 8.0

# LiDAR confidence floor. Below this the LiDAR fix is not trusted and NO
# alert is raised no matter how far the poses differ - don't cry wolf on a
# bad LiDAR. Semantics: HIGHER score == MORE confident (0..1 typical). If the
# sibling localiser ever publishes a residual (lower==better) instead, invert
# it before it reaches here; this module assumes higher-is-better.
SCORE_MIN = 0.5


def wrap_deg(a):
    """Fold an angle to [-180, 180) degrees."""
    return (a + 180.0) % 360.0 - 180.0


def _xyyaw(p):
    """Accept (x, y, yaw) as a tuple/list or a dict with x/y/yaw keys."""
    if isinstance(p, dict):
        return float(p['x']), float(p['y']), float(p['yaw'])
    return float(p[0]), float(p[1]), float(p[2])


def compare_poses(fused, lidar, score,
                  disagree_mm=DISAGREE_MM,
                  disagree_deg=DISAGREE_DEG,
                  score_min=SCORE_MIN):
    """Compare the fused pose against the LiDAR pose.

    fused, lidar : (x_m, y_m, yaw_deg) as a 3-sequence or {'x','y','yaw'}.
    score        : LiDAR confidence, higher == more confident.

    Returns (disagreement_mm, disagreement_deg, alert_bool).

    alert_bool is True only when the LiDAR is trustworthy (score >=
    score_min) AND the poses disagree beyond either threshold. A low score
    forces alert_bool False regardless of how far apart the poses are - the
    LiDAR is not ground truth when it is not confident, so there is nothing
    to be right about.
    """
    fx, fy, fyaw = _xyyaw(fused)
    lx, ly, lyaw = _xyyaw(lidar)

    disagreement_mm = math.hypot(fx - lx, fy - ly) * 1000.0
    disagreement_deg = abs(wrap_deg(fyaw - lyaw))

    lidar_ok = score is not None and float(score) >= score_min
    over = (disagreement_mm > disagree_mm) or (disagreement_deg > disagree_deg)
    alert_bool = bool(lidar_ok and over)

    return disagreement_mm, disagreement_deg, alert_bool

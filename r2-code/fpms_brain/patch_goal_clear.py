#!/usr/bin/env python3
"""Never hand Nav2 a goal that sits inside an obstacle's inflation.

OPERATOR 2026-09-04: "Use A* pls". A* (GridBased/NavFn) aborted the plan -
status 6, GoalStatus.STATUS_ABORTED - on runs 147 and 150, in both cases
before the rover moved at all. It planned fine on 146, 148 and 149. The
coin-flip is the tell.

plannable_goal walks the goal back along the line to the target until it is
inside the ARENA, and checks nothing else. With M2 hardcoded at (842, 1357)
the 300mm standoff lands at (842, 1058) - and the vase LiDAR now actually
sees is at (882, 1097), a measured 55mm away. Its position jitters over
(882,1086) - (889,1097) between scans, and the local costmap inflates
obstacles by inflation_radius 0.16m on top of the vase's own ~80mm radius,
so the goal needs roughly 240mm of separation to be outside lethal cost and
has 55mm. Whether NavFn aborts therefore depends on which scan the costmap
last integrated - hence success and failure on identical geometry.

ThetaStar tolerates a goal in inflated space; NavFn does not. That is not a
reason to go back to ThetaStar: a goal 55mm from a real obstacle is wrong
for both, and the one that refused it was right.

The goal now also has to clear every obstacle pre-flight found by its own
radius plus the costmap's inflation, walking further back along the line
until it does. That leaves M2's hardcoded coordinates untouched - which the
operator has been explicit about - and only moves the PLANNING goal, which
was never the place the rover stops: go_to re-plans every leg and
dock_on_node does the final approach against the LiDAR.

Worth flagging separately: the vase sits ~260mm nearer than the hardcoded
M2. Something has to give there eventually, but not by quietly editing a
constant the operator fixed on purpose.
"""
import ast
import shutil
import sys

PATH = "route_mission.py"

REPLACEMENTS = [
    (
        "    vx, vy = target[0] - pose[0], target[1] - pose[1]\n"
        "    L = math.hypot(vx, vy)\n"
        "    if L < 1.0:\n"
        "        return (pose[0], pose[1])\n"
        "    ux, uy = vx / L, vy / L\n"
        "    back = ZONE_STANDOFF_MM\n"
        "    while back < L:\n"
        "        gx = target[0] - ux * back\n"
        "        gy = target[1] - uy * back\n"
        "        if (ARENA_EDGE_KEEP_MM <= gx <= ARENA_W - ARENA_EDGE_KEEP_MM\n"
        "                and ARENA_EDGE_KEEP_MM <= gy <= ARENA_H - ARENA_EDGE_KEEP_MM):\n"
        "            return (gx, gy)\n"
        "        back += 25.0\n"
        "    return (pose[0], pose[1])",

        "    vx, vy = target[0] - pose[0], target[1] - pose[1]\n"
        "    L = math.hypot(vx, vy)\n"
        "    if L < 1.0:\n"
        "        return (pose[0], pose[1])\n"
        "    ux, uy = vx / L, vy / L\n"
        "    back = ZONE_STANDOFF_MM\n"
        "    while back < L:\n"
        "        gx = target[0] - ux * back\n"
        "        gy = target[1] - uy * back\n"
        "        if (ARENA_EDGE_KEEP_MM <= gx <= ARENA_W - ARENA_EDGE_KEEP_MM\n"
        "                and ARENA_EDGE_KEEP_MM <= gy <= ARENA_H - ARENA_EDGE_KEEP_MM\n"
        "                and goal_clear_of_obstacles((gx, gy))):\n"
        "            return (gx, gy)\n"
        "        back += 25.0\n"
        "    return (pose[0], pose[1])",
    ),
    (
        "def plannable_goal(pose, target):",

        "COSTMAP_INFLATION_MM = 160.0  # nav2_params.yaml inflation_radius 0.16.\n"
        "GOAL_CLEAR_EXTRA_MM = 30.0    # the vase's measured position moves ~10mm\n"
        "                              # between scans; do not sit on the edge.\n"
        "\n"
        "\n"
        "def goal_clear_of_obstacles(g):\n"
        "    \"\"\"Is g far enough from every pre-flight obstacle for Nav2 to plan?\n"
        "\n"
        "    NavFn refuses a goal in inflated cost and aborts with status 6;\n"
        "    ThetaStar quietly accepts one. A goal 55mm from a real vase is\n"
        "    wrong either way - the planner that refused it was right.\n"
        "    \"\"\"\n"
        "    for xy, r in OBSTACLES:\n"
        "        need = r + COSTMAP_INFLATION_MM + GOAL_CLEAR_EXTRA_MM\n"
        "        if math.hypot(g[0] - xy[0], g[1] - xy[1]) < need:\n"
        "            return False\n"
        "    return True\n"
        "\n"
        "\n"
        "def plannable_goal(pose, target):",
    ),
]


def main():
    src = open(PATH).read()
    for old, new in REPLACEMENTS:
        n = src.count(old)
        if n != 1:
            print("REFUSING: anchor occurs %d times, expected 1:\n%s"
                  % (n, old[:200]))
            return 1
        src = src.replace(old, new)
    try:
        ast.parse(src)
    except SyntaxError as e:
        print("REFUSING: does not parse: %s" % e)
        return 1
    shutil.copy(PATH, PATH + ".bak.goalclear-20260904")
    open(PATH, "w").write(src)
    print("patched: planning goal now clears obstacle inflation")
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/bin/bash
# SUPERSEDED. This now delegates to nav_up.sh. Do NOT restore the old body.
#
# It used to bring up a PLANNER-ONLY stack - filter_mask_server,
# costmap_filter_info_server, planner_server - under its own lifecycle manager
# listing exactly those three. That was correct when nothing else existed.
# Once nav_up.sh started all SIX nodes under ONE lifecycle manager, running
# this script silently broke the stack, because its kill list included
#     nav2_lifecycle_manager/lifecycle_manager
# so it killed the SIX-node manager and put back a THREE-node one. That left
# controller_server, velocity_smoother and bt_navigator alive but unmanaged,
# and it left a 2-4 s window with NO compute_path_to_pose server at all.
#
# 2026-10-14: this is what made a drive report
#     FINISHED at (223, 316), 1361 mm from the goal  [ABORTED]
# with the wheels never turning. RESET POSE (reset_pose.sh) called this script
# to reload the regenerated keepout mask. The goal arrived inside the window,
# so bt_navigator was up but the planner was not; the behaviour tree waited
# default_server_timeout = 250 ms for compute_path_to_pose, found nothing, and
# aborted 260 ms after accepting the goal. The only record was one line in
# /tmp/nav_bt.log.
#
# nav_up.sh restarts the two mask servers as well, so it does this job - the
# mask server reads its PGM once at startup - without the trap.
exec bash "$(dirname "$(readlink -f "$0")")/nav_up.sh" "$@"

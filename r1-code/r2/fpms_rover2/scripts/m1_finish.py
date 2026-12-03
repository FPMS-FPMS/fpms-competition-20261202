"""Finish an M1 run that stopped at the plant: spray, reverse BACK_MM, turn TURN_DEG.
Venue helper 2026-10-12 (M1 on a wire stand the LiDAR cannot see up close)."""
import sys, time
import rclpy
from fpms_rover2 import ros_node as R
from fpms_rover2.estimator import PoseEstimator
from fpms_rover2.motion import StrongTurn
from fpms_rover2.mission import SPRAY_MS
import m2_run
back_mm, turn_deg = float(sys.argv[1]), float(sys.argv[2])
t0 = time.time()
def log(*x):
    print("%s %6.1fs %s" % (time.strftime("%H:%M:%S"), time.time() - t0, " ".join(str(v) for v in x)), flush=True)
rclpy.init()
node = R.RoverNode(); chassis = R.Chassis(node, log=log)
pose = PoseEstimator(); act = R.Actuators(node, log=log)
chassis.pump(1.0); armed = False
try:
    if not act.arm(True):
        log("could not arm"); sys.exit(1)
    armed = True
    if "spray" in sys.argv[3:]:
      log("SPRAY"); chassis.stop(); chassis.pump(1.0)
      log("   sprayed: %s" % act.spray(SPRAY_MS)); chassis.pump(SPRAY_MS / 1000.0 + 1.5)
    log("REVERSE %.0f mm" % back_mm)
    back, why = m2_run.reverse_patient(chassis, back_mm)
    log("   backed %.0f mm (%s)" % (back, why))
    if why != "completed":
        sys.exit(1)
    log("TURN %+.1f deg to face forward" % turn_deg)
    ok, _, why = StrongTurn(chassis, pose, log=lambda *x: None).by(turn_deg, "face forward")
    log("   turn ok=%s %s" % (ok, why))
finally:
    chassis.stop(); chassis.pump(0.3)
    if armed:
        act.arm(False)

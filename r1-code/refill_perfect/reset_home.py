"""RESET POSE that cannot be lost: wait for the pose node's subscription, settle, send 'home' 3x, confirm from its status."""
import json, time, rclpy
from std_msgs.msg import String
rclpy.init(); n = rclpy.create_node('fpms_reset_home'); st = {}
pub = n.create_publisher(String, '/fpms/pose/reset', 5)
n.create_subscription(String, '/fpms/pose_r1/status', lambda m: st.update(json.loads(m.data)), 5)
t0 = time.time()
while pub.get_subscription_count() == 0 and time.time() - t0 < 8: rclpy.spin_once(n, timeout_sec=0.1)
t1 = time.time()
while time.time() - t1 < 0.8: rclpy.spin_once(n, timeout_sec=0.1)          # let the subscriber match us back
before = (st.get('x_mm'), st.get('y_mm'), st.get('h_deg'))
for _ in range(3):
    pub.publish(String(data='home'))
    t2 = time.time()
    while time.time() - t2 < 0.3: rclpy.spin_once(n, timeout_sec=0.05)
t3 = time.time(); ok = False
while time.time() - t3 < 6:
    rclpy.spin_once(n, timeout_sec=0.1)
    if st.get('from_home_mm') is not None and st['from_home_mm'] < 30: ok = True; break
print(json.dumps({'ok': ok, 'before': before, 'after': (st.get('x_mm'), st.get('y_mm'), st.get('h_deg')), 'from_home_mm': st.get('from_home_mm')}))

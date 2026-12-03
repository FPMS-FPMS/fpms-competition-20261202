"""fpms-sleep's battery log: /voltage every 5 min (and at start) -> ~/fpms-idle/voltage.log. Almost no CPU."""
import os, time, rclpy
from std_msgs.msg import Float32
rclpy.init(); n = rclpy.create_node('fpms_idle_voltage'); last = {'v': None}
n.create_subscription(Float32, '/voltage', lambda m: last.__setitem__('v', float(m.data)), 5)
LOG = os.path.expanduser('~/fpms-idle/voltage.log'); t_next = 0.0
open('/tmp/fpms_volt_log.pid', 'w').write(str(os.getpid()))
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=1.0)
    if last['v'] is not None and time.time() >= t_next:
        open(LOG, 'a').write('%s %.2f V\n' % (time.strftime('%F %T'), last['v'])); t_next = time.time() + 300

"""A service that answers after 0.2 s, ten times longer than the behaviour tree waits (20 ms)."""
import time, rclpy
from std_srvs.srv import Empty
rclpy.init(); n = rclpy.create_node('_slow_update')
def answer(request, response): time.sleep(0.2); return response
n.create_service(Empty, 'slow_update', answer); rclpy.spin(n)

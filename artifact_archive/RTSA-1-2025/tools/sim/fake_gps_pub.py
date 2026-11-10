#!/usr/bin/env python3
import rclpy, math, time
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus

class FakeGPS(Node):
    def __init__(self):
        super().__init__('fake_gps')
        self.pub = self.create_publisher(NavSatFix, '/fix', 10)
        self.t0 = time.time()
        self.lat0, self.lon0 = 32.095, -110.792
        self.timer = self.create_timer(0.1, self.tick)

    def tick(self):
        t = time.time() - self.t0
        dx = 40.0*math.cos(t/60.0*2*math.pi)
        dy = 40.0*math.sin(t/60.0*2*math.pi)
        R = 6378137.0
        dlat = dy/R * 180.0/math.pi
        dlon = dx/(R*math.cos(math.radians(self.lat0))) * 180.0/math.pi
        m = NavSatFix()
        m.status.status = NavSatStatus.STATUS_FIX
        m.latitude  = self.lat0 + dlat
        m.longitude = self.lon0 + dlon
        m.altitude  = 0.0
        m.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(m)

def main():
    rclpy.init(); n=FakeGPS(); rclpy.spin(n); n.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
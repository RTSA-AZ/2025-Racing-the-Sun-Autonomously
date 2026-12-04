#!/usr/bin/env python3
import rclpy, cv2, numpy as np, time
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class Cam(Node):
    def __init__(self, topic, phase):
        super().__init__(f'cam_{topic.strip("/").replace("/","_")}')
        self.pub = self.create_publisher(Image, topic, 10)
        self.bridge = CvBridge(); self.t = 0.0; self.phase = phase
        self.timer = self.create_timer(1/30, self.tick)

    def tick(self):
        h,w=720,1280
        img = np.zeros((h,w,3), np.uint8)
        y = np.linspace(0,h-1,h).astype(np.float32)
        x_center = w/2 + 200*np.sin(0.2*y/h*2*np.pi + self.t + self.phase)
        for dy in (-80, 80):
            x = (x_center + dy).astype(np.int32)
            pts = np.stack([x, y.astype(np.int32)], axis=1)
            cv2.polylines(img,[pts],False,(255,255,255),3)
        msg = self.bridge.cv2_to_imgmsg(img, 'bgr8'); self.pub.publish(msg)
        self.t += 0.1

def main():
    rclpy.init()
    nodes=[Cam('/cam0/image_raw', 0.0), Cam('/cam1/image_raw', 1.0), Cam('/cam2/image_raw', 2.0)]
    try:
        while rclpy.ok():
            for n in nodes: rclpy.spin_once(n, timeout_sec=0.0)
            time.sleep(0.001)
    finally:
        for n in nodes: n.destroy_node()
        rclpy.shutdown()

if __name__=='__main__': main()
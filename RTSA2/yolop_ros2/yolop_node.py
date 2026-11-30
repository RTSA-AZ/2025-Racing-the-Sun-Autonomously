import os
import cv2
import numpy as np
import rclpy
import tensorrt as trt
import torch
import serial
import time
import math
from collections import deque
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Float32

DRIVABLE_AREA_TENSOR_NAME = "677"

class YolopTrtNode(Node):
    def __init__(self):
        super().__init__('yolop_node')
        
        # Queue size 1 guarantees minimum latency and no buffering
        self.subscription = self.create_subscription(Image, 'camera/image_raw', self.listener_callback, 1)
        # Keep publisher_ active (or comment out block 5 below if you don't want debug images)
        self.publisher_ = self.create_publisher(Image, 'yolop/inference_result', 1)
        self.steer_pub = self.create_publisher(Float32, 'kart/steering_cmd', 1)
        self.bridge = CvBridge()
        
        # Frame counter to throttle heavy visualization publishing
        self.frame_count = 0

        # LiDAR offset state & subscriber
        self.lidar_offset = 0
        self.lidar_sub = self.create_subscription(
            Int32,
            '/lidar_offset',
            self.lidar_offset_callback,
            10
        )

        try:
            self.arduino = serial.Serial('/dev/ttyACM0', 115200, timeout=0.05)
            time.sleep(2)  
            self.get_logger().info('Connected to Arduino on /dev/ttyACM0')
        except Exception as e: 
            self.get_logger().error(f"Could not open serial port: {e}")
            self.arduino = None

        self.x_history = deque(maxlen=5)
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = time.time()
        
        self.Kp = 1.0
        self.Ki = 0.01
        self.Kd = 0.2

        self.get_logger().info('Loading TRT engine...')
        logger = trt.Logger(trt.Logger.WARNING)
        engine_path = os.path.expanduser('~/ros2_ws/models/yolopv2.engine')
        with open(engine_path, "rb") as f, trt.Runtime(logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())

        self.trt_context = self.engine.create_execution_context()
        self.inputs = {}
        self.outputs = {}

        for i in range(self.engine.num_io_tensors):
            name = self.engine.get_tensor_name(i)
            mode = self.engine.get_tensor_mode(name)
            dtype = trt.nptype(self.engine.get_tensor_dtype(name))
            shape = self.engine.get_tensor_shape(name)

            torch_dtype = torch.from_numpy(np.empty(0, dtype=dtype)).dtype
            tensor = torch.empty(tuple(shape), dtype=torch_dtype, device='cuda')
            self.trt_context.set_tensor_address(name, tensor.data_ptr())

            if mode == trt.TensorIOMode.INPUT:
                self.inputs[name] = tensor
            else:
                self.outputs[name] = tensor

        self.input_name = next(iter(self.inputs))
        self.stream = torch.cuda.Stream()
        self.get_logger().info('Engine loaded and running.')

    def lidar_offset_callback(self, msg: Int32):
        """Callback function to receive LiDAR offset value."""
        self.lidar_offset = msg.data

    def listener_callback(self, msg):
        try:
            # 1. Image ingest
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            
            # Avoid resize if camera_node already publishes 640x640
            if cv_image.shape[0] != 640 or cv_image.shape[1] != 640:
                img = cv2.resize(cv_image, (640, 640))
            else:
                img = cv_image

            # 2. Fast GPU Preprocessing & Inference
            img_tensor = torch.from_numpy(img).float().permute(2, 0, 1).unsqueeze(0).cuda()
            img_tensor /= 255.0
            self.inputs[self.input_name].copy_(img_tensor)

            with torch.cuda.stream(self.stream):
                self.trt_context.execute_async_v3(stream_handle=self.stream.cuda_stream)
            self.stream.synchronize()

            # 3. Mask extraction
            da_seg_out = self.outputs[DRIVABLE_AREA_TENSOR_NAME]
            da_predict = da_seg_out[:, 1, :, :] > da_seg_out[:, 0, :, :]
            da_mask = da_predict.squeeze().cpu().numpy().astype(np.uint8)

            # 4. Centroid & Fast PID
            bottom_half = da_mask[320:640, :]
            M = cv2.moments(bottom_half)

            if M["m00"] != 0:
                cX = int(M["m10"] / M["m00"])
                self.x_history.append(cX)
                avg_x = sum(self.x_history) / len(self.x_history)

                error = avg_x - 320
                current_time = time.time()
                dt = current_time - self.last_time
                if dt <= 0.0: dt = 0.001

                proportional = self.Kp * error
                self.integral += error * dt
                self.integral = np.clip(self.integral, -500.0, 500.0) # Anti-windup clamp
                derivative = self.Kd * ((error - self.last_error) / dt)

                pid_output = proportional + (self.Ki * self.integral) + derivative
                self.last_error = error
                self.last_time = current_time

                steering_angle = int(max(-400, min(400, pid_output)))

                # Combine YOLOP steering_angle with LiDAR offset BEFORE sending to Arduino/ROS
                if self.lidar_offset == 9999:
                    final_steering_cmd = 9999
                else:
                    final_steering_cmd = int(max(-400, min(400, steering_angle + self.lidar_offset)))

                # Send final modified command to Arduino over serial
                if self.arduino:
                    payload = f"<{final_steering_cmd}>\n"
                    self.arduino.write(payload.encode('utf-8'))

                # Publish final modified command to ROS topic kart/steering_cmd
                steer_msg = Float32()
                steer_msg.data = float(final_steering_cmd)
                self.steer_pub.publish(steer_msg)

            # 5. Throttle visual rendering: only process & publish debug image every 13th frame
            self.frame_count += 1
            if self.frame_count % 13 == 0:
                green_overlay = np.zeros_like(img)
                green_overlay[da_mask == 1] = (0, 255, 0)
                annotated_img = cv2.addWeighted(img, 1.0, green_overlay, 0.5, 0)
                if M["m00"] != 0:
                    cv2.circle(annotated_img, (cX, 450), 8, (0, 0, 255), -1)
                self.publisher_.publish(self.bridge.cv2_to_imgmsg(annotated_img, "bgr8"))

        except Exception as e:
            self.get_logger().error(f"Inference failed: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = YolopTrtNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
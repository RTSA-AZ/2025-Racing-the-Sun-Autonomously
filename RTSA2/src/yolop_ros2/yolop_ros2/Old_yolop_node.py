#!/usr/bin/env python3
import os
import time
import warnings
import cv2
import numpy as np
import rclpy
import serial
import tensorrt as trt
import torch
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Int32MultiArray
 
# Silence PyTorch CC 8.7 warning on Jetson Orin
warnings.filterwarnings("ignore", category=UserWarning)
 
DRIVABLE_AREA_TENSOR_NAME = "677"
 
# Geometry constants
FRAME_W = 640
FRAME_H = 640
CENTER_X = 320             # image center = straight ahead (steering reference)
 
# Dot band: only the strip from 150 px to 350 px above the bottom of the frame is used
BAND_NEAR_PX = 150                      # band edge closest to the kart
BAND_FAR_PX = 350                       # band edge farthest from the kart
BAND_Y_TOP = FRAME_H - BAND_FAR_PX      # = 290
BAND_Y_BOT = FRAME_H - BAND_NEAR_PX     # = 490
 
# One center-of-mass dot per horizontal stripe; the follow point is the average of the dots
NUM_STRIPES = 5
MIN_STRIPE_PIXELS = 100    # a stripe with fewer drivable pixels gives no dot
# Weights from the FARTHEST stripe (top of the band) to the nearest: far dots count more.
# 5:4:3:2:1 = 50% / 40% / 30% / 20% / 10%. Use np.ones(NUM_STRIPES) for a plain average.
STRIPE_WEIGHTS = np.linspace(5.0, 1.0, NUM_STRIPES)
MIN_DOTS = 2               # fewer dots than this = road lost ("blind")
BLIND_TIMEOUT_SEC = 1.0    # blind this long -> hold the last point, then drift back to straight
 
# LiDAR watchdog (seconds)
LIDAR_TIMEOUT_SEC = 0.5
 
# LiDAR fusion (modes come from lidar_obstacle_node.py on /lidar_avoid = [mode, value])
STOP_CMD = 9999
LIDAR_CLEAR, LIDAR_ADVISORY, LIDAR_OVERRIDE, LIDAR_STOP = 0, 1, 2, 3
OVERRIDE_BLEND_UP = 8.0     # camera -> lidar takeover, 1/s  (8 = fully lidar in ~0.12 s)
OVERRIDE_BLEND_DOWN = 2.5   # lidar -> camera hand-back, 1/s (2.5 = ~0.4 s, no sudden snap)
 
 
class YolopTrtNode(Node):
    def __init__(self):
        super().__init__('yolop_node')
 
        self.subscription = self.create_subscription(
            Image, 'camera/image_raw', self.listener_callback, 1
        )
        self.publisher_ = self.create_publisher(Image, 'yolop/inference_result', 1)
        #Float32
        self.steer_pub = self.create_publisher(Float32, 'kart/steering_cmd', 1)
        self.bridge = CvBridge()
        self.frame_count = 0
 
        # LiDAR state
        self.lidar_mode = LIDAR_CLEAR
        self.lidar_value = 0
        self.last_lidar_time = 0.0
        self.override_w = 0.0            # 0 = camera (+offset), 1 = lidar steering
        self.last_override_value = 0.0
        self.lidar_sub = self.create_subscription(
            Int32MultiArray, '/lidar_avoid', self.lidar_avoid_callback, 10
        )
 
        # Optional Arduino connection
        try:
            self.arduino = serial.Serial('/dev/ttyACM0', 115200, timeout=0.05)
            time.sleep(2)
        except Exception:
            self.arduino = None
 
        # Proportional steering gain
        self.Kp = 1.25
 
        # Smoothing & Rate-Limiting State
        self.smooth_dot = None        # Smoothed (x, y) of the averaged follow point
        self.alpha_dot = 0.25         # Smoothing factor (0.1 = heavy filter, 0.5 = responsive)
        self.last_seen_time = time.time()
        self.current_follow_x = float(CENTER_X)
        self.last_frame_time = time.time()
        self.max_pixel_rate = 250.0   # Maximum pixel change allowed per second
 
        # TensorRT Initialization
        logger = trt.Logger(trt.Logger.ERROR)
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
 
    def lidar_avoid_callback(self, msg: Int32MultiArray):
        if len(msg.data) >= 2:
            self.lidar_mode = int(msg.data[0])
            self.lidar_value = int(msg.data[1])
            self.last_lidar_time = time.time()
 
    def fuse_lidar(self, cam_cmd, dt):
        """
        Combine the camera command with the lidar decision.
          CLEAR / ADVISORY : camera + lidar offset (offset is already filtered in the lidar node)
          OVERRIDE         : lidar steering replaces the camera, blended in/out so it never snaps
          STOP             : 9999
        If the lidar goes silent for LIDAR_TIMEOUT_SEC the camera drives alone (as before).
        """
        fresh = (time.time() - self.last_lidar_time) <= LIDAR_TIMEOUT_SEC
        mode = self.lidar_mode if fresh else LIDAR_CLEAR
        value = self.lidar_value if fresh else 0
 
        if mode == LIDAR_STOP:
            return STOP_CMD
 
        if mode == LIDAR_OVERRIDE:
            self.last_override_value = float(value)
        target_w = 1.0 if mode == LIDAR_OVERRIDE else 0.0
        rate = OVERRIDE_BLEND_UP if target_w > self.override_w else OVERRIDE_BLEND_DOWN
        self.override_w += float(np.clip(target_w - self.override_w, -rate * dt, rate * dt))
 
        offset = 0.0 if mode == LIDAR_OVERRIDE else float(value)
        blended = (1.0 - self.override_w) * (cam_cmd + offset) + self.override_w * self.last_override_value
        return int(np.clip(blended, -400, 400))
 
    def find_dots_center(self, da_mask, now):
        """
        Splits the band BAND_Y_TOP..BAND_Y_BOT into NUM_STRIPES horizontal stripes and puts one
        center-of-mass dot in each stripe that has enough drivable pixels. The follow point is
        the WEIGHTED average of those dots (far dots weigh more, see STRIPE_WEIGHTS),
        EMA-smoothed across frames.
        Returns (x, y, seen, dots). If too few dots are found it holds the last point for
        BLIND_TIMEOUT_SEC, then returns straight ahead (seen=False).
        """
        edges = np.linspace(BAND_Y_TOP, BAND_Y_BOT, NUM_STRIPES + 1, dtype=int)
        dots, weights = [], []
        for i in range(NUM_STRIPES):
            y_top, y_bot = edges[i], edges[i + 1]
            xs = np.where(da_mask[y_top:y_bot, :] > 0)[1]
            if len(xs) >= MIN_STRIPE_PIXELS:
                dots.append((float(np.mean(xs)), float((y_top + y_bot) / 2.0)))
                weights.append(float(STRIPE_WEIGHTS[i]))
 
        if len(dots) >= MIN_DOTS:
            raw = np.average(np.array(dots), axis=0, weights=weights)   # weighted average -> (x, y)
            if self.smooth_dot is None:
                self.smooth_dot = raw
            else:
                self.smooth_dot = self.alpha_dot * raw + (1.0 - self.alpha_dot) * self.smooth_dot
            self.last_seen_time = now
            return float(self.smooth_dot[0]), float(self.smooth_dot[1]), True, dots
 
        # road lost
        if self.smooth_dot is not None and (now - self.last_seen_time) <= BLIND_TIMEOUT_SEC:
            return float(self.smooth_dot[0]), float(self.smooth_dot[1]), False, dots
        self.smooth_dot = None
        return float(CENTER_X), float((BAND_Y_TOP + BAND_Y_BOT) / 2.0), False, dots
 
    def listener_callback(self, msg):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            if cv_image.shape[0] != FRAME_H or cv_image.shape[1] != FRAME_W:
                img = cv2.resize(cv_image, (FRAME_W, FRAME_H))
            else:
                img = cv_image
 
            # 1. DMA Ingest (bypasses PyTorch CC 8.7 kernel execution)
            blob = np.ascontiguousarray(img.transpose(2, 0, 1), dtype=np.float32) / 255.0
            cpu_tensor = torch.from_numpy(blob).unsqueeze(0)
            self.inputs[self.input_name].copy_(cpu_tensor)
 
            # 2. TensorRT Inference
            with torch.cuda.stream(self.stream):
                self.trt_context.execute_async_v3(stream_handle=self.stream.cuda_stream)
            self.stream.synchronize()
 
            # 3. Mask extraction via CPU NumPy
            da_seg_out = self.outputs[DRIVABLE_AREA_TENSOR_NAME].cpu().numpy()
            da_mask = (da_seg_out[0, 1] > da_seg_out[0, 0]).astype(np.uint8)
 
            # 4. Stripe dots -> averaged follow point & Rate-Limiter
            now = time.time()
            dt = max(0.001, now - self.last_frame_time)
            self.last_frame_time = now
 
            target_x, target_y, seen, dots = self.find_dots_center(da_mask, now)
 
            # Slew-Rate Limiter (clamps maximum horizontal movement per frame)
            max_delta = self.max_pixel_rate * dt
            delta = target_x - self.current_follow_x
            delta_clamped = np.clip(delta, -max_delta, max_delta)
            self.current_follow_x += delta_clamped
 
            follow_x_int = int(np.clip(self.current_follow_x, 0, FRAME_W - 1))
 
            # 5. Steering Control & LiDAR Fusion
            error = follow_x_int - CENTER_X
            steering_angle = int(np.clip(self.Kp * error, -400, 400))
 
            final_steering_cmd = self.fuse_lidar(steering_angle, dt)
 
            if self.arduino is not None:
                try:
                    self.arduino.write(f"<{final_steering_cmd}>".encode('utf-8'))
                except Exception:
                    pass
 
            steer_msg = Float32()
            steer_msg.data = float(final_steering_cmd)
            #steer_msg
            self.steer_pub.publish(steer_msg)
 
            # 6. Throttled Visualization (10 Hz)
            self.frame_count += 1
            if self.frame_count % 10 == 0:
                overlay = np.zeros_like(img)
                overlay[da_mask == 1] = (0, 255, 0)
                annotated = cv2.addWeighted(img, 1.0, overlay, 0.35, 0)
 
                # Band limits (cyan): dots are only taken between these two lines
                cv2.line(annotated, (0, BAND_Y_TOP), (FRAME_W, BAND_Y_TOP), (255, 255, 0), 1)
                cv2.line(annotated, (0, BAND_Y_BOT), (FRAME_W, BAND_Y_BOT), (255, 255, 0), 1)
 
                # Straight-ahead reference inside the band (white)
                cv2.line(annotated, (CENTER_X, BAND_Y_TOP), (CENTER_X, BAND_Y_BOT), (255, 255, 255), 1)
 
                # One center-of-mass dot per stripe (yellow)
                for (cx, cy) in dots:
                    cv2.circle(annotated, (int(cx), int(cy)), 5, (0, 255, 255), -1)
 
                # Follow point = weighted average of the dots (red, orange when the road is lost)
                cv2.circle(annotated, (follow_x_int, int(target_y)), 8,
                           (0, 0, 255) if seen else (0, 165, 255), -1)
 
                self.publisher_.publish(self.bridge.cv2_to_imgmsg(annotated, "bgr8"))
 
        except Exception:
            pass
 
 
def main(args=None):
    rclpy.init(args=args)
    node = YolopTrtNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()
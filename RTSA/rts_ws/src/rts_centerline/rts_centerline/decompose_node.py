import rclpy, cv2, numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Path
from std_msgs.msg import Float32, Bool, Int32


def _two_peak_score(hist, min_separation=80, min_prominence=0.25):
    h = hist.astype(np.float32)
    if h.sum() <= 0:
        return False, 0
    h = h / (h.max() + 1e-6)
    peaks = []
    for x in range(2, len(h) - 2):
        if (
            h[x] > h[x - 1]
            and h[x] > h[x + 1]
            and h[x] > h[x - 2]
            and h[x] > h[x + 2]
            and h[x] >= min_prominence
        ):
            peaks.append((x, h[x]))
    if len(peaks) < 2:
        return False, 0
    peaks = sorted(peaks, key=lambda t: t[1], reverse=True)[:2]
    peaks.sort(key=lambda t: t[0])
    sep = abs(peaks[1][0] - peaks[0][0])
    return (sep >= int(min_separation)), int(sep)


class LapCounter:
    def __init__(self, p0, p1, min_frames_between=45):
        self.p0 = np.array(p0, dtype=np.float32)
        self.p1 = np.array(p1, dtype=np.float32)
        self.nf = int(min_frames_between)
        self._last_sign = None
        self._cooldown = 0
        self.count = 0
        self._prev_center_y = None

    def _signed_distance(self, p):
        v = self.p1 - self.p0
        n = np.array([v[1], -v[0]])
        return float(np.dot(p - self.p0, n) / (np.linalg.norm(v) + 1e-6))

    def update(self, centerline_pts):
        if centerline_pts is None or len(centerline_pts) < 2:
            if self._cooldown > 0:
                self._cooldown -= 1
            return self.count, False
        p = max(centerline_pts, key=lambda q: q[1])
        p = np.array(p, dtype=np.float32)
        d = self._signed_distance(p)
        sign = 1 if d > 0 else -1
        crossed = False
        if self._last_sign is None:
            self._last_sign = sign
        else:
            if sign != self._last_sign and self._cooldown == 0:
                if self._prev_center_y is None or p[1] >= (self._prev_center_y - 1.0):
                    self.count += 1
                    crossed = True
                    self._cooldown = self.nf
                self._last_sign = sign
        self._prev_center_y = float(p[1])
        if self._cooldown > 0:
            self._cooldown -= 1
        return self.count, crossed


class DecomposeNode(Node):
    def __init__(self):
        super().__init__('decompose_node')
        self.bridge = CvBridge()
        # Subscriptions
        self.declare_parameters('', [
            ('pano_topic', '/camera/pano'),
            ('centerline_topic', '/cv/centerline'),
            # ROI aligned with centerline node
            ('roi.top_y', 0.5), ('roi.bot_y', 0.98),
            ('roi.left_top_x', 0.05), ('roi.right_top_x', 0.95),
            ('roi.left_bot_x', 0.00), ('roi.right_bot_x', 1.00),
            # Edge params for fork detection
            ('canny_low', 50), ('canny_high', 150),
            # Steering/accel
            ('steering.enable', True),
            ('steering.max_angle_deg', 30.0),
            ('steering.gain', 1.0),
            ('steering.lookahead_row_frac', 0.25),
            ('accel.enable', True),
            ('accel.base_speed_mps', 3.0),
            ('accel.min_speed_mps', 1.0),
            ('accel.k_curvature', 8.0),
            # Fork detection
            ('fork.enable', True),
            ('fork.band_top_frac', 0.45),
            ('fork.band_bot_frac', 0.70),
            ('fork.min_sep_px', 80),
            ('fork.min_widen_rate', 0.12),
            ('fork.bias_frames', 25),
            ('fork.left_bias_px', 80.0),
            ('fork.left_center_offset_px', 0.0),
            # Lap counting
            ('lap.enable', False),
            ('lap.cooldown_frames', 45),
            ('lap.line_p0_xy_pct', [0.45, 0.60]),
            ('lap.line_p1_xy_pct', [0.55, 0.60]),
        ])

        self.sub_path = self.create_subscription(Path, self.get_parameter('centerline_topic').value, self.on_path, 10)
        self.sub_img = self.create_subscription(Image, self.get_parameter('pano_topic').value, self.on_img, 10)

        # Publishers
        self.pub_steer = self.create_publisher(Float32, '/cv/steering_deg', 10)
        self.pub_speed = self.create_publisher(Float32, '/cv/target_speed', 10)
        self.pub_fork = self.create_publisher(Bool, '/cv/fork_detected', 10)
        self.pub_fork_sep = self.create_publisher(Float32, '/cv/fork_sep_px', 10)
        self.pub_fork_widen = self.create_publisher(Float32, '/cv/fork_widening', 10)
        self.pub_lap = self.create_publisher(Int32, '/cv/lap_count', 10)
        self.pub_lap_cross = self.create_publisher(Bool, '/cv/lap_crossed', 10)

        self._last_img = None
        self._lapper = None
        self._fork_timer = 0
        self._fork_left_x = None

    def on_img(self, msg):
        self._last_img = msg
        # Fork detection runs on image; require latest path for ROI context
        if not self.get_parameter('fork.enable').value:
            return
        try:
            img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except Exception:
            return
        h, w = img.shape[:2]
        t = self.get_parameter
        tlx = int(t('roi.left_top_x').value * w)
        trx = int(t('roi.right_top_x').value * w)
        blx = int(t('roi.left_bot_x').value * w)
        brx = int(t('roi.right_bot_x').value * w)
        ty  = int(t('roi.top_y').value * h)
        by  = int(t('roi.bot_y').value * h)
        mask = np.zeros((h,w), np.uint8)
        poly = np.array([ [blx,by],[brx,by],[trx,ty],[tlx,ty] ], dtype=np.int32)
        cv2.fillConvexPoly(mask, poly, 255)
        roi = cv2.bitwise_and(img, img, mask=mask)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5,5), 0)
        edges = cv2.Canny(blur, t('canny_low').value, t('canny_high').value)

        # Fork band
        top_f = float(self.get_parameter('fork.band_top_frac').value)
        bot_f = float(self.get_parameter('fork.band_bot_frac').value)
        y0 = int(ty + top_f * max(1, (by - ty)))
        y1 = int(ty + bot_f * max(1, (by - ty)))
        y0 = max(0, min(h - 1, y0))
        y1 = max(0, min(h, y1))
        if y1 <= y0:
            return
        band = edges[y0:y1]
        col_hist = band.sum(axis=0)
        has_two, sep = _two_peak_score(col_hist, int(self.get_parameter('fork.min_sep_px').value))
        widths = []
        for yi in range(y0, y1, 3):
            xs = np.flatnonzero(edges[yi])
            if xs.size >= 2:
                widths.append(int(xs[-1] - xs[0]))
        widening = 0.0
        if len(widths) > 8:
            widths = np.array(widths, dtype=np.float32)
            n4 = len(widths) // 4
            if n4 > 0:
                early = float(widths[:n4].mean())
                late = float(widths[-n4:].mean())
                if early > 1:
                    widening = (late - early) / early
        is_fork = bool(has_two and (widening >= float(self.get_parameter('fork.min_widen_rate').value)))
        self.pub_fork.publish(Bool(data=is_fork))
        self.pub_fork_sep.publish(Float32(data=float(sep)))
        self.pub_fork_widen.publish(Float32(data=float(widening)))
        # When fork is detected, capture left peak x and arm timer to bias steering left
        if is_fork:
            hnorm = col_hist.astype(np.float32)
            if hnorm.max() > 0:
                hnorm = hnorm / hnorm.max()
            peaks = []
            for x in range(2, len(hnorm) - 2):
                v = hnorm[x]
                if v > hnorm[x-1] and v > hnorm[x+1] and v > hnorm[x-2] and v > hnorm[x+2] and v >= 0.25:
                    peaks.append((x, v))
            if len(peaks) >= 2:
                peaks = sorted(peaks, key=lambda t: t[1], reverse=True)[:2]
                peaks.sort(key=lambda t: t[0])
                self._fork_left_x = int(peaks[0][0])
            else:
                self._fork_left_x = None
            self._fork_timer = int(self.get_parameter('fork.bias_frames').value)
        else:
            if self._fork_timer > 0:
                self._fork_timer -= 1

    def on_path(self, msg: Path):
        if len(msg.poses) < 3:
            return
        # Extract centerline points (image pixel coordinates)
        pts = np.array([[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses], dtype=np.float32)
        # Steering and accel from polyfit x(y)
        ys = pts[:,1]
        xs = pts[:,0]
        try:
            fit = np.polyfit(ys, xs, 2)
        except Exception:
            return
        # To compute normalization and lookahead, infer ROI from params and last image size if present
        w = h = None
        if self._last_img is not None:
            im = self.bridge.imgmsg_to_cv2(self._last_img, 'bgr8')
            h, w = im.shape[:2]
        if w is None or h is None:
            w = int(max(xs.max() + 1, 1))
            h = int(max(ys.max() + 1, 1))

        t = self.get_parameter
        tlx = int(t('roi.left_top_x').value * w)
        trx = int(t('roi.right_top_x').value * w)
        blx = int(t('roi.left_bot_x').value * w)
        brx = int(t('roi.right_bot_x').value * w)
        ty  = int(t('roi.top_y').value * h)
        by  = int(t('roi.bot_y').value * h)
        roi_width = (brx - blx + trx - tlx) * 0.5
        cx_img = 0.5 * (brx + blx)

        if self.get_parameter('steering.enable').value:
            row_frac = float(self.get_parameter('steering.lookahead_row_frac').value)
            row_frac = min(1.0, max(0.0, row_frac))
            y_look = ty + row_frac * (by - ty)
            a, b, c = fit[0], fit[1], fit[2]
            x_des = a * y_look * y_look + b * y_look + c
            # If a fork was recently detected, bias target towards left branch
            if self._fork_timer > 0:
                if self._fork_left_x is not None:
                    x_des = float(self._fork_left_x + float(self.get_parameter('fork.left_center_offset_px').value))
                else:
                    x_des = float(x_des) - float(self.get_parameter('fork.left_bias_px').value)
            denom = max(roi_width * 0.5, 1.0)
            e = float((x_des - cx_img) / denom)
            max_deg = float(self.get_parameter('steering.max_angle_deg').value)
            gain = float(self.get_parameter('steering.gain').value)
            steer_deg = float(np.clip(gain * e * max_deg, -max_deg, max_deg))
            self.pub_steer.publish(Float32(data=steer_deg))

            if self.get_parameter('accel.enable').value:
                x_prime = 2.0 * a * y_look + b
                curv = abs(2.0 * a) / float((1.0 + (x_prime * x_prime)) ** 1.5)
                base = float(self.get_parameter('accel.base_speed_mps').value)
                vmin = float(self.get_parameter('accel.min_speed_mps').value)
                kcurv = float(self.get_parameter('accel.k_curvature').value)
                speed = base * (1.0 - np.clip(kcurv * curv, 0.0, 0.9))
                speed = float(np.clip(speed, vmin, base))
                self.pub_speed.publish(Float32(data=speed))

        # Lap counting using bottom-most point of centerline
        if self.get_parameter('lap.enable').value:
            if self._last_img is not None and self._lapper is None:
                im = self.bridge.imgmsg_to_cv2(self._last_img, 'bgr8')
                H, W = im.shape[:2]
                p0pct = self.get_parameter('lap.line_p0_xy_pct').value
                p1pct = self.get_parameter('lap.line_p1_xy_pct').value
                p0 = (int(p0pct[0] * W), int(p0pct[1] * H))
                p1 = (int(p1pct[0] * W), int(p1pct[1] * H))
                self._lapper = LapCounter(p0, p1, int(self.get_parameter('lap.cooldown_frames').value))
            elif self._lapper is not None:
                self._lapper.nf = int(self.get_parameter('lap.cooldown_frames').value)
            if self._lapper is not None:
                laps, crossed = self._lapper.update(pts.astype(np.int32))
                self.pub_lap.publish(Int32(data=int(laps)))
                if crossed:
                    self.pub_lap_cross.publish(Bool(data=True))


def main():
    rclpy.init()
    n = DecomposeNode()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()


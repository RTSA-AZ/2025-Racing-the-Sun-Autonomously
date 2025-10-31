import rclpy, cv2, numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, UInt8
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped


def sliding_window(binary_warped, nwindows=12, margin=60, minpix=40):
    histogram = np.sum(binary_warped[binary_warped.shape[0] // 2 :, :], axis=0)
    midpoint = histogram.shape[0] // 2
    leftx_base = int(np.argmax(histogram[:midpoint]))
    rightx_base = int(np.argmax(histogram[midpoint:]) + midpoint)

    window_height = int(binary_warped.shape[0] // nwindows)
    nonzero = binary_warped.nonzero()
    nonzeroy, nonzerox = np.array(nonzero[0]), np.array(nonzero[1])
    leftx, lefty, rightx, righty = [], [], [], []
    leftx_current, rightx_current = leftx_base, rightx_base

    for _ in range(nwindows):
        win_y_low = binary_warped.shape[0] - ( _ + 1) * window_height
        win_y_high = binary_warped.shape[0] - _ * window_height
        win_xleft_low  = leftx_current  - margin
        win_xleft_high = leftx_current  + margin
        win_xright_low = rightx_current - margin
        win_xright_high= rightx_current + margin

        good_left_inds = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) &
                          (nonzerox >= win_xleft_low) & (nonzerox < win_xleft_high)).nonzero()[0]
        good_right_inds= ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) &
                          (nonzerox >= win_xright_low)& (nonzerox < win_xright_high)).nonzero()[0]
        leftx.extend(nonzerox[good_left_inds]); lefty.extend(nonzeroy[good_left_inds])
        rightx.extend(nonzerox[good_right_inds]); righty.extend(nonzeroy[good_right_inds])

        if len(good_left_inds) > minpix:
            leftx_current = int(np.mean(nonzerox[good_left_inds]))
        if len(good_right_inds) > minpix:
            rightx_current = int(np.mean(nonzerox[good_right_inds]))

    return np.array(leftx), np.array(lefty), np.array(rightx), np.array(righty)


class CenterlineNode(Node):
    def __init__(self):
        super().__init__('centerline_node')
        self.bridge = CvBridge()
        self.declare_parameters('', [
            ('pano_topic','/camera/pano'),
            ('centerline_topic','/cv/centerline'),
            ('steering_topic','/cv/steering_deg'),
            ('speed_topic','/cv/target_speed'),
            ('speed_tier_topic','/vehicle/speed_tier'),
            ('frame_id','map'),
            ('roi.top_y',0.5), ('roi.bot_y',0.98),
            ('roi.left_top_x',0.05), ('roi.right_top_x',0.95),
            ('roi.left_bot_x',0.00), ('roi.right_bot_x',1.00),
            ('canny_low',50), ('canny_high',150),
            ('s_thresh',[120,255]), ('v_thresh',[180,255]),
            ('nwindows',12), ('margin_px',60), ('minpix',40),
            ('resample_ds',0.5), ('smooth_window',7),
            # Left-edge offset mode
            ('offset_right_m',2.0), ('road_width_m',12.0),
            # Control decomposition
            ('lookahead_frac',0.75), ('steer_gain',1.0), ('max_angle_deg',45.0),
            ('curv_low_thresh',0.006), ('curv_mid_thresh',0.003),
        ])
        self.pub = self.create_publisher(Path, self.get_parameter('centerline_topic').value, 10)
        self.steer_pub = self.create_publisher(Float32, self.get_parameter('steering_topic').value, 10)
        self.speed_pub = self.create_publisher(Float32, self.get_parameter('speed_topic').value, 10)
        self.tier_pub = self.create_publisher(UInt8, self.get_parameter('speed_tier_topic').value, 10)
        self.create_subscription(Image, self.get_parameter('pano_topic').value, self.on_img, 10)

    def on_img(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w = img.shape[:2]
        t = self.get_parameter
        tlx = int(t('roi.left_top_x').value * w)
        trx = int(t('roi.right_top_x').value * w)
        blx = int(t('roi.left_bot_x').value * w)
        brx = int(t('roi.right_bot_x').value * w)
        ty  = int(t('roi.top_y').value * h)
        by  = int(t('roi.bot_y').value * h)

        # ROI mask
        mask = np.zeros((h,w), np.uint8)
        poly = np.array([[blx,by],[brx,by],[trx,ty],[tlx,ty]], dtype=np.int32)
        cv2.fillConvexPoly(mask, poly, 255)
        roi = cv2.bitwise_and(img, img, mask=mask)

        # Edge + intensity boost
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        s_mask = cv2.inRange(hsv[:,:,1], t('s_thresh').value[0], t('s_thresh').value[1])
        v_mask = cv2.inRange(hsv[:,:,2], t('v_thresh').value[0], t('v_thresh').value[1])
        boost = cv2.bitwise_and(s_mask, v_mask)
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5,5), 0)
        edges = cv2.Canny(blur, t('canny_low').value, t('canny_high').value)
        binary = cv2.bitwise_or(edges, boost)

        # Sliding-window lanes
        leftx,lefty,rightx,righty = sliding_window(binary, t('nwindows').value, t('margin_px').value, t('minpix').value)
        if len(leftx) < 50:
            return
        lfit = np.polyfit(lefty, leftx, 2)
        rfit = np.polyfit(righty, rightx, 2) if len(rightx) >= 50 else None

        ys = np.linspace(ty, by-1, 50)
        xl = lfit[0]*ys**2 + lfit[1]*ys + lfit[2]

        # Convert offset (m) to pixels using ROI bottom width as scale proxy
        bottom_width_px = max(1.0, float(brx - blx))
        road_width_m = float(self.get_parameter('road_width_m').value)
        m_per_px = road_width_m / bottom_width_px
        offset_m = float(self.get_parameter('offset_right_m').value)
        offset_px = offset_m / max(1e-6, m_per_px)
        x_path = xl + offset_px

        # Constrain path inside ROI at each y
        t_rel = (ys - ty) / max(1.0, (by - ty))
        x_left_roi = tlx + t_rel * (blx - tlx)
        x_right_roi = trx + t_rel * (brx - trx)
        x_path = np.clip(x_path, x_left_roi + 2.0, x_right_roi - 2.0)

        # Smooth & publish
        pts = np.stack([x_path, ys], axis=1)
        k = self.get_parameter('smooth_window').value
        if k > 1 and len(pts) >= k:
            kernel = np.ones((k,1))/k
            xs_s = np.convolve(pts[:,0], kernel[:,0], mode='same')
            ys_s = np.convolve(pts[:,1], kernel[:,0], mode='same')
            pts = np.stack([xs_s, ys_s], axis=1)

        path = Path()
        path.header.stamp = msg.header.stamp
        path.header.frame_id = self.get_parameter('frame_id').value
        for x,y in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            self._set_quat(ps, 0.0)
            path.poses.append(ps)
        self.pub.publish(path)

        # Controls
        try:
            steer_deg, speed_pct, tier = self._compute_controls(lfit, rfit, ty, by, tlx, blx, trx, brx)
            self.steer_pub.publish(Float32(data=float(steer_deg)))
            self.speed_pub.publish(Float32(data=float(speed_pct)))
            self.tier_pub.publish(UInt8(data=int(tier)))
        except Exception:
            pass

    def _set_quat(self, ps, yaw):
        ps.pose.orientation.w = 1.0

    def _compute_controls(self, lfit, rfit, ty, by, tlx, blx, trx, brx):
        # Left fit + constant pixel offset
        a = lfit[0]; b = lfit[1]; c = lfit[2]
        bottom_width_px = max(1.0, float(brx - blx))
        road_width_m = float(self.get_parameter('road_width_m').value)
        m_per_px = road_width_m / bottom_width_px
        offset_m = float(self.get_parameter('offset_right_m').value)
        c = c + (offset_m / max(1e-6, m_per_px))

        frac = float(self.get_parameter('lookahead_frac').value)
        frac = float(np.clip(frac, 0.0, 1.0))
        yL = ty + frac * (by - ty)
        xL = a*yL*yL + b*yL + c

        t_rel = (yL - ty) / max(1.0, (by - ty))
        x_left  = tlx + t_rel * (blx - tlx)
        x_right = trx + t_rel * (brx - trx)
        x_mid = 0.5 * (x_left + x_right)
        half_w = max(1.0, 0.5 * (x_right - x_left))
        e_norm = float((xL - x_mid) / half_w)

        max_angle = float(self.get_parameter('max_angle_deg').value)
        gain = float(self.get_parameter('steer_gain').value)
        steer_deg = float(np.clip(gain * e_norm * max_angle, -max_angle, +max_angle))

        xprime = 2.0*a*yL + b
        kappa = abs(2.0*a) / max(1e-3, (1.0 + xprime*xprime) ** 1.5)
        k_low = float(self.get_parameter('curv_low_thresh').value)
        k_mid = float(self.get_parameter('curv_mid_thresh').value)
        if kappa > k_low:
            tier = 1; speed_pct = 33.0
        elif kappa > k_mid:
            tier = 2; speed_pct = 66.0
        else:
            tier = 3; speed_pct = 100.0
        return steer_deg, float(speed_pct), int(tier)


def main():
    rclpy.init()
    n = CenterlineNode()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()


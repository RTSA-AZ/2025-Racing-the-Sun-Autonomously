import rclpy, cv2, numpy as np
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped

def sliding_window(binary_warped, nwindows=12, margin=60, minpix=40):
    histogram = np.sum(binary_warped[binary_warped.shape[0]//2:,:], axis=0)
    midpoint = histogram.shape[0]//2
    leftx_base = np.argmax(histogram[:midpoint])
    rightx_base = np.argmax(histogram[midpoint:]) + midpoint

    window_height = int(binary_warped.shape[0]//nwindows)
    nonzero = binary_warped.nonzero()
    nonzeroy, nonzerox = np.array(nonzero[0]), np.array(nonzero[1])
    leftx, lefty, rightx, righty = [], [], [], []
    leftx_current, rightx_current = leftx_base, rightx_base

    for window in range(nwindows):
        win_y_low = binary_warped.shape[0] - (window+1)*window_height
        win_y_high = binary_warped.shape[0] - window*window_height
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

        if len(good_left_inds) > minpix:  leftx_current  = int(np.mean(nonzerox[good_left_inds]))
        if len(good_right_inds) > minpix: rightx_current = int(np.mean(nonzerox[good_right_inds]))

    return np.array(leftx), np.array(lefty), np.array(rightx), np.array(righty)

class CenterlineNode(Node):
    def __init__(self):
        super().__init__('centerline_node')
        self.bridge = CvBridge()
        self.declare_parameters('', [
            ('pano_topic','/camera/pano'),
            ('centerline_topic','/cv/centerline'),
            ('frame_id','map'),
            ('roi.top_y',0.5), ('roi.bot_y',0.98),
            ('roi.left_top_x',0.05), ('roi.right_top_x',0.95),
            ('roi.left_bot_x',0.00), ('roi.right_bot_x',1.00),
            ('canny_low',50), ('canny_high',150),
            ('s_thresh',[120,255]), ('v_thresh',[180,255]),
            ('nwindows',12), ('margin_px',60), ('minpix',40),
            ('resample_ds',0.5), ('smooth_window',7), ('max_curvature',0.25),
        ])
        self.pub = self.create_publisher(Path, self.get_parameter('centerline_topic').value, 10)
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
        poly = np.array([ [blx,by],[brx,by],[trx,ty],[tlx,ty] ], dtype=np.int32)
        cv2.fillConvexPoly(mask, poly, 255)
        roi = cv2.bitwise_and(img, img, mask=mask)

        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        s_mask = cv2.inRange(hsv[:,:,1], t('s_thresh').value[0], t('s_thresh').value[1])
        v_mask = cv2.inRange(hsv[:,:,2], t('v_thresh').value[0], t('v_thresh').value[1])
        boost = cv2.bitwise_and(s_mask, v_mask)

        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blur = cv2.GaussianBlur(gray, (5,5), 0)
        edges = cv2.Canny(blur, t('canny_low').value, t('canny_high').value)
        binary = cv2.bitwise_or(edges, boost)
        leftx,lefty,rightx,righty = sliding_window(binary, t('nwindows').value, t('margin_px').value, t('minpix').value)

        if len(leftx) < 50 or len(rightx) < 50:
            return  # not enough structure; avoid publishing garbage

        # Fit second-order polynomials y->x
        lfit = np.polyfit(lefty, leftx, 2)
        rfit = np.polyfit(righty, rightx, 2)
        ys = np.linspace(ty, by-1, 50)
        xl = lfit[0]*ys**2 + lfit[1]*ys + lfit[2]
        xr = rfit[0]*ys**2 + rfit[1]*ys + rfit[2]
        xc = (xl + xr) / 2.0

        # Smooth & resample centerline in image pixel space (project to 'map' later when homography available)
        pts = np.stack([xc, ys], axis=1)
        # simple moving average smoothing
        k = self.get_parameter('smooth_window').value
        if k > 1 and len(pts) >= k:
            kernel = np.ones((k,1))/k
            xc_s = np.convolve(pts[:,0], kernel[:,0], mode='same')
            ys_s = np.convolve(pts[:,1], kernel[:,0], mode='same')
            pts = np.stack([xc_s, ys_s], axis=1)

        # Publish as nav_msgs/Path in pano pixel coordinates (frame='map' placeholder).
        path = Path()
        path.header.stamp = msg.header.stamp
        path.header.frame_id = self.get_parameter('frame_id').value
        for x,y in pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            self._set_quat(ps, 0.0)  # yaw unknown until calibrated; set 0
            path.poses.append(ps)
        self.pub.publish(path)

    def _set_quat(self, ps, yaw):
        # no-op: orientation unused here; keep identity
        ps.pose.orientation.w = 1.0

def main():
    rclpy.init()
    n = CenterlineNode()
    rclpy.spin(n)
    n.destroy_node()
    rclpy.shutdown()

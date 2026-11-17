#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32


class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_node')

        # Configurable parameters
        self.declare_parameter('angle_offset_deg', 0.0)
        # Minimum number of consecutive neighboring rays to confirm a real object
        self.declare_parameter('min_cluster_points', 4)
        # Maximum distance jump (in meters) allowed between two adjacent rays in a cluster
        self.declare_parameter('cluster_dist_tolerance', 0.35)
        # Max angular gap (in degrees) allowed between neighbors (handles 1 dropped ray)
        self.declare_parameter('max_angle_gap_deg', 2.0)

        self.angle_offset = self.get_parameter('angle_offset_deg').value
        self.min_cluster_points = self.get_parameter('min_cluster_points').value
        self.cluster_tolerance = self.get_parameter('cluster_dist_tolerance').value
        self.max_angle_gap = self.get_parameter('max_angle_gap_deg').value

        # Subscribe to RPLidar C1 /scan topic
        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Publish the validated offset value to /lidar_offset
        self.offset_pub = self.create_publisher(Int32, '/lidar_offset', 10)
        self.get_logger().info(
            f'LiDAR Obstacle Node started (min_neighbors={self.min_cluster_points}, '
            f'dist_tol={self.cluster_tolerance}m)'
        )

    def normalize_angle_deg(self, angle_deg):
        """Normalize angle to [-180, 180) degrees."""
        return (angle_deg + 180.0) % 360.0 - 180.0

    def get_sector_value(self, angle_deg):
        """Map angle in [-45, 45] to the specified steering offset."""
        if -45.0 <= angle_deg < -35.0:
            return 50
        elif -35.0 <= angle_deg < -25.0:
            return 70
        elif -25.0 <= angle_deg < -15.0:
            return 80
        elif -15.0 <= angle_deg < -5.0:
            return 90
        elif -5.0 <= angle_deg <= 5.0:
            return 100
        elif 5.0 < angle_deg <= 15.0:
            return -90
        elif 15.0 < angle_deg <= 25.0:
            return -80
        elif 25.0 < angle_deg <= 35.0:
            return -70
        elif 35.0 < angle_deg <= 45.0:
            return -50
        return 0

    def extract_valid_clusters(self, fov_points):
        """
        Group sorted (angle_deg, dist) points into clusters of neighboring rays
        that have similar distance readings.
        """
        if not fov_points:
            return []

        clusters = []
        current_cluster = [fov_points[0]]

        for i in range(1, len(fov_points)):
            prev_angle, prev_dist = fov_points[i - 1]
            curr_angle, curr_dist = fov_points[i]

            angle_diff = abs(curr_angle - prev_angle)
            dist_diff = abs(curr_dist - prev_dist)

            # Check if the current ray is right next to the previous ray
            # AND measures a similar distance
            if angle_diff <= self.max_angle_gap and dist_diff <= self.cluster_tolerance:
                current_cluster.append(fov_points[i])
            else:
                if len(current_cluster) >= self.min_cluster_points:
                    clusters.append(current_cluster)
                current_cluster = [fov_points[i]]

        # Check the final cluster
        if len(current_cluster) >= self.min_cluster_points:
            clusters.append(current_cluster)

        return clusters

    def scan_callback(self, msg: LaserScan):
        fov_points = []

        # 1. Collect all valid points inside the [-45, +45] degree FOV
        for i, dist in enumerate(msg.ranges):
            if math.isinf(dist) or math.isnan(dist) or dist <= 0.05 or dist > 10.5:
                continue

            raw_angle_rad = msg.angle_min + (i * msg.angle_increment)
            angle_deg = math.degrees(raw_angle_rad) + self.angle_offset
            angle_deg = self.normalize_angle_deg(angle_deg)

            if -45.0 <= angle_deg <= 45.0:
                fov_points.append((angle_deg, dist))

        # 2. Sort points by angle so neighboring rays are strictly sequential
        # (Handles the wrap-around seam if 0 degrees is at the start/end of msg.ranges)
        fov_points.sort(key=lambda pt: pt[0])

        # 3. Filter out isolated noise spikes by keeping only multi-point clusters
        valid_clusters = self.extract_valid_clusters(fov_points)

        stop_triggered = False
        closest_cluster_dist = float('inf')
        selected_value = 0

        # 4. Evaluate each verified obstacle cluster
        for cluster in valid_clusters:
            # Count how many rays in this verified cluster fall into the emergency stop zone
            stop_zone_rays = [
                pt for pt in cluster if (-5.0 <= pt[0] <= 5.0 and pt[1] < 3.0)
            ]
            if len(stop_zone_rays) >= self.min_cluster_points:
                stop_triggered = True
                break

            # Calculate the median/mean distance and center angle of the cluster
            mean_angle = sum(pt[0] for pt in cluster) / len(cluster)
            mean_dist = sum(pt[1] for pt in cluster) / len(cluster)

            # Check if the verified obstacle cluster sits within the 4.0m to 10.0m range
            if 4.0 <= mean_dist <= 10.0:
                if mean_dist < closest_cluster_dist:
                    closest_cluster_dist = mean_dist
                    selected_value = self.get_sector_value(mean_angle)

        out_msg = Int32()
        out_msg.data = 9999 if stop_triggered else selected_value
        self.offset_pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
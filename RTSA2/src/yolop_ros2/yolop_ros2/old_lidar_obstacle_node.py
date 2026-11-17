#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32


class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_node')

        self.angle_offset = 180
        self.min_cluster_points = 4
        self.cluster_tolerance = 0.35
        self.max_angle_gap = 2.5

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data
        )
        self.offset_pub = self.create_publisher(Int32, '/lidar_offset', 10)

    def get_sector_value(self, angle_deg):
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
        if not fov_points:
            return []
        clusters = []
        current_cluster = [fov_points[0]]

        for i in range(1, len(fov_points)):
            prev_angle, prev_dist = fov_points[i - 1]
            curr_angle, curr_dist = fov_points[i]

            if abs(curr_angle - prev_angle) <= self.max_angle_gap and abs(curr_dist - prev_dist) <= self.cluster_tolerance:
                current_cluster.append(fov_points[i])
            else:
                if len(current_cluster) >= self.min_cluster_points:
                    clusters.append(current_cluster)
                current_cluster = [fov_points[i]]

        if len(current_cluster) >= self.min_cluster_points:
            clusters.append(current_cluster)
        return clusters

    def scan_callback(self, msg: LaserScan):
        try:
            fov_points = []
            for i, dist in enumerate(msg.ranges):
                if math.isinf(dist) or math.isnan(dist) or dist <= 0.05 or dist > 10.5:
                    continue

                raw_angle_rad = msg.angle_min + (i * msg.angle_increment)
                angle_deg = ((math.degrees(raw_angle_rad) + self.angle_offset + 180.0) % 360.0) - 180.0

                if -45.0 <= angle_deg <= 45.0:
                    fov_points.append((angle_deg, dist))

            fov_points.sort(key=lambda pt: pt[0])
            valid_clusters = self.extract_valid_clusters(fov_points)

            stop_triggered = False
            closest_cluster_dist = float('inf')
            selected_value = 0

            for cluster in valid_clusters:
                stop_zone_rays = [pt for pt in cluster if (-5.0 <= pt[0] <= 5.0 and pt[1] < 1.75)]
                if len(stop_zone_rays) >= self.min_cluster_points:
                    stop_triggered = True
                    break

                mean_angle = sum(pt[0] for pt in cluster) / len(cluster)
                mean_dist = sum(pt[1] for pt in cluster) / len(cluster)

                if 3.0 <= mean_dist <= 10.0 and mean_dist < closest_cluster_dist:
                    closest_cluster_dist = mean_dist
                    selected_value = self.get_sector_value(mean_angle)

            out_msg = Int32()
            out_msg.data = 9999 if stop_triggered else selected_value
            self.offset_pub.publish(out_msg)
        except Exception:
            pass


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
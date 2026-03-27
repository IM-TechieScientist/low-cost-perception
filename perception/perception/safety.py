import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2

import sensor_msgs_py.point_cloud2 as pc2

import time
import math


class SafetyStopNode(Node):

    def __init__(self):

        super().__init__('safety_stop')

        self.cmd_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_callback,
            10
        )

        self.pc_sub = self.create_subscription(
            PointCloud2,
            '/tof_cloud',
            self.pc_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel_actual',
            10
        )

        self.last_cmd = Twist()

        self.blocked_until = 0.0

        # --- Tunable Parameters ---

        self.stop_distance = 0.5
        self.distance_margin = 0.05

        self.min_points = 4
        self.required_frames = 3

        self.forward_width = 0.45

        # NEW — ignore same obstacle zone
        self.ignore_distance_band = 0.15

        # NEW — cooldown time
        self.cooldown_time = 2.0

        # Tracking
        self.hit_count = 0

        self.last_obstacle_distance = None

        self.last_trigger_time = 0.0


    def cmd_callback(self, msg):

        self.last_cmd = msg

        now = time.time()

        if now < self.blocked_until:

            self.cmd_pub.publish(Twist())

        else:

            self.cmd_pub.publish(msg)


    def pc_callback(self, msg):

        points = pc2.read_points(
            msg,
            field_names=("x", "y", "z"),
            skip_nans=True
        )

        candidate_distances = []

        for p in points:

            x, y, z = p

            if z <= 0 or z > 4.0:
                continue

            if abs(x) > self.forward_width:
                continue

            distance = math.sqrt(
                x*x + y*y + z*z
            )

            if distance < self.stop_distance:

                candidate_distances.append(distance)

        if len(candidate_distances) < self.min_points:

            self.hit_count = 0
            return

        # Distance clustering
        reference = candidate_distances[0]

        agreeing_points = 0

        for d in candidate_distances:

            if abs(d - reference) < self.distance_margin:

                agreeing_points += 1

        if agreeing_points >= self.min_points:

            self.hit_count += 1

        else:

            self.hit_count = 0


        # --- Debounce frames ---

        if self.hit_count < self.required_frames:
            return


        now = time.time()

        # --- Ignore same obstacle region ---

        if self.last_obstacle_distance is not None:

            if abs(reference - self.last_obstacle_distance) < self.ignore_distance_band:

                # Same obstacle — ignore
                return


        # --- Cooldown protection ---

        if now - self.last_trigger_time < self.cooldown_time:

            return


        # --- Confirm obstacle ---

        self.get_logger().info(
            f"Obstacle confirmed "
            f"({agreeing_points} pts @ {reference:.2f}m)"
        )

        self.blocked_until = (
            now + 3.0
        )

        self.cmd_pub.publish(Twist())

        # Store obstacle info
        self.last_obstacle_distance = reference

        self.last_trigger_time = now

        self.hit_count = 0


def main():

    rclpy.init()

    node = SafetyStopNode()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
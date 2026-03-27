import rclpy
from rclpy.node import Node

import serial
import numpy as np

from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header


class ToFPointCloud(Node):

    def __init__(self):

        super().__init__('tof_pointcloud')

        self.ser = serial.Serial(
            '/dev/ttyUSB0',
            921600,
            timeout=1
        )

        self.pub = self.create_publisher(
            PointCloud2,
            '/tof_cloud',
            10
        )

        self.timer = self.create_timer(
            0.05,
            self.read_serial
        )

        # VL53L5CX FoV ≈ 45°
        self.fov = np.deg2rad(45)

        self.resolution = 8

    def read_serial(self):

        line = self.ser.readline().decode(
            'utf-8',
            errors='ignore'
        )

        if not line.startswith("D:"):
            return

        try:

            values = list(
                map(
                    int,
                    line[2:].split(",")
                )
            )

            if len(values) != 64:
                return

            cloud = self.make_pointcloud(values)

            self.pub.publish(cloud)

        except:
            pass

    def make_pointcloud(self, distances):

        points = []

        res = self.resolution

        for i in range(res):

            for j in range(res):

                idx = i * res + j

                d = distances[idx] / 1000.0  # mm → m

                if d <= 0:
                    continue

                # compute angles
                angle_x = (
                    (j - res/2)
                    * self.fov / res
                )

                angle_y = (
                    (i - res/2)
                    * self.fov / res
                )

                x = d * np.tan(angle_x)
                y = d * np.tan(angle_y)
                z = d

                points.append([x, y, z])

        header = Header()
        header.frame_id = "tof_link"

        cloud = point_cloud2.create_cloud_xyz32(
            header,
            points
        )

        return cloud


def main():

    rclpy.init()

    node = ToFPointCloud()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
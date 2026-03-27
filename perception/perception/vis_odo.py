import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from scipy.spatial.transform import Rotation
import argparse



YAW_SCALE = 1.75  


class OpticalFlowOdometry(Node):
    def __init__(self, cam_index):
        super().__init__('optical_flow_odometry')
        self.cam_index = cam_index

        self.cap = cv2.VideoCapture(cam_index)
        if not self.cap.isOpened():
            self.get_logger().error(f"Cannot open camera {self.cam_index}")
            exit(1)

        self.publisher = self.create_publisher(Odometry, '/optical_flow/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.prev_gray = None

        self.position = np.array([0.0, 0.0])
        self.yaw = 0.0

        self.alpha_trans = 1.0
        self.filtered_flow = np.array([0.0, 0.0])

        self.alpha_rot = 1.0
        self.filtered_rot = 0.0

        self.scale = 0.02  # metres per pixel — calibrate this!

        self.last_time = self.get_clock().now().nanoseconds / 1e9
        self.timer = self.create_timer(0.05, self.timer_callback)  # 20 Hz

    @staticmethod
    def _fit_affine_flow(flow, cx, cy):
        h, w = flow.shape[:2]
        xs = np.arange(w, dtype=np.float32) - cx
        ys = np.arange(h, dtype=np.float32) - cy
        X, Y = np.meshgrid(xs, ys)

        u = flow[..., 0].ravel()
        v = flow[..., 1].ravel()
        Xf = X.ravel()
        Yf = Y.ravel()
        ones = np.ones_like(Xf)

        A = np.stack([ones, Xf, Yf], axis=1)

        res_u, _, _, _ = np.linalg.lstsq(A, u, rcond=None)
        res_v, _, _, _ = np.linalg.lstsq(A, v, rcond=None)

        tx = -res_u[0]
        ty =  res_v[0]
        rot_rate = 0.5 * (res_v[1] - res_u[2])

        return tx, ty, rot_rate

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            return

        frame = cv2.resize(frame, (frame.shape[1] // 2, frame.shape[0] // 2))
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        if self.prev_gray is None:
            self.prev_gray = gray
            return

        h, w = gray.shape
        cx, cy = w / 2.0, h / 2.0

        flow = cv2.calcOpticalFlowFarneback(
            self.prev_gray, gray,
            None, 0.5, 3, 15, 3, 5, 1.2, 0
        )

        tx_px, ty_px, rot_rate = self._fit_affine_flow(flow, cx, cy)

        self.filtered_flow = (
            self.alpha_trans * np.array([tx_px, ty_px])
            + (1.0 - self.alpha_trans) * self.filtered_flow
        )
        self.filtered_rot = (
            self.alpha_rot * rot_rate
            + (1.0 - self.alpha_rot) * self.filtered_rot
        )

        # Apply yaw scale correction before integrating
        self.yaw += self.filtered_rot * YAW_SCALE

        dx_body = self.filtered_flow[0] * self.scale
        dy_body = self.filtered_flow[1] * self.scale

        cos_y, sin_y = np.cos(self.yaw), np.sin(self.yaw)
        dx_world =  cos_y * dx_body - sin_y * dy_body
        dy_world =  sin_y * dx_body + cos_y * dy_body

        self.position += np.array([dx_world, dy_world])
        self.prev_gray = gray

        rot = Rotation.from_euler('z', self.yaw)
        qx, qy, qz, qw = rot.as_quat()

        current_time = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = current_time
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = float(self.position[0])
        odom.pose.pose.position.y = float(self.position[1])
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = float(qx)
        odom.pose.pose.orientation.y = float(qy)
        odom.pose.pose.orientation.z = float(qz)
        odom.pose.pose.orientation.w = float(qw)
        self.publisher.publish(odom)

        t = TransformStamped()
        t.header.stamp = current_time
        t.header.frame_id = "odom"
        t.child_frame_id = "base_link"
        t.transform.translation.x = float(self.position[0])
        t.transform.translation.y = float(self.position[1])
        t.transform.translation.z = 0.0
        t.transform.rotation.x = float(qx)
        t.transform.rotation.y = float(qy)
        t.transform.rotation.z = float(qz)
        t.transform.rotation.w = float(qw)
        self.tf_broadcaster.sendTransform(t)

        debug_frame = frame.copy()
        yaw_deg = np.degrees(self.yaw)
        lines = [
            f"X: {self.position[0]:.3f} m   Y: {self.position[1]:.3f} m",
            f"Yaw: {yaw_deg:.1f} deg  (scale: {YAW_SCALE:.2f}x)",
        ]
        for i, line in enumerate(lines):
            cv2.putText(
                debug_frame, line, (10, 22 + i * 22),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2
            )

        cv2.imshow("Optical Flow Odometry", debug_frame)
        key = cv2.waitKey(1)
        if key == ord('w'):
            self.position[:] = 0.0
            self.filtered_flow[:] = 0.0
            self.yaw = 0.0
            self.filtered_rot = 0.0
            self.get_logger().info("Pose reset.")


def main(args=None):
    rclpy.init(args=args)
    parser = argparse.ArgumentParser()
    parser.add_argument('--cam', type=int, default=2, help="Camera index (default: 2)")
    parsed_args, _ = parser.parse_known_args()
    node = OpticalFlowOdometry(parsed_args.cam)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
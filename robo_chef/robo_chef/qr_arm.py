import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster


class QRDetector(Node):
    def __init__(self):
        super().__init__('qr_detector')

        # --- parameters ---
        self.declare_parameter('qr_size', 0.16)  # meters, edge length
        self.declare_parameter('camera_frame', 'camera_optical_frame')
        self.declare_parameter('qr_frame', 'turtlebot_qr')

        self.qr_size = self.get_parameter('qr_size').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.qr_frame = self.get_parameter('qr_frame').value

        # --- 3D corners of the QR in its own frame (Z=0 plane) ---
        s = self.qr_size / 2.0
        self.object_points = np.array([
            [-s,  s, 0],   # top-left
            [ s,  s, 0],   # top-right
            [ s, -s, 0],   # bottom-right
            [-s, -s, 0],   # bottom-left
        ], dtype=np.float32)

        # --- camera intrinsics (filled in from /camera_info) ---
        self.camera_matrix = None
        self.dist_coeffs = None

        # --- ROS plumbing ---
        self.bridge = CvBridge()
        self.detector = cv2.QRCodeDetector()
        self.tf_broadcaster = TransformBroadcaster(self)

        self.image_sub = self.create_subscription(
            Image, '/image_raw', self.image_callback, 10)
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera_info', self.info_callback, 10)

        self.get_logger().info('QR detector node up; waiting for camera_info...')

    def info_callback(self, msg):
        # camera_info usually doesn't change, so grab it once and stop listening
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info('Camera intrinsics received')

    def image_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        data, points, _ = self.detector.detectAndDecode(cv_image)

        if points is not None and data:
            corners = points[0].astype(np.float32)

            # --- visualization (same as before) ---
            pts = corners.astype(int)
            cv2.polylines(cv_image, [pts], True, (0, 255, 0), 3)
            cv2.putText(cv_image, data, tuple(pts[0]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            for i, pt in enumerate(pts):
                cv2.circle(cv_image, tuple(pt), 6, (0, 0, 255), -1)
                cv2.putText(cv_image, str(i), tuple(pt + 8),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)

            # --- pose estimation ---
            if self.camera_matrix is not None:
                success, rvec, tvec = cv2.solvePnP(
                    self.object_points, corners,
                    self.camera_matrix, self.dist_coeffs)

                if success:
                    self.publish_transform(msg.header.stamp, rvec, tvec)
                    # draw the pose axes for visual confirmation
                    cv2.drawFrameAxes(cv_image, self.camera_matrix,
                                      self.dist_coeffs, rvec, tvec,
                                      self.qr_size / 2)
                    self.get_logger().info(
                        f'QR "{data}" at xyz=({tvec[0,0]:.3f}, '
                        f'{tvec[1,0]:.3f}, {tvec[2,0]:.3f})')

        cv2.imshow('QR Detector', cv_image)
        cv2.waitKey(1)

    def publish_transform(self, stamp, rvec, tvec):
        # convert rotation vector → rotation matrix → quaternion
        R, _ = cv2.Rodrigues(rvec)
        qx, qy, qz, qw = self._matrix_to_quaternion(R)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.camera_frame
        t.child_frame_id = self.qr_frame
        t.transform.translation.x = float(tvec[0])
        t.transform.translation.y = float(tvec[1])
        t.transform.translation.z = float(tvec[2])
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

    @staticmethod
    def _matrix_to_quaternion(R):
        # standard rotation-matrix-to-quaternion (handles all sign cases)
        trace = R[0, 0] + R[1, 1] + R[2, 2]
        if trace > 0.0:
            s = 0.5 / np.sqrt(trace + 1.0)
            qw = 0.25 / s
            qx = (R[2, 1] - R[1, 2]) * s
            qy = (R[0, 2] - R[2, 0]) * s
            qz = (R[1, 0] - R[0, 1]) * s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
            qw = (R[2, 1] - R[1, 2]) / s
            qx = 0.25 * s
            qy = (R[0, 1] + R[1, 0]) / s
            qz = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
            qw = (R[0, 2] - R[2, 0]) / s
            qx = (R[0, 1] + R[1, 0]) / s
            qy = 0.25 * s
            qz = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
            qw = (R[1, 0] - R[0, 1]) / s
            qx = (R[0, 2] + R[2, 0]) / s
            qy = (R[1, 2] + R[2, 1]) / s
            qz = 0.25 * s
        return qx, qy, qz, qw


def main(args=None):
    rclpy.init(args=args)
    node = QRDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


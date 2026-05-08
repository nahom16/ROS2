import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformBroadcaster
import tf_transformations


class QRDetector(Node):
    def __init__(self):
        super().__init__('qr_detector')

        # params
        self.declare_parameter('qr_size', 0.16)
        self.declare_parameter('camera_frame', 'camera_optical_frame')
        self.declare_parameter('qr_frame', 'turtlebot_qr')

        self.qr_size = self.get_parameter('qr_size').value
        self.camera_frame = self.get_parameter('camera_frame').value
        self.qr_frame = self.get_parameter('qr_frame').value

        # 3D corners of QR code (centered at origin, Z=0 plane)
        s = self.qr_size / 2.0
        self.object_points = np.array([
            [-s,  s, 0],
            [ s,  s, 0],
            [ s, -s, 0],
            [-s, -s, 0],
        ], dtype=np.float32)

        self.camera_matrix = None
        self.dist_coeffs = None
        self.bridge = CvBridge()
        self.detector = cv2.QRCodeDetector()
        self.tf_broadcaster = TransformBroadcaster(self)

        self.image_sub = self.create_subscription(
            Image, '/image_raw', self.image_callback, 10)
        self.info_sub = self.create_subscription(
            CameraInfo, '/camera_info', self.info_callback, 10)

        self.get_logger().info('QR detector ready, waiting for camera info...')

    def info_callback(self, msg):
        if self.camera_matrix is not None:
            return
        self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float64)
        self.get_logger().info('Got camera calibration')

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        qr_data, corners, _ = self.detector.detectAndDecode(frame)

        if corners is not None and qr_data:
            pts = corners[0].astype(np.float32)
            
            # draw debug stuff
            pixel_pts = pts.astype(int)
            cv2.polylines(frame, [pixel_pts], True, (0, 255, 0), 3)
            cv2.putText(frame, qr_data, tuple(pixel_pts[0]),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
            for i, pt in enumerate(pixel_pts):
                cv2.circle(frame, tuple(pt), 6, (0, 0, 255), -1)

            # try to estimate pose if we have camera calibration
            if self.camera_matrix is not None:
                ok, rvec, tvec = cv2.solvePnP(
                    self.object_points, pts,
                    self.camera_matrix, self.dist_coeffs)

                if ok:
                    self._send_transform(msg.header.stamp, rvec, tvec)
                    cv2.drawFrameAxes(frame, self.camera_matrix,
                                      self.dist_coeffs, rvec, tvec,
                                      self.qr_size / 2)
                    self.get_logger().info(
                        f'Found "{qr_data}" at ({tvec[0,0]:.2f}, '
                        f'{tvec[1,0]:.2f}, {tvec[2,0]:.2f})')

        cv2.imshow('QR view', frame)
        cv2.waitKey(1)

    def _send_transform(self, stamp, rvec, tvec):
        # convert rotation vector to rotation matrix, then to quaternion
        rot_mat, _ = cv2.Rodrigues(rvec)
        quat = tf_transformations.quaternion_from_matrix(rot_mat)
        
        # normalize just in case (tf2 likes normalized quaternions)
        norm = np.linalg.norm(quat)
        if norm != 0:
            quat = quat / norm

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.camera_frame
        t.child_frame_id = self.qr_frame
        t.transform.translation.x = float(tvec[0])
        t.transform.translation.y = float(tvec[1])
        t.transform.translation.z = float(tvec[2])
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = QRDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
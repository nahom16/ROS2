import base64
import roslibpy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Image, CameraInfo
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped, PoseArray, Pose
from std_msgs.msg import Int32MultiArray
from tf2_msgs.msg import TFMessage
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy


class TurtleBridge(Node):
    def __init__(self):
        super().__init__('turtle_bridge')

        # Connect to rosbridge on turtlebot
        self.ros_client = roslibpy.Ros(host='localhost', port=9090)
        self.ros_client.run()
        self.get_logger().info(f'Rosbridge connected: {self.ros_client.is_connected}')

        # Publishers on kilted machine (data coming FROM turtlebot)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.image_pub = self.create_publisher(Image, '/camera/rgb/image_raw', 10)
        self.camera_info_pub = self.create_publisher(CameraInfo, '/camera/rgb/camera_info', 10)
        self.aruco_poses_pub = self.create_publisher(PoseArray, '/aruco/poses', 10)
        self.aruco_ids_pub = self.create_publisher(Int32MultiArray, '/aruco/ids', 10)

        tf_static_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.tf_static_pub = self.create_publisher(TFMessage, '/tf_static', tf_static_qos)

        # Subscriber on kilted machine (cmd_vel going TO turtlebot)
        self.create_subscription(TwistStamped, '/cmd_vel', self.cmd_vel_cb, 10)
        self.cmd_vel_topic = roslibpy.Topic(
            self.ros_client, '/commands/velocity', 'geometry_msgs/msg/Twist')
        self.cmd_vel_topic.advertise()

        # Subscribe to turtlebot topics via rosbridge
        roslibpy.Topic(self.ros_client, '/scan', 'sensor_msgs/msg/LaserScan').subscribe(self.scan_cb)
        roslibpy.Topic(self.ros_client, '/odom', 'nav_msgs/msg/Odometry').subscribe(self.odom_cb)
        roslibpy.Topic(self.ros_client, '/tf', 'tf2_msgs/msg/TFMessage').subscribe(self.tf_cb)
        roslibpy.Topic(self.ros_client, '/tf_static', 'tf2_msgs/msg/TFMessage').subscribe(self.tf_static_cb)
        roslibpy.Topic(self.ros_client, '/aruco/poses', 'geometry_msgs/msg/PoseArray').subscribe(self.aruco_poses_cb)
        roslibpy.Topic(self.ros_client, '/aruco/ids', 'std_msgs/msg/Int32MultiArray').subscribe(self.aruco_ids_cb)

    # ── ArUco callbacks ───────────────────────────────────────────────────────

    def aruco_poses_cb(self, msg):
        out = PoseArray()
        stamp = msg['header'].get('stamp', {})
        out.header.stamp.sec = int(stamp.get('secs', 0) or stamp.get('sec', 0))
        out.header.stamp.nanosec = int(stamp.get('nsecs', 0) or stamp.get('nanosec', 0))
        if out.header.stamp.sec == 0:
            out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg['header']['frame_id']
        for p in (msg.get('poses') or []):
            pose = Pose()
            pose.position.x = float(p['position']['x'])
            pose.position.y = float(p['position']['y'])
            pose.position.z = float(p['position']['z'])
            pose.orientation.x = float(p['orientation']['x'])
            pose.orientation.y = float(p['orientation']['y'])
            pose.orientation.z = float(p['orientation']['z'])
            pose.orientation.w = float(p['orientation']['w'])
            out.poses.append(pose)
        self.aruco_poses_pub.publish(out)

    def aruco_ids_cb(self, msg):
        out = Int32MultiArray()
        out.data = [int(v) for v in (msg.get('data') or [])]
        self.aruco_ids_pub.publish(out)

    # ── Existing callbacks ────────────────────────────────────────────────────

    def scan_cb(self, msg):
        out = LaserScan()
        stamp = msg['header'].get('stamp', {})
        out.header.stamp.sec = int(stamp.get('secs', 0) or stamp.get('sec', 0))
        out.header.stamp.nanosec = int(stamp.get('nsecs', 0) or stamp.get('nanosec', 0))
        if out.header.stamp.sec == 0:
            out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg['header']['frame_id']
        out.angle_min = float(msg['angle_min'])
        out.angle_max = float(msg['angle_max'])
        out.angle_increment = float(msg['angle_increment'])
        out.time_increment = float(msg['time_increment'])
        out.scan_time = float(msg['scan_time'])
        out.range_min = float(msg['range_min'])
        out.range_max = float(msg['range_max'])
        out.ranges = [float(r) if r is not None else float('inf') for r in (msg['ranges'] or [])]
        out.intensities = [float(i) if i is not None else 0.0 for i in (msg['intensities'] or [])]
        self.scan_pub.publish(out)

    def odom_cb(self, msg):
        out = Odometry()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_footprint'
        out.pose.pose.position.x = float(msg['pose']['pose']['position']['x'])
        out.pose.pose.position.y = float(msg['pose']['pose']['position']['y'])
        out.pose.pose.orientation.x = float(msg['pose']['pose']['orientation']['x'])
        out.pose.pose.orientation.y = float(msg['pose']['pose']['orientation']['y'])
        out.pose.pose.orientation.z = float(msg['pose']['pose']['orientation']['z'])
        out.pose.pose.orientation.w = float(msg['pose']['pose']['orientation']['w'])
        out.twist.twist.linear.x = float(msg['twist']['twist']['linear']['x'])
        out.twist.twist.angular.z = float(msg['twist']['twist']['angular']['z'])
        self.odom_pub.publish(out)

    def tf_cb(self, msg):
        self.forward_tf(msg, self.tf_pub)

    def tf_static_cb(self, msg):
        self.forward_tf(msg, self.tf_static_pub)

    def forward_tf(self, msg, publisher):
        from geometry_msgs.msg import TransformStamped
        out = TFMessage()
        for transform in (msg.get('transforms') or []):
            ts = TransformStamped()
            stamp = transform['header'].get('stamp', {})
            ts.header.stamp.sec = int(stamp.get('secs', 0) or stamp.get('sec', 0))
            ts.header.stamp.nanosec = int(stamp.get('nsecs', 0) or stamp.get('nanosec', 0))
            if ts.header.stamp.sec == 0:
                ts.header.stamp = self.get_clock().now().to_msg()
            ts.header.frame_id = transform['header']['frame_id']
            ts.child_frame_id = transform['child_frame_id']
            t = transform['transform']
            ts.transform.translation.x = float(t['translation']['x'])
            ts.transform.translation.y = float(t['translation']['y'])
            ts.transform.translation.z = float(t['translation']['z'])
            ts.transform.rotation.x = float(t['rotation']['x'])
            ts.transform.rotation.y = float(t['rotation']['y'])
            ts.transform.rotation.z = float(t['rotation']['z'])
            ts.transform.rotation.w = float(t['rotation']['w'])
            out.transforms.append(ts)
        if out.transforms:
            publisher.publish(out)

    def image_cb(self, msg):
        out = Image()
        stamp = msg['header'].get('stamp', {})
        out.header.stamp.sec = int(stamp.get('secs', 0) or stamp.get('sec', 0))
        out.header.stamp.nanosec = int(stamp.get('nsecs', 0) or stamp.get('nanosec', 0))
        if out.header.stamp.sec == 0:
            out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg['header']['frame_id']
        out.height = int(msg['height'])
        out.width = int(msg['width'])
        out.encoding = msg['encoding']
        out.is_bigendian = int(msg['is_bigendian'])
        out.step = int(msg['step'])
        data = msg.get('data', '')
        if isinstance(data, str):
            out.data = list(base64.b64decode(data))
        else:
            out.data = list(data)
        self.image_pub.publish(out)

    def camera_info_cb(self, msg):
        out = CameraInfo()
        stamp = msg['header'].get('stamp', {})
        out.header.stamp.sec = int(stamp.get('secs', 0) or stamp.get('sec', 0))
        out.header.stamp.nanosec = int(stamp.get('nsecs', 0) or stamp.get('nanosec', 0))
        if out.header.stamp.sec == 0:
            out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = msg['header']['frame_id']
        out.width = int(msg['width'])
        out.height = int(msg['height'])
        out.distortion_model = msg.get('distortion_model', '')
        out.d = [float(d) for d in (msg.get('d') or [])]
        out.k = [float(k) for k in (msg.get('k') or msg.get('K') or [])]
        out.r = [float(r) for r in (msg.get('r') or msg.get('R') or [])]
        out.p = [float(p) for p in (msg.get('p') or msg.get('P') or [])]
        out.binning_x = int(msg.get('binning_x', 0))
        out.binning_y = int(msg.get('binning_y', 0))
        roi = msg.get('roi', {})
        if roi:
            out.roi.x_offset = int(roi.get('x_offset', 0))
            out.roi.y_offset = int(roi.get('y_offset', 0))
            out.roi.height = int(roi.get('height', 0))
            out.roi.width = int(roi.get('width', 0))
            out.roi.do_rectify = bool(roi.get('do_rectify', False))
        self.camera_info_pub.publish(out)

    def cmd_vel_cb(self, msg):
        self.cmd_vel_topic.publish(roslibpy.Message({
            'linear': {'x': msg.twist.linear.x, 'y': msg.twist.linear.y, 'z': msg.twist.linear.z},
            'angular': {'x': msg.twist.angular.x, 'y': msg.twist.angular.y, 'z': msg.twist.angular.z}
        }))


def main():
    rclpy.init()
    node = TurtleBridge()
    rclpy.spin(node)


if __name__ == '__main__':
    main()



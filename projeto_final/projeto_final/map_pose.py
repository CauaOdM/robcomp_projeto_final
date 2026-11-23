import math

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from robcomp_util.odom import euler_from_quaternion
from tf2_msgs.msg import TFMessage


class MapPose(Node):
    def __init__(self):
        super().__init__('map_pose_node')

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        self.odom_x = 0.0
        self.odom_y = 0.0
        self.odom_yaw = 0.0
        self.has_odom = False

        odom_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        tf_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, odom_qos)
        self.tf_sub = self.create_subscription(TFMessage, '/tf', self.tf_callback, tf_qos)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/map_pose', 10)

    def normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def odom_callback(self, msg: Odometry):
        self.odom_x = msg.pose.pose.position.x
        self.odom_y = msg.pose.pose.position.y
        _, _, self.odom_yaw = euler_from_quaternion(msg.pose.pose.orientation)
        self.has_odom = True

    def tf_callback(self, msg: TFMessage):
        if not self.has_odom:
            return

        for tf in msg.transforms:
            parent = tf.header.frame_id.lstrip('/')
            child = tf.child_frame_id.lstrip('/')
            if parent != 'map' or child != 'odom':
                continue

            tx = tf.transform.translation.x
            ty = tf.transform.translation.y
            _, _, tyaw = euler_from_quaternion(tf.transform.rotation)

            rx = self.odom_x * math.cos(tyaw) - self.odom_y * math.sin(tyaw)
            ry = self.odom_x * math.sin(tyaw) + self.odom_y * math.cos(tyaw)

            self.x = tx + rx
            self.y = ty + ry
            self.yaw = self.normalize_angle(tyaw + self.odom_yaw)
            self.publish_pose()

    def publish_pose(self):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        self.pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MapPose()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

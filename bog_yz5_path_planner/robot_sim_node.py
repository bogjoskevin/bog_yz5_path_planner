import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, TransformStamped
from visualization_msgs.msg import Marker
from tf2_ros import TransformBroadcaster


class RobotSimNode(Node):

    def __init__(self):
        super().__init__('robot_sim_node')

        self.declare_parameter('robot_speed', 1.2)

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub_path_ = self.create_subscription(Path, 'planned_path', self.path_callback, qos)

        self.pub_pose_ = self.create_publisher(PoseStamped, 'robot_pose', 10)
        self.pub_marker_ = self.create_publisher(Marker, 'robot_marker', 10)
        self.tf_broadcaster_ = TransformBroadcaster(self)

        self.dt_ = 0.05
        self.timer_ = self.create_timer(self.dt_, self.timer_callback)

        self.waypoints_ = []
        self.target_idx_ = 1
        self.x_ = 1.25
        self.y_ = 1.25
        self.yaw_ = 0.0
        self.frame_id_ = 'map'
        self.reached_ = False

        self.get_logger().info('robot_sim_node elindult.')

    def path_callback(self, msg):
        if not msg.poses:
            return

        new_pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if new_pts == self.waypoints_:
            return

        self.waypoints_ = new_pts
        self.frame_id_ = msg.header.frame_id or 'map'
        self.x_, self.y_ = self.waypoints_[0]
        self.target_idx_ = 1
        self.reached_ = len(self.waypoints_) < 2

        if not self.reached_:
            tx, ty = self.waypoints_[1]
            self.yaw_ = math.atan2(ty - self.y_, tx - self.x_)
        self.get_logger().info(f'Uj utvonal kovetesenek inditasa ({len(self.waypoints_)} pont).')

    def timer_callback(self):
        if self.waypoints_ and not self.reached_ and self.target_idx_ < len(self.waypoints_):
            speed = float(self.get_parameter('robot_speed').value)
            step_dist = speed * self.dt_

            while step_dist > 0.0 and self.target_idx_ < len(self.waypoints_):
                tx, ty = self.waypoints_[self.target_idx_]
                dx = tx - self.x_
                dy = ty - self.y_
                dist = math.hypot(dx, dy)

                if dist <= step_dist:
                    self.x_ = tx
                    self.y_ = ty
                    step_dist -= dist
                    self.target_idx_ += 1
                else:
                    self.yaw_ = math.atan2(dy, dx)
                    self.x_ += (dx / dist) * step_dist
                    self.y_ += (dy / dist) * step_dist
                    step_dist = 0.0

            if self.target_idx_ >= len(self.waypoints_):
                self.reached_ = True
                self.get_logger().info('A robot megerkezett a celba.')

        self.publish_state()

    def publish_state(self):
        now = self.get_clock().now().to_msg()
        qz = math.sin(self.yaw_ / 2.0)
        qw = math.cos(self.yaw_ / 2.0)

        # map -> base_link TF
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = self.frame_id_
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x_
        t.transform.translation.y = self.y_
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster_.sendTransform(t)

        pose = PoseStamped()
        pose.header.stamp = now
        pose.header.frame_id = self.frame_id_
        pose.pose.position.x = self.x_
        pose.pose.position.y = self.y_
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.pub_pose_.publish(pose)

        m = Marker()
        m.header.stamp = now
        m.header.frame_id = self.frame_id_
        m.ns = 'robot'
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.pose = pose.pose
        m.pose.position.z = 0.15
        m.scale.x = 0.45
        m.scale.y = 0.18
        m.scale.z = 0.18
        m.color.r = 1.0
        m.color.g = 0.65
        m.color.b = 0.0
        m.color.a = 1.0
        self.pub_marker_.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = RobotSimNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

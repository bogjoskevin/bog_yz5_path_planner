import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

from bog_yz5_path_planner.astar import astar_search, is_free


class AStarPlannerNode(Node):

    def __init__(self):
        super().__init__('astar_planner_node')

        self.declare_parameter('start_x', 2)
        self.declare_parameter('start_y', 2)
        self.declare_parameter('goal_x', 17)
        self.declare_parameter('goal_y', 17)
        self.declare_parameter('allow_diagonal', True)

        self.start_cell_ = (
            int(self.get_parameter('start_x').value),
            int(self.get_parameter('start_y').value),
        )
        self.goal_cell_ = (
            int(self.get_parameter('goal_x').value),
            int(self.get_parameter('goal_y').value),
        )

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.sub_map_ = self.create_subscription(OccupancyGrid, 'map', self.map_callback, qos)
        self.sub_start_ = self.create_subscription(
            PoseWithCovarianceStamped, 'initialpose', self.initialpose_callback, 10
        )
        self.sub_goal_ = self.create_subscription(
            PoseStamped, 'goal_pose', self.goal_callback, 10
        )

        self.pub_path_ = self.create_publisher(Path, 'planned_path', qos)
        self.timer_ = self.create_timer(1.0, self.timer_callback)

        self.map_msg_ = None
        self.last_path_msg_ = None
        self.planned_once_ = False

        self.get_logger().info('astar_planner_node elindult.')

    def map_callback(self, msg):
        if self.map_msg_ is not None and self.map_msg_.data == msg.data and self.planned_once_:
            return
        self.map_msg_ = msg
        self.plan_path()

    def initialpose_callback(self, msg):
        if self.map_msg_ is None:
            return
        cell = self.world_to_grid(msg.pose.pose.position.x, msg.pose.pose.position.y)
        if not self._is_valid_cell(cell):
            self.get_logger().warn(f'Ervenytelen start pozicio (akadaly vagy palyan kivul): {cell}')
            return
        self.start_cell_ = cell
        self.get_logger().info(f'Uj start pont kijelolve: {self.start_cell_}')
        self.plan_path()

    def goal_callback(self, msg):
        if self.map_msg_ is None:
            return
        cell = self.world_to_grid(msg.pose.position.x, msg.pose.position.y)
        if not self._is_valid_cell(cell):
            self.get_logger().warn(f'Ervenytelen cel pozicio (akadaly vagy palyan kivul): {cell}')
            return
        self.goal_cell_ = cell
        self.get_logger().info(f'Uj cel pont kijelolve: {self.goal_cell_}')
        self.plan_path()

    def _is_valid_cell(self, cell):
        w = self.map_msg_.info.width
        h = self.map_msg_.info.height
        return is_free(self.map_msg_.data, w, h, cell[0], cell[1])

    def world_to_grid(self, wx, wy):
        res = self.map_msg_.info.resolution
        ox = self.map_msg_.info.origin.position.x
        oy = self.map_msg_.info.origin.position.y
        gx = int(math.floor((wx - ox) / res))
        gy = int(math.floor((wy - oy) / res))
        return gx, gy

    def grid_to_world(self, gx, gy):
        res = self.map_msg_.info.resolution
        ox = self.map_msg_.info.origin.position.x
        oy = self.map_msg_.info.origin.position.y
        return ox + (gx + 0.5) * res, oy + (gy + 0.5) * res

    def plan_path(self):
        if self.map_msg_ is None:
            return

        start = self.start_cell_
        goal = self.goal_cell_

        width = self.map_msg_.info.width
        height = self.map_msg_.info.height
        allow_diag = bool(self.get_parameter('allow_diagonal').value)
        cells = astar_search(self.map_msg_.data, width, height, start, goal, allow_diag)

        self.planned_once_ = True
        if cells is None:
            self.get_logger().warn(f'Nem talalhato utvonal: {start} -> {goal}')
            return

        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = self.map_msg_.header.frame_id

        total_dist = 0.0
        prev_wx = None
        prev_wy = None

        for gx, gy in cells:
            pose = PoseStamped()
            pose.header = path_msg.header
            wx, wy = self.grid_to_world(gx, gy)
            if prev_wx is not None:
                total_dist += math.hypot(wx - prev_wx, wy - prev_wy)
            prev_wx = wx
            prev_wy = wy

            pose.pose.position.x = wx
            pose.pose.position.y = wy
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)

        self.last_path_msg_ = path_msg
        self.pub_path_.publish(path_msg)
        self.get_logger().info(
            f'Utvonal megtervezve: {len(cells)} lepes, {total_dist:.2f} m ({start} -> {goal})'
        )

    def timer_callback(self):
        if self.last_path_msg_ is not None:
            self.last_path_msg_.header.stamp = self.get_clock().now().to_msg()
            self.pub_path_.publish(self.last_path_msg_)


def main(args=None):
    rclpy.init(args=args)
    node = AStarPlannerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

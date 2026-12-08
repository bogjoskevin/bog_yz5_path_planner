import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker, MarkerArray

from bog_yz5_path_planner.astar import astar_search, is_free


class AStarPlannerNode(Node):

    def __init__(self):
        super().__init__('astar_planner_node')

        self.declare_parameter('start_x', 2)
        self.declare_parameter('start_y', 2)
        self.declare_parameter('goal_x', 17)
        self.declare_parameter('goal_y', 17)
        self.declare_parameter('allow_diagonal', True)
        self.declare_parameter('safety_weight', 0.4)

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
        self.pub_markers_ = self.create_publisher(MarkerArray, 'explored_markers', qos)

        self.timer_ = self.create_timer(1.0, self.timer_callback)
        self.anim_timer_ = self.create_timer(0.05, self.anim_callback)

        self.map_msg_ = None
        self.last_path_msg_ = None
        self.planned_once_ = False
        self.explored_cells_ = []
        self.anim_idx_ = 0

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

    def publish_markers(self, count):
        if self.map_msg_ is None:
            return

        now = self.get_clock().now().to_msg()
        frame_id = self.map_msg_.header.frame_id
        res = self.map_msg_.info.resolution

        arr = MarkerArray()

        # bejart cellak kirajzolasa
        explored_m = Marker()
        explored_m.header.stamp = now
        explored_m.header.frame_id = frame_id
        explored_m.ns = 'explored'
        explored_m.id = 0
        explored_m.type = Marker.CUBE_LIST
        explored_m.action = Marker.ADD
        explored_m.scale.x = res * 0.8
        explored_m.scale.y = res * 0.8
        explored_m.scale.z = 0.04
        explored_m.color.r = 0.2
        explored_m.color.g = 0.6
        explored_m.color.b = 1.0
        explored_m.color.a = 0.35

        for gx, gy in self.explored_cells_[:count]:
            wx, wy = self.grid_to_world(gx, gy)
            pt = Point()
            pt.x = wx
            pt.y = wy
            pt.z = 0.02
            explored_m.points.append(pt)
        arr.markers.append(explored_m)

        # start es cel marker
        endpoints = [
            (1, self.start_cell_, (0.1, 0.85, 0.2)),
            (2, self.goal_cell_, (0.9, 0.2, 0.2)),
        ]
        for mid, cell, col in endpoints:
            m = Marker()
            m.header.stamp = now
            m.header.frame_id = frame_id
            m.ns = 'endpoints'
            m.id = mid
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            wx, wy = self.grid_to_world(cell[0], cell[1])
            m.pose.position.x = wx
            m.pose.position.y = wy
            m.pose.position.z = 0.1
            m.pose.orientation.w = 1.0
            m.scale.x = res * 0.7
            m.scale.y = res * 0.7
            m.scale.z = 0.18
            m.color.r = col[0]
            m.color.g = col[1]
            m.color.b = col[2]
            m.color.a = 0.9
            arr.markers.append(m)

        self.pub_markers_.publish(arr)

    def anim_callback(self):
        if not self.explored_cells_:
            return
        if self.anim_idx_ < len(self.explored_cells_):
            self.anim_idx_ = min(self.anim_idx_ + 6, len(self.explored_cells_))
            self.publish_markers(self.anim_idx_)

    def plan_path(self):
        if self.map_msg_ is None:
            return

        start = self.start_cell_
        goal = self.goal_cell_

        width = self.map_msg_.info.width
        height = self.map_msg_.info.height
        allow_diag = bool(self.get_parameter('allow_diagonal').value)
        safety_w = float(self.get_parameter('safety_weight').value)
        cells, explored = astar_search(
            self.map_msg_.data,
            width,
            height,
            start,
            goal,
            allow_diag,
            return_explored=True,
            safety_weight=safety_w,
        )

        self.planned_once_ = True
        self.explored_cells_ = explored
        self.anim_idx_ = 0
        self.publish_markers(0)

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
            f'Utvonal megtervezve: {len(cells)} lepes, {total_dist:.2f} m, '
            f'bejart cellak: {len(explored)} ({start} -> {goal})'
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

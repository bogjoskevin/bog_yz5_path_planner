import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid


class GridMapNode(Node):

    def __init__(self):
        super().__init__('grid_map_node')

        self.declare_parameter('map_preset', 'maze')

        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub_ = self.create_publisher(OccupancyGrid, 'map', qos)
        self.timer_ = self.create_timer(1.0, self.timer_callback)

        self.width_ = 20
        self.height_ = 20
        self.resolution_ = 0.5

        preset = str(self.get_parameter('map_preset').value)
        if preset == 'simple':
            self.grid_data_ = self._build_simple_map()
        elif preset == 'slalom':
            self.grid_data_ = self._build_slalom_map()
        else:
            preset = 'maze'
            self.grid_data_ = self._build_maze_map()

        self.publish_map()
        self.get_logger().info(f'grid_map_node elindult (20x20 racs, palya: {preset}).')

    def add_wall(self, grid, x0, y0, x1, y1):
        for y in range(y0, y1 + 1):
            for x in range(x0, x1 + 1):
                if 0 <= x < self.width_ and 0 <= y < self.height_:
                    grid[y * self.width_ + x] = 100

    def _add_outer_walls(self, grid):
        self.add_wall(grid, 0, 0, self.width_ - 1, 0)
        self.add_wall(grid, 0, self.height_ - 1, self.width_ - 1, self.height_ - 1)
        self.add_wall(grid, 0, 0, 0, self.height_ - 1)
        self.add_wall(grid, self.width_ - 1, 0, self.width_ - 1, self.height_ - 1)

    def _build_simple_map(self):
        grid = [0] * (self.width_ * self.height_)
        self._add_outer_walls(grid)

        self.add_wall(grid, 6, 1, 6, 13)
        self.add_wall(grid, 13, 6, 13, 18)
        self.add_wall(grid, 9, 9, 10, 11)
        return grid

    def _build_maze_map(self):
        grid = [0] * (self.width_ * self.height_)
        self._add_outer_walls(grid)

        # labirintus falak atjarokkal
        self.add_wall(grid, 4, 1, 4, 14)
        self.add_wall(grid, 8, 5, 8, 18)
        self.add_wall(grid, 12, 1, 12, 14)
        self.add_wall(grid, 16, 6, 16, 18)
        self.add_wall(grid, 10, 8, 10, 10)
        self.add_wall(grid, 14, 10, 14, 12)
        return grid

    def _build_slalom_map(self):
        grid = [0] * (self.width_ * self.height_)
        self._add_outer_walls(grid)

        # szlalom akadaly blokkok
        self.add_wall(grid, 5, 2, 6, 7)
        self.add_wall(grid, 9, 12, 10, 17)
        self.add_wall(grid, 13, 2, 14, 8)
        self.add_wall(grid, 7, 7, 8, 9)
        return grid

    def publish_map(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'

        msg.info.resolution = self.resolution_
        msg.info.width = self.width_
        msg.info.height = self.height_
        msg.info.origin.position.x = 0.0
        msg.info.origin.position.y = 0.0
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        msg.data = self.grid_data_
        self.map_pub_.publish(msg)

    def timer_callback(self):
        self.publish_map()


def main(args=None):
    rclpy.init(args=args)
    node = GridMapNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

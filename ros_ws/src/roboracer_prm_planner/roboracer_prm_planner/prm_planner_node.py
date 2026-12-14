"""ROS 2 node: PRM path on the occupancy grid from /map.

Start: RViz "2D Pose Estimate" (/initialpose). Goal: RViz "2D Goal Pose" (/goal_pose).
Publishes nav_msgs/Path on /prm_path.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.ndimage import binary_dilation

from roboracer_prm_planner.prm_core import plan


class PrmPlannerNode(Node):
    def __init__(self):
        super().__init__('prm_planner')
        self.declare_parameter('num_samples', 500)
        self.declare_parameter('connection_radius', 1.0)   # m
        self.declare_parameter('robot_radius', 0.25)       # m, obstacles grow by this
        self.declare_parameter('occupied_threshold', 50)   # 0..100
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('path_topic', '/prm_path')

        self.map = None
        self.blocked = None
        self.start = None

        # /map is published once and latched, so subscribe with transient-local QoS
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, self.get_parameter('map_topic').value,
                                 self.map_cb, map_qos)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.start_cb, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.path_pub = self.create_publisher(Path, self.get_parameter('path_topic').value, 10)
        self.get_logger().info(
            'PRM planner ready: set start (2D Pose Estimate) and goal (2D Goal Pose) in RViz')

    def map_cb(self, msg):
        old = self.map
        self.map = msg
        h, w = msg.info.height, msg.info.width
        grid = np.array(msg.data, dtype=np.int16).reshape(h, w)
        thr = self.get_parameter('occupied_threshold').value
        blocked = (grid >= thr) | (grid < 0)          # occupied or unknown
        cells = int(math.ceil(self.get_parameter('robot_radius').value / msg.info.resolution))
        if cells > 0:
            blocked = binary_dilation(blocked, iterations=cells)
        self.blocked = blocked
        # SLAM republishes the map every few seconds: only log when its size changes
        if old is None or (old.info.width, old.info.height) != (w, h):
            self.get_logger().info(
                f'map received: {w}x{h} cells, resolution {msg.info.resolution:.3f} m')

    def is_free(self, p):
        info = self.map.info   # assumes the map origin has no rotation (normal for slam_toolbox)
        col = int((p[0] - info.origin.position.x) / info.resolution)
        row = int((p[1] - info.origin.position.y) / info.resolution)
        if not (0 <= row < info.height and 0 <= col < info.width):
            return False
        return not self.blocked[row, col]

    def start_cb(self, msg):
        self.start = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.get_logger().info(f'start set to ({self.start[0]:.2f}, {self.start[1]:.2f})')

    def goal_cb(self, msg):
        if self.map is None or self.start is None:
            self.get_logger().warn('need a map and a start pose before a goal')
            return
        goal = (msg.pose.position.x, msg.pose.position.y)
        info = self.map.info
        bounds = (info.origin.position.x,
                  info.origin.position.x + info.width * info.resolution,
                  info.origin.position.y,
                  info.origin.position.y + info.height * info.resolution)
        points = plan(self.start, goal, self.is_free, bounds,
                      num_samples=self.get_parameter('num_samples').value,
                      radius=self.get_parameter('connection_radius').value,
                      step=info.resolution)
        if not points:
            self.get_logger().warn('no path found (start/goal blocked, or too few samples)')
            return

        path = Path()
        path.header.frame_id = self.map.header.frame_id
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = x
            ps.pose.position.y = y
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)
        self.get_logger().info(f'path published: {len(points)} points')


def main(args=None):
    rclpy.init(args=args)
    node = PrmPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

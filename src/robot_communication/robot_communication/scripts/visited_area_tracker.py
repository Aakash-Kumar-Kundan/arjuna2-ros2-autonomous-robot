#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseWithCovarianceStamped
import math

class VisitedAreaTracker(Node):
    def __init__(self):
        super().__init__('visited_area_tracker')

        # Declare parameters
        self.declare_parameter('robot_namespaces', ['robot1', 'robot2'])
        self.declare_parameter('visited_radius', 0.5)  # Width of path to mark as visited (meters)
        self.declare_parameter('publish_rate', 1.0)     # Rate in Hz

        self.namespaces = self.get_parameter('robot_namespaces').get_parameter_value().string_array_value
        self.radius = self.get_parameter('visited_radius').get_parameter_value().double_value
        publish_rate = self.get_parameter('publish_rate').get_parameter_value().double_value

        self.get_logger().info(f"Starting visited area tracker for namespaces: {self.namespaces}")

        # Map metadata
        self.map_received = False
        self.map_info = None
        self.visited_grid_data = []

        # Subscribe to static map to get dimensions
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        # Pose subscribers for each robot
        self.pose_subs = []
        for ns in self.namespaces:
            topic = f"/{ns}/amcl_pose" if ns else "/amcl_pose"
            sub = self.create_subscription(
                PoseWithCovarianceStamped,
                topic,
                lambda msg, robot_ns=ns: self.pose_callback(msg, robot_ns),
                10
            )
            self.pose_subs.append(sub)

        # Publisher for the shared visited map
        self.visited_map_pub = self.create_publisher(OccupancyGrid, '/shared_visited_map', 10)

        # Timer to publish visited map periodically
        self.timer = self.create_timer(1.0 / publish_rate, self.publish_visited_map)

    def map_callback(self, msg):
        if not self.map_received:
            self.get_logger().info("Received static map. Initializing visited grid...")
            self.map_info = msg.info
            # Initialize visited grid with 0 (unvisited)
            self.visited_grid_data = [0] * (self.map_info.width * self.map_info.height)
            self.map_received = True

    def pose_callback(self, msg, robot_ns):
        if not self.map_received:
            return

        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Convert position to grid coordinate
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        resolution = self.map_info.resolution

        col = int((x - origin_x) / resolution)
        row = int((y - origin_y) / resolution)
        width = self.map_info.width
        height = self.map_info.height

        # Mark cells inside visited radius
        cell_radius = int(self.radius / resolution)

        for r_offset in range(-cell_radius, cell_radius + 1):
            for c_offset in range(-cell_radius, cell_radius + 1):
                c = col + c_offset
                r = row + r_offset

                # Check bounds
                if 0 <= c < width and 0 <= r < height:
                    # Circular radius check
                    dist = math.sqrt(c_offset**2 + r_offset**2)
                    if dist <= cell_radius:
                        index = r * width + c
                        # Mark as visited (cost 100)
                        self.visited_grid_data[index] = 100

    def publish_visited_map(self):
        if not self.map_received:
            return

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info = self.map_info
        msg.data = self.visited_grid_data

        self.visited_map_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = VisitedAreaTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

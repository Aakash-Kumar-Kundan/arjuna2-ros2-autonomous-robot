#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import PointCloud2, PointField
import struct
import math

class MutualPoseAvoidance(Node):
    def __init__(self):
        super().__init__('mutual_pose_avoidance')

        # Declare parameters for namespaces
        self.declare_parameter('robot_namespace', 'robot1')
        self.declare_parameter('other_robot_namespace', 'robot2')
        self.declare_parameter('robot_radius', 0.3)  # Radius of the obstacle in meters

        self.robot_ns = self.get_parameter('robot_namespace').get_parameter_value().string_value
        self.other_ns = self.get_parameter('other_robot_namespace').get_parameter_value().string_value
        self.radius = self.get_parameter('robot_radius').get_parameter_value().double_value

        self.get_logger().info(f"Starting mutual pose avoidance: tracking {self.other_ns} for {self.robot_ns}")

        # Subscribe to other robot's AMCL pose
        # AMCL pose topic: /{other_ns}/amcl_pose
        other_pose_topic = f"/{self.other_ns}/amcl_pose" if self.other_ns else "/amcl_pose"
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            other_pose_topic,
            self.pose_callback,
            10
        )

        # Publisher for the obstacle point cloud
        obstacle_topic = f"/{self.robot_ns}/other_robot_obstacle" if self.robot_ns else "/other_robot_obstacle"
        self.obstacle_pub = self.create_publisher(PointCloud2, obstacle_topic, 10)

    def pose_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        z = msg.pose.pose.position.z

        # Create a circle of points around the other robot's position
        points = []
        num_points = 12
        for i in range(num_points):
            angle = (2 * math.pi / num_points) * i
            px = x + self.radius * math.cos(angle)
            py = y + self.radius * math.sin(angle)
            pz = z  # Same height
            points.append((px, py, pz))

        # Generate PointCloud2 message
        pc2_msg = self.create_point_cloud_2(msg.header.stamp, points)
        self.obstacle_pub.publish(pc2_msg)

    def create_point_cloud_2(self, stamp, points):
        msg = PointCloud2()
        msg.header.frame_id = 'map'  # Positions are relative to the shared map
        msg.header.stamp = stamp
        msg.height = 1
        msg.width = len(points)
        
        # Define fields (x, y, z)
        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.fields = fields
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        
        # Package point bytes
        data = []
        for p in points:
            data.extend(struct.pack('fff', p[0], p[1], p[2]))
        msg.data = bytes(data)
        
        return msg

def main(args=None):
    rclpy.init(args=args)
    node = MutualPoseAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

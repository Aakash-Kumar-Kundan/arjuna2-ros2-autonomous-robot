#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from action_msgs.msg import GoalStatus

class RobotClient:
    def __init__(self, node, namespace):
        self.node = node
        self.ns = namespace
        self.active_goal = None
        self.current_waypoint_idx = None

        # Build action server name
        action_name = f"/{namespace}/navigate_to_pose" if namespace else "/navigate_to_pose"
        self.node.get_logger().info(f"Connecting to action server: {action_name}...")
        self.client = ActionClient(node, NavigateToPose, action_name)

    def is_server_ready(self):
        return self.client.wait_for_server(timeout_sec=1.0)

    def send_goal(self, x, y, idx, done_callback):
        self.current_waypoint_idx = idx
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation.w = 1.0  # Default orientation

        self.node.get_logger().info(f"[{self.ns}] Sending goal to waypoint {idx}: ({x}, {y})")
        
        self.client.wait_for_server()
        send_goal_future = self.client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(lambda future: self.goal_response_callback(future, done_callback))

    def goal_response_callback(self, future, done_callback):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.node.get_logger().warn(f"[{self.ns}] Goal rejected for waypoint {self.current_waypoint_idx}!")
            done_callback(self.ns, self.current_waypoint_idx, False)
            return

        self.node.get_logger().info(f"[{self.ns}] Goal accepted for waypoint {self.current_waypoint_idx}.")
        self.active_goal = goal_handle
        
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(lambda future: self.get_result_callback(future, done_callback))

    def get_result_callback(self, future, done_callback):
        result = future.result()
        status = result.status
        self.active_goal = None
        wp_idx = self.current_waypoint_idx
        self.current_waypoint_idx = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.node.get_logger().info(f"[{self.ns}] Reached waypoint {wp_idx} successfully!")
            done_callback(self.ns, wp_idx, True)
        else:
            self.node.get_logger().warn(f"[{self.ns}] Failed to reach waypoint {wp_idx}. Status: {status}")
            done_callback(self.ns, wp_idx, False)


class FleetWaypointCoordinator(Node):
    def __init__(self):
        super().__init__('fleet_waypoint_coordinator')

        # Declare parameters
        self.declare_parameter('robot_namespaces', ['robot1', 'robot2'])
        
        # Predefined waypoint targets (x, y)
        self.waypoints = [
            (1.0, 1.5),
            (2.5, 0.0),
            (-1.5, 2.0),
            (-2.0, -1.0),
            (0.0, 0.0)
        ]
        
        # Track status of waypoints: 'PENDING', 'ASSIGNED', 'COMPLETED'
        self.waypoint_status = ['PENDING'] * len(self.waypoints)
        
        namespaces = self.get_parameter('robot_namespaces').get_parameter_value().string_array_value
        self.get_logger().info(f"Initializing fleet coordinator for: {namespaces}")

        # Initialize clients for each robot
        self.robots = {}
        for ns in namespaces:
            self.robots[ns] = RobotClient(self, ns)

        # Timer to start and monitor dispatch
        self.timer = self.create_timer(2.0, self.dispatch_loop)

    def dispatch_loop(self):
        # 1. Ensure action servers are connected
        all_ready = True
        for ns, robot in self.robots.items():
            if not robot.is_server_ready():
                self.get_logger().warn(f"Waiting for action server of {ns} to start...")
                all_ready = False
        if not all_ready:
            return

        # 2. Assign pending waypoints to idle robots
        for ns, robot in self.robots.items():
            if robot.active_goal is None:
                # Find first pending waypoint
                next_wp_idx = self.get_next_pending_waypoint()
                if next_wp_idx is not None:
                    self.waypoint_status[next_wp_idx] = 'ASSIGNED'
                    x, y = self.waypoints[next_wp_idx]
                    robot.send_goal(x, y, next_wp_idx, self.on_waypoint_done)
                else:
                    # No pending waypoints left
                    active_tasks = [r.current_waypoint_idx for r in self.robots.values() if r.active_goal is not None]
                    if not active_tasks:
                        self.get_logger().info("All waypoints have been processed. Coordination finished!")
                        self.timer.cancel()

    def get_next_pending_waypoint(self):
        for idx, status in enumerate(self.waypoint_status):
            if status == 'PENDING':
                return idx
        return None

    def on_waypoint_done(self, robot_ns, wp_idx, success):
        if success:
            self.waypoint_status[wp_idx] = 'COMPLETED'
            self.get_logger().info(f"Waypoint {wp_idx} marked COMPLETED.")
        else:
            self.waypoint_status[wp_idx] = 'PENDING'
            self.get_logger().warn(f"Waypoint {wp_idx} returned to PENDING for retry.")

def main(args=None):
    rclpy.init(args=args)
    node = FleetWaypointCoordinator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

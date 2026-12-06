#!/usr/bin/env python3
"""
Arjuna Autonomous Navigation - Terminal-controlled Nav2 Client
==============================================================
A simple non-interactive terminal client to send a single navigation goal (X, Y) 
to the Nav2 Action Server. Once the goal completes, the user is prompted to run again.

-----------------------------------------------------------------------------------------
ARCHITECTURE & CONTROL FLOW:
1. Odometry Subscription:
   - Subscribes to '/robot_pose_ekf/odom_combined' to track the robot's current position and heading.
   - Yaw orientation is calculated to turn the robot towards the goal before initiating linear motion.
2. Action Client Integration:
   - Utilizes ActionClient for 'NavigateToPose' (nav2_msgs/action/NavigateToPose) to target the 'map' frame.
   - Coordinates yaw angle calculation using math.atan2 relative to the starting location.
3. Threaded Executor:
   - Starts a background SingleThreadedExecutor spin loop so ROS callbacks run concurrently 
     with blocking terminal input prompts (input()).

Company: NEWRRO TECH LLP
Website: www.newrro.in
-----------------------------------------------------------------------------------------
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
import math
import time
import threading

class ArjunaNav2TerminalClient(Node):
    def __init__(self):
        super().__init__('go_to_point_terminal')
        
        # Position and state variables
        self.current_position = Point()
        self.current_yaw = 0.0
        self.odom_received = False
        
        # Subscribe to EKF odometry to find current pose (for calculating yaw to target)
        self.odom_sub = self.create_subscription(
            Odometry, 
            '/robot_pose_ekf/odom_combined',
            self.odom_callback, 
            10)
            
        # Nav2 Action Client to request autonomous goal path tracking
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        self.goal_handle = None
        self.goal_done = False
        self.goal_status = None
        
        self.get_logger().info("Nav2 Terminal Client Node Started")

    def odom_callback(self, msg):
        """
        Extracts current 2D coordinates and heading from incoming odometry messages.
        Converts the quaternion orientation into a yaw Euler angle.
        """
        self.current_position.x = msg.pose.pose.position.x
        self.current_position.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        
        # Convert Quaternion to Euler Yaw
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def send_goal(self, x, y):
        """
        Prepares and sends a navigation goal coordinate to the Nav2 action server.
        """
        self.goal_done = False
        self.goal_status = None
        
        # Verify Action server is online
        self.get_logger().info("Waiting for 'navigate_to_pose' Action Server...")
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 Action Server not available! Make sure bringup_launch.py is running.")
            return False
            
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        
        # Calculate yaw pointing towards the goal from the current position
        dx = x - self.current_position.x
        dy = y - self.current_position.y
        yaw = math.atan2(dy, dx)
        
        # Convert Euler yaw to quaternion representation
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        self.get_logger().info(f"Sending goal ({x:.2f}, {y:.2f}) to Nav2...")
        
        # Send action goal asynchronously
        self.send_goal_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        self.send_goal_future.add_done_callback(self.goal_response_callback)
        return True

    def goal_response_callback(self, future):
        """Processes the action server's response to the goal submission."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by Nav2 server!")
            self.goal_done = True
            return
            
        self.get_logger().info("Goal accepted by Nav2. Navigating...")
        self.goal_handle = goal_handle
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        """Optional callback for progress feedback from the Nav2 controller/planner."""
        pass

    def get_result_callback(self, future):
        """Fires when the navigation action completes (reaches target, cancels, or aborts)."""
        result = future.result()
        self.goal_status = result.status
        self.goal_done = True
        self.goal_handle = None

    def cancel_goal(self):
        """Sends a cancel command to the Action server to stop the robot."""
        if self.goal_handle is not None:
            self.get_logger().info("Canceling current goal...")
            self.goal_handle.cancel_goal_async()

def main(args=None):
    # Initialize without default SIGINT handler to avoid CLI conflicts
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    client = ArjunaNav2TerminalClient()
    
    # Spin node inside a background thread to maintain callback responsiveness
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(client)
    
    def spin_executor():
        try:
            executor.spin()
        except Exception:
            pass
            
    executor_thread = threading.Thread(target=spin_executor, daemon=True)
    executor_thread.start()
    
    # Block until odometry is verified online
    client.get_logger().info("Waiting for odometry...")
    while rclpy.ok() and not client.odom_received:
        time.sleep(0.1)
    client.get_logger().info("✓ Odometry received.")
    
    try:
        # CLI Loop
        while rclpy.ok():
            try:
                x = float(input("\nEnter X coordinate for goal: "))
                y = float(input("Enter Y coordinate for goal: "))
            except ValueError:
                print("Invalid input. Please enter numeric values.")
                continue
            except (KeyboardInterrupt, EOFError):
                break
                
            if not client.send_goal(x, y):
                continue
                
            # Block this thread until the goal is completed or canceled
            try:
                while rclpy.ok() and not client.goal_done:
                    time.sleep(0.1)
            except KeyboardInterrupt:
                client.cancel_goal()
                while not client.goal_done:
                    time.sleep(0.1)
                print("Navigation canceled.")
                continue
                
            # Check result status
            from action_msgs.msg import GoalStatus
            if client.goal_status == GoalStatus.STATUS_SUCCEEDED:
                print("\n===========================================")
                print("✓ GOAL REACHED!")
                print("===========================================")
            else:
                print(f"Navigation finished with status code: {client.goal_status}")
                
            try:
                cont = input("\nNavigate to another point? (y/n): ")
            except (KeyboardInterrupt, EOFError):
                break
            if cont.lower() != 'y':
                break
                
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            client.cancel_goal()
            client.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
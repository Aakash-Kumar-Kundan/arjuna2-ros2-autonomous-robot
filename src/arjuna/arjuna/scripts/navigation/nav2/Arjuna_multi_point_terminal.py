#!/usr/bin/env python3
"""
Arjuna Autonomous Navigation - Multi-Point Terminal Nav2 Client
==============================================================
This node allows the user to input a sequence of waypoints via the terminal console, 
and executes them one-by-one by sending sequential goals to the Nav2 Action Server.

-----------------------------------------------------------------------------------------
ARCHITECTURE & CONTROL FLOW:
1. Waypoint Collection Phase (User Input):
   - Prompt loop collects coordinate pairs (e.g. "1.5, 2.0") until the user types "done".
   - Inputs are validated as floating-point coordinates and listed back to the user for confirmation.
2. Waypoint Execution Phase (Action Client Sequence):
   - Iterates through the list of collected coordinates.
   - For each coordinate, a NavigateToPose goal is constructed targeting the 'map' frame.
   - Computes target heading using math.atan2 relative to the robot's current EKF odometry pose.
   - Transmits the goal asynchronously and blocks execution until the goal reaches STATUS_SUCCEEDED.
   - Inserts a 1-second pause between successive waypoints for system settling.
   - If any waypoint fails (GoalStatus is not Succeeded) or the user presses Ctrl-C, 
     the entire route is aborted.
3. Threaded Executor:
   - Runs a background SingleThreadedExecutor spin loop to handle subscription callbacks 
     (EKF odometry) and Action status updates concurrently with the blocking terminal CLI.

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

class ArjunaMultiPointNav2Client(Node):
    def __init__(self):
        super().__init__('multi_point_terminal')
        
        # Position and state variables
        self.current_position = Point()
        self.current_yaw = 0.0
        self.odom_received = False
        
        # Subscribe to EKF odometry (wheel odom + IMU fused) to calculate heading to waypoints
        self.odom_sub = self.create_subscription(
            Odometry, 
            '/robot_pose_ekf/odom_combined',
            self.odom_callback, 
            10)
            
        # Action Client for Nav2 NavigateToPose
        self.action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        self.goal_handle = None
        self.goal_done = False
        self.goal_status = None
        
        self.get_logger().info("Nav2 Multi-Point Client Node Started")

    def odom_callback(self, msg):
        """
        Receives fused odometry data and extracts the 2D position and heading (yaw).
        Converts the orientation quaternion to yaw.
        """
        self.current_position.x = msg.pose.pose.position.x
        self.current_position.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        
        # Convert quaternion to yaw
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def send_goal(self, x, y):
        """
        Assembles and transmits a NavigateToPose Goal to the Nav2 action server.
        """
        self.goal_done = False
        self.goal_status = None
        
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 Action Server not available!")
            return False
            
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = x
        goal_msg.pose.pose.position.y = y
        
        # Calculate yaw pointing towards the goal coordinate from current position
        dx = x - self.current_position.x
        dy = y - self.current_position.y
        yaw = math.atan2(dy, dx)
        
        # Convert Euler yaw to quaternion
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        
        # Send goal asynchronously
        self.send_goal_future = self.action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        self.send_goal_future.add_done_callback(self.goal_response_callback)
        return True

    def goal_response_callback(self, future):
        """Processes the action server's response to the waypoint goal request."""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected by Nav2 server!")
            self.goal_done = True
            return
            
        self.goal_handle = goal_handle
        self.get_result_future = goal_handle.get_result_async()
        self.get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        """Optional progress callback for Nav2 telemetry."""
        pass

    def get_result_callback(self, future):
        """Fires when navigation to the active waypoint completes."""
        result = future.result()
        self.goal_status = result.status
        self.goal_done = True
        self.goal_handle = None

    def cancel_goal(self):
        """Cancels the active waypoint action request."""
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def get_waypoints(self):
        """
        Interactive loop that gathers multiple coordinates from the terminal.
        Returns a list of tuples containing (x, y) coordinates.
        """
        waypoints = []
        print("\n===========================================")
        print("MULTI-POINT WAYPOINT COLLECTION")
        print("===========================================")
        print("Enter coordinates for each waypoint.")
        print("Type 'done' when finished.")
        print("")
        
        waypoint_num = 1
        while True:
            try:
                print(f"Waypoint #{waypoint_num}:")
                user_input = input("  Enter X,Y coordinates (or 'done'): ")
            except (KeyboardInterrupt, EOFError):
                return []
                
            if user_input.lower() == 'done':
                if len(waypoints) == 0:
                    print("  No waypoints added. Add at least one.")
                    continue
                else:
                    break
            
            try:
                coords = user_input.split(',')
                if len(coords) != 2:
                    print("  Invalid format. Use: X,Y (example: 1.5,2.3)")
                    continue
                    
                x = float(coords[0].strip())
                y = float(coords[1].strip())
                
                waypoints.append((x, y))
                print(f"  ✓ Waypoint #{waypoint_num} added: ({x:.2f}, {y:.2f})")
                waypoint_num += 1
                
            except ValueError:
                print("  Invalid input. Enter numbers or 'done'.")
                continue
        
        print("\n===========================================")
        print("WAYPOINT COLLECTION COMPLETE")
        print("===========================================")
        print(f"Total waypoints: {len(waypoints)}")
        for i, (x, y) in enumerate(waypoints):
            print(f"  #{i+1}: ({x:.2f}, {y:.2f})")
        print("")
        
        return waypoints

    def execute_waypoints(self, waypoints):
        """
        Sequentially executes navigation to the collected list of waypoints.
        Aborts if any waypoint fails or is canceled.
        """
        print("===========================================")
        print("STARTING MULTI-POINT NAVIGATION")
        print("===========================================")
        print(f"Total waypoints: {len(waypoints)}")
        print("")
        
        from action_msgs.msg import GoalStatus
        
        for i, (x, y) in enumerate(waypoints):
            print(f"\n>>> Waypoint {i+1}/{len(waypoints)}: ({x:.2f}, {y:.2f})")
            
            if not self.send_goal(x, y):
                print(f"Failed to send goal for Waypoint #{i+1}. Aborting route.")
                return False
                
            # Block this thread until active waypoint goal completes
            try:
                while rclpy.ok() and not self.goal_done:
                    time.sleep(0.1)
            except KeyboardInterrupt:
                self.cancel_goal()
                while not self.goal_done:
                    time.sleep(0.1)
                print("\nRoute navigation canceled by user.")
                return False
                
            if self.goal_status == GoalStatus.STATUS_SUCCEEDED:
                print(f"✓ Waypoint #{i+1} reached successfully")
                if i < len(waypoints) - 1:
                    time.sleep(1.0)  # Rest briefly before proceeding
            else:
                print(f"Failed to reach Waypoint #{i+1} (status: {self.goal_status}). Aborting route.")
                return False
                
        print("\n===========================================")
        print("ALL WAYPOINTS COMPLETED SUCCESSFULLY")
        print("===========================================")
        return True

def main(args=None):
    # Initialize without default SIGINT handler to avoid CLI conflicts
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    navigator = ArjunaMultiPointNav2Client()
    
    # Start spinning inside a background executor thread
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(navigator)
    
    def spin_executor():
        try:
            executor.spin()
        except Exception:
            pass
            
    executor_thread = threading.Thread(target=spin_executor, daemon=True)
    executor_thread.start()
    
    # Wait for EKF odometry connection
    navigator.get_logger().info("Waiting for odometry...")
    while rclpy.ok() and not navigator.odom_received:
        time.sleep(0.1)
    navigator.get_logger().info("✓ Odometry received.")
    
    try:
        while rclpy.ok():
            waypoints = navigator.get_waypoints()
            if not waypoints:
                break
                
            success = navigator.execute_waypoints(waypoints)
            if not success:
                navigator.get_logger().error("Multi-point navigation aborted.")
            
            try:
                cont = input("\nPlan another multi-point route? (y/n): ")
            except (KeyboardInterrupt, EOFError):
                break
            if cont.lower() != 'y':
                break
                
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            navigator.cancel_goal()
            navigator.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()

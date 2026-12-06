#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, Point
from nav_msgs.msg import Odometry
import math
from time import sleep
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
import sys
import os

# Add Newrro_NavLib to path
_CURR_DIR = os.path.realpath(os.path.dirname(__file__))
_PARENT_DIR = os.path.dirname(_CURR_DIR)
for _d in [_CURR_DIR, _PARENT_DIR]:
    _nav_lib = os.path.join(_d, 'Newrro_NavLib')
    if os.path.exists(_nav_lib) and _nav_lib not in sys.path:
        sys.path.append(_nav_lib)
from Newrro_Navigation import (
    stop, set_cmd_publisher
)
from Newrro_obs_script import (
    is_path_clear, avoid_obstacle, is_obstacle_detected, reset_avoidance_state, is_currently_avoiding
)

# Navigation parameters
LINEAR_VELOCITY  = 0.35   # m/s
ANGULAR_VELOCITY = 0.5    # rad/s
RECOVERY_TIMEOUT = 5.0
GOAL_TOLERANCE   = 0.08   # 8 cm tolerance
YAW_TOLERANCE    = 0.087  # ~5 degrees


class GoToPointTerminal(Node):
    def __init__(self):
        super().__init__('go_to_point_terminal')

        self.position_ = Point()
        self.yaw_      = 0.0
        self.state_    = 0   # 0=rotating, 1=moving

        # Home position variables (Field Origin)
        self.home_position_ = None
        self.home_yaw_      = None

        self.regions = {}

        self.last_position_ = Point()
        self.stuck_time_    = 0.0

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        set_cmd_publisher(self.cmd_pub)

        self.laser_sub = self.create_subscription(
            LaserScan, '/scan', self.laser_callback, 10)

        self.odom_sub_combined = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_combined_callback, 10)

        self.odom_sub_raw = self.create_subscription(
            Odometry, '/odom', self.odom_raw_callback, 10)

        self.tf_buffer   = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.get_logger().info("Go To Point (Terminal) Node Started")
        self.get_logger().info("Mode: ABSOLUTE FIELD COORDINATES (Home = 0,0)")

    # ------------------------------------------------------------------
    # LIDAR
    # ------------------------------------------------------------------
    def laser_callback(self, msg):
        num_ranges = len(msg.ranges)
        if num_ranges == 0:
            return

        def get_region_min(start_deg, end_deg):
            start_idx = int((start_deg / 360.0) * num_ranges)
            end_idx   = int((end_deg   / 360.0) * num_ranges)
            if start_idx < end_idx:
                subset = msg.ranges[start_idx:end_idx]
            else:
                subset = msg.ranges[start_idx:] + msg.ranges[:end_idx]
            min_range = max(msg.range_min, 0.15)
            valid = [r for r in subset if min_range < r < msg.range_max]
            return min(valid) if valid else 10.0

        self.regions = {
            'front_L': get_region_min(0,   30),
            'fleft':   get_region_min(30,  75),
            'left':    get_region_min(75,  135),
            'right':   get_region_min(225, 285),
            'fright':  get_region_min(285, 330),
            'front_R': get_region_min(330, 360),
        }

    # ------------------------------------------------------------------
    # Odometry callbacks
    # ------------------------------------------------------------------
    def odom_combined_callback(self, msg):
        self.update_pose(msg.pose.pose)

    def odom_raw_callback(self, msg):
        self.update_pose(msg.pose.pose)

    def update_pose(self, pose):
        self.position_ = pose.position
        o = pose.orientation
        siny_cosp = 2 * (o.w * o.z + o.x * o.y)
        cosy_cosp = 1 - 2 * (o.y * o.y + o.z * o.z)
        self.yaw_ = math.atan2(siny_cosp, cosy_cosp)

    # ------------------------------------------------------------------
    # TF pose lookup
    # ------------------------------------------------------------------
    def get_current_pose(self):
        try:
            trans = self.tf_buffer.lookup_transform(
                'odom', 'base_footprint', rclpy.time.Time())
            position   = Point()
            position.x = trans.transform.translation.x
            position.y = trans.transform.translation.y
            position.z = trans.transform.translation.z
            q = trans.transform.rotation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            return position, math.atan2(siny_cosp, cosy_cosp)
        except Exception:
            return None

    # ------------------------------------------------------------------
    # Set Home (Origin of the tomato field)
    # ------------------------------------------------------------------
    def set_home_if_needed(self):
        """Captures the robot's startup position as the (0,0) field origin."""
        if self.home_position_ is None:
            # Try to get the most accurate TF pose
            tf_pose = self.get_current_pose()
            if tf_pose is not None:
                self.home_position_, self.home_yaw_ = tf_pose
            else:
                # Fallback to pure odometry if TF fails
                self.home_position_ = Point(x=self.position_.x, y=self.position_.y, z=0.0)
                self.home_yaw_ = self.yaw_
            
            self.get_logger().info("=" * 50)
            self.get_logger().info(f"HOME (0,0) SET AT ODOM POSE: ({self.home_position_.x:.2f}, {self.home_position_.y:.2f})")
            self.get_logger().info(f"HOME HEADING: {math.degrees(self.home_yaw_):.1f}°")
            self.get_logger().info("=" * 50)

    # ------------------------------------------------------------------
    # Convert Field Coordinate to Absolute Odom Goal
    # ------------------------------------------------------------------
    def field_to_odom_goal(self, field_x, field_y):
        """
        Transforms a fixed coordinate in the tomato field into the absolute Odom frame.
        The tomato field's (0,0) is where the robot was when it received its first command.
        The tomato field's X axis is exactly the direction the robot was facing at startup.
        """
        hx = self.home_position_.x
        hy = self.home_position_.y
        hyaw = self.home_yaw_

        goal = Point()
        goal.x = hx + field_x * math.cos(hyaw) - field_y * math.sin(hyaw)
        goal.y = hy + field_x * math.sin(hyaw) + field_y * math.cos(hyaw)
        return goal

    # ------------------------------------------------------------------
    # Stuck detection
    # ------------------------------------------------------------------
    def check_if_stuck(self):
        dist_moved = math.sqrt(
            (self.position_.x - self.last_position_.x) ** 2 +
            (self.position_.y - self.last_position_.y) ** 2
        )
        if dist_moved < 0.01 and self.state_ == 1:
            self.stuck_time_ += 0.1
            if self.stuck_time_ > RECOVERY_TIMEOUT:
                self.get_logger().warn("Robot stuck! Activating recovery")
                self.state_      = 0
                self.stuck_time_ = 0.0
        else:
            self.stuck_time_ = 0.0
        self.last_position_.x = self.position_.x
        self.last_position_.y = self.position_.y

    def normalize_angle(self, angle):
        while angle >  math.pi: angle -= 2.0 * math.pi
        while angle < -math.pi: angle += 2.0 * math.pi
        return angle

    # ------------------------------------------------------------------
    # Navigation loop
    # ------------------------------------------------------------------
    def navigate_to_goal(self, field_x, field_y):
        # Wait a moment to ensure pose is stable, then update
        sleep(0.3)
        tf_pose = self.get_current_pose()
        if tf_pose is not None:
            self.position_, self.yaw_ = tf_pose

        # 1. Establish the (0,0) field origin on the very first run
        self.set_home_if_needed()

        # 2. Transform the user's field coordinate to an absolute odom point
        desired_pose = self.field_to_odom_goal(field_x, field_y)

        reset_avoidance_state()
        self.state_           = 0
        self.last_position_.x = self.position_.x
        self.last_position_.y = self.position_.y
        self.stuck_time_      = 0.0

        self.get_logger().info("=" * 50)
        self.get_logger().info(f"Target Field Coord: ({field_x:.2f}, {field_y:.2f})")
        self.get_logger().info(f"Target Odom Coord:  ({desired_pose.x:.3f}, {desired_pose.y:.3f})")
        self.get_logger().info("*** NAVIGATION STARTED ***")
        self.get_logger().info("=" * 50)

        rate = self.create_rate(10)  # 10 Hz

        while rclpy.ok():

            # POSE UPDATE
            tf_pose = self.get_current_pose()
            if tf_pose is not None:
                self.position_, self.yaw_ = tf_pose

            self.check_if_stuck()

            # RECALCULATE every cycle
            dx               = desired_pose.x - self.position_.x
            dy               = desired_pose.y - self.position_.y
            distance_to_goal = math.sqrt(dx * dx + dy * dy)
            heading_to_goal  = math.atan2(dy, dx)
            angle_error      = self.normalize_angle(heading_to_goal - self.yaw_)

            # GOAL REACHED
            if distance_to_goal <= GOAL_TOLERANCE:
                stop()
                self.get_logger().info("=" * 50)
                self.get_logger().info(f"*** REACHED FIELD COORD ({field_x}, {field_y}) ***")
                self.get_logger().info("=" * 50)
                return True

            # OBSTACLE AVOIDANCE (highest priority)
            if self.regions and (is_obstacle_detected(self.regions) or is_currently_avoiding()):
                obstacle_cmd = avoid_obstacle(self.regions)
                if obstacle_cmd:
                    self.cmd_pub.publish(obstacle_cmd)
                    rate.sleep()
                    continue

            # NORMAL NAVIGATION
            cmd = Twist()

            if abs(angle_error) > YAW_TOLERANCE:
                # Rotate to face goal
                kp = 1.5
                cmd.angular.z = max(-ANGULAR_VELOCITY,
                                    min(ANGULAR_VELOCITY, kp * angle_error))
                cmd.linear.x  = 0.0
                self.state_   = 0
            else:
                # Aligned - drive forward
                kp_a = 0.8
                cmd.angular.z = max(-ANGULAR_VELOCITY * 0.3,
                                    min(ANGULAR_VELOCITY * 0.3, kp_a * angle_error))
                
                # DECELERATION: Smoothly slow down within 0.3m to prevent overshoot
                if distance_to_goal < 0.3:
                    cmd.linear.x = max(0.1, LINEAR_VELOCITY * (distance_to_goal / 0.3))
                else:
                    cmd.linear.x = LINEAR_VELOCITY
                    
                self.state_   = 1

            self.cmd_pub.publish(cmd)

            # Progress log every 3 s
            if int(self.get_clock().now().seconds_nanoseconds()[0]) % 3 == 0:
                self.get_logger().info(
                    f"Dist to target: {distance_to_goal:.2f} m | "
                    f"Angle err: {math.degrees(angle_error):.1f}°"
                )

            rate.sleep()

        return False


# ----------------------------------------------------------------------
def main(args=None):
    rclpy.init(args=args)
    node = GoToPointTerminal()

    import threading
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    sleep(1.5)   # Wait for initial sensor and TF data to establish Home

    print("\n" + "=" * 60)
    print("  ARJUNA - TOMATO FIELD NAVIGATION (Absolute Origin)")
    print("=" * 60)
    print("  The robot's current starting position is now the (0,0) Origin.")
    print("  All inputs are exact coordinates relative to this Origin.")
    print("")
    print("  Examples:")
    print("    1  0   -> Moves to X=1m, Y=0m in the field")
    print("    2  0   -> Moves to X=2m, Y=0m (1m further ahead)")
    print("    2  1   -> Moves to X=2m, Y=1m (shifts 1m left)")
    print("    0  0   -> Returns back to the exact starting home spot")
    print("=" * 60 + "\n")

    try:
        while rclpy.ok():
            try:
                x = float(input("Enter Field X Coordinate: "))
                y = float(input("Enter Field Y Coordinate: "))
            except ValueError:
                print("Invalid input. Please enter numeric values.")
                continue

            node.navigate_to_goal(x, y)

            cont = input("\nNavigate to another point? (y/n): ")
            if cont.lower() != 'y':
                break

    except KeyboardInterrupt:
        pass
    finally:
        stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


#!/usr/bin/env python3
"""
Company Name : NEWRRO TECH
ROS Version  : ROS 2
Obstacle avoidance functions with persistent two-stage avoidance to prevent oscillations.
"""

from geometry_msgs.msg import Twist
import time

# ---------------------------------------------------------------------------
# Tunable parameters
# ---------------------------------------------------------------------------
OBSTACLE_DIST_THRESHOLD = 0.5     # m - below this = "obstacle detected"
SAFE_DISTANCE           = 0.65    # m - must exceed this to count as "clear"
SIDE_CRITICAL_DISTANCE  = 0.25    # m - side distance that forces a hard reaction

LINEAR_SPEED_MAX   = 0.25         # m/s - normal cruising speed, clear path
LINEAR_SPEED_TURN  = 0.08         # m/s - crawl speed while actively turning away
ANGULAR_SPEED_MAX  = 1.0          # rad/s - sharpest turn rate (obstacle very close)
ANGULAR_SPEED_MIN  = 0.3          # rad/s - gentlest turn rate (obstacle at threshold)

CONFIRM_CLEAR_SCANS = 3           # consecutive clear scans needed to resume normal driving
BACKUP_SPEED = -0.1               # m/s - reverse speed when surrounded

# Track avoidance state
avoidance_state = {
    'avoiding': False,
    'avoidance_type': None,     # 'back_up', 'turn_right', 'turn_left', 'adjust_right', 'adjust_left'
    'clear_scan_count': 0
}

def is_currently_avoiding():
    """Check if the robot is currently executing an avoidance maneuver"""
    return avoidance_state['avoiding']

def reset_avoidance_state():
    """Reset avoidance state - call when starting new navigation task"""
    global avoidance_state
    avoidance_state['avoiding'] = False
    avoidance_state['avoidance_type'] = None
    avoidance_state['clear_scan_count'] = 0

def proportional_turn_rate(distance):
    """Map an obstacle distance to turn rate"""
    d = max(0.0, min(distance, OBSTACLE_DIST_THRESHOLD))
    closeness = 1.0 - (d / OBSTACLE_DIST_THRESHOLD)  # 1.0 = right on top of it, 0.0 = at threshold
    return ANGULAR_SPEED_MIN + (ANGULAR_SPEED_MAX - ANGULAR_SPEED_MIN) * closeness

def is_path_clear(regions):
    """Check if front path is clear of obstacles and side is not critical"""
    if not regions:
        return True
    side_critical = regions['left'] < SIDE_CRITICAL_DISTANCE or regions['right'] < SIDE_CRITICAL_DISTANCE
    front_clear = (regions['front_L'] > SAFE_DISTANCE and regions['front_R'] > SAFE_DISTANCE and
                   regions['fleft'] > SAFE_DISTANCE and regions['fright'] > SAFE_DISTANCE)
    return front_clear and not side_critical

def is_obstacle_detected(regions):
    """Check if any obstacle is within threshold"""
    if not regions:
        return False
    front_obstacle = regions['front_L'] < OBSTACLE_DIST_THRESHOLD or regions['front_R'] < OBSTACLE_DIST_THRESHOLD
    left_obstacle  = regions['fleft'] < OBSTACLE_DIST_THRESHOLD or regions['left'] < OBSTACLE_DIST_THRESHOLD
    right_obstacle = regions['fright'] < OBSTACLE_DIST_THRESHOLD or regions['right'] < OBSTACLE_DIST_THRESHOLD
    return front_obstacle or left_obstacle or right_obstacle

def avoid_obstacle(regions):
    """
    Generate avoidance command with persistent behavior.
    """
    global avoidance_state
    
    if not regions:
        return None
        
    msg = Twist()
    
    front_obstacle = regions['front_L'] < OBSTACLE_DIST_THRESHOLD or regions['front_R'] < OBSTACLE_DIST_THRESHOLD
    left_obstacle  = regions['fleft'] < OBSTACLE_DIST_THRESHOLD or regions['left'] < OBSTACLE_DIST_THRESHOLD
    right_obstacle = regions['fright'] < OBSTACLE_DIST_THRESHOLD or regions['right'] < OBSTACLE_DIST_THRESHOLD
    side_critical  = regions['left'] < SIDE_CRITICAL_DISTANCE or regions['right'] < SIDE_CRITICAL_DISTANCE

    # RULE 1: front is clear and nothing is critically close on the sides
    if is_path_clear(regions):
        avoidance_state['clear_scan_count'] += 1
        if avoidance_state['avoiding'] and avoidance_state['clear_scan_count'] < CONFIRM_CLEAR_SCANS:
            # still confirming - keep a light straightening motion
            msg.linear.x = LINEAR_SPEED_MAX * 0.6
            msg.angular.z = 0.0
            return msg
        else:
            avoidance_state['avoiding'] = False
            avoidance_state['avoidance_type'] = None
            return None # Resume normal navigation

    # Not simply driving straight
    avoidance_state['clear_scan_count'] = 0
    avoidance_state['avoiding'] = True

    # RULE 2: surrounded on all sides -> back up
    if front_obstacle and left_obstacle and right_obstacle:
        avoidance_state['avoidance_type'] = 'back_up'
        msg.linear.x = BACKUP_SPEED
        msg.angular.z = 0.0

    # RULE 3: front obstacle -> stop forward motion, turn toward the side with more room
    elif front_obstacle:
        nearest_front = min(regions['front_L'], regions['front_R'])
        turn_rate = proportional_turn_rate(nearest_front)
        if regions['left'] > regions['right']:
            avoidance_state['avoidance_type'] = 'turn_left'
            msg.angular.z = turn_rate
        else:
            avoidance_state['avoidance_type'] = 'turn_right'
            msg.angular.z = -turn_rate
        msg.linear.x = 0.0

    # RULE 4: side-only obstacle -> drift away
    elif left_obstacle or right_obstacle:
        nearest_side = regions['left'] if left_obstacle else regions['right']
        turn_rate = proportional_turn_rate(nearest_side) * 0.5
        if left_obstacle:
            avoidance_state['avoidance_type'] = 'adjust_right'
            msg.angular.z = -turn_rate
        else:
            avoidance_state['avoiding'] = True
            avoidance_state['avoidance_type'] = 'adjust_left'
            msg.angular.z = turn_rate
        msg.linear.x = LINEAR_SPEED_TURN if not side_critical else 0.05

    else:
        msg.linear.x = LINEAR_SPEED_TURN
        msg.angular.z = 0.0

    return msg


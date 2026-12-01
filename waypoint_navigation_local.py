#!/usr/bin/env python3
import math
import rospy
import numpy as np
import jetauto_sdk.common as common
from move_base_msgs.msg import MoveBaseActionResult
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Twist

# Define your array of waypoints here: (x, y, orientation_in_degrees)
waypoints = [
    # (-0.825, 0.2, 0.0),
    (0.8, -0.35, -0.000618), (4.75, 1.28, 0.0012), (3.81, -0.241, 0.00223), (-0.704, -0.32, 0.00368)
]

current_wp_index = 0
markerArray = MarkerArray()

from geometry_msgs.msg import PoseWithCovarianceStamped

def set_initial_pose(x, y, yaw_deg):
    """
    Publishes an initial pose to AMCL.

    :param x: X position (meters)
    :param y: Y position (meters)
    :param yaw_deg: Orientation in degrees
    """
    pub = rospy.Publisher('/jetauto_1/initialpose', PoseWithCovarianceStamped, queue_size=1)
    rospy.sleep(0.5)  # allow publisher to connect

    init_pose = PoseWithCovarianceStamped()
    init_pose.header.frame_id = map_frame
    init_pose.header.stamp = rospy.Time.now()

    # Position
    init_pose.pose.pose.position.x = x
    init_pose.pose.pose.position.y = y

    # Orientation
    q = common.rpy2qua(0.0, 0.0, math.radians(yaw_deg))
    init_pose.pose.pose.orientation = q

    # Covariance (important for AMCL)
    init_pose.pose.covariance = [
        0.25, 0, 0, 0, 0, 0,
        0, 0.25, 0, 0, 0, 0,
        0, 0, 0.0, 0, 0, 0,
        0, 0, 0, 0.0, 0, 0,
        0, 0, 0, 0, 0.0, 0,
        0, 0, 0, 0, 0, 0.06853891945200942
    ]

    rospy.loginfo(f"Setting initial pose -> x: {x}, y: {y}, yaw: {yaw_deg}")
    pub.publish(init_pose)

    rospy.sleep(1.0)  # give AMCL time to process

def perform_localization_motion(num_rotations=5, linear_speed=0.2, angular_speed=0.5):
    """
    Rotate in place several times so AMCL can match laser scans to the map
    and converge on the robot's pose before navigation starts.
    """
    cmd_pub = rospy.Publisher('/jetauto_1/cmd_vel', Twist, queue_size=10)
    rospy.sleep(0.5)

    move_cmd = Twist()

    for i in range(num_rotations):
        rospy.loginfo(f"LOCALIZATION: Step {i+1}/{num_rotations} - Rotating")

        # ---- Rotate ~360 degrees ----
        move_cmd.linear.x = 0.0
        move_cmd.angular.z = angular_speed

        rotation_time = (2 * math.pi) / angular_speed
        start_time = rospy.Time.now().to_sec()

        while rospy.Time.now().to_sec() - start_time < rotation_time:
            cmd_pub.publish(move_cmd)
            rospy.sleep(0.1)

        # Stop rotation
        move_cmd.angular.z = 0.0
        cmd_pub.publish(move_cmd)
        rospy.sleep(1.0)

    rospy.loginfo("LOCALIZATION: Motion routine completed.")

def set_current_waypoint():
    global current_wp_index, markerArray

    if current_wp_index >= len(waypoints):
        rospy.loginfo("=====================================================")
        rospy.loginfo("STATUS UPDATE: All waypoints reached!")
        rospy.loginfo("=====================================================")
        return

    target_x, target_y, target_yaw = waypoints[current_wp_index]
    rospy.loginfo(f"STATUS UPDATE: Setting goal for Waypoint {current_wp_index + 1}/{len(waypoints)} -> x: {target_x}, y: {target_y}, yaw: {target_yaw}")

    # Clear previous markers
    marker_Array = MarkerArray()
    marker = Marker()
    marker.header.frame_id = map_frame
    marker.action = Marker.DELETEALL
    marker_Array.markers.append(marker)
    mark_pub.publish(marker_Array)

    # Create Pose
    pose = PoseStamped()
    pose.header.frame_id = map_frame
    pose.header.stamp = rospy.Time.now()

    q = common.rpy2qua(0.0, 0.0, math.radians(target_yaw))
    pose.pose.position.x = target_x
    pose.pose.position.y = target_y
    pose.pose.orientation = q

    # Set up the visual marker (flag) in RViz
    marker = Marker()
    marker.header.frame_id = map_frame
    marker.type = marker.MESH_RESOURCE
    marker.mesh_resource = "package://rviz_plugin/media/flag.dae"
    marker.action = marker.ADD
    marker.scale.x = 0.08
    marker.scale.y = 0.08
    marker.scale.z = 0.2

    # Randomize marker color
    color = list(np.random.choice(range(256), size=3))
    marker.color.a = 1
    marker.color.r = color[0] / 255.0
    marker.color.g = color[1] / 255.0
    marker.color.b = color[2] / 255.0

    marker.pose.position.x = pose.pose.position.x
    marker.pose.position.y = pose.pose.position.y
    marker.pose.orientation = pose.pose.orientation

    markerArray.markers.clear()
    markerArray.markers.append(marker)

    # Publish marker and navigation goal
    mark_pub.publish(markerArray)
    goal_pub.publish(pose)
    rospy.loginfo(f"STATUS UPDATE: Robot is now moving to Waypoint {current_wp_index + 1}...")

def status_callback(msg):
    global current_wp_index

    status = msg.status.status

    # Status 3 means the goal was reached successfully
    if status == 3:
        rospy.loginfo(f'STATUS UPDATE: Waypoint {current_wp_index + 1} reached successfully.')
        current_wp_index += 1

        if current_wp_index < len(waypoints):
            rospy.loginfo("STATUS UPDATE: Preparing for the next waypoint in 2 seconds...")
            rospy.sleep(2.0)
            set_current_waypoint()
        else:
            set_current_waypoint() # This will trigger the "Navigation complete" block

    # Handle failure states
    elif status == 4:
        rospy.logwarn(f'STATUS UPDATE: Waypoint {current_wp_index + 1} was aborted by move_base. Stopping sequence.')
    elif status == 5:
        rospy.logwarn(f'STATUS UPDATE: Waypoint {current_wp_index + 1} was rejected by move_base. Stopping sequence.')
    elif status == 9:
        rospy.logwarn(f'STATUS UPDATE: Waypoint {current_wp_index + 1} was lost. Stopping sequence.')

if __name__ == '__main__':
    rospy.init_node('key_start_waypoint_nav', anonymous=True)

    map_frame = rospy.get_param('~map_frame', 'jetauto_1/map')
    move_base_result = rospy.get_param('~move_base_result', '/jetauto_1/move_base/result')

    goal_pub = rospy.Publisher('/jetauto_1/move_base_simple/goal', PoseStamped, queue_size=1)
    mark_pub = rospy.Publisher('jetauto_1/path_point', MarkerArray, queue_size=100)

    rospy.Subscriber(move_base_result, MoveBaseActionResult, status_callback)

    # Give a brief moment for publishers to register with the ROS Master
    rospy.sleep(0.5)

    rospy.loginfo("STATUS UPDATE: Node initialized and ready.")

    set_initial_pose(x=7.38, y=0.558, yaw_deg=0.00252)

    # Wait for the user to press Enter in the terminal
    input(">>> Press [ENTER] to begin the localization sequence... <<<")

    perform_localization_motion(num_rotations=5)
    print(">>>>> Completed Rotations")
    rospy.loginfo("STATUS UPDATE: Starting waypoint sequence!")

    input(">>> Press [ENTER] to begin the navigation sequence... <<<")

    set_current_waypoint()

    try:
        rospy.spin()
    except Exception as e:
        rospy.logerr(str(e))

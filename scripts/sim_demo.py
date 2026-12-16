#!/usr/bin/env python3
"""Simulation-only startup. Wait for live sensors and model warmup before climbing."""
import time

import rospy
from gazebo_msgs.srv import GetPhysicsProperties, GetWorldProperties, SetPhysicsProperties
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image, Range
from std_msgs.msg import Bool
from std_srvs.srv import Trigger


def wait_true(topic):
    while not rospy.is_shutdown():
        if rospy.wait_for_message(topic, Bool, timeout=120).data:
            return
        rospy.sleep(.1)
    raise rospy.ROSInterruptException()


def wait_for_gazebo():
    # Use only model presence, never its pose. Verify this is our simulation
    # before calling the same takeoff service exposed by the hardware driver.
    rospy.wait_for_service("/gazebo/get_world_properties", timeout=120)
    world = rospy.ServiceProxy("/gazebo/get_world_properties", GetWorldProperties)
    deadline = time.monotonic() + 30.
    while "oafd_drone" not in world().model_names:
        if time.monotonic() > deadline or rospy.is_shutdown():
            raise RuntimeError("Expected oafd_drone in the Gazebo test world")
        time.sleep(.2)
    rate = rospy.get_param("~sim_rate", 1.0)
    if not 0.1 <= rate <= 1.:
        raise ValueError("sim_rate must be in [0.1, 1]")
    if rate != 1.:
        rospy.wait_for_service("/gazebo/get_physics_properties", timeout=30)
        rospy.wait_for_service("/gazebo/set_physics_properties", timeout=30)
        current = rospy.ServiceProxy("/gazebo/get_physics_properties", GetPhysicsProperties)()
        if not current.success or current.time_step <= 0:
            raise RuntimeError(current.status_message)
        update = rospy.ServiceProxy("/gazebo/set_physics_properties", SetPhysicsProperties)
        result = update(current.time_step, rate / current.time_step, current.gravity, current.ode_config)
        if not result.success:
            raise RuntimeError(result.status_message)
        rospy.loginfo("Requested Gazebo real-time factor %.2f", rate)


def run():
    if not rospy.get_param("/use_sim_time", False):
        raise RuntimeError("Simulation demo requires Gazebo time")
    wait_true("/mono/ready")
    wait_true("/midas/ready")
    rospy.wait_for_message("/oafd/range", Range, timeout=45)
    rospy.wait_for_message("/camera/depth", Image, timeout=45)
    rospy.wait_for_service("/oafd/takeoff", timeout=30)
    # gazebo_ros initializes dynamic reconfigure during server startup and
    # can overwrite physics settings applied before the first image.
    wait_for_gazebo()
    rospy.sleep(.5)
    result = rospy.ServiceProxy("/oafd/takeoff", Trigger)()
    if not result.success:
        raise RuntimeError(result.message)
    rospy.loginfo("Gazebo takeoff. Waiting for metric alignment and EGO.")
    if not rospy.get_param("~auto_goal", True):
        return
    pub = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    wait_true("/oafd/ready")
    rospy.sleep(.5)
    wait_true("/oafd/ready")
    goal = PoseStamped()
    goal.header.stamp = rospy.Time.now()
    goal.header.frame_id = "world"
    goal.pose.position.x = rospy.get_param("~goal_x", 3.0)
    goal.pose.position.y = rospy.get_param("~goal_y", 0.0)
    goal.pose.position.z = 1.
    goal.pose.orientation.w = 1.
    pub.publish(goal)
    rospy.sleep(1.)


if __name__ == "__main__":
    rospy.init_node("sim_demo")
    try:
        run()
    except rospy.ROSInterruptException:
        pass

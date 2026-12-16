#!/usr/bin/env python3
"""Follow EGO's spatial control points with the original 20 Hz body-frame PD."""
import threading

import numpy as np
import rospy
from ego_planner.msg import Bspline
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float64
from std_srvs.srv import Trigger, TriggerResponse

from oafd.control import PathPD, fresh
from oafd.geometry import rotation


def vec(v):
    return np.array([v.x, v.y, v.z])


class Controller:
    def __init__(self):
        self.lock = threading.RLock()
        self.pd = PathPD()
        self.odom = self.cloud_stamp = None
        self.request = self.traj_id = self.points = None
        self.airborne = self.tracking = self.scaled = False
        self.max_age = rospy.get_param("~max_age", .5)
        self.limit = rospy.get_param("~goal_limit", 6.)
        self.velocity = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        self.goals = rospy.Publisher("/waypoint_generator/waypoints", Path, queue_size=1)
        self.ready = rospy.Publisher("/oafd/ready", Bool, queue_size=1, latch=True)
        self.active = rospy.Publisher("/oafd/active", Bool, queue_size=1, latch=True)
        self.latency = rospy.Publisher("~sensor_age_ms", Float64, queue_size=1)
        self.result = rospy.Publisher("/PDctrl_result", Vector3, queue_size=1)
        self.derivative = rospy.Publisher("/de_result", Vector3, queue_size=1)
        rospy.Subscriber("/visual_slam/odom", Odometry, self.odometry, queue_size=1)
        rospy.Subscriber("/oafd/obstacles", PointCloud2, self.cloud, queue_size=1, buff_size=2**21)
        rospy.Subscriber("/oafd/airborne", Bool, self.flag, "airborne", queue_size=1)
        rospy.Subscriber("/oafd/tracking", Bool, self.flag, "tracking", queue_size=1)
        rospy.Subscriber("/oafd/scale", Float64, self.flag, "scaled", queue_size=1)
        self.paths = rospy.Subscriber("/planning/bspline", Bspline, self.spline, queue_size=1)
        rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.goal, queue_size=1)
        rospy.Service("/oafd/stop", Trigger, self.stop)

    def flag(self, msg, name):
        with self.lock:
            setattr(self, name, np.isfinite(msg.data) and msg.data > 0)
            if not getattr(self, name):
                self.cancel()
                self.odom = self.cloud_stamp = None

    def odometry(self, msg):
        with self.lock:
            self.odom = msg if msg.header.frame_id == "world" else None

    def cloud(self, msg):
        with self.lock:
            if msg.width and msg.header.frame_id == "world":
                self.cloud_stamp = msg.header.stamp.to_sec()
            else:
                self.cloud_stamp = None

    def healthy(self, now):
        return (self.airborne and self.tracking and self.scaled and self.odom is not None
                and fresh(now, self.odom.header.stamp.to_sec(), self.max_age)
                and fresh(now, self.cloud_stamp, self.max_age)
                and self.goals.get_num_connections() > 0 and self.paths.get_num_connections() > 0)

    def cancel(self):
        if self.request is not None:
            self.velocity.publish(Twist())
            self.active.publish(False)
        self.points = self.traj_id = self.request = None
        self.pd.reset()

    def stop(self, _):
        with self.lock:
            self.cancel()
            self.velocity.publish(Twist())
        return TriggerResponse(True, "Goal cleared. A new goal is required.")

    def goal(self, msg):
        with self.lock:
            now = rospy.get_time()
            p = vec(msg.pose.position)
            if (msg.header.frame_id != "world" or not np.isfinite(p).all()
                    or max(abs(p[0]), abs(p[1])) > self.limit or not self.healthy(now)
                    or not fresh(now, msg.header.stamp.to_sec(), 1.)):
                rospy.logwarn("Goal rejected: expected a recent world XY goal and healthy navigation")
                return
            self.cancel()
            self.request = now
            # The pinned EGO waypointCallback uses a fixed one-metre cruise height.
            msg.pose.position.z = 1.
            self.goals.publish(Path(header=msg.header, poses=[msg]))
            rospy.loginfo("Sent XY goal to EGO (%.2f, %.2f)", *p[:2])

    def spline(self, msg):
        with self.lock:
            # Time only rejects pre-request or delayed messages. It never
            # advances the PD target. EGO's pos_pts and optimal_list use
            # exactly the same control-point matrix in the pinned revision.
            start = msg.start_time.to_sec()
            if self.request is None or start < self.request:
                return
            if self.traj_id is not None and msg.traj_id <= self.traj_id:
                return
            points = np.array([vec(p) for p in msg.pos_pts])
            # EGO EmergencyStop emits a constant spline (six identical points)
            # without the visualization Marker published for ordinary plans.
            if (not -.02 <= rospy.get_time() - start <= self.max_age
                    or msg.order != 3 or len(points) < 4 or not np.isfinite(points).all()
                    or np.max(np.ptp(points, axis=0)) < 1e-6):
                rospy.logwarn("Emergency stop, stale or invalid path. Goal cleared.")
                self.cancel()
                return
            self.points = points
            self.traj_id = msg.traj_id

    def step(self):
        with self.lock:
            now = rospy.get_time()
            healthy = self.healthy(now)
            self.ready.publish(healthy)
            if self.request is not None and (
                    not healthy or (self.points is None and now - self.request > 3.)):
                rospy.logwarn("Goal cleared: planner or sensor input unavailable")
                self.cancel()
            self.active.publish(self.points is not None)
            if self.points is None:
                self.velocity.publish(Twist())
                return
            pose = self.odom.pose.pose
            q = pose.orientation
            try:
                v, yaw = self.pd.command(vec(pose.position), rotation([q.x, q.y, q.z, q.w]), self.points)
            except (ValueError, ArithmeticError) as exc:
                rospy.logwarn("Control input rejected: %s", exc)
                self.cancel()
                return
            self.result.publish(Vector3(*self.pd.output[:3]))
            self.derivative.publish(Vector3(*self.pd.derivative[:3]))
            self.velocity.publish(Twist(linear=Vector3(*v), angular=Vector3(z=yaw)))
            self.latency.publish(1000 * (now - min(self.cloud_stamp, self.odom.header.stamp.to_sec())))


if __name__ == "__main__":
    rospy.init_node("planner_ctrl")
    controller = Controller()
    rospy.on_shutdown(lambda: controller.stop(None))
    rate = rospy.Rate(20)
    try:
        while not rospy.is_shutdown():
            controller.step()
            rate.sleep()
    except rospy.ROSInterruptException:
        pass

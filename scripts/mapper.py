#!/usr/bin/env python3
"""Publish metric odometry immediately. Fuse depth asynchronously at its capture pose."""
import copy
import threading

import message_filters
import cv2
import numpy as np
import rospy
import tf2_ros
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point, PoseStamped, Quaternion, TransformStamped, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2, PointField, Range
from std_msgs.msg import Bool, Float64, Header, UInt32

from oafd.geometry import LocalMap, Projection, pitch_matrix, quaternion, rotation
from oafd.scale import TakeoffScale


FIELDS = [PointField(name, i * 4, PointField.FLOAT32, 1) for i, name in enumerate("xyz")]


def xyz_cloud(header, points):
    return PointCloud2(header=header, height=1, width=len(points), fields=FIELDS,
                       is_bigendian=False, point_step=12, row_step=12 * len(points),
                       data=np.asarray(points, dtype="<f4").tobytes(), is_dense=True)


def raw_pose(msg):
    p, q = msg.pose.position, msg.pose.orientation
    return np.array([p.x, p.y, p.z]), rotation([q.x, q.y, q.z, q.w])


def transform(header, child, position, orientation):
    tf = TransformStamped(header=header, child_frame_id=child)
    tf.transform.translation = Vector3(*position)
    tf.transform.rotation = Quaternion(*quaternion(orientation))
    return tf


class Mapper:
    def __init__(self):
        self.projector = Projection(rospy.get_param("~settings"), rospy.get_param("~stride", 6))
        self.mount = pitch_matrix(rospy.get_param("~camera_pitch", 0.0))
        self.camera_offset = np.array([rospy.get_param("~camera_x", 0.0), 0., 0.])
        # The raw ORB map is aligned with the camera at first initialization.
        # Assume level takeoff. A fixed camera pitch rotates that map to FLU.
        self.level = self.mount
        self.range_offset = rospy.get_param("~range_offset", 0.0)
        self.max_age = rospy.get_param("~max_age", 0.5)
        self.estimator = TakeoffScale(min_span=rospy.get_param("~min_span", 0.20))
        self.local_map = LocalMap(rospy.get_param("~map_horizon", 7.0))
        self.bridge = CvBridge()
        self.airborne = False
        self.previous = None
        self.lock = threading.RLock()
        self.stopping = False
        rospy.on_shutdown(self.shutdown)
        self.tf = tf2_ros.TransformBroadcaster()
        self.static = tf2_ros.StaticTransformBroadcaster()
        self.static.sendTransform([
            transform(Header(frame_id="tello"), "camera", self.camera_offset, self.mount),
            transform(Header(frame_id="tello"), "tof", [0, 0, -self.range_offset],
                      pitch_matrix(np.pi / 2)),
            transform(Header(frame_id="camera"), "camera_optical", [0, 0, 0],
                      np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])),
        ])
        self.scale_pub = rospy.Publisher("/oafd/scale", Float64, queue_size=1, latch=True)
        self.scale_pub.publish(0.)
        self.odom = rospy.Publisher("/visual_slam/odom", Odometry, queue_size=1)
        self.planner = rospy.Publisher("/oafd/planner_odom", Odometry, queue_size=1)
        self.camera = rospy.Publisher("/orb_slam3_ros/camera", PoseStamped, queue_size=1)
        self.sparse = rospy.Publisher("/orb_slam3_ros/map_points", PointCloud2, queue_size=1)
        self.cloud = rospy.Publisher("/test_pcd", PointCloud2, queue_size=1)
        self.obstacles = rospy.Publisher("/oafd/obstacles", PointCloud2, queue_size=1)
        self.inliers = rospy.Publisher("~inliers", UInt32, queue_size=1)
        self.latency = rospy.Publisher("~latency_ms", Float64, queue_size=1)
        rospy.Subscriber("/oafd/range", Range, self.range_cb, queue_size=20)
        rospy.Subscriber("/oafd/airborne", Bool, self.flight_cb, queue_size=1)
        pose = message_filters.Subscriber("/oafd/raw/pose", PoseStamped, queue_size=4)
        pose.registerCallback(self.pose_cb)
        points = message_filters.Subscriber("/oafd/raw/points", PointCloud2, queue_size=3)
        depth = message_filters.Subscriber("/camera/depth", Image, queue_size=2, buff_size=2**23)
        self.sync = message_filters.TimeSynchronizer([pose, points, depth], 12)
        self.sync.registerCallback(self.fuse)

    def shutdown(self):
        # Wait for the current publisher callback before rospy closes topics.
        with self.lock:
            self.stopping = True

    def flight_cb(self, msg):
        with self.lock:
            if self.stopping:
                return
            if self.airborne and not msg.data:
                self.estimator.reset()
                self.local_map.history.clear()
                self.previous = None
                self.scale_pub.publish(0.)
            self.airborne = msg.data

    def range_cb(self, msg):
        if msg.min_range <= msg.range < msg.max_range:
            with self.lock:
                self.estimator.range(msg.header.stamp.to_sec(), msg.range + self.range_offset)

    def pose_cb(self, msg):
        with self.lock:
            if self.stopping:
                return
            try:
                pos, rot = raw_pose(msg)
            except ValueError as exc:
                rospy.logwarn_throttle(2, "Ignoring invalid pose: %s", exc)
                return
            pos = self.level @ pos
            if not np.isfinite(pos).all():
                return
            stamp = msg.header.stamp.to_sec()
            prior = self.estimator.alignment
            alignment = self.estimator.observe(msg.header.frame_id, stamp, pos[2], self.airborne)
            if alignment is None:
                if prior is not None:
                    self.previous = None
                    self.local_map.history.clear()
                    self.scale_pub.publish(0.)
                if self.airborne:
                    rospy.logwarn_throttle(3, "Waiting for synchronized ToF and visual height change")
                return
            if prior is None:
                rospy.loginfo("Scale locked %.4f m/unit, offset %.3f m, %d inliers, RMSE %.3f m",
                              alignment.metres_per_unit, alignment.offset_z,
                              alignment.inliers, alignment.rmse)
                self.scale_pub.publish(alignment.metres_per_unit)
            # Map origin is the first camera. Use the initial body XY as the
            # world origin, and remove the rotated lever arm for body odometry.
            camera_p = alignment.metres_per_unit * pos + self.camera_offset + (0, 0, alignment.offset_z)
            camera_r = self.level @ rot
            body_r = camera_r @ self.mount.T
            p = camera_p - body_r @ self.camera_offset
            velocity = np.zeros(3)
            if self.previous is not None:
                old_t, old_p, old_v = self.previous
                dt = stamp - old_t
                if dt <= 0:
                    return
                if dt < 0.5:
                    alpha = dt / (0.12 + dt)
                    velocity = old_v + alpha * ((p - old_p) / dt - old_v)
            self.previous = stamp, p, velocity
            header = Header(stamp=msg.header.stamp, frame_id="world")
            camera = PoseStamped(header=header)
            camera.pose.position = Point(*camera_p)
            camera.pose.orientation = Quaternion(*quaternion(camera_r))
            self.camera.publish(camera)
            self.tf.sendTransform(transform(header, "tello", p, body_r))
            odom = Odometry(header=header, child_frame_id="tello")
            odom.pose.pose.position = Point(*p)
            odom.pose.pose.orientation = Quaternion(*quaternion(body_r))
            odom.twist.twist.linear = Vector3(*(body_r.T @ velocity))
            self.odom.publish(odom)
            # EGO expects the velocity in world axes, unlike nav_msgs/Odometry.
            planner = copy.deepcopy(odom)
            planner.twist.twist.linear = Vector3(*velocity)
            self.planner.publish(planner)

    def fuse(self, pose, points, depth):
        try:
            self.fuse_frame(pose, points, depth)
        except (ValueError, ArithmeticError, np.linalg.LinAlgError, CvBridgeError, cv2.error) as exc:
            rospy.logwarn_throttle(2, "Invalid depth frame: %s", str(exc))

    def fuse_frame(self, pose, points, depth):
        stamp = pose.header.stamp
        with self.lock:
            alignment = self.estimator.alignment
            if (self.stopping or not alignment or not self.airborne or
                    self.estimator.map_id != pose.header.frame_id or
                    points.header.frame_id != pose.header.frame_id):
                return
        if not 0 <= (rospy.Time.now() - stamp).to_sec() <= self.max_age:
            return
        if (points.point_step != 12 or points.is_bigendian or points.width == 0
                or len(points.data) != points.width * 12):
            return
        # The raw adapter publishes packed, little-endian x,y,z float32.
        sparse = np.frombuffer(points.data, "<f4").reshape(-1, 3)
        pos, rot = raw_pose(pose)
        in_camera = ((sparse - pos) @ rot) * alignment.metres_per_unit
        header = Header(stamp=stamp, frame_id="world")
        sparse_world = alignment.world(sparse, self.level) + self.camera_offset
        image = self.bridge.imgmsg_to_cv2(depth, "32FC1")
        result = self.projector.dense(image, in_camera)
        if result is None:
            with self.lock:
                if not self.stopping:
                    self.inliers.publish(0)
                    rospy.logwarn_throttle(2, "Insufficient consistent depth matches. Cloud withheld.")
            return
        camera_xyz, n = result
        camera_p = alignment.world(pos, self.level) + self.camera_offset
        world = camera_xyz @ (self.level @ rot).T + camera_p
        with self.lock:
            if (self.stopping or self.estimator.alignment is not alignment or
                    not 0 <= (rospy.Time.now() - stamp).to_sec() <= self.max_age):
                return
            obstacles = self.local_map.integrate(stamp.to_sec(), world, sparse_world)
            self.obstacles.publish(xyz_cloud(header, obstacles))
            self.cloud.publish(xyz_cloud(header, world))
            if self.sparse.get_num_connections():
                self.sparse.publish(xyz_cloud(header, sparse_world))
            self.inliers.publish(n)
            self.latency.publish((rospy.Time.now() - stamp).to_sec() * 1000.)


if __name__ == "__main__":
    rospy.init_node("mapper")
    cv2.setNumThreads(1)
    mapper = Mapper()
    rospy.spin()

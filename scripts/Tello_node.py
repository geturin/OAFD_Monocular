#!/usr/bin/env python3
"""Tello hardware adapter. Connecting and starting the stream never arms the aircraft."""
from threading import Event, Lock, Thread
import time

import cv2
from cv_bridge import CvBridge
from djitellopy import Tello
import rospy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, Range
from std_msgs.msg import Bool, Float32, Header, String
from std_srvs.srv import Trigger, TriggerResponse

from oafd.control import Watchdog, fresh, legacy_rc, to_rc


class TelloDriver:
    def __init__(self, drone):
        self.drone = drone
        self.allowed = rospy.get_param("~allow_takeoff", False)
        self.source = rospy.get_param("~control_source", "cmd_vel")
        if self.source not in ("cmd_vel", "message"):
            raise ValueError("Choose exactly one control source: cmd_vel or message")
        self.watchdog = Watchdog(rospy.get_param("~command_timeout", 0.25))
        self.gain = rospy.get_param("~rc_per_mps", 100.)
        self.limit = int(rospy.get_param("~rc_limit", 30))
        if not 1 <= self.limit <= 100 or not 0 < self.gain <= 1000:
            raise ValueError("Invalid RC conversion settings")
        self.bridge = CvBridge()
        self.closed = Event()
        self.flight_lock, self.cmd_lock = Lock(), Lock()
        self.flying = False
        self.video_time = self.range_time = None
        self.frame = self.state = None
        self.image = rospy.Publisher("/camera/image_raw", Image, queue_size=1)
        self.tof = rospy.Publisher("/tof", Float32, queue_size=1)
        self.ranges = rospy.Publisher("/oafd/range", Range, queue_size=1)
        self.flight = rospy.Publisher("/oafd/airborne", Bool, queue_size=1, latch=True)
        self.flight.publish(False)
        self.drone.connect()
        self.drone.streamon()
        self.reader = self.drone.get_frame_read()
        if self.source == "message":
            rospy.Subscriber("/message", String, self.legacy, queue_size=1)
        else:
            rospy.Subscriber("/cmd_vel", Twist, self.velocity, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1 / 30.), self.sensors)
        self.worker = Thread(target=self.send, daemon=True)
        self.worker.start()
        rospy.Service("/oafd/takeoff", Trigger, self.takeoff)
        rospy.Service("/oafd/land", Trigger, self.land)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo("Tello streaming. Takeoff enabled: %s. Input: %s", self.allowed, self.source)

    def sensors(self, _):
        # djitellopy 2.5 replaces these objects on each decoded frame / UDP packet.
        # Never restamp an old frame or repeated telemetry as a new observation.
        state = self.drone.get_current_state()
        if state is not self.state and "tof" in state:
            self.state = state
            cm = float(state["tof"])
            if 0 < cm < 500:
                self.range_time = time.monotonic()
                self.tof.publish(cm)  # original external interface in centimetres
                self.ranges.publish(Range(header=Header(stamp=rospy.Time.now(), frame_id="tof"),
                                          radiation_type=Range.INFRARED, field_of_view=.1,
                                          min_range=.1, max_range=5., range=cm * .01))
        frame = self.reader.frame
        if frame is self.frame or frame is None or frame.shape != (720, 960, 3):
            return
        self.frame = frame
        self.video_time = time.monotonic()
        stamp = rospy.Time.now()
        image = self.bridge.cv2_to_imgmsg(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR), "bgr8")
        image.header = Header(stamp=stamp, frame_id="camera_optical")
        self.image.publish(image)

    def takeoff(self, _):
        with self.flight_lock:
            now = time.monotonic()
            if not self.allowed or self.flying or self.closed.is_set():
                return TriggerResponse(False, "Takeoff disabled or already flying")
            if not fresh(now, self.video_time, .5) or not fresh(now, self.range_time, .5):
                return TriggerResponse(False, "Waiting for fresh video and ToF telemetry")
            try:
                self.drone.takeoff()
            except Exception as exc:
                # SDK timeout does not prove that the aircraft stayed on the ground.
                rospy.logerr("Unconfirmed takeoff. Requesting landing: %s", exc)
                try:
                    self.drone.land()
                except Exception as landing:
                    rospy.logerr("Landing unconfirmed: %s", landing)
                return TriggerResponse(False, str(exc))
            with self.cmd_lock:
                self.watchdog.reset()
                self.flying = True
            self.flight.publish(True)
            return TriggerResponse(True, "Takeoff acknowledged")

    def land(self, _):
        with self.flight_lock:
            with self.cmd_lock:
                self.watchdog.reset()
                self.flying = False
            self.flight.publish(False)
            try:
                self.drone.land()
            except Exception as exc:
                return TriggerResponse(False, "Landing unconfirmed: " + str(exc))
            return TriggerResponse(True, "Landing acknowledged")

    def velocity(self, msg):
        v = msg.linear
        self.update(to_rc((v.x, v.y, v.z), msg.angular.z, self.gain, self.limit))

    def legacy(self, msg):
        if msg.data.strip() == "land":
            self.land(None)
            return
        try:
            self.update(legacy_rc(msg.data, self.limit))
        except ValueError:
            self.update((0, 0, 0, 0))
            rospy.logwarn_throttle(2, "Rejected /message. Use rc or land.")

    def update(self, rc):
        with self.cmd_lock:
            if self.flying:
                self.watchdog.update(time.monotonic(), rc)

    def send(self):
        while not self.closed.wait(.05):
            with self.cmd_lock:
                if not self.flying:
                    continue
                try:
                    self.drone.send_rc_control(*self.watchdog.sample(time.monotonic()))
                except Exception as exc:
                    self.watchdog.reset()
                    rospy.logerr_throttle(1, "RC transmission failed: %s", exc)

    def shutdown(self):
        self.closed.set()
        self.timer.shutdown()
        self.worker.join(timeout=1.)
        with self.flight_lock:
            # djitellopy.end() lands if its SDK state is flying, then stops the stream.
            self.drone.end()


if __name__ == "__main__":
    rospy.init_node("tello_driver")
    if rospy.get_param("/use_sim_time", False):
        raise RuntimeError("Refusing hardware connection when use_sim_time is enabled")
    driver = TelloDriver(Tello())
    rospy.spin()

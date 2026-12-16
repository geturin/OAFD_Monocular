"""No hardware or ROS master. Exercise the real ROS messages in a sourced workspace."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
WITH_ROS = importlib.util.find_spec("rospy") is not None


def script(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / "scripts" / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


if WITH_ROS:
    import rospy
    from ego_planner.msg import Bspline
    from geometry_msgs.msg import Point, PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import Bool, Float64, Header, String
    controller = script("planner_ctrl")
    hardware = script("Tello_node")
    mapper = script("mapper")


@unittest.skipUnless(WITH_ROS, "Source the ROS workspace to test the adapters")
class RosAdapterTest(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.params = {}
        self.ros = Mock()
        self.ros.get_param.side_effect = lambda key, default=None: self.params.get(key, default)
        self.ros.Time.now.side_effect = lambda: self.stamp()
        self.ros.get_time.side_effect = lambda: self.stamp().to_sec()
        self.ros.Publisher.side_effect = lambda *args, **kwargs: Mock()
        for mod in (controller, hardware, mapper):
            self.patch(mod, "rospy", self.ros)

    def patch(self, module, name, value):
        handle = patch.object(module, name, value)
        handle.start()
        self.addCleanup(handle.stop)

    def stamp(self):
        return rospy.Time.from_sec(self.now)

    def header(self, frame="world"):
        return Header(frame_id=frame, stamp=self.stamp())

    def vehicle(self):
        self.patch(hardware, "time", Mock(monotonic=lambda: self.now))
        self.patch(hardware, "Thread", Mock())
        self.drone = Mock()
        self.state = {"tof": 58}
        self.drone.get_current_state.return_value = self.state
        self.rgb = np.zeros((720, 960, 3), np.uint8)
        self.rgb[0, 0] = [250, 110, 20]
        self.drone.get_frame_read.return_value.frame = self.rgb
        driver = hardware.TelloDriver(self.drone)
        self.drone.takeoff.assert_not_called()
        return driver

    def test_tello_no_implicit_takeoff_or_restamping(self):
        driver = self.vehicle()
        driver.sensors(None)
        self.now += .1
        driver.sensors(None)
        self.assertEqual(driver.image.publish.call_count, 1)
        self.assertEqual(driver.ranges.publish.call_count, 1)
        image = driver.image.publish.call_args.args[0]
        self.assertEqual(image.encoding, "bgr8")
        self.assertEqual(list(image.data[:3]), [20, 110, 250])
        driver.tof.publish.assert_called_once_with(58.)
        self.assertAlmostEqual(driver.ranges.publish.call_args.args[0].range, .58)
        self.assertFalse(driver.takeoff(None).success)
        self.drone.takeoff.assert_not_called()
        self.assertEqual(self.ros.Subscriber.call_args.args[0], "/cmd_vel")
        driver.shutdown()
        self.drone.end.assert_called_once()

    def test_tello_takeoff_requires_live_telemetry_and_resets_rc(self):
        self.params.update({"~allow_takeoff": True, "~control_source": "message"})
        driver = self.vehicle()
        self.assertEqual(self.ros.Subscriber.call_args.args[0], "/message")
        self.assertFalse(driver.takeoff(None).success)
        driver.sensors(None)
        self.now += 1.
        self.assertFalse(driver.takeoff(None).success)
        self.drone.get_current_state.return_value = dict(self.state)
        driver.reader.frame = self.rgb.copy()
        driver.sensors(None)
        driver.legacy(String("rc 12 12 12 12"))
        self.assertTrue(driver.takeoff(None).success)
        self.assertFalse(driver.takeoff(None).success)
        self.assertEqual(driver.watchdog.sample(self.now), (0, 0, 0, 0))
        driver.legacy(String("rc 10 80 -50 1"))
        self.assertEqual(driver.watchdog.sample(self.now), (10, 30, -30, 1))
        driver.legacy(String("flip l"))
        self.assertEqual(driver.watchdog.sample(self.now), (0, 0, 0, 0))
        driver.legacy(String("land"))
        self.drone.land.assert_called_once()
        self.assertFalse(driver.flying)

    def test_unconfirmed_takeoff_attempts_landing(self):
        self.params["~allow_takeoff"] = True
        driver = self.vehicle()
        driver.sensors(None)
        self.drone.takeoff.side_effect = RuntimeError("timeout")
        self.assertFalse(driver.takeoff(None).success)
        self.drone.land.assert_called_once()
        self.assertFalse(driver.flying)

    def nav(self):
        self.ctrl = controller.Controller()
        self.ctrl.goals.get_num_connections.return_value = 1
        self.ctrl.paths.get_num_connections.return_value = 1
        self.ctrl.flag(Bool(True), "tracking")
        self.ctrl.flag(Bool(True), "airborne")
        self.ctrl.flag(Float64(3.), "scaled")
        self.odom()
        self.cloud()
        self.ctrl.goal(PoseStamped(header=self.header()))
        self.assertIsNotNone(self.ctrl.request)
        self.spline()
        self.ctrl.step()
        self.assertGreater(self.twist().linear.x, 0.)

    def odom(self):
        msg = Odometry(header=self.header())
        msg.pose.pose.orientation.w = 1.
        self.ctrl.odometry(msg)

    def cloud(self):
        self.ctrl.cloud(PointCloud2(header=self.header(), width=20))

    def spline(self, ident=1, stop=False):
        self.ctrl.spline(Bspline(start_time=self.stamp(), order=3, traj_id=ident,
                                 knots=list(range(-3, 7)),
                                 pos_pts=[Point(x=0. if stop else .1*i) for i in range(6)]))

    def twist(self):
        return self.ctrl.velocity.publish.call_args.args[0]

    def assert_stopped(self):
        self.assertIsNone(self.ctrl.request)
        self.assertEqual(self.twist(), Twist())

    def test_emergency_spline_cancels_old_motion(self):
        self.nav()
        self.spline(ident=2, stop=True)
        self.assert_stopped()
        self.spline(ident=3)
        self.ctrl.step()
        self.assert_stopped()

    def test_stale_inputs_and_status_are_latched_stops(self):
        for event in ("cloud", "odom", "planner", "tracking", "invalid", "stop"):
            with self.subTest(event=event):
                self.nav()
                self.now += .6
                if event != "cloud":
                    self.cloud()
                if event != "odom":
                    self.odom()
                if event == "planner":
                    self.ctrl.paths.get_num_connections.return_value = 0
                if event == "invalid":
                    self.ctrl.spline(Bspline(start_time=self.stamp(), traj_id=2))
                if event == "tracking":
                    self.ctrl.flag(Bool(False), "tracking")
                    self.ctrl.flag(Bool(True), "tracking")
                if event == "stop":
                    self.assertTrue(self.ctrl.stop(None).success)
                self.ctrl.step()
                self.assert_stopped()
                self.odom()
                self.cloud()
                self.spline(ident=3)
                self.ctrl.step()
                self.assert_stopped()

    def test_clock_and_velocity_do_not_advance_the_path(self):
        self.nav()
        self.ctrl.step()  # steady error, zero finite difference
        baseline = self.twist()
        self.now += 4.
        self.odom()
        self.ctrl.odom.twist.twist.linear.x = -100.
        self.cloud()
        self.ctrl.step()
        self.assertEqual(self.twist(), baseline)
        # Arrival uses the observed pose, independent of the planner clock.
        self.ctrl.odom.pose.pose.position.x = .5
        self.ctrl.step()
        self.ctrl.step()
        self.assertEqual(self.twist(), Twist())
        topics = [call.args[0] for call in self.ros.Subscriber.call_args_list]
        self.assertNotIn("/planning/pos_cmd", topics)


if __name__ == "__main__":
    unittest.main()

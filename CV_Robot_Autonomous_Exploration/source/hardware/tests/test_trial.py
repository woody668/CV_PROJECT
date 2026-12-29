"""Offline tests. With --ros only parse launch and construct in-memory messages."""
import json
import math
import sys
import threading
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import trial
from trial_gate import Gate
from trial_heading import ChassisHeading, MAX_DIRECTION_ERROR
from verify_records import INCIDENT, first_direction_alert

sys.path.insert(0, str(trial.ROOT / "scripts"))
sys.path.insert(0, str(trial.ROOT / "src/websocket_control/scripts"))
sys.path.insert(0, str(trial.ROOT / "src/websocket_control/src"))
sys.path.insert(0, str(trial.ROOT / "src/robot_control/scripts"))
from record_real import Motion

ROS = "--ros" in sys.argv
if ROS:
    sys.argv.remove("--ros")


def config():
    cfg = json.loads((trial.HERE / "trial.example.json").read_text())
    cfg.update(chassis_ip="192.0.2.1", vehicle_length=0.9, vehicle_width=0.7, vehicle_height=1.8,
               sensor_height=1.6, sensor_offset_x=0.1, sensor_offset_y=-0.1, camera_offset_z=0,
               sensor_yaw=0)
    return cfg


def ready():
    gate = Gate()
    gate.started = 10
    gate.bound = gate.session = "current"
    gate.mode = "auto"
    return gate


class TestTrial(unittest.TestCase):
    def test_parameters(self):
        for field, value in [("sensor_height", None), ("linear_limit", 0.51),
                             ("angular_limit", 0), ("vehicle_length", float("nan")), ("duration", -1),
                             ("initial_head_yaw", float("nan")), ("head_offset_x", None)]:
            with self.subTest(field=field), self.assertRaises(ValueError):
                trial.launch_args(dict(config(), **{field: value}))
        old = {k: v for k, v in config().items() if k not in trial.HEAD_FIELDS}
        self.assertEqual(trial.launch_args(old), trial.launch_args(config()))

    def test_preflight(self):
        good = [{"twist": {"linear": 0.0, "angular": 0.0}}] * 5
        trial.validate_preflight(good)
        for samples in (good[:4], [{"twist": None}] * 5,
                        [{"twist": {"linear": 0.03, "angular": 0}}] * 5):
            with self.subTest(samples=samples[0]), self.assertRaises(ValueError):
                trial.validate_preflight(samples)

    def test_optional_head_and_scanner_observations(self):
        import query_woosh_info as info
        state = "name: [arm, neck_yaw, head_pitch]\nposition: [1.8, -0.12, 0.01]\n"
        with patch.object(info.subprocess, "run", return_value=Mock(stdout=state)) as command:
            self.assertEqual(info.head_observation()["positions_rad"], {"neck_yaw": -.12, "head_pitch": .01})
            self.assertEqual(command.call_args[0][0][-1], "/joint_states")
            command.side_effect = FileNotFoundError()
            self.assertNotIn("positions_rad", info.head_observation())
        for bounds in ({"range_min": .05, "range_max": 4}, {"rangeMin": .05, "rangeMax": 4}):
            result = info.scan_summary(dict(bounds, ranges=[0, .04, .5, .21, None, 8]))
            self.assertEqual(result, {"count": 6, "valid": 2, "nearest_m": .21})
        self.assertNotIn("nearest_m", info.scan_summary({}))

    def test_unknown_head_mount_estimated_after_motion(self):
        from cmath import exp
        for initial in (-7, 5):
            # Supply only LiDAR poses and chassis motion. Hide the initial head angle, pivot offset and map rotation.
            h = ChassisHeading()
            travel = 0j
            for i in range(100):
                theta = 2.9 + .4 * math.sin(i * .11)
                base = theta + 1.2
                psi = base + math.radians(initial) + .45 * math.sin(i * .28)
                travel += .015 * exp(1j * theta)
                point = (2 - 3j + travel * exp(1.2j) + .09 * exp(1j * base)
                         + complex(.06, -.015) * exp(1j * psi))
                h.update((point.real, point.imag, psi), theta, travel)
            offset = h.offset
            result = h.mount_report()
            self.assertAlmostEqual(result["initial_head_deg"], initial)
            self.assertEqual(result["head_offset_xy_m"], [.06, -.015])
            self.assertAlmostEqual(result["distance_scale"], 1.)
            self.assertEqual(h.offset, offset)

    def test_static_and_fixed_head_do_not_invent_calibration(self):
        h = ChassisHeading()
        for _ in range(20):
            h.update((0, 0, .12), 0., 0j)
        self.assertIsNone(h.mount_report()["initial_head_deg"])
        self.assertIsNone(h.mount_report()["head_offset_xy_m"])
        for i in range(20):
            h.update((i * .05, 0, .12), 0., i * .05)
        fit = h.mount_report()
        self.assertEqual(fit["initial_head_deg"], round(math.degrees(.12), 2))
        self.assertIsNone(fit["head_offset_xy_m"])

    def test_interrupted_preflight(self):
        from unittest.mock import AsyncMock
        cfg = config()
        with patch.object(trial, "readonly_preflight", new_callable=AsyncMock,
                          side_effect=ValueError("standstill check failed")), patch.object(trial, "prepare") as start, \
                patch.object(trial, "Path") as path, patch.dict(trial.os.environ, {}):
            path.home.return_value.__truediv__.return_value.__truediv__.return_value.__str__.return_value = "test"
            with self.assertRaisesRegex(ValueError, "standstill"):
                trial.run(cfg, trial.launch_args(cfg))
            start.assert_not_called()

    def test_braking(self):
        self.assertTrue(Gate().braking)
        self.assertFalse(ready().braking)
        for name, value in [("finished", True), ("started", None),
                            ("mode", "standby"), ("failure", "lost")]:
            gate = ready()
            setattr(gate, name, value)
            with self.subTest(name=name):
                self.assertTrue(gate.braking)

    def test_near_returns_startup_hold_only(self):
        gate = Gate()
        gate.proximity(0.84)
        self.assertTrue(gate.braking)
        for _ in range(5):
            gate.proximity(None)
        self.assertFalse(gate.proximity_hold)
        running = ready()
        running.proximity(None)
        self.assertFalse(running.proximity_hold)

    @unittest.skipUnless(ROS, "Use Noetic with --ros")
    def test_transient_chassis_session_recovery(self):
        gate = ready()
        gate.requested = True
        gate.session = gate.bound = "old"
        gate.session_lost(10.0)
        self.assertTrue(gate.recovering)
        self.assertAlmostEqual(gate.elapsed_before_recovery, 0.0)
        self.assertTrue(gate.braking)
        self.assertIsNone(gate.started)
        gate.session_restored("new")
        self.assertEqual(gate.session, "new")
        self.assertFalse(gate.failure)
        self.assertTrue(gate.recovering)
        gate.replanning_hold = True
        self.assertTrue(gate.braking)
        gate.replanning_hold = False
        gate.mode = "auto"
        gate.started = 11.0
        import trial_ros as ros
        node = ros.Trial.__new__(ros.Trial)
        node.gate = gate
        node.sync_brake = Mock()
        gate.requested = True
        gate.bound = "new"
        node.status(ros.String(data="auto"), "mode")
        self.assertFalse(gate.recovering)
        self.assertIsNone(gate.link_lost_at)
        self.assertFalse(gate.braking)

    @unittest.skipUnless(ROS, "Use Noetic with --ros")
    def test_path_sources_keep_independent_holds(self):
        import trial_ros as ros
        from geometry_msgs.msg import PoseStamped
        node = ros.Trial.__new__(ros.Trial)
        node.gate = ready()
        node.sync_brake = Mock()
        node.gate.started = 10.0
        node.gate.mode = "auto"
        with patch.object(ros, "fresh", return_value=True), patch.object(ros.rospy, "logwarn_throttle"):
            node.local_path(ros.Path(poses=[PoseStamped(), PoseStamped()]))
            self.assertTrue(node.gate.tare_path_valid)
            self.assertFalse(node.gate.adev_path_valid)
            self.assertTrue(node.gate.replanning_hold)
            node.vehicle_path(ros.Path(poses=[PoseStamped(), PoseStamped()]))
            self.assertTrue(node.gate.tare_path_valid)
            self.assertTrue(node.gate.adev_path_valid)
            self.assertFalse(node.gate.replanning_hold)
            node.local_path(ros.Path(poses=[PoseStamped()]))
            self.assertFalse(node.gate.tare_path_valid)
            self.assertTrue(node.gate.adev_path_valid)
            self.assertTrue(node.gate.replanning_hold)

    def test_only_retry_initial_standby(self):
        for err in ("odometry_unavailable", "managed_planner_required", "no_fresh_tare_waypoint"):
            g = Gate()
            g.requested = g.planning = True
            g.resume_result(Mock(ok=False, mode="standby", error=err))
            self.assertFalse(g.requested or g.planning or g.failure)
            self.assertTrue(g.braking)
        for started, mode, err in [(None, "standby", "resume_cancelled"),
                                   (None, "standby", "chassis_offline"),
                                   (None, "manual", "no_fresh_tare_waypoint"),
                                   (10, "standby", "odometry_unavailable")]:
            g = ready()
            g.requested, g.started = True, started
            g.resume_result(Mock(ok=False, mode=mode, error=err))
            self.assertIn(err, g.failure)
            self.assertTrue(g.braking)

    @patch("trial.sleep")
    @patch("trial.monotonic")
    def test_wait_clear_and_retry_without_restarting_after_stop(self, clock, delay):
        g = Gate()
        g.mode, g.session, g.planning = "standby", "test", True
        g.proximity(.61)
        node = Mock(gate=g)
        clock.side_effect = range(20)
        def tick(_):
            if g.proximity_hold:
                self.assertEqual(node.command.call_count, 0)
                g.proximity(None)
            elif not g.planning:
                self.assertFalse(g.requested)
                g.planning = True
            elif node.command.call_count == 1:
                g.resume_result(Mock(ok=False, mode="standby", error="odometry_unavailable"))
            elif g.started is None:
                g.mode = "auto"
            else:
                g.mode = "standby"
        delay.side_effect = tick
        self.assertIn("left autonomous mode", trial.supervise(Mock(cancel=False), node, 60))
        self.assertEqual(node.command.call_count, 2)
        self.assertTrue(g.braking)

    def test_terrain_keeps_unknown_points_and_wall(self):
        import numpy as np
        from trial_proximity import Proximity
        p = Proximity.__new__(Proximity)
        p.match = Mock(return_value=np.array([True, False, False, False]))
        points = np.array([[x, 0, -0.3] for x in (0.2, 0.22, 0.24, 0.28)])
        keep, distance = p.inspect(points, np.eye(3), np.eye(3))
        self.assertEqual(keep.tolist(), [False, False, False, False])
        self.assertIsNone(distance)
        keep, distance = p.inspect(points + [0.17, 0., 0.], np.eye(3), np.eye(3))
        self.assertTrue(keep.all())
        self.assertAlmostEqual(distance, 0.41)
        self.assertEqual(p.match.call_count, 0)

    def test_recorded_returns_with_swivel_wall_and_unknown(self):
        import numpy as np
        from trial_proximity import Proximity
        # Use the 20:53 field template and inject mounting tilt, head rotation and obstacle points.
        up = np.array([.24725348, -.04217513, -.96803253])
        up /= np.linalg.norm(up)
        left = np.cross(up, [1., 0., 0.])
        left /= np.linalg.norm(left)
        mount = np.array([np.cross(left, up), left, up])
        for degrees, lever in [(-45, 0.), (-45, .08), (-19, .08), (0, .08), (34, .08), (49, .08)]:
            p = Proximity()
            yaw = math.radians(degrees)
            c, s = math.cos(yaw), math.sin(yaw)
            turn = np.array([[c, -s, 0], [s, c, 0], [0., 0., 1.]])
            delta = p.fixed.data @ mount.T - [lever*(c-1), lever*s, 0.]
            args = turn @ mount, np.eye(3), mount, 0., complex(lever*(c-1), lever*s)
            with self.subTest(angle=degrees):
                keep, distance = p.inspect(delta, *args)
                self.assertFalse(keep.any())
                self.assertIsNone(distance)
                points = [[.21, y, -.9] for y in (-.02, 0., .02)]
                keep, distance = p.inspect(np.vstack((delta, points)), *args)
                self.assertEqual(keep.sum(), 0)
                self.assertIsNone(distance)
                wall = [[.384, y, -.3] for y in (-.01, 0., .01)]
                keep, distance = p.inspect(np.vstack((delta, wall)), *args)
                self.assertEqual(keep[-3:].tolist(), [True, True, True])
                self.assertFalse(keep[:-3].any())
                self.assertAlmostEqual(distance, math.hypot(.384, .01))
                keep, distance = p.inspect(np.array(wall), *args)
                self.assertTrue(keep.all())
                self.assertIsNotNone(distance)
                # Preserve independent obstacles and sparse returns after pivot compensation.
                moved = np.linalg.norm(delta[:, :2], axis=1) >= .36
                if moved.sum() >= 3:
                    sparse = delta[moved][:3]
                    keep, distance = p.inspect(sparse, *args)
                    adjusted = sparse[:, :2] + [args[-1].real, args[-1].imag]
                    outside = np.linalg.norm(adjusted, axis=1) >= .36
                    self.assertEqual(keep.tolist(), outside.tolist())
                    if outside.sum() >= 3:
                        self.assertGreaterEqual(distance, .36)
                    else:
                        self.assertIsNone(distance)

    def test_heading_at_scan_wraps_at_pi(self):
        heading = ChassisHeading()
        heading.feedback(10, math.radians(179), 0.1, 0.2)
        heading.feedback(10.2, math.radians(-179), 0.3, 0)
        self.assertIsNone(heading.at(9))
        theta, speed, rate, position = heading.at(10.1)
        self.assertAlmostEqual(abs(theta), math.pi)
        self.assertAlmostEqual(speed, 0.2)
        self.assertAlmostEqual(rate, 0.1)
        self.assertAlmostEqual(position.real, -0.02, places=4)

    def test_lidar_rotation_and_lever(self):
        heading = ChassisHeading(0.17)
        heading.update((0.17, 0, 0), 0, 0j)
        yaw, relative, error = heading.update((0., 0.17, 1.9), math.pi / 2, 0j)
        self.assertAlmostEqual(yaw, math.pi / 2)
        self.assertAlmostEqual(relative, 1.9 - math.pi / 2)
        self.assertIsNone(error)
        _, _, error = heading.update((0., 0.49, 1.9), math.pi / 2, .32j)
        self.assertAlmostEqual(error, 0)
        _, _, error = heading.update((.32, 0.49, 1.9), math.pi / 2, .64j)
        self.assertAlmostEqual(error, -math.pi / 2)

    def test_moving_head_does_not_steer_vehicle(self):
        h = ChassisHeading(.17, -.03, math.radians(15), .08, .02)
        for i, (theta, head) in enumerate([(0, 15), (60, -70), (-179, 82), (179, -45)]):
            a, b = math.radians(theta), math.radians(head)
            base = complex(math.cos(a), math.sin(a))
            joint = complex(math.cos(a+b), math.sin(a+b))
            center = .32j*i
            point = center + complex(.09, -.05)*base + complex(.08, .02)*joint
            yaw, relative, error = h.update((point.real, point.imag, a+b), a, center)
            self.assertAlmostEqual(yaw, a)
            self.assertAlmostEqual(relative, b)
            if i:
                self.assertAlmostEqual(error, 0)

    def test_motion_not_mode_duration(self):
        motion = Motion()
        for t, v, w in [(0, 0, 0.1), (0.2, 0.5, 0), (0.6, 0, 0), (1, 0.5, 0), (2, 0, 0)]:
            motion.sample(t, dict(linear=v, angular=w))
        self.assertEqual(motion.summary(), dict(feedback_sec=1, feedback_gap_sec=1,
                          linear_motion_sec=.4, turning_sec=.2, estimated_distance_m=.2))

    @unittest.skipUnless(INCIDENT.is_file(), "Incident fixture unavailable")
    def test_incident_direction_before_last_path_loss(self):
        data = json.loads(INCIDENT.read_text(encoding="utf-8"))
        last_path = max(t for t, n, *_ in data["path"] if n > 1)
        for offset in (0., .17):
            stamp, angle = first_direction_alert(data, offset)
            self.assertLess(stamp, last_path)
            self.assertGreater(abs(math.radians(angle)), MAX_DIRECTION_ERROR)

    def test_malformed_speed(self):
        for invalid in (None, {"linear": 0}, {"linear": True, "angular": 0},
                        {"linear": 0, "angular": float("nan")}):
            gate = ready()
            gate.feedback(invalid, 10)
            self.assertTrue(gate.braking)

    def test_stop(self):
        gate = ready()
        gate.feedback(dict(linear=0, angular=0), 10)
        self.assertFalse(gate.stationary(10.41))
        for now in (10.2, 10.41):
            gate.feedback(dict(linear=0, angular=0), now)
        self.assertTrue(gate.stationary(10.42))
        self.assertFalse(gate.stationary(11))
        gate.feedback(dict(linear=0, angular=0.1), 10.5)
        self.assertFalse(gate.stationary(10.51))

    def test_early_exit(self):
        children = trial.Processes(None)
        children.children["record"] = Mock()
        children.children["record"].poll.return_value = 1
        with self.assertRaisesRegex(RuntimeError, "record"):
            trial.supervise(children, Mock(), 60)

    @patch("trial.os.killpg", create=True)
    def test_close_master_last(self, send):
        children = trial.Processes(None)
        events = []
        send.side_effect = lambda pid, sig: events.append(("signal", pid))
        for name in ("core", "record", "lio", "driver", "launch"):
            p = children.children[name] = Mock(pid=name, returncode=0)
            p.poll.return_value = None
            p.wait.side_effect = lambda timeout, key=name: events.append(("wait", key))
        children.close()
        self.assertEqual([k for k, _ in events[:4]], ["signal"] * 4)
        self.assertEqual(events[-2:], [("signal", "core"), ("wait", "core")])

    @patch("trial.sleep")
    @patch("trial.monotonic")
    def test_sequence(self, clock, delay):
        gate = ready()
        gate.mode, gate.bound, gate.started = "standby", "", None
        ros = Mock(gate=gate)
        children = Mock(cancel=False)
        clock.side_effect = [10, 10, 10.01, 10.02, 10.12]
        def tick(_):
            if not gate.planning:
                ros.command.assert_not_called()
                gate.planning = True
            elif gate.bound:
                gate.mode = "auto"
        delay.side_effect = tick
        self.assertEqual(trial.supervise(children, ros, 0.05), "time limit reached")
        ros.command.assert_called_once_with("resume")
        self.assertEqual(gate.started, 10.02)
        ros.permission.publish.assert_not_called()

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_launch(self):
        from roslaunch.config import load_config_default
        path = trial.ROOT / "src/websocket_control/launch/real_robot.launch"
        for active in (True, False):
            args = trial.launch_args(config())
            if not active:
                args[0] = "trial:=false"
                args[1] = "enable_tare:=false"
            launch = load_config_default([(str(path), args)], None, verbose=False,
                                         assign_machines=False)
            params = {k: v.value for k, v in launch.params.items()}
            node = next(n for n in launch.nodes if n.name == "chassis_client")
            self.assertFalse(any("permit" in a for a, b in node.remap_args))
            self.assertEqual(params["/chassis_client/stop_topic"], "/stop" if active else "")
            self.assertEqual(params["/chassis_client/linear_limit"], params["/pathFollower/maxSpeed"])
            self.assertEqual(params["/localPlanner/checkRotObstacle"], active)
            if active:
                self.assertAlmostEqual(math.radians(params["/pathFollower/maxYawRate"]),
                                       params["/chassis_client/angular_limit"])

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_stop_detaches_scans_but_waits_for_feedback(self):
        import trial_ros as ros
        node = ros.Trial.__new__(ros.Trial)
        g = node.gate = ready()
        node.scan_inputs = [Mock(), Mock()]
        node.command, node.sync_brake = Mock(), Mock()
        g.feedback(dict(linear=0, angular=0), 9.0)
        g.feedback(dict(linear=0, angular=0), 9.45)
        times = iter([10.05, 10.26, 10.49])
        with patch.object(ros, "monotonic", return_value=10.) as now, patch.object(ros, "sleep") as delay:
            def receive(_):
                self.assertTrue(g.braking)
                node.command.assert_called_once_with("standby")
                for scan in node.scan_inputs:
                    scan.unregister.assert_called_once_with()
                g.mode = "standby"
                now.return_value = g.mode_at = next(times)
                g.feedback(dict(linear=0, angular=0), now.return_value)
            delay.side_effect = receive
            self.assertTrue(node.stop())
            self.assertEqual(delay.call_count, 3)

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_odom_pause_and_resume_after_fresh_session_data(self):
        import manual_control as control
        clock = control.rospy.Time
        car = control.RobotControl.__new__(control.RobotControl)
        car.cv = threading.Condition()
        car.require_link, car.team, car.mode, car.link = True, False, "auto", "same"
        car.last_odom = car.last_goal = 10.
        car.link_time, car.odom_stamp = 10.5, clock(10)
        car.pending_resume = None
        car.start_auto = False
        car.output, car.goal, car.permit = Mock(), Mock(), Mock()
        goal = control.PointStamped()
        with car.cv, patch.object(control.time, "monotonic", return_value=10.65) as now, \
                patch.object(clock, "now", return_value=clock(10.65)), patch.object(control.rospy, "logwarn"):
            car.expire()
            car.output.assert_called_once_with(hold=True)
            self.assertIsNotNone(car.pending_resume)
            goal.header.stamp = clock(10.75)
            car.waypoint(goal)
            car.goal.publish.assert_not_called()
            car.odom_stamp, car.last_odom = clock(10.75), 10.75
            now.return_value = 10.8
            goal.header.stamp = clock(10.1)
            car.waypoint(goal)
            car.goal.publish.assert_not_called()
            goal.header.stamp = clock(10.8)
            car.waypoint(goal)
            self.assertIsNone(car.pending_resume)
            car.goal.publish.assert_called_once_with(goal)
            car.link_time, now.return_value = 10.5, 12.1
            car.expire()
            self.assertEqual(car.mode, "auto")
            car.waypoint(goal)
            self.assertEqual(car.mode, "auto")
            car.mode, car.pending_resume = "auto", clock(12)
            car.last_odom, car.link_time, car.odom_stamp = 12.05, 10.5, clock(12.05)
            car.chassis_session(control.String(data=""))
            car.chassis_session(control.String(data="replacement"))
            goal.header.stamp = clock(12.2)
            car.waypoint(goal)
            self.assertEqual(car.mode, "auto")
            self.assertIsNone(car.pending_resume)
            self.assertEqual(car.goal.publish.call_count, 2)
            car.goal.publish.assert_called_with(goal)

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_controller_permit_and_stop(self):
        import chassis_client as client
        from std_msgs.msg import Int8, String
        bridge = client.ChassisBridge.__new__(client.ChassisBridge)
        bridge.linear, bridge.angular = 0.5, 0.2
        bridge.permit, bridge.command, bridge.stopped = ("", 0), None, True
        msg = client.TwistStamped()
        msg.header.stamp = client.rospy.Time(1)
        msg.twist.linear.x = 0.1
        with patch.object(client.rospy.Time, "now", return_value=msg.header.stamp), \
                patch.object(client.time, "monotonic") as clock:
            clock.return_value = 10
            bridge.permission(String(data="current"))
            clock.return_value = 10.1
            bridge.velocity(msg)
            self.assertEqual(bridge.speed("current"), (0, 0))
            bridge.brake(Int8(data=0))
            self.assertEqual(bridge.speed("current"), (0, 0))
            clock.return_value = 10.2
            bridge.velocity(msg)
            self.assertEqual(bridge.speed("current"), (0.1, 0))
            self.assertEqual(bridge.speed("other"), (0, 0))
            clock.return_value = 10.41
            bridge.velocity(msg)
            self.assertEqual(bridge.speed("current"), (0, 0))
            bridge.permission(String(data="current"))
            clock.return_value = 10.42
            bridge.velocity(msg)
            self.assertEqual(bridge.speed("current"), (0.1, 0))
            bridge.brake(Int8(data=2))
            self.assertEqual(bridge.speed("current"), (0, 0))

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_planning_and_stop_events(self):
        import trial_ros as ros
        node = ros.Trial.__new__(ros.Trial)
        node.gate = ready()
        node.target, node.brake = Mock(), Mock()
        node.last_brake, node.brake_lock = None, threading.Lock()
        goal = ros.PointStamped()
        goal.header.frame_id, goal.point.x = "map", 12
        with patch.object(ros, "fresh", return_value=True):
            node.goal(goal)
            node.target.publish.assert_not_called()
            node.finish(ros.Bool(data=False))
            node.goal(goal)
            node.target.publish.assert_called_once_with(goal)
        node.sync_brake()
        node.sync_brake()
        node.status(ros.String(data="replacement"), "session")
        node.finish(ros.Bool(data=True))
        self.assertFalse(node.gate.finished)
        node.finish(ros.Bool(data=True))
        node.finish(ros.Bool(data=True))
        self.assertTrue(node.gate.finished)
        self.assertEqual([call.args[0] for call in node.brake.publish.call_args_list], [2])

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_pair_callback(self):
        import trial_ros as ros
        import numpy as np
        from aligned_scan import points, Header
        node = ros.Trial.__new__(ros.Trial)
        node.accels = [[0, 0, 9.81]] * 300
        node.gate = Gate()
        node.heading = ros.ChassisHeading()
        node.proximity, node.terrain_scan, node.brake = Mock(), Mock(), Mock()
        node.proximity.inspect.return_value = (np.array([True]), None)
        node.last_brake, node.brake_lock = None, threading.Lock()
        node.yaw, node.basis = 0, None
        node.head_yaw = node.head_yaw_at = None
        node.tf, node.odom, node.scan = Mock(), Mock(), Mock()
        stamp = ros.rospy.Time(1)
        odom = ros.Odometry(header=Header(stamp=stamp))
        odom.pose.pose.orientation.w = 1
        cloud = points(Header(stamp=stamp), np.array([[1., 2., 3.]]))
        with patch.object(ros.rospy.Time, "now", return_value=stamp), \
                patch.object(ros, "monotonic", return_value=10):
            node.pair(odom, cloud)
            # FAST-LIO pose and points remain available while chassis feedback
            # is absent; the motion component must be zero in that case.
            self.assertEqual(node.odom.publish.call_count, 1)
            self.assertEqual(node.odom.publish.call_args[0][0].twist.twist.linear.x, 0)
            self.assertEqual(node.odom.publish.call_args[0][0].twist.twist.angular.z, 0)
            node.feedback(ros.String(data='{"pose":{"theta":1},"twist":{"linear":0.04,"angular":0.1}}'))
            node.pair(odom, cloud)
            self.assertEqual(node.odom.publish.call_args[0][0].twist.twist.linear.x, 0.04)
            self.assertEqual(node.odom.publish.call_count, 2)
            self.assertEqual(node.scan.publish.call_count, 2)
            self.assertEqual(node.terrain_scan.publish.call_count, 2)
            node.gate.session = node.gate.bound = "session"
            node.gate.started, node.gate.mode = 10, "auto"
            node.sync_brake()
            node.heading.update = Mock(return_value=(0, 0, math.radians(68)))
            node.pair(odom, cloud)
            node.brake.publish.assert_called_with(0)
            self.assertFalse(node.gate.failure)
            self.assertEqual(node.odom.publish.call_count, 3)

    @unittest.skipUnless(ROS, "Pass --ros under ROS Noetic")
    def test_transform(self):
        import trial_ros
        import numpy as np
        from aligned_scan import aligned, xyz
        pose, _, odom, cloud = aligned(trial_ros.rospy.Time(1), [1, 2, 3], [0, 0, 0, 1],
                                       np.array([[4, 5, 6]]), np.eye(3), np.eye(3))
        self.assertEqual(pose, [1, 2, 0])
        self.assertEqual(odom.header.stamp, cloud.header.stamp)
        np.testing.assert_allclose(xyz(cloud), [[4, 5, 6]])
        np.testing.assert_allclose(
            trial_ros.sensor_mount(np.pi / 2, [0, 0, 9.81]),
            [[0, -1, 0], [1, 0, 0], [0, 0, 1]], atol=1e-12)


if __name__ == "__main__":
    unittest.main()

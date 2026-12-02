#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Host behavioral unit tests for arm6_can and arm6_dyn Python nodes."""

import asyncio
import csv
import importlib
import math
import os
import sys
import tempfile
import threading
import types
import unittest
from unittest import mock

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
ARM6_CAN_ROOT = os.path.join(REPO_ROOT, "stack", "arm6_can")
ARM6_DYN_ROOT = os.path.join(REPO_ROOT, "stack", "arm6_dyn")

for _p in (ARM6_CAN_ROOT, ARM6_DYN_ROOT):
    if _p not in sys.path:
        sys.path.insert(0, _p)


def _install_host_stubs():
    """Install lightweight stdlib stubs for ROS 2, Moteus, NumPy, and Pinocchio."""

    # --- numpy stub ---
    if "numpy" not in sys.modules:
        np_mod = types.ModuleType("numpy")

        class _FakeArray(list):
            pass

        np_mod.ndarray = _FakeArray
        np_mod.zeros = lambda n: _FakeArray([0.0] * int(n))
        sys.modules["numpy"] = np_mod

    # --- pinocchio stub ---
    pin_mod = types.ModuleType("pinocchio")

    class _PinModel:
        def __init__(self, urdf_path: str):
            self.urdf_path = urdf_path
            self.name = "arm6"
            self.nq = 6
            self.nv = 6
            self.njoints = 7
            self.names = ["universe", "Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]

        def createData(self):
            return {"urdf": self.urdf_path}

    pin_mod.buildModelFromUrdf = lambda urdf_path: _PinModel(urdf_path)
    pin_mod.computeGeneralizedGravity = lambda model, data, q: [
        0.0,
        2.0 * math.cos(q[1]),
        0.5 * math.cos(q[1] + q[2]),
        0.1,
        0.05,
        0.0,
    ]
    pin_mod.rnea = lambda model, data, q, v, a: [
        0.1 * a[0],
        2.0 * math.cos(q[1]) + 0.2 * a[1],
        0.5 * math.cos(q[1] + q[2]),
        0.1,
        0.05,
        0.0,
    ]
    sys.modules["pinocchio"] = pin_mod

    # --- moteus stub ---
    moteus_mod = types.ModuleType("moteus")
    moteus_mod.INT16 = "INT16"

    class _Register:
        POSITION = 0x001
        VELOCITY = 0x002
        MODE = 0x000
        FAULT = 0x00F
        Q_CURRENT = 0x004
        MOTOR_TEMPERATURE = 0x00D

    class _QueryResolution:
        def __init__(self):
            self.q_current = None
            self.motor_temperature = None

    class _FakeController:
        def __init__(self, id, transport=None, query_resolution=None):
            self.id = id
            self.transport = transport
            self.query_resolution = query_resolution

        def make_stop(self):
            return {"kind": "stop", "id": self.id}

        def make_query(self):
            return {"kind": "query", "id": self.id}

        def make_position(self, **kwargs):
            cmd = {"kind": "position", "id": self.id}
            cmd.update(kwargs)
            return cmd

    moteus_mod.Register = _Register
    moteus_mod.QueryResolution = _QueryResolution
    moteus_mod.Controller = _FakeController
    moteus_mod._transport_factory = None

    def _get_singleton_transport():
        if moteus_mod._transport_factory is None:
            raise RuntimeError("No mock moteus transport configured")
        return moteus_mod._transport_factory()

    moteus_mod.get_singleton_transport = _get_singleton_transport
    sys.modules["moteus"] = moteus_mod

    # --- rclpy & ROS message stubs ---
    rclpy_mod = types.ModuleType("rclpy")
    rclpy_node_mod = types.ModuleType("rclpy.node")
    rclpy_action_mod = types.ModuleType("rclpy.action")
    rclpy_duration_mod = types.ModuleType("rclpy.duration")

    class _Logger:
        def __init__(self):
            self.records = []

        def info(self, msg):
            self.records.append(("INFO", msg))

        def warn(self, msg):
            self.records.append(("WARN", msg))

        def error(self, msg):
            self.records.append(("ERROR", msg))

        def debug(self, msg):
            self.records.append(("DEBUG", msg))

    class _ParamValue:
        def __init__(self, value):
            self.value = value

    class _Timer:
        def __init__(self, period, cb):
            self.period = period
            self.cb = cb
            self.cancelled = False

        def cancel(self):
            self.cancelled = True

    class _Publisher:
        def __init__(self):
            self.published = []

        def publish(self, msg):
            self.published.append(msg)

    class _Node:
        _param_overrides = {}

        def __init__(self, node_name):
            self._node_name = node_name
            self._params = {}
            self._logger = _Logger()
            self._services = {}
            self._subs = {}
            self._pubs = {}
            self._timers = []
            self.destroyed = False

        def declare_parameter(self, name, value, descriptor=None):
            self._params[name] = self._param_overrides.get(name, value)

        def get_parameter(self, name):
            return _ParamValue(self._params[name])

        def get_logger(self):
            return self._logger

        def create_service(self, srv_type, name, cb):
            self._services[name] = (srv_type, cb)
            return cb

        def create_subscription(self, msg_type, topic, cb, qos):
            self._subs[topic] = (msg_type, cb, qos)
            return cb

        def create_publisher(self, msg_type, topic, qos):
            pub = _Publisher()
            self._pubs[topic] = pub
            return pub

        def create_timer(self, period, cb):
            t = _Timer(period, cb)
            self._timers.append(t)
            return t

        def destroy_node(self):
            self.destroyed = True

    class _ActionClient:
        def __init__(self, node, action_type, action_name):
            self.node = node
            self.action_type = action_type
            self.action_name = action_name

        def wait_for_server(self, timeout_sec=1.0):
            return False

    class _Duration:
        def __init__(self, seconds=0, nanoseconds=0):
            self.seconds = seconds
            self.nanoseconds = nanoseconds

        def to_msg(self):
            return types.SimpleNamespace(sec=self.seconds, nanosec=self.nanoseconds)

    rclpy_mod._init_calls = []
    rclpy_mod._spin_nodes = []
    rclpy_mod._shutdown_calls = 0
    rclpy_mod._spin_hook = None

    def _init(args=None):
        rclpy_mod._init_calls.append(list(args) if args is not None else [])

    def _spin(node):
        rclpy_mod._spin_nodes.append(node)
        if rclpy_mod._spin_hook is not None:
            rclpy_mod._spin_hook(node)

    def _shutdown():
        rclpy_mod._shutdown_calls += 1

    rclpy_mod.init = _init
    rclpy_mod.spin = _spin
    rclpy_mod.spin_until_future_complete = lambda *a, **kw: None
    rclpy_mod.shutdown = _shutdown
    rclpy_node_mod.Node = _Node
    rclpy_action_mod.ActionClient = _ActionClient
    rclpy_duration_mod.Duration = _Duration
    rclpy_mod.node = rclpy_node_mod
    rclpy_mod.action = rclpy_action_mod
    rclpy_mod.duration = rclpy_duration_mod

    sys.modules["rclpy"] = rclpy_mod
    sys.modules["rclpy.node"] = rclpy_node_mod
    sys.modules["rclpy.action"] = rclpy_action_mod
    sys.modules["rclpy.duration"] = rclpy_duration_mod

    rcl_int_mod = types.ModuleType("rcl_interfaces")
    rcl_int_msg_mod = types.ModuleType("rcl_interfaces.msg")
    rcl_int_msg_mod.ParameterDescriptor = lambda **kw: types.SimpleNamespace(**kw)
    rcl_int_msg_mod.ParameterType = types.SimpleNamespace(
        PARAMETER_DOUBLE=3, PARAMETER_DOUBLE_ARRAY=8
    )
    sys.modules["rcl_interfaces"] = rcl_int_mod
    sys.modules["rcl_interfaces.msg"] = rcl_int_msg_mod

    sensor_mod = types.ModuleType("sensor_msgs")
    sensor_msg_mod = types.ModuleType("sensor_msgs.msg")

    class _JointState:
        def __init__(self):
            self.name = []
            self.position = []
            self.velocity = []
            self.effort = []

    sensor_msg_mod.JointState = _JointState
    sys.modules["sensor_msgs"] = sensor_mod
    sys.modules["sensor_msgs.msg"] = sensor_msg_mod

    std_mod = types.ModuleType("std_msgs")
    std_msg_mod = types.ModuleType("std_msgs.msg")

    class _Float64MultiArray:
        def __init__(self):
            self.data = []

    std_msg_mod.Float64MultiArray = _Float64MultiArray
    sys.modules["std_msgs"] = std_mod
    sys.modules["std_msgs.msg"] = std_msg_mod

    arm6_msgs_mod = types.ModuleType("arm6_msgs")
    arm6_msgs_srv_mod = types.ModuleType("arm6_msgs.srv")
    for srv in ("InitUsb2Can", "WriteUsb2Can", "ReadUsb2Can"):
        setattr(arm6_msgs_srv_mod, srv, type(srv, (), {}))
    sys.modules["arm6_msgs"] = arm6_msgs_mod
    sys.modules["arm6_msgs.srv"] = arm6_msgs_srv_mod

    ctrl_msgs_mod = types.ModuleType("control_msgs")
    ctrl_msgs_act_mod = types.ModuleType("control_msgs.action")

    class _FollowJointTrajectory:
        class Goal:
            def __init__(self):
                self.trajectory = types.SimpleNamespace(joint_names=[], points=[])

        class Result:
            SUCCESSFUL = 0

    ctrl_msgs_act_mod.FollowJointTrajectory = _FollowJointTrajectory
    sys.modules["control_msgs"] = ctrl_msgs_mod
    sys.modules["control_msgs.action"] = ctrl_msgs_act_mod

    traj_msgs_mod = types.ModuleType("trajectory_msgs")
    traj_msgs_msg_mod = types.ModuleType("trajectory_msgs.msg")

    class _JointTrajectoryPoint:
        def __init__(self):
            self.positions = []
            self.velocities = []
            self.time_from_start = None

    traj_msgs_msg_mod.JointTrajectoryPoint = _JointTrajectoryPoint
    sys.modules["trajectory_msgs"] = traj_msgs_mod
    sys.modules["trajectory_msgs.msg"] = traj_msgs_msg_mod

    ament_mod = types.ModuleType("ament_index_python")
    ament_pkg_mod = types.ModuleType("ament_index_python.packages")
    ament_pkg_mod.get_package_share_directory = lambda pkg: os.path.join(REPO_ROOT, "stack", pkg)
    sys.modules["ament_index_python"] = ament_mod
    sys.modules["ament_index_python.packages"] = ament_pkg_mod


_install_host_stubs()

usb2can_node = importlib.import_module("arm6_can.usb2can_node")
gravity_controller_node = importlib.import_module("arm6_dyn.gravity_controller_node")
home_position_client = importlib.import_module("arm6_can.home_position_client")


class _FakeReply:
    def __init__(self, motor_id: int, pos_turns: float, vel_turns_s: float = 0.0):
        self.id = motor_id
        self.source = motor_id
        self.values = {
            sys.modules["moteus"].Register.POSITION: pos_turns,
            sys.modules["moteus"].Register.VELOCITY: vel_turns_s,
            sys.modules["moteus"].Register.MODE: 10,
            sys.modules["moteus"].Register.FAULT: 0,
        }


class _FakeTransport:
    def __init__(self, reply_ids=None, positions=None, delay_s=0.0):
        self.reply_ids = list(reply_ids) if reply_ids is not None else [1, 2, 3, 4, 5, 6]
        self.positions = dict(positions or {})
        self.delay_s = delay_s
        self.sent_batches = []
        self.cycle_event = threading.Event()

    async def cycle(self, cmds):
        self.sent_batches.append(list(cmds))
        if self.delay_s > 0:
            await asyncio.sleep(self.delay_s)
        self.cycle_event.set()
        replies = []
        for c in cmds:
            mid = c["id"]
            if mid in self.reply_ids:
                replies.append(_FakeReply(mid, self.positions.get(mid, 0.1 * mid), 0.0))
        return replies


def _reset_ros_stubs(transport_factory=None, param_overrides=None):
    rclpy_mod = sys.modules["rclpy"]
    rclpy_mod._init_calls.clear()
    rclpy_mod._spin_nodes.clear()
    rclpy_mod._shutdown_calls = 0
    rclpy_mod._spin_hook = None
    rclpy_mod.node.Node._param_overrides = dict(param_overrides or {})
    sys.modules["moteus"]._transport_factory = transport_factory


class TestUsb2CanNode(unittest.TestCase):
    def tearDown(self):
        _reset_ros_stubs()

    def test_main_unpacks_config_kp_kd_base_and_ros_args(self):
        transport = _FakeTransport()
        _reset_ros_stubs(transport_factory=lambda: transport)
        rclpy_mod = sys.modules["rclpy"]

        usb2can_node.main([
            "--input-mode", "trap_traj",
            "--vel-limit", "0.55",
            "--accel-limit", "0.65",
            "--kp-des", "1600.0",
            "--kd-des", "18.0",
            "--config-kp-base", "800.0",
            "--config-kd-base", "8.0",
            "--max-torque", "4.2",
            "--grav-k2", "1.1",
            "--grav-k3", "0.25",
            "--ros-args", "-r", "__node:=u2c_host",
        ])

        self.assertEqual(rclpy_mod._init_calls, [["--ros-args", "-r", "__node:=u2c_host"]])
        self.assertEqual(len(rclpy_mod._spin_nodes), 1)
        node = rclpy_mod._spin_nodes[0]
        self.assertTrue(node.destroyed)
        self.assertEqual(rclpy_mod._shutdown_calls, 1)

        self.assertEqual(node.input_mode, usb2can_node.INPUT_MODE_TRAP_TRAJ)
        self.assertAlmostEqual(node.kp_nominal, 800.0)
        self.assertAlmostEqual(node.kd_nominal, 8.0)
        self.assertAlmostEqual(node.kp_des, 1600.0)
        self.assertAlmostEqual(node.kd_des, 18.0)
        self.assertFalse(node.cycle_log_enabled)
        self.assertEqual(node.cycle_log_path, "")

        worker = node.moteus_worker
        self.assertAlmostEqual(worker.kp_nominal, 800.0)
        self.assertAlmostEqual(worker.kd_nominal, 8.0)
        self.assertFalse(worker.cycle_log_enabled)
        self.assertEqual(worker.cycle_log_path, "")
        worker.thread.join(timeout=1.0)

    def test_main_defaults_without_cli_overrides(self):
        transport = _FakeTransport()
        _reset_ros_stubs(transport_factory=lambda: transport)
        rclpy_mod = sys.modules["rclpy"]

        usb2can_node.main([])

        self.assertEqual(len(rclpy_mod._spin_nodes), 1)
        node = rclpy_mod._spin_nodes[0]
        self.assertAlmostEqual(node.kp_nominal, usb2can_node.DEFAULT_KP_NOMINAL)
        self.assertAlmostEqual(node.kd_nominal, usb2can_node.DEFAULT_KD_NOMINAL)
        node.moteus_worker.thread.join(timeout=1.0)

    def test_cycle_log_params_create_csv_and_clean_shutdown(self):
        transport = _FakeTransport()
        with tempfile.TemporaryDirectory() as tmpdir:
            csv_path = os.path.join(tmpdir, "sub", "cycle.csv")
            _reset_ros_stubs(
                transport_factory=lambda: transport,
                param_overrides={"cycle_log_enabled": True, "cycle_log_path": csv_path},
            )
            node = usb2can_node.USB2CANNode()
            try:
                self.assertTrue(node.cycle_log_enabled)
                self.assertEqual(node.cycle_log_path, csv_path)
                self.assertTrue(node.moteus_worker.cycle_log_enabled)
                self.assertEqual(node.moteus_worker.cycle_log_path, csv_path)

                JointState = sys.modules["sensor_msgs.msg"].JointState
                js = JointState()
                js.name = ["Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6"]
                js.position = [0.2, 0.4, -0.2, 0.0, 0.0, 0.0]
                js.velocity = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0]
                js.effort = [0.5, 0.6, 0.0, 0.0, 0.0, 0.0]
                node.joint_state_callback(js)

                self.assertTrue(transport.cycle_event.wait(timeout=1.5))
                # Wait briefly for at least one command batch after hold init.
                deadline = threading.Event()
                deadline.wait(0.05)
            finally:
                node.on_shutdown()
                node.moteus_worker.thread.join(timeout=1.5)

            self.assertTrue(os.path.isfile(csv_path))
            with open(csv_path, newline="") as fh:
                rows = list(csv.DictReader(fh))
            self.assertGreaterEqual(len(rows), 1)
            self.assertIn("m1_pos", rows[0])
            self.assertIn("num_cmds", rows[0])

    def test_invalid_nominal_gains_rejected(self):
        _reset_ros_stubs(
            transport_factory=lambda: _FakeTransport(),
            param_overrides={"kp_nominal": 0.0},
        )
        with self.assertRaises(ValueError):
            usb2can_node.USB2CANNode()

    def test_worker_scaling_gravity_priority_and_joint_direction(self):
        _reset_ros_stubs(transport_factory=lambda: _FakeTransport())
        worker = usb2can_node.MoteusWorker(
            interface="socketcan",
            channel="can0",
            motor_ids=[1, 2, 3],
            vel_limit=0.4,
            accel_limit=0.4,
            kp_des=1800.0,
            kd_des=18.0,
            kp_nominal=900.0,
            kd_nominal=9.0,
            ff_torques={1: 0.2, 2: 9.9},
            grav_k2=1.5,
            grav_k3=0.4,
        )
        moteus_mod = sys.modules["moteus"]
        worker.controllers = {
            mid: moteus_mod.Controller(id=mid) for mid in (1, 2, 3)
        }
        worker.enable_all()
        worker.apply_joint_commands([
            (1, 0.1, 0.0, 0.3, None),
            (2, 0.0, 0.0, 0.0, None),
            (3, 0.25, 0.0, 0.0, None),
        ])
        cmds = {c["id"]: c for c in worker.pending_commands}
        self.assertAlmostEqual(cmds[1]["kp_scale"], 2.0)
        self.assertAlmostEqual(cmds[1]["kd_scale"], 2.0)
        self.assertAlmostEqual(cmds[1]["feedforward_torque"], 0.5)
        self.assertAlmostEqual(cmds[2]["feedforward_torque"], 1.5 * math.cos(0.0))
        self.assertAlmostEqual(cmds[3]["feedforward_torque"], 0.4 * math.cos(math.pi / 2.0))


class TestGravityControllerNode(unittest.TestCase):
    def tearDown(self):
        _reset_ros_stubs()

    def _default_args(self):
        return types.SimpleNamespace(
            mode="gravity",
            kp_des=400.0,
            kd_des=6.0,
            vel_limit=0.4,
            accel_limit=0.08,
        )

    def test_transport_failure_aborts_without_enabling_motors(self):
        def failing_transport():
            raise RuntimeError("CAN device busy")

        _reset_ros_stubs(transport_factory=failing_transport)
        enable_calls = 0
        orig_enable = gravity_controller_node.DynamicsMoteus.enable_all

        def spy_enable(self_w):
            nonlocal enable_calls
            enable_calls += 1
            return orig_enable(self_w)

        with mock.patch.object(gravity_controller_node.DynamicsMoteus, "enable_all", spy_enable):
            with mock.patch.object(sys, "argv", ["gravity_controller"]):
                rc = gravity_controller_node.main()
            self.assertNotEqual(rc, 0)
            self.assertEqual(enable_calls, 0)

            with self.assertRaises(RuntimeError):
                gravity_controller_node.GravityControllerNode(self._default_args())
            self.assertEqual(enable_calls, 0)

    def test_missing_joint_id_aborts_without_enabling_motors(self):
        transport = _FakeTransport(reply_ids=[1, 2, 3, 4, 5])  # Joint 6 missing
        _reset_ros_stubs(transport_factory=lambda: transport)
        enable_calls = 0
        orig_enable = gravity_controller_node.DynamicsMoteus.enable_all

        def spy_enable(self_w):
            nonlocal enable_calls
            enable_calls += 1
            return orig_enable(self_w)

        with mock.patch.object(gravity_controller_node.DynamicsMoteus, "enable_all", spy_enable):
            with mock.patch.object(sys, "argv", ["gravity_controller"]):
                rc = gravity_controller_node.main()
            self.assertNotEqual(rc, 0)
            self.assertEqual(enable_calls, 0)

            with self.assertRaises(RuntimeError):
                gravity_controller_node.GravityControllerNode(self._default_args())
            self.assertEqual(enable_calls, 0)

    def test_feedback_timeout_aborts_and_never_calls_enable_all(self):
        # Keep _shutdown_event unset while _feedback_ready.wait times out.
        transport = _FakeTransport(reply_ids=[1, 2, 3, 4, 5, 6], delay_s=0.2)
        _reset_ros_stubs(transport_factory=lambda: transport)
        enable_calls = 0
        orig_enable = gravity_controller_node.DynamicsMoteus.enable_all
        orig_wait = threading.Event.wait

        def spy_enable(self_w):
            nonlocal enable_calls
            enable_calls += 1
            return orig_enable(self_w)

        def fast_timeout_wait(self_ev, timeout=None):
            if timeout == 3.0:
                return False
            return orig_wait(self_ev, timeout=timeout)

        with mock.patch.object(gravity_controller_node.DynamicsMoteus, "enable_all", spy_enable):
            with mock.patch.object(threading.Event, "wait", fast_timeout_wait):
                with mock.patch.object(sys, "argv", ["gravity_controller"]):
                    rc = gravity_controller_node.main()
                self.assertNotEqual(rc, 0)
                self.assertEqual(enable_calls, 0)

                with self.assertRaises(RuntimeError):
                    gravity_controller_node.GravityControllerNode(self._default_args())
                self.assertEqual(enable_calls, 0)

    def test_valid_feedback_enables_and_tracks_initial_positions(self):
        turns = {1: 0.1, 2: 0.25, 3: -0.15, 4: 0.05, 5: 0.0, 6: 0.0}
        transport = _FakeTransport(reply_ids=[1, 2, 3, 4, 5, 6], positions=turns)
        _reset_ros_stubs(transport_factory=lambda: transport)

        node = gravity_controller_node.GravityControllerNode(self._default_args())
        try:
            self.assertTrue(node._moteus.enabled)
            # Motor 1 direction is inverted (-1); motors 2..6 are +1.
            self.assertAlmostEqual(node._hold_q[0], -0.1 * 2.0 * math.pi)
            self.assertAlmostEqual(node._hold_q[1], 0.25 * 2.0 * math.pi)
            node._ctrl_loop()
            self.assertEqual(len(node._moteus.pending_commands), 6)
            self.assertGreaterEqual(len(node._grav_pub.published), 1)
        finally:
            node.on_shutdown()


class TestHomePositionClient(unittest.TestCase):
    def test_parse_positions_and_duration_helpers(self):
        vals = home_position_client._parse_positions("0.1, -0.2; 0.3, 0, 0, 0", 6)
        self.assertEqual(len(vals), 6)
        self.assertAlmostEqual(vals[1], -0.2)

        with self.assertRaises(ValueError):
            home_position_client._parse_positions("0, 0, 0", 6)
        with self.assertRaises(ValueError):
            home_position_client._parse_positions([0.0, float("nan"), 0.0, 0.0, 0.0, 0.0], 6)

        dur = home_position_client._duration_msg(1.25)
        self.assertEqual(dur.sec, 1)
        self.assertEqual(dur.nanosec, 250000000)


if __name__ == "__main__":
    unittest.main(verbosity=2)

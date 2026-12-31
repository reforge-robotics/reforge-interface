"""Offline tests for the YAM Pro adapter. No CAN adapter, robot, or IMU is used.

Most tests use FakeI2rt, which copies the i2RT behaviour the adapter relies on.
The last group runs i2RT's real model and control loop, and is skipped when i2RT
is not installed.
"""

import argparse
import threading
import time

import numpy as np
import pytest

from reforge_core.calibration import run_helpers
from reforge_core.calibration import validate_robot_interface as qualification
from robot import robot_interface as yam

START = [0.1, 0.5, 0.6, -0.2, 0.3, -0.4]  # A different value for every joint.


class FakeI2rt:
    """Stand-in for i2RT's MotorChainRobot with instant, perfect motion."""

    def __init__(self, gripper=None, joints=START):
        self.pos = np.array([*joints, *([] if gripper is None else [gripper])])
        self.vel = np.arange(len(self.pos)) / 100
        self.eff = np.arange(len(self.pos)) + 1.0
        self.commands = []
        self.closed = 0
        self.dead = False
        self.moves = True
        self.dies_after = None  # Number of commands accepted before the loop dies.

    def num_dofs(self):
        return len(self.pos)

    def _raise_if_dead(self):
        if self.dead:
            raise RuntimeError("control loop died; create a new robot")

    def get_observations(self):
        # As in i2RT, a closed robot still returns its last reading.
        self._raise_if_dead()
        reading = {
            "joint_pos": self.pos[:6],
            "joint_vel": self.vel[:6],
            "joint_eff": self.eff[:6],
        }
        if len(self.pos) == 7:
            reading["gripper_pos"] = self.pos[6:]
        return reading

    def command_joint_pos(self, target):
        self._raise_if_dead()
        target = np.array(target, dtype=float)
        if target.shape != self.pos.shape or not np.all(np.isfinite(target)):
            raise ValueError("bad command")
        self.commands.append(target)
        if self.moves:
            self.pos = target
            self.vel = np.zeros_like(target)
        if self.dies_after is not None and len(self.commands) >= self.dies_after:
            self.dead = True

    def close(self):
        self.closed += 1


class FakeClock:
    """Replace the adapter's clock so that moves finish instantly."""

    def __init__(self):
        self.now = 0.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


def connect(vendor, **kwargs):
    return yam.RobotInterface(
        "can0",
        imu_comm_mode="virtual",
        gripper="no_gripper",
        vendor_factory=lambda channel, gripper: vendor,
        **kwargs,
    )


@pytest.fixture
def clock(monkeypatch):
    clock = FakeClock()
    monkeypatch.setattr(yam, "time", clock)
    return clock


@pytest.fixture
def vendor():
    return FakeI2rt()


@pytest.fixture
def arm(vendor, clock):
    return connect(vendor)


# --- Configuration ----------------------------------------------------------


def test_calibration_pose_values_describe_the_same_pose(arm):
    position, quaternion = arm.model.get_forward_kinematics(yam.FULL_STRETCH_JOINTS)
    assert np.allclose(position, yam.FULL_STRETCH_XYZ, atol=1e-6)
    assert np.allclose(quaternion, yam.FULL_STRETCH_QUAT, atol=1e-6)
    assert max(abs(position[:2])) == pytest.approx(0.640, abs=1e-3)


def test_model_has_the_six_arm_joints_in_order(arm):
    assert list(arm.model.joint_names) == [f"joint{n}" for n in range(1, 7)]


# --- Feedback ---------------------------------------------------------------


@pytest.mark.parametrize("gripper", [None, 0.7])
def test_joint_state_is_six_values_in_vendor_order_and_units(clock, gripper):
    q, qd, tau = connect(FakeI2rt(gripper)).get_joint_state()
    assert q == START  # Radians in, radians out, no sign change.
    assert qd == [0.0, 0.01, 0.02, 0.03, 0.04, 0.05]
    assert tau == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]


def test_tcp_pose_is_metres_then_xyzw_quaternion(arm, vendor):
    vendor.pos = np.array(yam.FULL_STRETCH_JOINTS)
    pose = arm.get_tcp_pose()
    assert np.allclose(pose[:3], yam.FULL_STRETCH_XYZ, atol=1e-6)
    # Rotate the tool Z axis using x, y, z, w. At this pose it points outward (+X).
    x, y, z, w = pose[3:]
    tool_z = [2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)]
    assert np.allclose(tool_z, [0.995, 0.0, -0.0998], atol=1e-3)


@pytest.mark.parametrize("bad", [[np.nan] * 6, [0.0] * 5])
def test_unusable_feedback_raises(arm, vendor, bad):
    vendor.pos = np.array(bad)
    with pytest.raises(RuntimeError, match="Unusable joint position"):
        arm.get_joint_state()


def test_closed_arm_does_not_return_its_last_reading(arm, vendor):
    arm.close()
    assert vendor.get_observations()  # i2RT itself still answers.
    with pytest.raises(RuntimeError, match="not connected"):
        arm.get_joint_state()


# --- Commands ---------------------------------------------------------------


def test_servo_target_reaches_i2rt_unchanged(arm, vendor):
    target = np.add(START, [0.01, -0.02, 0.03, -0.04, 0.05, -0.06])
    assert arm.command_servo_j(target) == 0
    assert np.array_equal(vendor.commands[-1], target)


def test_gripper_is_held_where_it_was(clock):
    vendor = FakeI2rt(gripper=0.7)
    arm = connect(vendor)
    arm.command_servo_j(START)
    arm.command_move_j(yam.FULL_STRETCH_JOINTS)
    assert {command[6] for command in vendor.commands} == {0.7}


@pytest.mark.parametrize("command", ["command_servo_j", "command_move_j"])
@pytest.mark.parametrize("bad", [[np.nan] * 6, [np.inf] * 6, [0.0] * 5, [0.0] * 7])
def test_malformed_targets_are_refused(arm, vendor, command, bad):
    with pytest.raises(ValueError, match="6 finite joint targets"):
        getattr(arm, command)(bad)
    assert vendor.commands == []


@pytest.mark.parametrize("command", ["command_servo_j", "command_move_j"])
@pytest.mark.parametrize("joint", range(6))
@pytest.mark.parametrize("side", [0, 1])
def test_targets_past_a_limit_are_refused_not_clipped(
    arm, vendor, command, joint, side
):
    target = list(START)
    target[joint] = arm.model.joint_limits[side][joint] + (-0.03, 0.03)[side]
    with pytest.raises(ValueError, match=f"joint{joint + 1} target"):
        getattr(arm, command)(target)
    assert vendor.commands == []


def test_move_accepts_a_resting_reading_just_past_a_limit(arm, vendor):
    arm.command_move_j([0.0, -0.01, -0.01, 0.0, 0.0, 0.0])
    assert np.array_equal(vendor.commands[-1], np.zeros(6))


def test_servo_refuses_a_large_jump(arm, vendor):
    with pytest.raises(ValueError, match="jumps"):
        arm.command_servo_j(np.add(START, [0.2, 0, 0, 0, 0, 0]))
    assert vendor.commands == []


def test_move_is_smooth_and_limited_in_speed(arm, vendor):
    assert arm.command_move_j(yam.FULL_STRETCH_JOINTS, speed=50) == 0
    path = np.array([START, *vendor.commands])
    speed = np.abs(np.diff(path, axis=0)).max(axis=1) * yam.ROBOT_MAX_FREQ
    assert speed.max() <= 0.5 * yam.MAX_MOVE_SPEED_RAD_S * 1.001
    assert speed[0] < 0.01 and speed[-1] < 0.01
    assert np.allclose(path[-1], yam.FULL_STRETCH_JOINTS)


def test_move_raises_when_the_arm_does_not_arrive(arm, vendor):
    vendor.moves = False
    with pytest.raises(RuntimeError, match="did not settle"):
        arm.command_move_j(np.add(START, 0.2))


def test_tcp_move_reaches_the_requested_pose(arm, vendor):
    # The grid pose used by the reference simulator preview.
    joints = [0.0, 2.3606, 2.4146, 1.5168, 0.0, 0.0]
    position, quaternion = arm.model.get_forward_kinematics(joints)
    assert arm.command_move_pose(quaternion, position) == 0
    assert np.allclose(arm.get_tcp_pose()[:3], position, atol=1e-3)
    assert abs(np.dot(arm.get_tcp_pose()[3:], quaternion)) > 0.99999


def test_unreachable_tcp_pose_raises_without_moving(arm, vendor):
    with pytest.raises(RuntimeError, match="No joint solution"):
        arm.command_move_pose([0.0, 0.0, 0.0, 1.0], [2.0, 0.0, 0.2])
    assert vendor.commands == []


# --- Streaming through the unchanged SDK path -------------------------------


def test_inherited_streaming_sends_every_target_on_time(vendor):
    arm = connect(vendor)
    times = np.arange(40) / 200
    path = np.array([np.add(START, 0.02 * np.sin(6 * t)) for t in times])
    sent = arm.command_joint_trajectory(times, path.tolist(), Ts=1 / 200)
    assert np.allclose(vendor.commands, path)
    stamps = np.array([stamp for stamp, _ in sent])
    assert stamps[-1] - stamps[0] == pytest.approx(times[-1], abs=0.05)


def test_loop_death_during_a_stream_stops_the_stream(vendor):
    arm = connect(vendor)
    vendor.dies_after = 5
    times = np.arange(40) / 200
    with pytest.raises(RuntimeError, match="control loop died"):
        arm.command_joint_trajectory(times, [START] * 40, Ts=1 / 200)
    assert len(vendor.commands) == 5
    for call in (arm.get_joint_state, arm.enter_servo_mode, arm.enter_position_mode):
        with pytest.raises(RuntimeError, match="control loop died"):
            call()


def test_recorder_reports_loop_death(vendor):
    arm = connect(vendor)
    arm.start_recording()
    time.sleep(0.05)
    vendor.dead = True
    time.sleep(0.05)
    status = arm.stop_recording()
    assert not status.ok
    assert "control loop died" in str(status)


# --- Connection and cleanup -------------------------------------------------


def test_gripper_setting_is_required_and_passed_on(monkeypatch, vendor):
    calls = []

    def factory(channel, gripper):
        calls.append((channel, gripper))
        return vendor

    monkeypatch.delenv(yam.GRIPPER_ENV, raising=False)
    with pytest.raises(ValueError, match=yam.GRIPPER_ENV):
        yam.RobotInterface("can1", imu_comm_mode="virtual", vendor_factory=factory)
    assert calls == []
    monkeypatch.setenv(yam.GRIPPER_ENV, "linear_4310")
    yam.RobotInterface("can1", imu_comm_mode="virtual", vendor_factory=factory)
    assert calls == [("can1", "linear_4310")]


def test_vendor_failure_is_reported():
    def factory(channel, gripper):
        raise OSError("No such device")

    with pytest.raises(RuntimeError, match="can0: No such device"):
        yam.RobotInterface(
            "can0",
            imu_comm_mode="virtual",
            gripper="no_gripper",
            vendor_factory=factory,
        )


@pytest.mark.parametrize("motors", [5, 8])
def test_wrong_motor_count_closes_the_vendor(vendor, motors):
    vendor.pos = np.zeros(motors)
    with pytest.raises(RuntimeError, match=f"{motors} motors"):
        connect(vendor)
    assert vendor.closed == 1


def test_bad_first_reading_closes_the_vendor(vendor):
    vendor.pos = np.full(6, np.nan)
    with pytest.raises(RuntimeError, match="Unusable"):
        connect(vendor)
    assert vendor.closed == 1


def test_bad_imu_setting_fails_before_the_motors_are_enabled():
    connected = []
    with pytest.raises(ValueError):
        yam.RobotInterface(
            "can0",
            imu_comm_mode="virtual",
            imu_record_mode="logging",
            gripper="no_gripper",
            vendor_factory=lambda *args: connected.append(args),
        )
    assert connected == []


def test_close_is_safe_twice_and_before_connecting(arm, vendor):
    arm.close()
    arm.close()
    assert vendor.closed == 1
    yam.RobotInterface.__new__(yam.RobotInterface).close()


def test_discarding_the_interface_closes_the_vendor(vendor):
    # The SDK qualification drops each interface this way and never calls close().
    arm = connect(vendor)
    qualification._release_robot_interface(arm)
    del arm
    assert vendor.closed == 1


def test_cli_session_closes_the_arm_when_the_command_fails(monkeypatch, vendor):
    monkeypatch.setenv(yam.GRIPPER_ENV, "no_gripper")
    original = yam.RobotInterface

    def build(**kwargs):
        return original(vendor_factory=lambda *_: vendor, **kwargs)

    session = yam.prepare_cli_session(argparse.Namespace(subsystem_id=None))
    with pytest.raises(KeyError):
        with session as (factory, model_path):
            assert model_path.is_file()
            monkeypatch.setattr(yam, "RobotInterface", build)
            factory(robot_ip="can0", imu_comm_mode="virtual", robot_id="demo")
            raise KeyError("command failed")
    assert vendor.closed == 1


def test_cli_accepts_a_usb_imu_and_port():
    session = yam.prepare_cli_session(argparse.Namespace(subsystem_id=None))
    with session as (factory, _):
        args = argparse.Namespace(
            imu_comm_mode="usb", imu_usb_port="/dev/ttyACM0", robot_ip="can0"
        )
        selected = run_helpers._capture_imu_kwargs(
            args=args, robot_interface_class=factory
        )
    assert selected["imu_comm_mode"] == "usb"
    assert selected["imu_usb_port"] == "/dev/ttyACM0"


def test_unsupported_features_say_so(arm):
    assert not arm.supports_teaching_mode()
    assert not arm.supports_flange_button()
    assert not arm.supports_close_gripper()
    for call in (
        arm.enter_teaching_mode,
        arm.read_flange_button_pressed,
        lambda: arm.gripper_closed(True),
        arm.read_motor_gains,
        lambda: arm.command_move_j(START, wait=False),
    ):
        with pytest.raises(NotImplementedError):
            call()


# --- Against the real i2RT code (skipped when i2RT is not installed) ---------


@pytest.fixture(scope="module")
def i2rt_utils():
    pytest.importorskip("i2rt")
    from i2rt.robots import utils

    return utils


def test_urdf_matches_the_i2rt_model(i2rt_utils):
    """Joint order, signs, limits, and quaternion order against i2RT's MuJoCo model."""
    import mujoco

    path = i2rt_utils.combine_arm_and_gripper_xml(
        i2rt_utils.ArmType.YAM_PRO, i2rt_utils.GripperType.NO_GRIPPER
    )
    vendor_model = mujoco.MjModel.from_xml_path(path)
    data = mujoco.MjData(vendor_model)
    model = connect(FakeI2rt()).model
    lower, upper = (np.asarray(limit) for limit in model.joint_limits)
    assert np.allclose(vendor_model.jnt_range[:6], np.column_stack([lower, upper]))

    random = np.random.default_rng(0)
    for _ in range(100):
        joints = random.uniform(lower, upper)
        data.qpos[:6] = joints
        mujoco.mj_forward(vendor_model, data)
        position, xyzw = model.get_forward_kinematics(joints)
        w, x, y, z = data.body("gripper").xquat  # MuJoCo puts w first.
        assert np.allclose(position, data.body("gripper").xpos, atol=1e-6)
        assert abs(np.dot(xyzw, [x, y, z, w])) == pytest.approx(1.0, abs=1e-9)


def simulated_i2rt(i2rt_utils, gripper_name):
    """Run i2RT's real MotorChainRobot on its simulated YAM Pro motors."""
    from i2rt.robots import get_robot
    from i2rt.robots.motor_chain_robot import MotorChainRobot
    from i2rt.robots.sim_motor_chain import SimMotorChain

    arm_type = i2rt_utils.ArmType.YAM_PRO
    gripper = i2rt_utils.GripperType.from_string_name(gripper_name)
    config = get_robot._load_arm_config(arm_type)
    path = i2rt_utils.combine_arm_and_gripper_xml(arm_type, gripper)
    chain = SimMotorChain(path, get_robot._yam_motor_list(arm_type, gripper))
    # The bare model has no rotor inertia, which makes position control unstable in
    # simulation. This value only steadies the test rig; it is not a YAM Pro value.
    chain.model.dof_armature[:] = 0.05
    chain.place(np.concatenate([START, np.zeros(chain.model.nq - 6)]))
    limits = get_robot._load_joint_limits_from_xml(
        arm_type.get_xml_path(), gripper.get_xml_path()
    )
    kp, kd, extra = config.kp, config.kd, {}
    if len(chain) == 7:
        gripper_kp, gripper_kd = gripper.get_motor_kp_kd(arm_type)
        kp, kd = np.append(kp, gripper_kp), np.append(kd, gripper_kd)
        extra = {
            "gripper_index": 6,
            "gripper_limits": chain.model.jnt_range[6].copy(),
            "gripper_type": gripper,
        }
    return MotorChainRobot(
        motor_chain=chain,
        xml_path=path,
        gravity_comp_factor=np.ones(len(chain)),
        joint_limits=limits[:6],
        kp=kp,
        kd=kd,
        grav_comp_kd=np.zeros(len(chain)),
        coulomb_friction=np.zeros(len(chain)),
        zero_gravity_mode=False,
        arm_type=arm_type,
        **extra,
    )


@pytest.mark.filterwarnings("ignore::pytest.PytestUnhandledThreadExceptionWarning")
@pytest.mark.parametrize("gripper", ["no_gripper", "linear_4310"])
def test_adapter_drives_the_real_i2rt_control_loop(i2rt_utils, gripper):
    vendor = simulated_i2rt(i2rt_utils, gripper)
    arm = connect(vendor)
    try:
        assert np.allclose(arm.get_joint_state()[0], START, atol=0.05)
        target = np.add(START, [0.1, 0.1, -0.1, 0.1, -0.1, 0.1])
        assert arm.command_move_j(target, speed=100) == 0
        assert np.allclose(arm.get_joint_state()[0], target, atol=0.05)
        assert arm.command_servo_j(target) == 0

        # A CAN failure inside i2RT must reach the caller through every call.
        def fail(*args, **kwargs):
            raise OSError("CAN bus failed")

        vendor.motor_chain.set_commands = fail
        vendor._server_thread.join(timeout=2)
        with pytest.raises(RuntimeError, match="control loop died"):
            arm.get_joint_state()
        with pytest.raises(RuntimeError, match="control loop died"):
            arm.command_servo_j(target)
    finally:
        arm.close()
    assert "robot_server" not in {thread.name for thread in threading.enumerate()}

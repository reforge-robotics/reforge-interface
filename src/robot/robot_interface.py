# src/robot/robot_interface.py
# Author: Reforge Robotics (Nosa Edoimioya)
# Description: Calibration interface for the I2RT YAM Pro (six arm axes over CAN).
# Version: 2.0

import argparse
import os
import time
import weakref
from collections.abc import Callable, Iterator, Mapping
from contextlib import ExitStack, contextmanager
from importlib.resources import as_file, files
from pathlib import Path
from typing import Any, Literal, Optional, Sequence

import numpy as np

from reforge_core.hw_interfaces.arm_client import ArmClient
from reforge_core.hw_interfaces.imu_recorder import ImuRecorder
from reforge_core.calibration.paths import (
    subsystem_path,
    validate_subsystem_identity,
)
from reforge_core.calibration.run_helpers import RobotInterfaceFactory

# How the two control loops fit together (details in urdf/yam-pro/README.md):
#   Reforge streams targets from the main thread through command_servo_j().
#   i2RT's own threads resend the newest target to the motors over CAN and
#   store the newest feedback. This adapter only writes targets and reads state.

INTEGRATION_ID = "yam-pro"
# Reforge supplies the lab capture name with --robot_id.
BOT_ID: dict[str | None, str] = {None: ""}
URDF_PATH = "urdf/yam-pro/yam_pro_shaper.urdf"
# 200 Hz matches the SDK's default calibration rate and is the fastest rate the
# Reforge IMU can stream. i2RT's CAN rate is not fixed, so check it in the lab.
ROBOT_MAX_FREQ = 200  # [Hz]

# Extended calibration pose. All three values describe the same pose: XYZ and
# QUAT are the URDF forward kinematics of JOINTS at the default TCP link, "gripper".
FULL_STRETCH_JOINTS = [0.0, 3.0, 2.9, 0.0, 0.0, 0.0]  # [rad]
FULL_STRETCH_XYZ = [0.640155, 0.000001, 0.174857]  # [m]
FULL_STRETCH_QUAT = [0.524365, -0.524365, 0.474386, -0.474386]  # [qx, qy, qz, qw]
FULL_STRETCH_POSE_OVERRIDE = None

# General constants
IS_DEGREES = False  # i2RT already uses radians, so nothing is converted.

# End effector fitted to the arm. i2RT needs it for gravity compensation and for
# the motor count, and may move the gripper while connecting. It has no default,
# because a wrong value makes the arm sag. See urdf/yam-pro/README.md.
GRIPPER_ENV = "YAM_PRO_GRIPPER"

# Point-to-point motion. i2RT has no speed limit of its own.
MAX_MOVE_SPEED_RAD_S = 1.0  # Peak joint speed at speed=100 [rad/s]
MOVE_SETTLE_TIMEOUT_S = 3.0  # Time allowed to arrive after the last target [s]
MOVE_TOLERANCE_RAD = 0.05  # Same joint tolerance as the SDK qualification [rad]
MOVE_SETTLED_SPEED_RAD_S = 0.1  # [rad/s]

# i2RT silently clips targets that pass a joint limit. Moves may overshoot by this
# much, because a resting arm can read slightly past a limit; servo targets may not.
MOVE_LIMIT_TOLERANCE_RAD = 0.02  # [rad]
SERVO_LIMIT_TOLERANCE_RAD = 1e-6  # Rounding only [rad]
MAX_SERVO_STEP_RAD = 0.1  # Largest accepted jump between two servo targets [rad]

# For a single-subsystem robot (e.g., single arm), keep None/None to preserve its existing paths
# and unscoped data. For multiple subsystems, set subsystem_id to the selected
# subsystem and subsystem_id_values to all supported IDs, for example
# ("left", "right"). Derive hardware, URDF/TCP, and local path choices from
# this one ID; do not add a second selector. Per-subsystem joint indices stay
# local to that subsystem. subsystem_path validates these declarations.
subsystem_id: str | None = None
subsystem_id_values: tuple[str, ...] | None = None
DEFAULT_SUBSYSTEM_ID = subsystem_id
# Keep this configured default stable while subsystem_id tracks the active choice.


def _configure_subsystem(selected_subsystem_id: str | None) -> None:
    """Validate and select the active subsystem for this module.

    Args:
        selected_subsystem_id: Configured default or CLI-selected identity.

    Raises:
        ValueError: If the identity is not in subsystem_id_values.
    """
    global subsystem_id

    validate_subsystem_identity(selected_subsystem_id, subsystem_id_values)
    subsystem_id = selected_subsystem_id


_configure_subsystem(DEFAULT_SUBSYSTEM_ID)  # Initialize direct/static callers.


def connect_i2rt(channel: str, gripper: str) -> Any:
    """Connect to a YAM Pro through i2RT, holding the pose it starts in.

    This is the only place that imports i2RT, so the simulator, the CLI help, and
    the tests (which pass their own ``vendor_factory``) run without it.

    Args:
        channel: SocketCAN interface name, for example ``can0``.
        gripper: i2RT gripper name, for example ``linear_4310`` or ``no_gripper``.

    Returns:
        A running i2RT ``MotorChainRobot``.
    """
    from i2rt.robots.get_robot import get_yam_robot
    from i2rt.robots.utils import ArmType, GripperType

    return get_yam_robot(
        channel=channel,
        arm_type=ArmType.YAM_PRO,  # i2RT defaults to the standard YAM.
        gripper_type=GripperType.from_string_name(gripper),
        zero_gravity_mode=False,  # i2RT defaults to letting the arm float.
    )


def _close_vendor(vendor: Any) -> None:
    """Close i2RT. The motors stop holding the arm shortly afterwards."""
    print("Closing YAM Pro: support the arm, it will stop holding its pose.")
    vendor.close()


@contextmanager
def prepare_cli_session(
    args: argparse.Namespace,
) -> Iterator[tuple[RobotInterfaceFactory, Path]]:
    """Configure one CLI subsystem and scope its model resources.

    Settings and the model path are prepared before the factory is yielded. The
    launcher runs its command during the yield; when it finishes or raises,
    ExitStack releases any package resources opened by this session.

    Args:
        args: Parsed CLI arguments from the robot launcher.

    Yields:
        A robot-interface factory and the model path used by the CLI command.
    """
    selected_subsystem_id = getattr(args, "subsystem_id", None)
    if selected_subsystem_id is None:
        selected_subsystem_id = DEFAULT_SUBSYSTEM_ID
    _configure_subsystem(selected_subsystem_id)
    RobotInterface.subsystem_id = subsystem_id

    with ExitStack() as resources:
        model_path = resources.enter_context(
            as_file(files("robot").joinpath(URDF_PATH))
        )

        # The SDK checks these parameter names to decide whether the
        # --imu-comm-mode and --imu-usb-port options are supported.
        def create_interface(
            robot_ip: str,
            *,
            ext_token: str = "",
            use_reforge_imu: bool = USE_REFORGE_IMU,
            imu_comm_mode: Literal["ble", "usb", "virtual"] = DEFAULT_IMU_COMM_MODE,
            imu_record_mode: Literal["streaming", "logging"] = DEFAULT_IMU_RECORD_MODE,
            imu_usb_port: str | None = None,
            **kwargs: Any,
        ) -> RobotInterface:
            """Connect one interface and close it when the CLI session ends."""
            interface = RobotInterface(
                robot_ip=robot_ip,
                ext_token=ext_token,
                use_reforge_imu=use_reforge_imu,
                imu_comm_mode=imu_comm_mode,
                imu_record_mode=imu_record_mode,
                imu_usb_port=imu_usb_port,
                urdf_path=model_path,
                **kwargs,
            )
            resources.callback(interface.close)
            return interface

        yield create_interface, model_path


DATA_LOCATION_PREFIX = str(
    subsystem_path("src/robot/data", subsystem_id, subsystem_id_values)
)
SIM_DATA_LOCATION_PREFIX = str(
    subsystem_path(
        Path(__file__).resolve().parent / "data" / "sim",
        subsystem_id,
        subsystem_id_values,
    )
)
DEFAULT_TCP_PAYLOAD = 0.0  # Extra mass beyond the URDF's gripper [kg]
TCP_LINK_NAME: str | None = None  # The SDK default resolves to "gripper".

MAX_ROBOT_JOINTS_BANDWIDTH = 5.0  # Scaffold default; not measured on this arm [Hz]

# IMU information. USB is the default because the ordinary calibrate command has no
# IMU option, and "virtual" would record zeros without any error.
USE_REFORGE_IMU = True
DEFAULT_IMU_COMM_MODE: Literal["ble", "usb", "virtual"] = "usb"
DEFAULT_IMU_RECORD_MODE: Literal["streaming", "logging"] = "streaming"
DEFAULT_IMU_RECORD_FREQUENCY_HZ = ROBOT_MAX_FREQ


class RobotInterface(ArmClient):
    """Drive the six arm axes of an I2RT YAM Pro for Shaper calibration.

    Joint order is ``joint1`` to ``joint6``, in radians, in both directions. A
    fitted gripper is held where it was at connection and is never actuated.

    Always call ``close()``. i2RT's threads keep Python alive until then.
    """

    subsystem_id: str | None = subsystem_id
    subsystem_id_values: tuple[str, ...] | None = subsystem_id_values

    # Class defaults, so close() is safe even before a connection exists.
    _close_once: weakref.finalize | None = None
    _last_target: np.ndarray | None = None  # Target i2RT is holding [rad].

    # Python captures defaults when __init__ is defined. If TCP links vary by
    # subsystem, use None and resolve the active link inside __init__.
    def __init__(
        self,
        robot_ip: str,
        local_ip: str = "",
        ext_token: str = "",
        api_token: str = "",
        robot_id: str | None = None,
        use_reforge_imu: bool = USE_REFORGE_IMU,
        imu_record_mode: Literal["streaming", "logging"] = DEFAULT_IMU_RECORD_MODE,
        imu_comm_mode: Literal["ble", "usb", "virtual"] = DEFAULT_IMU_COMM_MODE,
        imu_record_frequency_hz: float | int = DEFAULT_IMU_RECORD_FREQUENCY_HZ,
        imu_recorder: ImuRecorder | None = None,
        tcp_payload: float = DEFAULT_TCP_PAYLOAD,
        tcp_payload_com: Sequence[float] | None = None,
        tcp_link_name: str | None = TCP_LINK_NAME,
        urdf_path: str | Path | None = None,
        imu_usb_port: str | None = None,
        gripper: str | None = None,
        vendor_factory: Callable[[str, str], Any] = connect_i2rt,
    ) -> None:
        """Load the model, connect to the arm, and hold its current pose.

        Args:
            robot_ip: SocketCAN interface name, for example ``can0``.
            local_ip: Unused; accepted because the SDK passes it.
            ext_token: Unused; accepted because the SDK passes it.
            api_token: Reforge API token.
            robot_id: Reforge robot ID.
            use_reforge_imu: Whether to use the Reforge IMU.
            imu_record_mode: Reforge IMU acquisition mode.
            imu_comm_mode: Reforge IMU connection.
            imu_record_frequency_hz: Reforge IMU recording frequency [Hz].
            imu_recorder: Optional recorder used instead of the Reforge IMU.
            tcp_payload: Payload mass attached at the TCP [kg].
            tcp_payload_com: Optional payload center of mass in TCP coordinates [m].
            tcp_link_name: Optional URDF link to use as the default TCP frame.
            urdf_path: Optional filesystem path overriding the bundled model.
            imu_usb_port: Optional serial port of the Reforge IMU.
            gripper: i2RT gripper name. Defaults to ``YAM_PRO_GRIPPER``.
            vendor_factory: Creates the i2RT client; tests pass a fake here.

        Raises:
            ValueError: If the channel or the gripper setting is missing.
            RuntimeError: If connecting fails or the feedback is unusable.
        """
        if robot_ip == "sim":
            raise ValueError(
                "RobotInterface is hardware-only; construct simulator mode "
                "through reforge_core.calibration.run_helpers."
            )
        if not robot_ip.strip():
            raise ValueError("Pass the CAN interface name, for example can0.")
        gripper = gripper or os.environ.get(GRIPPER_ENV, "").strip()
        if not gripper:
            raise ValueError(
                f"Set {GRIPPER_ENV} to the fitted gripper, for example linear_4310 "
                "or no_gripper. Some grippers move while connecting."
            )

        super().__init__(
            name="I2RT YAM Pro", recording_data_frequency_hz=ROBOT_MAX_FREQ
        )

        self._held_gripper: list[float] = []
        self.gripper_used = False
        self.max_sampling_frequency_hz = ROBOT_MAX_FREQ
        self.data_folder_prefix = DATA_LOCATION_PREFIX
        self.servo_bandwidth_hz = MAX_ROBOT_JOINTS_BANDWIDTH
        self.calibration_start_joints = FULL_STRETCH_JOINTS
        self.calibration_start_quat = FULL_STRETCH_QUAT
        self.calibration_start_xyz = FULL_STRETCH_XYZ
        self.full_stretch_pose_override = FULL_STRETCH_POSE_OVERRIDE

        # Initialize URDF location
        self.module_dir = files("robot")
        if urdf_path is None:
            resource = self.module_dir.joinpath(URDF_PATH)
            with as_file(resource) as p:
                self._urdf_path = str(p)
        else:
            selected_path = Path(urdf_path).expanduser().resolve(strict=True)
            if not selected_path.is_file():
                raise FileNotFoundError(f"Robot URDF file not found: {selected_path}")
            self._urdf_path = str(selected_path)
        print(f"URDF Path: {self._urdf_path}")

        # Load robot model from URDF
        if not self.model_is_loaded:
            self.model = self.initialize_model_from_urdf(
                urdf_path=self.urdf_path,
                tcp_payload=tcp_payload,
                tcp_payload_com=tcp_payload_com,
                tcp_link_name=tcp_link_name,
            )
            # Use the model joint count as the ground truth for downstream
            # dynamics calls (the hardware may report extra fixed joints/grippers).
            self.num_joints = self.model.num_joints

        self.use_reforge_imu = use_reforge_imu

        self.reforge_api_token = api_token
        self.id = BOT_ID[subsystem_id] if robot_id is None else robot_id

        # Set up the IMU manager before connecting, so a bad IMU setting is
        # reported while the motors are still off. This opens no IMU connection.
        if not self.imu_manager_is_loaded:
            selected_imu_recorder = imu_recorder
            if selected_imu_recorder is None and not self.use_reforge_imu:
                selected_imu_recorder = self.create_robot_imu_recorder()
            self.use_reforge_imu = selected_imu_recorder is None
            self.arm_imu_manager = self.initialize_arm_imu_manager(
                arm_sample_time_s=1.0 / ROBOT_MAX_FREQ,
                imu_record_mode=imu_record_mode,
                imu_comm_mode=imu_comm_mode,
                imu_record_frequency_hz=imu_record_frequency_hz,
                imu_recorder=selected_imu_recorder,
                imu_usb_port=imu_usb_port,
            )

        try:
            self.robot = vendor_factory(robot_ip, gripper)
            # Runs once, on close() or when this object is discarded. The SDK
            # qualification discards interfaces without calling close().
            self._close_once = weakref.finalize(self, _close_vendor, self.robot)
            self._read_held_gripper()
            self._last_target = np.asarray(self._get_joint_positions())
            self.pose_length = len(self.get_tcp_pose())
        except BaseException as error:
            try:
                self.close()
            except Exception as close_error:
                error.add_note(f"Closing i2RT also failed: {close_error!r}")
            if not isinstance(error, Exception):
                raise
            raise RuntimeError(
                f"Could not connect to the YAM Pro on {robot_ip}: {error}"
            ) from error

    def close(self) -> None:
        """Stop i2RT and release the CAN bus. Safe to call more than once.

        The motors stop holding the arm shortly afterwards, so support it first.
        """
        self.robot = None
        self._last_target = None
        if self._close_once is not None:
            self._close_once()

    def _vendor(self) -> Any:
        """Return the open i2RT client, or raise when there is none.

        i2RT keeps returning its last reading after a normal close, so a closed
        interface must refuse reads itself.
        """
        if self.robot is None:
            raise RuntimeError("The YAM Pro is not connected.")
        return self.robot

    def _read_held_gripper(self) -> None:
        """Check the motor count and remember the gripper position to hold."""
        motors = int(self._vendor().num_dofs())
        if motors not in (self.num_joints, self.num_joints + 1):
            raise RuntimeError(
                f"i2RT reports {motors} motors; expected {self.num_joints}, "
                "or one more with a gripper."
            )
        if motors > self.num_joints:
            held = np.asarray(self._vendor().get_observations()["gripper_pos"], float)
            if held.shape != (1,) or not np.all(np.isfinite(held)):
                raise RuntimeError(f"Unusable gripper feedback from i2RT: {held!r}")
            self._held_gripper = held.tolist()

    def _checked_target(
        self, target_joints: Sequence[float] | np.ndarray, limit_tolerance_rad: float
    ) -> np.ndarray:
        """Return a finite six-joint target inside the joint limits [rad]."""
        target = np.array(target_joints, dtype=float)
        if target.shape != (self.num_joints,) or not np.all(np.isfinite(target)):
            raise ValueError(
                f"Expected {self.num_joints} finite joint targets [rad], "
                f"got {target_joints!r}."
            )
        lower, upper = (np.asarray(limit) for limit in self.model.joint_limits)
        outside = (target < lower - limit_tolerance_rad) | (
            target > upper + limit_tolerance_rad
        )
        if np.any(outside):
            joint = int(np.flatnonzero(outside)[0])
            raise ValueError(
                f"joint{joint + 1} target {target[joint]:.4f} rad is outside "
                f"[{lower[joint]:.4f}, {upper[joint]:.4f}] rad."
            )
        return np.clip(target, lower, upper)

    def _send(self, target: np.ndarray) -> None:
        """Hand one six-joint target to i2RT, which repeats it until the next."""
        self._vendor().command_joint_pos(np.array([*target, *self._held_gripper]))
        self._last_target = target

    def create_robot_imu_recorder(self) -> ImuRecorder:
        """Create the robot-native IMU adapter used when Reforge IMU is disabled.

        Robot integrations should override this method and return an
        `ImuRecorder` that converts SDK samples into `IMUState` values in SI
        units. The recorder must emit Unix epoch timestamps aligned with arm
        state timestamps, either because both originate from one controller
        clock or because `prepare()` estimates and applies their offset.

        Returns:
            `ImuRecorder` backed by the robot vendor's native IMU API.

        Raises:
            NotImplementedError: If this robot template has not implemented a
                native IMU adapter.
        """
        raise NotImplementedError(
            "use_reforge_imu=False requires RobotInterface."
            "create_robot_imu_recorder() to return a vendor-specific "
            "ImuRecorder."
        )

    @property
    def in_sim_mode(self) -> bool:
        """Return whether the interface is running in simulator mode.

        Returns:
            `bool` always false for the hardware adapter.
        """
        return False

    @property
    def urdf_path(self) -> str:
        """Return the absolute path to the URDF file.

        Returns:
            `str` path to the URDF file.
        """
        return self._urdf_path

    def command_move_j(
        self,
        target_joints: np.ndarray | list[float] | tuple[float, ...],
        *,
        speed: float = 50.0,
        wait: bool = True,
    ) -> int:
        """Move all joints together to a target and wait for arrival.

        i2RT applies any target at once and has no speed limit, so this sends a
        smooth path that starts from the previous target, with zero speed at
        both ends.

        Args:
            target_joints: Target joint positions [rad].
            speed: Percentage of ``MAX_MOVE_SPEED_RAD_S``, above 0 and up to 100.
            wait: Must be True.

        Returns:
            Zero on success.

        Raises:
            ValueError: If the target or the speed is invalid.
            NotImplementedError: If ``wait`` is False.
            RuntimeError: If i2RT stops or the arm does not arrive in time.
        """
        if not wait:
            raise NotImplementedError("YAM Pro moves always wait for arrival.")
        if not 0.0 < speed <= 100.0:
            raise ValueError(f"speed must be above 0 and at most 100, got {speed}.")
        target = self._checked_target(target_joints, MOVE_LIMIT_TOLERANCE_RAD)
        self._vendor()

        start = self._last_target
        assert start is not None  # Set for as long as the vendor is connected.
        # This path's peak speed is 1.875 times its average speed.
        peak_speed_rad_s = MAX_MOVE_SPEED_RAD_S * speed / 100.0
        duration_s = 1.875 * float(np.max(np.abs(target - start))) / peak_speed_rad_s
        steps = max(1, int(np.ceil(duration_s * ROBOT_MAX_FREQ)))
        began_s = time.monotonic()
        for step in range(1, steps + 1):
            x = step / steps
            blend = x**3 * (10.0 - 15.0 * x + 6.0 * x**2)
            self._send(start + blend * (target - start))
            time.sleep(max(0.0, began_s + step / ROBOT_MAX_FREQ - time.monotonic()))

        self._wait_until_arrived(target)
        return 0

    def _wait_until_arrived(self, target: np.ndarray) -> None:
        """Wait until the measured joints are at the target and nearly still."""
        deadline_s = time.monotonic() + MOVE_SETTLE_TIMEOUT_S
        while True:
            q, qd, _ = self.get_joint_state()
            error = np.abs(np.asarray(q) - target)
            if (
                np.max(error) <= MOVE_TOLERANCE_RAD
                and np.max(np.abs(qd)) <= MOVE_SETTLED_SPEED_RAD_S
            ):
                return
            if time.monotonic() >= deadline_s:
                joint = int(np.argmax(error))
                raise RuntimeError(
                    f"YAM Pro did not settle at its target: joint{joint + 1} is "
                    f"{error[joint]:.3f} rad away after {MOVE_SETTLE_TIMEOUT_S} s."
                )
            time.sleep(1.0 / ROBOT_MAX_FREQ)

    def command_move_pose(
        self,
        target_quat: np.ndarray | list[float],
        target_xyz: np.ndarray | list[float],
        *,
        speed: float = 50.0,
        wait: bool = True,
        locked_joints: Mapping[int, float] | None = None,
    ) -> int:
        """Solve for the joints that reach a TCP pose, then move to them.

        The path is straight in joint space, not in Cartesian space, and is not
        checked for collisions.

        Args:
            target_quat: Target orientation ``[qx, qy, qz, qw]`` in the base frame.
            target_xyz: Target position ``[x, y, z]`` in the base frame [m].
            speed: Speed percentage; see ``command_move_j``.
            wait: Must be True.
            locked_joints: Simulator-only; must be None.

        Returns:
            Zero on success.

        Raises:
            ValueError: If the pose is malformed.
            RuntimeError: If no joint solution is found. The arm does not move.
        """
        if locked_joints is not None:
            raise RuntimeError("locked_joints is only supported in simulator mode.")
        pose = np.array([*target_xyz, *target_quat], dtype=float)
        if len(target_xyz) != 3 or pose.shape != (7,) or not np.all(np.isfinite(pose)):
            raise ValueError("Expected a finite [x, y, z] and [qx, qy, qz, qw].")
        norm = float(np.linalg.norm(pose[3:]))
        if abs(norm - 1.0) > 5e-3:
            raise ValueError(f"Target quaternion must have unit length, got {norm}.")
        pose[3:] /= norm

        # The solver can miss a reachable pose from a poor starting point, so try
        # the extended pose too. It also returns its best miss, hence the report.
        for seed in (self._get_joint_positions(), FULL_STRETCH_JOINTS):
            joints, report = self.model.get_inverse_kinematics(
                target_pose=pose,
                initial_angles=np.asarray(seed, dtype=float),
                tol=1e-4,
                get_report=True,
            )
            if report.converged:
                return self.command_move_j(joints, speed=speed, wait=wait)
        raise RuntimeError(
            f"No joint solution found for TCP pose {pose.round(4).tolist()}; "
            "the arm was not moved."
        )

    def command_servo_j(
        self,
        target_joints: np.ndarray | list[float],
        *,
        wait: bool = False,
    ) -> int:
        """Send one streamed joint target and return without waiting.

        A target past a joint limit is refused, because i2RT would clip it and
        the recording would no longer match what the arm was told to do.

        Args:
            target_joints: Target joint positions [rad].
            wait: Must be False; the caller sets the stream timing.

        Returns:
            Zero when i2RT accepted the target.

        Raises:
            ValueError: If the target is invalid or jumps too far.
            RuntimeError: If i2RT's control loop has stopped.
        """
        if wait:
            raise NotImplementedError("Use command_move_j to wait for arrival.")
        target = self._checked_target(target_joints, SERVO_LIMIT_TOLERANCE_RAD)
        self._vendor()
        jump = float(np.max(np.abs(target - self._last_target)))
        if jump > MAX_SERVO_STEP_RAD:
            raise ValueError(
                f"Servo target jumps {jump:.3f} rad; the limit is "
                f"{MAX_SERVO_STEP_RAD} rad."
            )
        self._send(target)
        return 0

    def enter_position_mode(self) -> Optional[int | None]:
        """Confirm that i2RT is running. It has one mode for moves and streams."""
        self.get_joint_state()
        return 0

    def enter_servo_mode(self) -> Optional[int | None]:
        """Confirm that i2RT is running. It has one mode for moves and streams."""
        self.get_joint_state()
        return 0

    # Teaching mode, the flange button, and gripper motion are not supported. The
    # matching action methods are inherited and raise NotImplementedError.
    def supports_teaching_mode(self) -> bool:
        """Return False: hand guiding is not implemented."""
        return False

    def supports_flange_button(self) -> bool:
        """Return False: no flange button is read."""
        return False

    def supports_close_gripper(self) -> bool:
        """Return False: the gripper is held, never actuated."""
        return False

    def get_joint_state(self) -> tuple[list[float], list[float], list[float]]:
        """Return i2RT's newest reading for the six arm joints.

        Returns:
            Positions [rad], velocities [rad/s], and motor torque estimates [Nm].

        Raises:
            RuntimeError: If i2RT is closed or stopped, or the reading is unusable.
        """
        reading = self._vendor().get_observations()
        q, qd, tau = (
            np.asarray(reading[key], dtype=float)
            for key in ("joint_pos", "joint_vel", "joint_eff")
        )
        for name, values in (("position", q), ("velocity", qd), ("effort", tau)):
            if values.shape != (self.num_joints,) or not np.all(np.isfinite(values)):
                raise RuntimeError(f"Unusable joint {name} from i2RT: {values!r}")
        return q.tolist(), qd.tolist(), tau.tolist()

    def get_tcp_pose(self) -> list[float]:
        """Return the TCP pose computed from the measured joints and the URDF.

        Returns:
            ``[x, y, z, qx, qy, qz, qw]`` in the base frame, position in [m].
        """
        position, quaternion = self.model.get_forward_kinematics(
            self._get_joint_positions()
        )
        return [*np.asarray(position).tolist(), *np.asarray(quaternion).tolist()]

    def read_motor_gains(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Read proportional, integral, and derivative gains for each joint.

        Return gains in ``(p_gains, i_gains, d_gains)`` order. Each array must
        be one-dimensional with length ``self.num_joints``, in the same joint
        order as ``get_joint_state`` and motion commands. Gain units are
        controller-specific. For each unsupported gain family, return an
        all-NaN array (for example, all NaNs for I on a PD-only controller).
        This method is optional unless using the PD Tuner. PD Tuner support also
        requires the class attributes ``kp_limits`` and ``kd_limits``, which bound
        the tuner's gain search; an integration may also enforce them on writes.

        Returns:
            Per-joint proportional, integral, and derivative gains, in that
            order.

        Raises:
            NotImplementedError: If this optional PD Tuner method has not been
                implemented.
        """
        raise NotImplementedError(
            "RobotInterface.read_motor_gains() must be implemented "
            "when using the PD Tuner."
        )

    def write_motor_gains(
        self,
        p_gains: np.ndarray | None = None,
        i_gains: np.ndarray | None = None,
        d_gains: np.ndarray | None = None,
    ) -> None:
        """Write selected proportional, integral, and derivative gains.

        Each provided array must be one-dimensional with length
        ``self.num_joints``, in the same joint order as ``get_joint_state`` and
        motion commands. Gain units are controller-specific. Passing ``None``
        leaves that gain family unchanged; omitting all three arrays makes no
        gain changes. This method is optional unless using the PD Tuner. Persist
        every provided gain family durably across reconnections and process
        restarts. Every future motion command through this interface and every
        applicable controller mode must use the provided gains. Account for
        separate position and velocity paths or modes that use different gain
        sets; merely storing values without applying them to every applicable
        path does not fulfill this contract.

        Args:
            p_gains: Optional proportional-gain array, ordered by robot joint.
            i_gains: Optional integral-gain array, ordered by robot joint.
            d_gains: Optional derivative-gain array, ordered by robot joint.

        Raises:
            NotImplementedError: If this optional PD Tuner method has not been
                implemented.
        """
        raise NotImplementedError(
            "RobotInterface.write_motor_gains() must be implemented "
            "when using the PD Tuner."
        )

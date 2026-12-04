# src/robot/robot_interface.py
# Author: Reforge Robotics (Nosa Edoimioya)
# Description: Specific code to create calibration interface for any Python Robot.
# Version: 2.0


import argparse
import sys
import time
from collections.abc import Coroutine, Iterator, Mapping
from contextlib import ExitStack, contextmanager
from functools import wraps
from importlib.metadata import PackageNotFoundError, version
from importlib.resources import as_file, files
from pathlib import Path
from tempfile import TemporaryDirectory
from typing import (
    TYPE_CHECKING,
    Any,
    Callable,
    Concatenate,
    Literal,
    Optional,
    ParamSpec,
    Sequence,
    TypeVar,
    cast,
)

import numpy as np

# almond-axol requires Python 3.12+. On 3.11, asyncio.wait_for can swallow a
# task cancellation, so the SDK's motor telemetry loops never stop and
# disconnect()/enable() hang.
if sys.version_info < (3, 12):
    raise RuntimeError(
        "The Axol interface requires Python 3.12+ (almond-axol's minimum); "
        f"this is Python {sys.version.split()[0]}."
    )

# Almond SDK imports including async libraries
from almond_axol.constants import (
    ARM_JOINTS,
    CAN_LEFT,
    CAN_RIGHT,
    Joint,
    urdf_arm_joint_names,
)
from almond_axol.robot import Axol
from almond_axol.teleop.config import VRTeleopConfig
import asyncio
from concurrent.futures import Future
import threading

from reforge_core.hw_interfaces.arm_client import ArmClient
from reforge_core.hw_interfaces.imu_recorder import ImuRecorder
from reforge_core.calibration.paths import subsystem_path
from reforge_core.calibration.run_helpers import RobotInterfaceFactory
from reforge_core.util.runtime_urdf import build_selected_arm_urdf
from reforge_core.util.utility import rotation_matrix_to_quaternion  # {~.~}

if TYPE_CHECKING:
    from almond_axol.kinematics import KinematicsSolver

# This is Almond's only user-selected subsystem. Keep hardware selection,
# model geometry, calibration paths, and uploaded data aligned with this value.
subsystem_id: str = "left"
subsystem_id_values: tuple[str, ...] = ("left", "right")
left_used = subsystem_id == "left"

# ========== PER-ARM PARAMETERS =============
AXOL_SIDE = subsystem_id
AXOL_CAN_CHANNEL = CAN_LEFT if left_used else CAN_RIGHT
AXOL_SDK_ARM_ATTRIBUTE = AXOL_SIDE
AXOL_TCP_LINK = f"{AXOL_SIDE}_gripper"
AXOL_JOINT_NAMES = tuple(joint.value for joint in ARM_JOINTS)
AXOL_URDF_JOINT_NAMES = tuple(urdf_arm_joint_names(is_left=left_used))

INTEGRATION_ID = "almond_arm"
BOT_ID = ""
# Resolve the source bimanual and generated arm models from this adapter package.
# The upstream ox-cart model is the sole user-configured model. Runtime routes
# materialize one fixed-body/seven-joint view inside a scoped temporary folder.
URDF_PATH = "urdf/axol_ox_cart.urdf"
# Arm straight out from the original torso frame; the slight elbow bend keeps
# encoder noise away from the URDF's straight-arm limit.
RIGHT_FULL_STRETCH_JOINTS = [-np.pi / 2, 0.0, 0.0, -0.05, 0.0, 0.0, 0.0]
LEFT_FULL_STRETCH_JOINTS = [np.pi / 2, 0.0, 0.0, 0.05, 0.0, 0.0, 0.0]
FULL_STRETCH_JOINTS = (
    LEFT_FULL_STRETCH_JOINTS if left_used else RIGHT_FULL_STRETCH_JOINTS
)
# TCP pose of FULL_STRETCH_JOINTS in the upstream ox-cart world frame
# ([x, y, z], [qx, qy, qz, qw]).
FULL_STRETCH_XYZ = [0.71151, 0.19958 if left_used else -0.19958, 0.877453]
FULL_STRETCH_QUAT = (
    [0.512342, 0.512342, -0.487345, -0.487345]
    if left_used
    else [0.512341, 0.512344, -0.487344, -0.487346]
)
DEFAULT_TCP_PAYLOAD = 0.0

# ========== COMMON PARAMETERS ==============
ROBOT_MAX_FREQ = 240  # {~.~} [CHANGE TO ROBOT'S MAX SAMPLING FREQUENCY] in [Hz]
FULL_STRETCH_POSE_OVERRIDE = None  # {~.~} list of home pose (xyz and quaternion) to override additional height not in base height
AXOL_MAX_JOINT_SPEED = 2.0 * np.pi
AXOL_MAX_JOINT_ACCELERATION = 3.5 * 2.0 * np.pi
# Rest pose and return speed match `axol teleop`'s reset (0.63 rad/s average).
AXOL_REST_JOINTS = (
    VRTeleopConfig().rest_pose_left if left_used else VRTeleopConfig().rest_pose_right
).tolist()
AXOL_REST_SPEED_PERCENT = 15.0
AXOL_REST_TOLERANCE = 0.02  # [rad]

# Completion uses both fresh CAN feedback and a dwell, since the SDK has no
# settled acknowledgement. Gripper position is normalized; velocity is raw rad/s.
AXOL_GRIPPER_TIMEOUT_S = 10.0
AXOL_GRIPPER_SETTLE_S = 0.2
AXOL_GRIPPER_TELEMETRY_TIMEOUT_S = 0.25
AXOL_GRIPPER_POSITION_TOLERANCE = 0.02
AXOL_GRIPPER_VELOCITY_TOLERANCE_RAD_S = 0.05
AXOL_GRIPPER_CONTACT_TORQUE_FRACTION = 0.8
AXOL_GRIPPER_ARM_SPEED_TOLERANCE_RAD_S = 0.02
# Fraction of the gripper torque limit above which the motor is treated as holding
# a payload at connect. Needs hardware tuning.
AXOL_GRIPPER_HELD_TORQUE_FRACTION = 0.05

# General constants
IS_DEGREES = False  # {~.~} [CHANGE TO TRUE IF ROBOT USES DEGREES]
# Anchored to this package so data lands in src/robot/data/<date> from any working directory.
DATA_LOCATION_PREFIX = str(
    subsystem_path(
        Path(__file__).resolve().parent / "data",
        subsystem_id,
        subsystem_id_values,
    )
)
SIM_DATA_LOCATION_PREFIX = str(
    subsystem_path(
        Path(__file__).resolve().parent / "data" / "sim",
        subsystem_id,
        subsystem_id_values,
    )
)

_CommandParams = ParamSpec("_CommandParams")
_CommandResult = TypeVar("_CommandResult")


def _serialize_axol_command(
    method: Callable[Concatenate["RobotInterface", _CommandParams], _CommandResult],
) -> Callable[Concatenate["RobotInterface", _CommandParams], _CommandResult]:
    """Serialize synchronous adapter commands against gripper motion and close."""

    @wraps(method)
    def serialized(
        self: "RobotInterface",
        *args: _CommandParams.args,
        **kwargs: _CommandParams.kwargs,
    ) -> _CommandResult:
        with self._axol_gripper_lock:
            return method(self, *args, **kwargs)

    return serialized


def _wait_for_axol_future(future: Future[_CommandResult]) -> _CommandResult:
    """Wait for SDK work to finish before letting its caller release ownership."""
    try:
        return future.result()
    except KeyboardInterrupt:
        # Repeated interrupts must not let another command take ownership
        # while the submitted coroutine can still send a target.
        while not future.done():
            try:
                future.result()
            except KeyboardInterrupt:
                continue
            except Exception:
                break
        raise


def _input_confirm(prompt: str) -> bool:
    """Ask the operator a yes/no question on the console, defaulting to yes.

    Args:
        prompt: Question shown before the operator answers.

    Returns:
        True for Enter, `y`, or `yes`. Unavailable input, Ctrl-C, or any other
        answer is False.
    """
    try:
        answer = input(prompt)
    except (EOFError, KeyboardInterrupt):
        return False
    return answer.strip().lower() in {"", "y", "yes"}


MAX_ROBOT_JOINTS_BANDWIDTH = (
    3.0  # {~.~} Servo motor bandwidth. Leave as is if you don't know [Hz]
)

# {~.~} IMU information
USE_REFORGE_IMU = True
DEFAULT_IMU_COMM_MODE: Literal["ble", "usb", "virtual"] = "virtual"
DEFAULT_IMU_RECORD_MODE: Literal["streaming", "logging"] = "streaming"
DEFAULT_IMU_RECORD_FREQUENCY_HZ = ROBOT_MAX_FREQ


@contextmanager
def prepare_cli_session(
    args: argparse.Namespace,
) -> Iterator[tuple[RobotInterfaceFactory, Path]]:
    """Prepare Almond CLI resources and clean up interfaces created by dispatch.

    The selected simulator model is materialized with its referenced meshes
    in one hidden temporary directory. That directory remains alive through
    dispatch and interface cleanup. Callers supplying a simulator override
    prepare the selected-arm model themselves.

    Args:
        args: Parsed CLI arguments from the shared robot launcher.

    Yields:
        Live-interface factory and selected model filesystem path.
    """
    resource_stack = ExitStack()
    opened: list[RobotInterface] = []
    primary_error: BaseException | None = None
    try:
        package = files(__package__)
        urdf_directory = resource_stack.enter_context(as_file(package.joinpath("urdf")))
        source_path = urdf_directory / Path(URDF_PATH).name
        temporary_directory = Path(
            resource_stack.enter_context(
                TemporaryDirectory(prefix="almond-axol-model-")
            )
        )
        default_sim_urdf = build_selected_arm_urdf(
            source_path,
            temporary_directory / "default",
            active_joint_names=AXOL_URDF_JOINT_NAMES,
            tcp_link_name=AXOL_TCP_LINK,
        )

        def create_interface(**kwargs: Any) -> RobotInterface:
            """Create and track one successfully initialized Almond interface.

            Args:
                **kwargs: Constructor arguments supplied by the SDK route.

            Returns:
                The initialized interface.
            """
            interface = RobotInterface(**{**kwargs, "urdf_path": source_path})
            opened.append(interface)
            return interface

        yield create_interface, default_sim_urdf
    except BaseException as error:
        primary_error = error
        raise
    finally:
        cleanup_failure = primary_error
        cleanup_callbacks = [interface.close for interface in reversed(opened)]
        cleanup_callbacks.append(resource_stack.close)
        for cleanup in cleanup_callbacks:
            try:
                cleanup()
            except BaseException as error:
                if cleanup_failure is None:
                    cleanup_failure = error
                else:
                    cleanup_failure.add_note(f"Almond cleanup failed: {error}")
        if primary_error is None and cleanup_failure is not None:
            raise cleanup_failure


@contextmanager
def prepare_urdf_for_validation() -> Iterator[Path]:
    """Yield the hidden seven-joint model used by static/live qualification.

    `URDF_PATH` remains a package-relative source resource for configuration
    validation. Qualifications which need a filesystem path use this context
    manager so Dynamics and the live viewer see the exact selected-arm model.
    """
    with ExitStack() as resource_stack:
        package = files(__package__)
        urdf_directory = resource_stack.enter_context(as_file(package.joinpath("urdf")))
        source_path = urdf_directory / Path(URDF_PATH).name
        if not source_path.is_file():
            raise FileNotFoundError(f"Robot URDF resource not found: {URDF_PATH}")
        temporary_directory = Path(
            resource_stack.enter_context(
                TemporaryDirectory(prefix="almond-axol-validation-")
            )
        )
        yield build_selected_arm_urdf(
            source_path,
            temporary_directory,
            active_joint_names=AXOL_URDF_JOINT_NAMES,
            tcp_link_name=AXOL_TCP_LINK,
        )


class RobotInterface(ArmClient):
    """Provide a concrete robot implementation for system identification and calibration.

    Args:
        robot_ip: Live robot internet protocol address.
        tcp_payload: Optional payload of the robot for NN prediction of
            payload changes.
        tcp_payload_com: Optional 3x1 center of mass location of the
            payload, defined relative to the origin of the TCP [meters].
        local_ip: Local internet protocol address for networked setups.
        ext_token: Robot maker SDK credential, from ``REFORGE_EXT_TOKEN``.
        sdk_token: Deprecated alias of ``ext_token``, kept for old callers. Do not use in new code.
        robot_id: Identifier for the robot in the control stack.

    Side Effects:
        Loads the robot model from the configured Unified Robot Description Format file.
        Connects to the robot hardware.

    Raises:
        ValueError: If the simulator sentinel is passed to the hardware adapter.
        RuntimeError: If the robot connection fails or required telemetry is missing.
        ValueError: If reported joint counts do not match the loaded model.

    Preconditions:
        The robot software development kit is installed and the Unified Robot
        Description Format file path is valid.
    """

    subsystem_id: str | None = subsystem_id
    subsystem_id_values: tuple[str, ...] | None = subsystem_id_values
    allow_nonvertical_base_joint_axes = True
    # Enforced on writes and searched by the PD tuner; Kp floor > 0 (log-scale search).
    kp_limits: tuple[float, float] = (1.0, 500.0)
    kd_limits: tuple[float, float] = (0.0, 5.0)

    def __init__(
        self,
        robot_ip: str,
        local_ip: str = "",
        ext_token: str = "",
        api_token: str = "",
        robot_id: str = BOT_ID,
        use_reforge_imu: bool = USE_REFORGE_IMU,
        imu_record_mode: Literal["streaming", "logging"] = DEFAULT_IMU_RECORD_MODE,
        imu_comm_mode: Literal["ble", "usb", "virtual"] = DEFAULT_IMU_COMM_MODE,
        imu_record_frequency_hz: float | int = DEFAULT_IMU_RECORD_FREQUENCY_HZ,
        imu_recorder: ImuRecorder | None = None,
        tcp_payload: float = DEFAULT_TCP_PAYLOAD,
        tcp_payload_com: Sequence[float] | None = None,
        urdf_path: str | Path | None = None,
        sdk_token: str = "",
    ) -> None:
        """Initialize the robot interface and load the URDF model.

        Args:
            robot_ip: Live robot IP address.
            local_ip: Local machine IP address if required by the SDK.
            ext_token: Robot maker SDK credential, from ``REFORGE_EXT_TOKEN``.
            sdk_token: Deprecated alias of ``ext_token``, kept for old callers. Do not use in new code.
            api_token: Reforge API token.
            robot_id: Reforge robot ID (most cases) or SDK identifier used by the control stack.
            use_reforge_imu: Whether to use the built-in Reforge IMU backend
                when `imu_recorder` is not supplied.
            imu_record_mode: Reforge IMU acquisition backend used when
                `imu_recorder` is not supplied.
            imu_comm_mode: Reforge IMU communication backend used when
                `imu_recorder` is not supplied.
            imu_record_frequency_hz: Reforge IMU recording frequency [Hz] used
                when `imu_recorder` is not supplied.
            imu_recorder: Optional vendor-specific recorder supplied directly
                by an application or integration test.
            tcp_payload: Payload mass attached at the TCP [kg].
            tcp_payload_com: Optional payload center of mass in TCP coordinates [m].
            urdf_path: Optional filesystem path for the model. If omitted, the
                selected model is resolved from this adapter's package.

        Side Effects:
            Loads the URDF model and connects to robot hardware.

        Raises:
            ValueError: If the simulator sentinel is passed to the hardware adapter.
            RuntimeError: If the robot connection fails.
            FileNotFoundError: If the selected URDF file is missing.
            ValueError: If the selected model does not have seven joints or reported
                joint counts do not match the URDF.

        Preconditions:
            The URDF file is available and the SDK is installed.
        """
        if robot_ip == "sim":
            raise ValueError(
                "RobotInterface is hardware-only; construct simulator mode "
                "through reforge_core.calibration.run_helpers."
            )

        super().__init__(name="My Robot", recording_data_frequency_hz=ROBOT_MAX_FREQ)
        self.max_sampling_frequency_hz = ROBOT_MAX_FREQ
        self.data_folder_prefix = DATA_LOCATION_PREFIX
        self.servo_bandwidth_hz = MAX_ROBOT_JOINTS_BANDWIDTH
        selected_urdf_path = Path(urdf_path) if urdf_path is not None else None
        self.calibration_start_joints = FULL_STRETCH_JOINTS
        self.calibration_start_quat = FULL_STRETCH_QUAT
        self.calibration_start_xyz = FULL_STRETCH_XYZ
        self.full_stretch_pose_override = FULL_STRETCH_POSE_OVERRIDE

        # Keep package resources and the reduced URDF plus its referenced meshes
        # alive until close. Direct callers and CLI-created interfaces share the
        # same model transformation; the CLI simulator model has its own session.
        self._resource_stack = ExitStack()
        try:
            self.module_dir = files(__package__)
            if selected_urdf_path is not None:
                source_path = selected_urdf_path.expanduser().resolve()
            else:
                resource_directory = self.module_dir.joinpath("urdf")
                urdf_directory = self._resource_stack.enter_context(
                    as_file(resource_directory)
                )
                source_path = urdf_directory / Path(URDF_PATH).name
                if not source_path.is_file():
                    raise FileNotFoundError(
                        f"Robot URDF resource not found: {URDF_PATH}"
                    )
            if not source_path.is_file():
                raise FileNotFoundError(f"Robot URDF file not found: {source_path}")

            runtime_directory = Path(
                self._resource_stack.enter_context(
                    TemporaryDirectory(prefix="almond-axol-interface-")
                )
            )
            self._almond_solver: KinematicsSolver | None = None
            self._urdf_path = str(
                build_selected_arm_urdf(
                    source_path,
                    runtime_directory,
                    active_joint_names=AXOL_URDF_JOINT_NAMES,
                    tcp_link_name=AXOL_TCP_LINK,
                )
            )

            # Validate the selected model before opening a CAN connection.
            if not self.model_is_loaded:
                self.model = self.initialize_model_from_urdf(
                    urdf_path=self.urdf_path,
                    tcp_payload=tcp_payload,
                    tcp_payload_com=tcp_payload_com,
                    tcp_link_name=AXOL_TCP_LINK,
                )
                self.num_joints = self.model.num_joints
            if self.num_joints != len(ARM_JOINTS):
                raise ValueError(
                    f"Selected arm URDF has {self.num_joints} joints; expected {len(ARM_JOINTS)}."
                )
        except BaseException as error:
            try:
                self._resource_stack.close()
            except BaseException as cleanup_error:
                error.add_note(f"URDF resource cleanup failed: {cleanup_error}")
            raise

        self.use_reforge_imu = use_reforge_imu
        self.robot: Axol | None = None
        self._axol_loop: asyncio.AbstractEventLoop | None = None
        self._axol_thread: threading.Thread | None = None

        # define axol states - motion, teaching, P2P
        self._axol_motion_enabled = False
        self._axol_pd_epoch = object()
        # Set before the first gripper motion, or at bring-up when the gripper is
        # found holding a payload; a used gripper may hold a payload at shutdown.
        self.gripper_used = False
        # Operator consent before shutdown opens the gripper. Must return a bool; only
        # an exact True consents. Replace this attribute to route the question through
        # another UI or API.
        self.confirm_gripper_release: Callable[[str], bool] = _input_confirm
        # Normalized opening (1.0 open, 0.0 closed). Arm commands carry this value in
        # the gripper slot until gripper_closed changes it.
        self._axol_gripper_target = 1.0
        self._axol_gripper_lock = threading.RLock()
        self._axol_disconnect_pending = False
        self._axol_close_pending = False

        self._axol_teaching_future: Future[None] | None = None  # {~.~}
        self._axol_teaching_stop = threading.Event()  # {~.~}

        self._axol_move_future: Future[None] | None = None  # {~.~}
        self._axol_move_active = False

        # Reforge API and robot ID token is needed for "joint_tracker" product
        # Add it in the CLI with `--identify`
        self.reforge_api_token = api_token
        try:
            # The gripper joins the selected session so enable() calibrates it.
            joints = (*ARM_JOINTS, Joint.GRIPPER)
            # Instantiate live robot mode.
            self.robot = Axol(
                left_channel=AXOL_CAN_CHANNEL if left_used else None,
                right_channel=None if left_used else AXOL_CAN_CHANNEL,
                left_joints=joints if left_used else None,
                right_joints=None if left_used else joints,
                loop_hz=ROBOT_MAX_FREQ,
                max_vel=AXOL_MAX_JOINT_SPEED,
                max_accel=AXOL_MAX_JOINT_ACCELERATION,
            )
            self._axol_loop = asyncio.new_event_loop()
            self._axol_thread = threading.Thread(
                target=self._axol_loop.run_forever,
                name="axol-event-loop",
                daemon=True,
            )
            self._axol_thread.start()

            self._run_axol(self.robot.connect())
            self._run_axol(self.robot.start_telemetry(ROBOT_MAX_FREQ, torque=True))
            self._run_axol(self.robot.wait_for_telemetry())
            active_arm = self.robot.left if left_used else self.robot.right
            inactive_arm = self.robot.right if left_used else self.robot.left
            if active_arm is None or inactive_arm is not None:
                raise RuntimeError("Axol did not isolate the selected arm.")

            self.id = robot_id
            # enable() below calibrates the gripper, so reject a missing motor or
            # unusable limits before any jaw motion.
            if Joint.GRIPPER not in active_arm.motors:
                raise RuntimeError(
                    f"The configured {AXOL_SIDE} Axol arm has no gripper."
                )
            grip = active_arm._arm_config.gripper
            if not all(
                np.isfinite(x) and x > 0 for x in (grip.max_speed, grip.torque_limit)
            ):
                raise RuntimeError(
                    "Axol gripper speed and torque limits must be positive and finite."
                )
            self.pose_length = 7

            # enable position mode but do not move
            # this unlocks telemetry so we can call get_joint_state()
            self.enter_position_mode()

        except BaseException as error:
            self._cleanup_axol_after_error(error)
            if isinstance(error, Exception):
                raise RuntimeError(
                    f"Error getting {robot_ip} operational: {error}"
                ) from error
            raise

        try:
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
                )
        except BaseException as error:
            self._cleanup_axol_after_error(error)
            raise

    def _cleanup_axol_after_error(self, error: BaseException) -> None:
        try:
            self.close()
        except BaseException as cleanup_error:
            error.add_note(f"Axol cleanup failed: {cleanup_error}")

    def _run_axol(
        self, coroutine: Coroutine[Any, Any, _CommandResult]
    ) -> _CommandResult:
        """Run an SDK coroutine on the persistent Axol event loop."""
        if self._axol_loop is None:
            coroutine.close()
            raise RuntimeError("Axol event loop is not initialized.")
        # Submit one synchronous SDK call to the persistent Axol loop.
        return _wait_for_axol_future(
            asyncio.run_coroutine_threadsafe(coroutine, self._axol_loop)
        )

    # Axol point-to-point helpers.
    async def _axol_joint_move(self, robot: Axol, trajectory: np.ndarray) -> None:
        """Stream seven arm targets while preserving the selected gripper target.

        Args:
            robot: SDK session that owned the arm when the move was planned.
            trajectory: Arm joint positions shaped `(N, 7)` [rad].

        Raises:
            RuntimeError: If the controller faults or goes limp during the move.
        """
        period_s = 1.0 / ROBOT_MAX_FREQ
        loop = asyncio.get_running_loop()
        for target in trajectory:
            started_s = loop.time()
            command = np.zeros(8, dtype=np.float32)
            command[: len(ARM_JOINTS)] = target
            command[-1] = self._axol_gripper_target
            await self._send_axol_target(robot, command)
            if robot.fault is not None:
                raise RuntimeError(f"Axol realtime core faulted: {robot.fault}")
            if robot.limp is not None:
                raise RuntimeError(f"Axol realtime core is limp: {robot.limp}")
            await asyncio.sleep(max(0.0, period_s - (loop.time() - started_s)))

    def _wait_for_axol_move(self) -> None:
        future = self._axol_move_future
        if future is None:
            return
        try:
            _wait_for_axol_future(future)
        finally:
            if future.done() and self._axol_move_future is future:
                self._axol_move_future = None

    @staticmethod
    def _validate_move_speed(speed: float) -> float:
        try:
            speed_percent = float(speed)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("Axol move speed must be numeric.") from exc
        if not np.isfinite(speed_percent) or not 0.0 < speed_percent <= 100.0:
            raise ValueError("Axol move speed must be in (0, 100].")
        return speed_percent / 100.0

    @_serialize_axol_command
    def _submit_axol_trajectory(
        self, robot: Axol, trajectory: Sequence[Sequence[float]], wait: bool
    ) -> None:
        arm_trajectory = self._validate_axol_trajectory(trajectory)
        if self._axol_loop is None:
            raise RuntimeError("Axol event loop is not initialized.")
        self._check_axol_arm_commands()
        self._wait_for_axol_move()
        self._axol_move_active = True
        try:
            self._run_axol(self._axol_joint_move(robot, arm_trajectory[:1]))
            self._axol_move_future = asyncio.run_coroutine_threadsafe(
                self._axol_joint_move(robot, arm_trajectory[1:]), self._axol_loop
            )
        finally:
            self._axol_move_active = False
        if wait:
            self._wait_for_axol_move()

    @staticmethod
    def _validate_axol_trajectory(
        trajectory: Sequence[Sequence[float]] | np.ndarray,
    ) -> np.ndarray:
        """Validate an Almond command trajectory before any motion submission.

        Args:
            trajectory: Candidate arm trajectory shaped `(N, 7)` [rad].

        Returns:
            A finite, nonempty trajectory in the SDK's float32 format.

        Raises:
            RuntimeError: If dimensions, length, or values are invalid.
        """
        arm_trajectory = np.asarray(trajectory, dtype=np.float32)
        if arm_trajectory.ndim != 2 or arm_trajectory.shape[1] != len(ARM_JOINTS):
            raise RuntimeError("Axol planner returned an invalid arm trajectory.")
        if arm_trajectory.shape[0] == 0:
            raise RuntimeError("Axol planner returned an empty arm trajectory.")
        if not np.all(np.isfinite(arm_trajectory)):
            raise RuntimeError("Axol planner returned a non-finite arm trajectory.")
        return arm_trajectory

    # Axol teaching helpers.
    async def _axol_teaching_loop(self, robot: Axol) -> None:
        """Stream gravity compensation without weakening a commanded grasp.

        Args:
            robot: SDK session owning the selected arm.

        Raises:
            RuntimeError: If another operation or controller fault interrupts teaching.
        """
        period_s = 1.0 / ROBOT_MAX_FREQ
        loop = asyncio.get_running_loop()
        while not self._axol_teaching_stop.is_set():
            started_s = loop.time()
            if robot.fault is not None or robot.limp is not None:
                raise RuntimeError(f"Axol cannot teach: {robot.fault or robot.limp}")
            gripper_targets = (
                (self._axol_gripper_target, None)
                if left_used
                else (None, self._axol_gripper_target)
            )
            await robot.gravity_compensate(kd=0.5, gripper_targets=gripper_targets)
            await asyncio.sleep(max(0.0, period_s - (loop.time() - started_s)))

    def _stop_axol_teaching(self) -> bool:
        future = self._axol_teaching_future
        if future is None:
            return False
        self._axol_teaching_stop.set()
        try:
            _wait_for_axol_future(future)
        finally:
            if future.done() and self._axol_teaching_future is future:
                self._axol_teaching_future = None
        return True

    def _get_joint_positions(self) -> list[float]:
        if self.robot is None:
            raise RuntimeError("Axol robot is not initialized.")
        arm = self.robot.left if left_used else self.robot.right
        if arm is None:
            raise RuntimeError(f"No {AXOL_SIDE} Axol arm is available.")
        return np.asarray(arm.positions, dtype=float)[: self.num_joints].tolist()

    def _get_almond_solver(self) -> "KinematicsSolver":
        """Return the cached collision-aware solver for Almond's bundled Ox Cart."""
        if self._almond_solver is None:
            from almond_axol.kinematics import KinematicsConfig, KinematicsSolver

            self._almond_solver = KinematicsSolver(
                KinematicsConfig(robot_model="ox_cart", self_collision=True)
            )
        return self._almond_solver

    def _check_axol_arm_commands(self) -> None:
        """Reject arm commands while Axol CAN ownership is uncertain after close."""
        if self._axol_disconnect_pending:
            raise RuntimeError("Axol CAN ownership is uncertain. Retry close().")

    async def _send_axol_target(self, robot: Axol, command: np.ndarray) -> None:
        """Reject faulted or limp control before issuing a target on the SDK loop.

        Args:
            robot: SDK session owning the selected arm.
            command: Arm angles [rad] and normalized gripper opening.
        """
        if robot.fault is not None or robot.limp is not None:
            raise RuntimeError(
                f"Axol cannot send a target: {robot.fault or robot.limp}"
            )
        await robot.motion_control(**{AXOL_SDK_ARM_ATTRIBUTE: command})

    async def _axol_stationary_positions(self, robot: Axol) -> np.ndarray:
        """Get the SDK hold target from a stationary arm with fresh feedback.

        Args:
            robot: The SDK session owning the selected arm.

        Returns:
            Seven arm angles [rad] and the normalized gripper opening.
        """
        if robot.fault is not None or robot.limp is not None:
            raise RuntimeError(
                f"Axol cannot operate the gripper: {robot.fault or robot.limp}"
            )
        arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE)
        velocities = (await robot.get_velocities())[0 if left_used else 1]
        age_s = time.time() - np.array([arm.motors[j].feedback_ts for j in ARM_JOINTS])
        command = np.array(arm.positions, dtype=np.float32)
        if not (
            velocities is not None
            and np.all(
                np.abs(velocities[: len(ARM_JOINTS)])
                <= AXOL_GRIPPER_ARM_SPEED_TOLERANCE_RAD_S
            )
            and np.all((0.0 <= age_s) & (age_s <= AXOL_GRIPPER_TELEMETRY_TIMEOUT_S))
            and np.all(np.isfinite(command))
        ):
            raise RuntimeError(
                "Axol gripper control requires a stationary arm with fresh feedback."
            )
        return command

    async def _axol_connect_gripper_state(self, robot: Axol) -> tuple[float, float]:
        """Read the gripper opening and torque from telemetry newer than enable().

        Args:
            robot: The SDK session whose enable() has just returned.

        Returns:
            Normalized gripper opening and absolute gripper torque [Nm].

        Raises:
            RuntimeError: If no post-enable telemetry arrives before the telemetry
                timeout or the feedback is non-finite.
        """
        arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE)
        motor = arm.motors[Joint.GRIPPER]
        loop = asyncio.get_running_loop()
        enabled_s = time.time()
        deadline_s = loop.time() + AXOL_GRIPPER_TELEMETRY_TIMEOUT_S
        while motor.feedback_ts <= enabled_s:
            if loop.time() >= deadline_s:
                raise RuntimeError("Axol gripper telemetry is stale or unavailable.")
            await asyncio.sleep(1.0 / ROBOT_MAX_FREQ)
        opening, torque = float(arm.positions[-1]), abs(float(motor.torque))
        if not np.all(np.isfinite((opening, torque))):
            raise RuntimeError("Axol gripper feedback is non-finite.")
        return opening, torque

    async def _axol_gripper_move(self, closed: bool) -> None:
        """Hold the arm while the gripper settles at an endpoint or on contact.

        Args:
            closed: Whether to close under the SDK torque limit or fully open.

        Raises:
            RuntimeError: If control or feedback is unsafe.
            TimeoutError: If the jaws do not settle before the deadline.
        """
        robot = self._require_connected_arm()
        command = await self._axol_stationary_positions(robot)
        arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE)
        motor = arm.motors[Joint.GRIPPER]
        threshold_nm = (
            AXOL_GRIPPER_CONTACT_TORQUE_FRACTION * arm._arm_config.gripper.torque_limit
        )
        command[-1] = self._axol_gripper_target = 0.0 if closed else 1.0
        loop = asyncio.get_running_loop()
        deadline_s = loop.time() + AXOL_GRIPPER_TIMEOUT_S
        last_sample_s = time.time()
        settled_since_s: tuple[float, float] | None = None
        while loop.time() < deadline_s:
            await self._send_axol_target(robot, command)
            sample_s = motor.feedback_ts
            if not 0.0 <= time.time() - sample_s <= AXOL_GRIPPER_TELEMETRY_TIMEOUT_S:
                raise RuntimeError("Axol gripper telemetry is stale or unavailable.")
            if sample_s > last_sample_s:
                last_sample_s = sample_s
                opening, speed, torque = arm.positions[-1], motor.velocity, motor.torque
                if not np.all(np.isfinite((opening, speed, torque))):
                    raise RuntimeError("Axol gripper feedback is non-finite.")
                endpoint = abs(opening - command[-1]) <= AXOL_GRIPPER_POSITION_TOLERANCE
                contact = closed and torque * arm._close_direction >= threshold_nm
                if abs(speed) > AXOL_GRIPPER_VELOCITY_TOLERANCE_RAD_S or not (
                    endpoint or contact
                ):
                    settled_since_s = None
                elif settled_since_s is None:
                    settled_since_s = (sample_s, loop.time())
                elif (
                    min(sample_s - settled_since_s[0], loop.time() - settled_since_s[1])
                    >= AXOL_GRIPPER_SETTLE_S
                ):
                    if robot.fault is None and robot.limp is None:
                        return
            await asyncio.sleep(1.0 / ROBOT_MAX_FREQ)
        raise TimeoutError("Axol gripper did not finish before the motion timeout.")

    def supports_close_gripper(self) -> bool:
        """Return whether an Axol session is connected to command the gripper.

        Returns:
            `bool` true while the selected arm session is open.
        """
        return self.robot is not None

    def gripper_closed(self, closed: bool) -> None:
        """Move the gripper and wait for it to settle.

        Bring-up calibrates the gripper with empty jaws, which leaves it open when
        calibration succeeds.

        Args:
            closed: True closes to a stop or payload. False fully opens.

        Raises:
            TypeError: If closed is not a bool.
            RuntimeError: If the arm is busy, shutdown is pending, or feedback is unsafe.
            TimeoutError: If the gripper fails to settle before the deadline.
        """
        if type(closed) is not bool:
            raise TypeError("Axol gripper closed must be a bool.")
        if not self._axol_gripper_lock.acquire(blocking=False):
            raise RuntimeError("Axol command active; cannot start a gripper operation.")
        try:
            self._require_connected_arm()
            if self._axol_close_pending:
                raise RuntimeError("Axol shutdown is pending. Retry close().")
            if any(
                future and not future.done()
                for future in (self._axol_move_future, self._axol_teaching_future)
            ):
                raise RuntimeError("Stop Axol arm motion before using the gripper.")
            # Mark use before motion: a timed-out or faulted move may still hold a payload.
            self.gripper_used = True
            self._run_axol(self._axol_gripper_move(closed))
        finally:
            self._axol_gripper_lock.release()

    def _return_to_rest(self) -> bool:
        """Move the active arm to its rest pose; return whether it got there."""
        robot = self.robot
        if robot is None or robot.fault is not None or robot.limp is not None:
            return False
        rest = np.asarray(AXOL_REST_JOINTS, dtype=float)
        current = np.asarray(self._get_joint_positions(), dtype=float)
        if np.max(np.abs(current - rest)) > AXOL_REST_TOLERANCE:
            print("Returning the Axol arm to rest before disabling ...")
            self.command_move_j(rest, speed=AXOL_REST_SPEED_PERCENT, wait=True)
            current = np.asarray(self._get_joint_positions(), dtype=float)
        return bool(np.max(np.abs(current - rest)) <= 2.0 * AXOL_REST_TOLERANCE)

    def close(self) -> None:
        """Close the Axol session and release owned model resources.

        Hardware cleanup returns the arm to rest before disabling torque when
        motion was enabled. After gripper use, opening and disabling require an
        affirmative operator response. Refusal or failure releases CAN while
        preserving motor torque; an uncertain CAN release retains the session and
        event loop so close can be retried. Model resources are always released.

        Raises:
            RuntimeError: If release is refused or cannot safely be completed.
            BaseException: Hardware or cleanup failures propagate after preserving
                torque wherever the SDK still permits it.
        """
        close_error: BaseException | None = None
        try:
            with self._axol_gripper_lock:
                self._close_axol()
        except BaseException as error:
            close_error = error
            raise
        finally:
            try:
                self._resource_stack.close()
            except BaseException as cleanup_error:
                if close_error is None:
                    raise
                close_error.add_note(f"URDF resource cleanup failed: {cleanup_error}")

    def _close_axol(self) -> None:
        """Park and release with consent, or disconnect preserving motor torque."""
        robot = self.robot
        if robot is None:
            return
        error: BaseException | None = None
        disabled = False
        try:
            for stop in (self._wait_for_axol_move, self._stop_axol_teaching):
                try:
                    stop()
                except Exception as stream_error:
                    error = stream_error
            self.stop_recording()
            if error is not None:
                raise error
            faulted = robot.fault is not None or robot.limp is not None
            can_disable = (
                self._axol_motion_enabled
                and not self._axol_disconnect_pending
                and not faulted
            )
            if can_disable:
                try:
                    can_disable = self._return_to_rest()
                except Exception as rest_error:
                    if self.gripper_used:
                        raise
                    print(f"Axol return to rest failed: {rest_error}")
                    can_disable = False
                if not can_disable:
                    print(
                        "Axol did not reach its rest pose. Motor torque will remain on."
                    )
            if self.gripper_used:
                if not can_disable:
                    raise RuntimeError(
                        "Axol cannot safely release the gripper at shutdown."
                    )
                released = self.confirm_gripper_release(
                    "The arm is at rest. The Axol gripper is about to open and "
                    "release its payload. Support the payload and keep hands clear. "
                    "Open the gripper and disable? [Y/n] "
                )
                if released is not True:
                    raise RuntimeError("Gripper release declined.")
                self._check_axol_parked()
                self.gripper_closed(False)
                self._check_axol_parked()
            if can_disable:
                self._run_axol(robot.disable())
                disabled = True
        except BaseException as shutdown_error:
            error = shutdown_error

        if not disabled:
            self._axol_close_pending = True
            self._axol_disconnect_pending = True
            try:
                self._run_axol(robot.disconnect())
            except BaseException as disconnect_error:
                if error is None:
                    raise
                error.add_note(
                    f"Preserving Axol disconnect failed; retry close(): {disconnect_error}"
                )
                raise error

        self._axol_disconnect_pending = self._axol_motion_enabled = False
        if self._axol_loop is not None:
            self._axol_loop.call_soon_threadsafe(self._axol_loop.stop)
        if self._axol_thread is not None:
            self._axol_thread.join()
        if self._axol_loop is not None:
            self._axol_loop.close()
        self.robot = None
        self._axol_loop = None
        self._axol_thread = None
        if error is not None:
            raise error

    def _check_axol_parked(self) -> None:
        """Require the arm to remain at rest through confirmed release."""
        robot = self._require_connected_arm()
        command = self._run_axol(self._axol_stationary_positions(robot))
        if not np.allclose(
            command[:-1],
            AXOL_REST_JOINTS,
            atol=2.0 * AXOL_REST_TOLERANCE,
            rtol=0.0,
        ):
            raise RuntimeError("Axol moved away from rest during gripper release.")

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

    # REQUIRED METHODS
    @_serialize_axol_command
    def command_move_j(
        self,
        target_joints: np.ndarray | list[float] | tuple[float, ...],
        *,
        speed: float = 50.0,
        wait: bool = True,
    ) -> int:
        """Send a blocking/non-blocking point-to-point joint command using the
        robot's native position control interface.

        Args:
            target_joints: Target joint positions [rad] as a list or array.
            speed: Speed percentage for the motion, if supported by the robot. Default is 50%.
            wait: If `True`, block until the motion is complete. If `False`, return immediately after sending the command.

        Returns:
            An integer status code from the robot's command interface, if applicable.
            If the robot does not provide a status code, return 0 for success or raise an exception for failure.
        """
        target = self._validate_joint_target(target_joints)
        speed_scale = self._validate_move_speed(speed)
        lower_limits, upper_limits = (
            np.asarray(limit, dtype=float) for limit in self.model.joint_limits
        )
        expected_shape = (len(ARM_JOINTS),)
        if (
            lower_limits.shape != expected_shape
            or upper_limits.shape != expected_shape
            or not np.all(np.isfinite(lower_limits))
            or not np.all(np.isfinite(upper_limits))
            or np.any(lower_limits > upper_limits)
        ):
            raise RuntimeError("Axol runtime model returned invalid joint limits.")
        limit_tolerance = (
            2.0
            * np.finfo(np.float32).eps
            * np.maximum(1.0, np.maximum(np.abs(lower_limits), np.abs(upper_limits)))
        )
        if np.any(target < lower_limits - limit_tolerance) or np.any(
            target > upper_limits + limit_tolerance
        ):
            raise ValueError("Axol joint target exceeds the URDF joint limits.")

        self.enter_position_mode()
        robot = self._require_connected_arm()
        start = np.asarray(self._get_joint_positions(), dtype=np.float32)
        if start.shape != expected_shape or not np.all(np.isfinite(start)):
            raise RuntimeError("Axol returned an invalid selected-arm start state.")
        if np.allclose(start, target, atol=1e-7, rtol=0.0):
            return 0
        solver = self._get_almond_solver()
        active_indices = solver.left_indices if left_used else solver.right_indices
        q_from = np.zeros(solver.num_joints, dtype=np.float32)
        q_from[list(active_indices)] = start
        q_to = q_from.copy()
        q_to[list(active_indices)] = target

        from almond_axol.teleop.trajectory import plan_collision_aware_trajectory

        full_trajectory = plan_collision_aware_trajectory(
            solver,
            q_from,
            q_to,
            speed=AXOL_MAX_JOINT_SPEED * speed_scale / 1.5,
            rate=ROBOT_MAX_FREQ,
            min_duration=1.0 / ROBOT_MAX_FREQ,
        )
        planned_full = np.asarray(full_trajectory, dtype=np.float32)
        if (
            planned_full.ndim != 2
            or planned_full.shape[0] == 0
            or planned_full.shape[1] != solver.num_joints
            or not np.all(np.isfinite(planned_full))
        ):
            raise RuntimeError("Axol planner returned an invalid 14-joint trajectory.")
        planned = self._validate_axol_trajectory(planned_full[:, list(active_indices)])
        if np.any(planned < lower_limits - limit_tolerance) or np.any(
            planned > upper_limits + limit_tolerance
        ):
            raise RuntimeError("Axol planner returned a path outside the URDF limits.")
        self._submit_axol_trajectory(robot, planned, wait)
        return 0

    @_serialize_axol_command
    def command_move_pose(
        self,
        target_quat: np.ndarray | list[float],
        target_xyz: np.ndarray | list[float],
        *,
        speed: float = 50.0,
        wait: bool = True,
        locked_joints: Mapping[int, float] | None = None,
    ) -> int:
        """Send a blocking/non-blocking point-to-point pose command using the
        robot's native position control interface.

        Args:
            target_quat: Target TCP orientation as a quaternion `[qx, qy, qz, qw]` [-] in the robot's base frame.
            target_xyz: Target TCP position `[x, y, z]` [m] in the robot's base frame.
            speed: Speed percentage for the motion, if supported by the robot. Default is 50%.
            wait: If `True`, block until the motion is complete. If `False`, return immediately after sending the command.
            locked_joints: Simulator-only joint-index to fixed position map [rad].

        Returns:
            An integer status code from the robot's command interface, if applicable.
            If the robot does not provide a status code, return 0 for success or raise an exception for failure.
        """
        if locked_joints is not None:
            raise RuntimeError("locked_joints is only supported in simulator mode.")
        self._validate_move_speed(speed)
        try:
            xyz = np.asarray(target_xyz, dtype=float)
            quat = np.asarray(target_quat, dtype=float)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("Axol Cartesian targets must be numeric.") from exc

        if xyz.shape != (3,) or quat.shape != (4,):
            raise ValueError(
                "Expected target_xyz shape (3,) and target_quat shape (4,)."
            )
        if not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(quat)):
            raise ValueError("Axol Cartesian targets must be finite.")
        quat_norm = float(np.linalg.norm(quat))
        if not np.isfinite(quat_norm) or quat_norm == 0.0:
            raise ValueError("Axol target quaternion must have a finite, nonzero norm.")

        self.enter_position_mode()
        start = np.asarray(self._get_joint_positions(), dtype=np.float32)
        target_pose = np.concatenate((xyz, quat / quat_norm))
        target, report = self.model.get_inverse_kinematics(
            target_pose=target_pose,
            initial_angles=start,
            tol=1e-4,
            link_name=AXOL_TCP_LINK,
            get_report=True,
        )
        if not report.converged:
            raise RuntimeError(
                "Axol pose IK did not converge "
                f"({report.position_error_mag:.6f} m, "
                f"{report.rotation_error_mag:.6f} rad error)."
            )
        target = self._validate_joint_target(target)
        lower_limits, upper_limits = self.model.joint_limits
        if np.any(target < lower_limits) or np.any(target > upper_limits):
            raise ValueError("Axol pose IK target exceeds the URDF joint limits.")
        # Point-to-point, not a straight line: a Cartesian path out of the
        # near-singular stretched pose cannot be tracked, so move in joint
        # space (collision-aware) to the IK solution.
        return self.command_move_j(target, speed=speed, wait=wait)

    @staticmethod
    def _validate_joint_target(
        target_joints: Sequence[float] | np.ndarray,
    ) -> np.ndarray:
        try:
            target = np.asarray(target_joints, dtype=np.float32)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError("Axol joint targets must be numeric.") from exc
        if target.shape != (len(ARM_JOINTS),):
            raise ValueError(f"Expected {len(ARM_JOINTS)} joint targets.")
        if not np.all(np.isfinite(target)):
            raise ValueError("Axol joint targets must be finite.")
        return target

    @_serialize_axol_command
    def command_servo_j(
        self,
        target_joints: np.ndarray | list[float],
        *,
        wait: bool = False,
    ) -> int:
        """Send one servo command in radians.

        This function will be used to stream a sequence of positions in a for loop in the calibration routine.

        Args:
            target_joints: Target joint position [rad] as a list or array.
            wait: If `True`, block until the motion is complete. If `False`, return immediately after sending the command.

        Returns:
            An integer status code from the robot's command interface, if applicable.
            If the robot does not provide a status code, return 0 for success or raise an exception for failure.
        """
        self._check_axol_arm_commands()
        self._wait_for_axol_move()  # do not overlap P2P and servo streams.
        robot = self._require_connected_arm()
        del wait  # Axol has no target-settled acknowledgement.
        target = self._validate_joint_target(target_joints)
        command = np.zeros(8, dtype=np.float32)
        command[: len(ARM_JOINTS)] = target

        command[-1] = self._axol_gripper_target
        self._run_axol(self._send_axol_target(robot, command))
        return 0

    @_serialize_axol_command
    def enter_position_mode(self) -> Optional[int | None]:
        """
        Ensure the controller is in point-to-point position mode before issuing queued P2P moves.

        Returns:
            the mode/state codes so they can be inspected when debugging.
        """
        self._check_axol_arm_commands()
        self._wait_for_axol_move()  # only change mode after axol stops moving
        robot = self._require_connected_arm()
        if not self._axol_motion_enabled:
            # Axol uses the same mode for position and servo control
            self._run_axol(robot.enable())
            # A gripper left holding by a previous disconnect() keeps its grasp
            # through enable(), so detect a payload before motion is marked enabled.
            arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE)
            opening, torque = self._run_axol(self._axol_connect_gripper_state(robot))
            if torque >= (
                AXOL_GRIPPER_HELD_TORQUE_FRACTION * arm._arm_config.gripper.torque_limit
            ):
                self.gripper_used = True
                self._axol_gripper_target = float(np.clip(opening, 0.0, 1.0))
            self._axol_motion_enabled = True
        if robot.fault is not None:
            raise RuntimeError(f"Axol realtime core faulted: {robot.fault}")  # {~.~}
        if robot.limp is not None:
            raise RuntimeError(f"Axol realtime core is limp: {robot.limp}")  # {~.~}
        was_teaching = self._axol_teaching_future is not None
        try:
            self._stop_axol_teaching()
        finally:
            if was_teaching:
                robot.reset_command_state()
                self.command_servo_j(self._get_joint_positions())
        return 0

    def enter_servo_mode(self) -> Optional[int | None]:
        """Ensure the controller is set to servo control mode.

        Returns:
            the mode/state codes so they can be inspected when debugging.
        """
        return self.enter_position_mode()  # Axol shares one realtime control mode.

    def supports_teaching_mode(self) -> bool:
        """Return whether the robot supports manual teaching mode.

        Override this method when the robot SDK supports hand-guided teaching.

        Returns:
            `bool` indicating whether manual teaching mode is implemented.
        """
        return True  # Axol streams gravity compensation for teaching.

    @_serialize_axol_command
    def enter_teaching_mode(self) -> Optional[int | None]:
        """Ensure the controller is set to manual teaching mode.

        Override this method with the robot SDK's teaching-mode command.

        Returns:
            Vendor-specific mode/state code when available.
        """
        future = self._axol_teaching_future
        if future is not None and not future.done():
            return 0

        # Run a coroutine which continually applies gravity compensation to realtime loop.
        self.enter_position_mode()
        robot = self._require_connected_arm()
        if self._axol_loop is None:
            raise RuntimeError("Axol event loop is not initialized.")
        self._axol_pd_epoch = object()
        self._axol_teaching_stop.clear()
        self._axol_teaching_future = asyncio.run_coroutine_threadsafe(
            self._axol_teaching_loop(robot), self._axol_loop
        )
        return 0

    def supports_flange_button(self) -> bool:
        """Return whether the robot exposes a readable flange button.

        Override this method when the robot SDK exposes a button or equivalent
        operator input near the tool flange.

        Returns:
            `bool` indicating whether flange-button reads are implemented.
        """
        return False  # Axol exposes no documented flange-button input.

    def read_flange_button_pressed(self) -> bool:
        """Return whether the flange button is currently pressed.

        Override this method with the robot SDK's flange-button read.

        Returns:
            `bool` indicating the current flange-button state.
        """
        raise NotImplementedError("Axol does not expose a flange-button input.")

    def get_joint_state(self) -> tuple[list[float], list[float], list[float]]:
        """Return one joint state sample as ``(q, qd, tau)``.

        Returns:
            Tuple of three lists: joint positions `q` [rad], velocities `qd` [rad/s],
            and efforts/currents `tau` [SDK units].
        """
        robot = self._require_connected_arm()

        async def read_joint_state():
            return await asyncio.gather(
                robot.get_positions(),
                robot.get_velocities(),
                robot.get_torques(),
            )

        try:
            side_index = 0 if left_used else 1
            channels = tuple(
                np.asarray(states[side_index], dtype=float)[: self.num_joints]
                for states in self._run_axol(read_joint_state())
            )
        except Exception as exc:
            raise RuntimeError(f"Unable to read {AXOL_SIDE} Axol joint state.") from exc
        if any(
            channel.shape != (self.num_joints,) or not np.all(np.isfinite(channel))
            for channel in channels
        ):
            raise RuntimeError(f"Axol {AXOL_SIDE} joint state is unavailable.")
        q, qd, tau = (channel.tolist() for channel in channels)
        return q, qd, tau

    def get_tcp_pose(self) -> list[float]:
        """Return TCP pose as ``[x, y, z, qx, qy, qz, qw]``.

        Returns:
            List of 7 floats representing the TCP pose in meters for positions
            and unitless normalized for quaternions.
        """
        joint_positions = self._get_joint_positions()
        transform = self.model.get_transformation_matrix(
            joint_angles=joint_positions,
            link_name=AXOL_TCP_LINK,
        )
        position = np.asarray(transform[:3, 3], dtype=float)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            raise RuntimeError("Reforge model returned an invalid TCP position.")
        quaternion = rotation_matrix_to_quaternion(
            np.asarray(transform[:3, :3], dtype=float)
        )
        quaternion_norm = float(np.linalg.norm(quaternion))
        if not np.isfinite(quaternion_norm) or quaternion_norm == 0.0:
            raise RuntimeError("Reforge model returned an invalid TCP quaternion.")
        quaternion = quaternion / quaternion_norm
        return [*position.tolist(), *quaternion.tolist()]

    # OPTIONAL OVERRIDES
    def read_motor_gains(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Read effective P, I, and D gains in ``ARM_JOINTS`` order.

        The SDK does not expose an impedance-config read method. This uses
        ``AxolArm._arm_config``, the effective gains consumed by
        ``motion_control()``, and is pinned to almond-axol 0.2.47. Axol has no
        integral-gain control, so the returned I array is all NaN.

        Returns:
            Three independent one-dimensional arrays of length
            ``self.num_joints`` in P, I, D order. P and D contain the
            effective impedance gains; I contains NaN for every joint.

        Raises:
            RuntimeError: If the Axol event loop, robot, or selected arm is not
                initialized.
        """
        if self._axol_loop is None:
            raise RuntimeError("Axol event loop is not initialized.")

        async def read_effective_gains() -> tuple[np.ndarray, np.ndarray, np.ndarray]:
            """Read the selected arm config on Axol's persistent loop."""
            robot = self.robot
            if robot is None:
                raise RuntimeError("Axol robot is not initialized.")
            arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE, None)
            if arm is None:
                raise RuntimeError(f"No {AXOL_SIDE} Axol arm is available.")

            arm_config = arm._arm_config
            p_gains = np.array(
                [float(getattr(arm_config, joint.value).kp) for joint in ARM_JOINTS],
                dtype=float,
            )
            i_gains = np.full(self.num_joints, np.nan, dtype=float)
            d_gains = np.array(
                [float(getattr(arm_config, joint.value).kd) for joint in ARM_JOINTS],
                dtype=float,
            )
            return p_gains, i_gains, d_gains

        return cast(
            tuple[np.ndarray, np.ndarray, np.ndarray],
            self._run_axol(read_effective_gains()),
        )

    @staticmethod
    def _validate_motor_gain_array(
        gains: np.ndarray,
        gain_name: str,
        limits: tuple[float, float],
        num_joints: int,
    ) -> np.ndarray:
        """Validate and copy one Axol impedance-gain array.

        Args:
            gains: Numeric gain values ordered by joint.
            gain_name: Controller gain key used in validation messages.
            limits: Inclusive lower and upper bounds for the gain.
            num_joints: Required number of joint values.

        Returns:
            A validated float array that does not share storage with the caller.

        Raises:
            ValueError: If the array is nonnumeric, boolean, complex, has an
                invalid shape, contains non-finite values, or exceeds limits.
        """
        values = np.asarray(gains)
        if (
            values.ndim != 1
            or values.shape != (num_joints,)
            or not np.issubdtype(values.dtype, np.number)
            or np.issubdtype(values.dtype, np.bool_)
            or np.issubdtype(values.dtype, np.complexfloating)
        ):
            raise ValueError(
                f"Axol {gain_name} gains must be a real numeric array "
                f"with shape ({num_joints},)."
            )
        try:
            validated = np.array(values, dtype=np.float64, copy=True)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"Axol {gain_name} gains must be numeric.") from exc
        if not np.all(np.isfinite(validated)):
            raise ValueError(f"Axol {gain_name} gains must be finite.")
        if np.any(validated < limits[0]) or np.any(validated > limits[1]):
            raise ValueError(
                f"Axol {gain_name} gains must be in [{limits[0]:g}, {limits[1]:g}]."
            )
        return validated

    def _current_pd_tuner_target(self) -> tuple[object, ...] | None:
        """Identify the verified Axol impedance target on the SDK event loop.

        Returns:
            Identity of the current PD epoch, arm, and ordered joint configs,
            or None when the pinned PD command path cannot be established.
        """
        robot = self.robot
        if (
            not isinstance(robot, Axol)
            or not self._axol_motion_enabled
            or self._axol_disconnect_pending
            or robot.fault is not None
            or robot.limp is not None
            or self._axol_teaching_future is not None
            or self.num_joints != len(ARM_JOINTS)
        ):
            return None
        try:
            if version("almond-axol") != "0.2.47":
                return None
        except PackageNotFoundError:
            return None
        arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE, None)
        config = getattr(arm, "_arm_config", None)
        joints = tuple(getattr(config, joint.value, None) for joint in ARM_JOINTS)
        if any(joint is None for joint in joints):
            return None
        return (self._axol_pd_epoch, robot, arm, config, *joints)

    @_serialize_axol_command
    def pd_tuner_apply_target(self) -> object | None:
        """Capture the connected Axol PD target before acquisition.

        Returns:
            The run-bound control identity, or None if it cannot be verified.
        """
        if self._axol_loop is None:
            return None

        async def current_target() -> object | None:
            """Read the target on its owning SDK loop."""
            return self._current_pd_tuner_target()

        return self._run_axol(current_target())

    @_serialize_axol_command
    def apply_tuned_pd_gains(
        self,
        *,
        expected_target: object,
        p_gains: np.ndarray,
        d_gains: np.ndarray,
        cancellation_check: Callable[[], None] | None = None,
    ) -> bool:
        """Apply P/D gains only if the captured Axol controller still owns the run.

        Args:
            expected_target: Identity returned by the PD pre-capture check.
            p_gains: Tuned proportional gains in canonical arm order.
            d_gains: Tuned derivative gains in canonical arm order.
            cancellation_check: Optional stop checkpoint before any gain mutation.

        Returns:
            Whether the gains were persisted and installed in the live PD config.
        """
        if (
            not isinstance(expected_target, tuple)
            or self._axol_loop is None
            or self.robot is None
        ):
            return False
        return self._write_motor_gains(
            p_gains,
            d_gains,
            expected_pd_target=expected_target,
            cancellation_check=cancellation_check,
        )

    @_serialize_axol_command
    def write_motor_gains(
        self,
        p_gains: np.ndarray | None = None,
        i_gains: np.ndarray | None = None,
        d_gains: np.ndarray | None = None,
    ) -> None:
        """Persist and apply provided Axol P and D gains.

        Values are ordered by ``ARM_JOINTS`` and are the effective gains used
        by commanded position and servo motion. Axol does not support integral
        gain control. Each provided P or D array is copied and validated before
        any robot or settings interaction. Omitted arrays retain their current
        effective gains both live and after restart.

        Args:
            p_gains: Optional proportional gains, each in [1, 500].
            i_gains: Unsupported; must be ``None``.
            d_gains: Optional derivative gains, each in [0, 5].

        Raises:
            ValueError: If integral gains are requested or a provided P/D array
                is not real numeric, finite, correctly shaped, and in range.
            RuntimeError: If the Axol event loop, robot, or selected arm is not
                initialized, or motion/teaching is active.
            OSError: If the shared Almond settings cannot be read or persisted.
            KeyError: If the settings store rejects a canonical key.
        """
        if i_gains is not None:
            raise ValueError("Axol does not support integral gain control.")
        if p_gains is None and d_gains is None:
            return
        self._write_motor_gains(p_gains, d_gains)

    def _write_motor_gains(
        self,
        p_gains: np.ndarray | None,
        d_gains: np.ndarray | None,
        *,
        expected_pd_target: tuple[object, ...] | None = None,
        cancellation_check: Callable[[], None] | None = None,
    ) -> bool:
        """Persist and apply validated gains while the caller owns the command lock.

        Args:
            p_gains: Proportional gains or None to preserve the current values.
            d_gains: Derivative gains or None to preserve the current values.
            expected_pd_target: Optional target that must still match before applying.
            cancellation_check: Optional checkpoint before persistence and live update.

        Returns:
            Whether the update was performed.
        """
        validated_p_gains = (
            None
            if p_gains is None
            else self._validate_motor_gain_array(
                p_gains, "P", self.kp_limits, self.num_joints
            )
        )
        validated_d_gains = (
            None
            if d_gains is None
            else self._validate_motor_gain_array(
                d_gains, "D", self.kd_limits, self.num_joints
            )
        )

        if self.robot is None:
            raise RuntimeError("Axol robot is not initialized.")
        if self._axol_loop is None:
            raise RuntimeError("Axol event loop is not initialized.")

        async def persist_and_apply() -> bool:
            """Verify any reviewed target and apply on the same Axol loop turn."""
            if expected_pd_target is not None:
                current_target = self._current_pd_tuner_target()
                if (
                    current_target is None
                    or len(current_target) != len(expected_pd_target)
                    or any(
                        current is not expected
                        for current, expected in zip(current_target, expected_pd_target)
                    )
                ):
                    return False
            robot = self.robot
            if robot is None:
                raise RuntimeError("Axol robot is not initialized.")
            arm = getattr(robot, AXOL_SDK_ARM_ATTRIBUTE, None)
            if arm is None:
                raise RuntimeError(f"No {AXOL_SIDE} Axol arm is available.")
            move_future = self._axol_move_future
            if self._axol_move_active or (
                move_future is not None and not move_future.done()
            ):
                raise RuntimeError(
                    "Cannot write Axol motor gains while an arm move is active."
                )
            teaching_future = self._axol_teaching_future
            if teaching_future is not None and not teaching_future.done():
                raise RuntimeError(
                    "Cannot write Axol motor gains while teaching mode is active."
                )
            if self._axol_disconnect_pending:
                raise RuntimeError(
                    "Cannot write Axol motor gains while CAN ownership is uncertain."
                )

            arm_config = arm._arm_config
            joint_configs = {
                joint.value: getattr(arm_config, joint.value) for joint in ARM_JOINTS
            }
            from almond_axol.settings import load_store

            values: dict[str, float] = {}
            for joint_index, joint in enumerate(ARM_JOINTS):
                joint_name = joint.value
                joint_config = joint_configs[joint_name]
                effective_kp = float(joint_config.kp)
                effective_kd = float(joint_config.kd)
                if validated_p_gains is not None:
                    effective_kp = float(validated_p_gains[joint_index])
                if validated_d_gains is not None:
                    effective_kd = float(validated_d_gains[joint_index])
                values[f"axol.{AXOL_SIDE}.{joint_name}.kp"] = effective_kp
                values[f"axol.{AXOL_SIDE}.{joint_name}.kd"] = effective_kd
                # resolved() blends kd_host with stiffness too. Saving each
                # current effective value prevents a restart changing it.
                values[f"axol.{AXOL_SIDE}.{joint_name}.kd_host"] = float(
                    joint_config.kd_host
                )
            values[f"axol.{AXOL_SIDE}_stiffness"] = 1.0
            if cancellation_check is not None:
                cancellation_check()
            load_store(strict=True).update(values=values)

            for joint_index, joint in enumerate(ARM_JOINTS):
                joint_config = joint_configs[joint.value]
                if validated_p_gains is not None:
                    joint_config.kp = float(validated_p_gains[joint_index])
                if validated_d_gains is not None:
                    joint_config.kd = float(validated_d_gains[joint_index])

            return True

        return self._run_axol(persist_and_apply())

    @_serialize_axol_command
    def command_joint_trajectory(
        self,
        time_data: Sequence[float],
        position_stream: Sequence[Sequence[float]],
        velocity_stream: Sequence[Sequence[float]] | None = None,
        acceleration_stream: Sequence[Sequence[float]] | None = None,
        Ts: float = 1.0 / ROBOT_MAX_FREQ,
    ) -> list[tuple[float, list[float]]]:
        """Send one complete joint trajectory and return command timestamps.

        *OVERRIDE* this method when the robot SDK supports a native trajectory
        upload/stream API, requires velocity or acceleration feedforward, or
        needs controller-specific readiness checks before publishing a full
        trajectory. The default implementation delegates to `ArmClient`, which
        streams each sample through `command_servo_j()` at the requested timing.

        Args:
            time_data: Command timestamps [s].
            position_stream: Joint position commands [rad].
            velocity_stream: Optional joint velocity commands [rad/s].
            acceleration_stream: Optional joint acceleration commands [rad/s^2].
            Ts: Sampling time [s].

        Returns:
            `list[tuple[float, list[float]]]` host publish timestamps [s] and
            joint position commands [rad].
        """
        # {~.~} OPTIONAL: Only override this method if the robot SDK has a
        # native trajectory upload/stream API or requires special handling for
        # velocity/acceleration feedforward. Otherwise, the default
        # implementation in `ArmClient` will stream each sample using
        # `command_servo_j()` at the specified timing.
        return super().command_joint_trajectory(
            time_data=time_data,
            position_stream=position_stream,
            velocity_stream=velocity_stream,
            acceleration_stream=acceleration_stream,
            Ts=Ts,
        )

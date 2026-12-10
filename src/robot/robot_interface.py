# src/robot/robot_interface.py
# Author: Reforge Robotics (Nosa Edoimioya)
# Description: Specific code to create calibration interface for any Python Robot.
# Version: 2.0 - sync test

from importlib.resources import files, as_file
import math
from pathlib import Path
from typing import Any, Literal, Optional, Sequence
import uuid
import time

import numpy as np
from scipy.spatial.transform import Rotation

from reforge_core.app.protocols import RunCancelled, RunContext
from reforge_core.hw_interfaces.arm_client import (
    ArmClient,
    ArmJointStateSample,
    ClockMapping,
    NativeArmTimestamp,
)
from reforge_core.hw_interfaces.imu_recorder import ImuRecorder
from reforge_core.calibration.paths import subsystem_path

# Trossen WidowX AI follower configuration.
INTEGRATION_ID = "trossen_arm"
# robot_ip = 192.168.1.3
# BOT_ID = "dd65af8b-1ea9-47db-83c7-8a75c4d0d817"
BOT_ID = "78554eb2-209e-4075-af33-d1d5ede177a5"
URDF_PATH = "urdf/trossen/wxai_follower.urdf"
ROBOT_MAX_FREQ = 200  # Trossen's documented high-rate recording frequency [Hz].
TROSSEN_DEFAULT_MOVE_TIME_S = 2.0
TROSSEN_GRIPPER_JOINT_INDEX = 6
TROSSEN_GRIPPER_HOLD_POSITION_M = 0.018035
# The pinned driver's PIDParameterRaw serializes each public double as a float.
TROSSEN_PID_WIRE_MAX = float(np.finfo(np.float32).max)
TROSSEN_EFFORT_CORRECTIONS = [
    1.2000000476837158,
    1.1591770648956299,
    1.05,
    1.1,
    1.108412265777588,
    1.2000000476837158,
    0.2,
]  # These gains are for gravity compensation while using KineCal.

# Fully stretched position of the robot for calibration.
FULL_STRETCH_XYZ = [0.517762, 0.0, 0.4275]  # Fallback from the bundled URDF [m].
FULL_STRETCH_QUAT = [0.0, 0.0, 0.0, 1.0]
FULL_STRETCH_JOINTS = [0.0, 5 * np.pi / 6, 2 * np.pi / 3, np.pi / 6, 0.0, 0.0]
FULL_STRETCH_POSE_OVERRIDE = None

# General constants
IS_DEGREES = False
subsystem_id: str | None = None
subsystem_id_values: tuple[str, ...] | None = None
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
DEFAULT_TCP_PAYLOAD = 0.0

MAX_ROBOT_JOINTS_BANDWIDTH = 2.5

USE_REFORGE_IMU = True
DEFAULT_IMU_COMM_MODE: Literal["ble", "usb", "virtual"] = "virtual"
DEFAULT_IMU_RECORD_MODE: Literal["streaming", "logging"] = "streaming"
DEFAULT_IMU_RECORD_FREQUENCY_HZ = ROBOT_MAX_FREQ
DEFAULT_IMU_TO_TCP_X = 0.0
DEFAULT_IMU_TO_TCP_Y = 0.0
DEFAULT_IMU_TO_TCP_Z = 0.043


def __getattr__(name: str) -> Any:
    """Resolve legacy enum exports only when a caller requests them."""
    if name not in (
        "TROSSEN_MODEL",
        "TROSSEN_END_EFFECTOR",
        "TROSSEN_INTERPOLATION_SPACE",
    ):
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    import trossen_arm

    return {
        "TROSSEN_MODEL": trossen_arm.Model.wxai_v0,
        "TROSSEN_END_EFFECTOR": trossen_arm.StandardEndEffector.wxai_v0_follower,
        "TROSSEN_INTERPOLATION_SPACE": trossen_arm.InterpolationSpace.joint,
    }[name]


class RobotInterface(ArmClient):
    """Provide a concrete robot implementation for system identification and calibration.

    Args:
        robot_ip: Robot internet protocol address or `sim` for simulator mode.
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
        Connects to the robot hardware when not in simulator mode.

    Raises:
        RuntimeError: If the robot connection fails or required telemetry is missing.
        ValueError: If reported joint counts do not match the loaded model.

    Preconditions:
        The robot software development kit is installed and the Unified Robot
        Description Format file path is valid.
    """

    subsystem_id: str | None = subsystem_id
    subsystem_id_values: tuple[str, ...] | None = subsystem_id_values
    # User-selected PD search policy; these are not vendor P/PI or hardware limits.
    kp_limits: tuple[float, float] = (1.0, 200.0)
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
        sdk_token: str = "",
        calibration_config: Any | None = None,
        configured_driver: Any | None = None,
        urdf_path: str | Path | None = None,
    ) -> None:
        """Initialize the robot interface and load the URDF model.

        Args:
            robot_ip: Robot IP address or `sim` for simulator mode.
            tcp_payload: Payload of the tcp (default=0)
            tcp_payload_com: Optional 3x1 center of mass of the tcp payload.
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
            calibration_config: Optional already validated local-app profile.
                When provided, it supplies the profile URDF, recording and IMU
                settings, and calibration start pose without changing the
                normal selector integration defaults.
            configured_driver: Optional driver configured by an app-owned
                lifecycle provider after review admission. The interface uses
                it without constructing or configuring another driver.
            urdf_path: Optional filesystem path overriding the bundled model or
                the path carried by `calibration_config`.
            tcp_payload: payload of end-effector [kg].
            tcp_payload_com: (N x 3) center of mass of end-effector payload [m].

        Side Effects:
            Loads the URDF model and may connect to robot hardware.

        Raises:
            RuntimeError: If the robot connection fails.
            ValueError: If reported joint counts do not match the URDF.

        Preconditions:
            The URDF file is available and the SDK is installed.
        """
        ext_token = ext_token or sdk_token
        super().__init__(
            name="Trossen WidowX AI Follower",
            recording_data_frequency_hz=ROBOT_MAX_FREQ,
        )

        self.max_sampling_frequency_hz = ROBOT_MAX_FREQ
        self.data_folder_prefix = DATA_LOCATION_PREFIX
        self.servo_bandwidth_hz = MAX_ROBOT_JOINTS_BANDWIDTH
        self.calibration_start_joints = FULL_STRETCH_JOINTS
        self.calibration_start_quat: list[float] | None = FULL_STRETCH_QUAT
        self.calibration_start_xyz: list[float] | None = FULL_STRETCH_XYZ
        self.full_stretch_pose_override = FULL_STRETCH_POSE_OVERRIDE

        # Initialize URDF location
        if urdf_path is not None:
            selected_path = Path(urdf_path).expanduser().resolve(strict=True)
            if not selected_path.is_file():
                raise FileNotFoundError(f"Robot URDF file not found: {selected_path}")
            self._urdf_path = str(selected_path)
        elif calibration_config is None:
            self.module_dir = files("robot")
            resource = self.module_dir.joinpath(URDF_PATH)
            with as_file(resource) as p:
                self._urdf_path = str(p)
        else:
            self._urdf_path = str(calibration_config.urdf_path)
            self.data_folder_prefix = str(calibration_config.output_root)
            self.calibration_start_joints = list(calibration_config.start_joints_rad)
            self.calibration_start_quat = None
            self.calibration_start_xyz = None
            self.full_stretch_pose_override = None
            self.max_trajectory_velocity_rad_s = calibration_config.max_velocity_rad_s
            self.max_trajectory_acceleration_rad_s2 = (
                calibration_config.max_acceleration_rad_s2
            )
            self.set_recording_data_frequency(calibration_config.sample_frequency_hz)
        print(f"URDF Path: {self._urdf_path}")

        # Is robot in simulation mode?
        self._in_sim_mode = robot_ip == "sim"

        # Load robot model from URDF
        if not self.model_is_loaded:
            self.model = self.initialize_model_from_urdf(
                urdf_path=self.urdf_path,
                tcp_payload=tcp_payload,
                tcp_payload_com=tcp_payload_com,
            )
            # Use the model joint count as the ground truth for downstream
            # dynamics calls (the hardware may report extra fixed joints/grippers).
            self.num_joints = self.model.num_joints

        self.use_reforge_imu = use_reforge_imu
        self._calibration_config = calibration_config
        self._app_run_context: RunContext | None = None
        self._app_session_id = uuid.uuid4().hex
        self._app_configuration_epoch = uuid.uuid4().hex

        # Reforge API and robot ID token is needed for "feedforward" product
        # Add it in the CLI with `--identify`
        self.reforge_api_token = api_token
        try:
            if robot_ip != "sim":
                # Trossen's driver does not use the local IP or SDK token.
                _ = local_ip, ext_token, sdk_token
                if configured_driver is None:
                    import trossen_arm

                    self.robot = trossen_arm.TrossenArmDriver()
                    self.robot.configure(
                        trossen_arm.Model.wxai_v0,
                        trossen_arm.StandardEndEffector.wxai_v0_follower,
                        robot_ip,
                        False,
                    )
                    self.robot.set_arm_modes(trossen_arm.Mode.position)
                else:
                    self.robot = configured_driver
                print(
                    "Connected to Trossen arm "
                    f"(driver={self.robot.get_driver_version()}, "
                    f"controller={self.robot.get_controller_version()})."
                )

                # Set ID for robot
                self.id = (
                    calibration_config.robot_id
                    if calibration_config is not None
                    else robot_id
                )

                # Should be equivalent to Dynamics model joints
                num_joints_sdk = len(self._get_joint_positions())
                if num_joints_sdk != self.num_joints:
                    raise RuntimeError(
                        f"Number of robot joints in URDF ({self.num_joints}) is not equivalent to the number"
                        f"of joints returned by the robot SDK ({num_joints_sdk})."
                    )
                self.pose_length = len(self.get_tcp_pose())
            else:
                # Simulation mode
                self.id = robot_id
                self.num_joints = 6
                self.pose_length = 7

        except Exception as e:
            # Print exception error message
            raise RuntimeError(f"Error getting {robot_ip} operational: {str(e)}")

        if not self.imu_manager_is_loaded:
            selected_imu_recorder = imu_recorder
            if selected_imu_recorder is None and not self.use_reforge_imu:
                selected_imu_recorder = self.create_robot_imu_recorder()
            self.use_reforge_imu = selected_imu_recorder is None
            self.arm_imu_manager = self.initialize_arm_imu_manager(
                arm_sample_time_s=1.0
                / (
                    calibration_config.sample_frequency_hz
                    if calibration_config is not None
                    else ROBOT_MAX_FREQ
                ),
                imu_record_mode=(
                    calibration_config.imu_record_mode
                    if calibration_config is not None
                    else imu_record_mode
                ),
                imu_comm_mode=(
                    calibration_config.imu_communication_mode
                    if calibration_config is not None
                    else imu_comm_mode
                ),
                imu_record_frequency_hz=(
                    calibration_config.imu_record_frequency_hz
                    if calibration_config is not None
                    else imu_record_frequency_hz
                ),
                imu_recorder=selected_imu_recorder,
            )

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
            `bool` indicating simulator mode.

        Side Effects:
            None.

        Raises:
            None.

        Preconditions:
            None.
        """
        return self._in_sim_mode

    @property
    def urdf_path(self) -> str:
        """Return the absolute path to the URDF file.

        Returns:
            `str` path to the URDF file.

        Side Effects:
            None.

        Raises:
            None.

        Preconditions:
            The URDF path has been initialized.
        """
        return self._urdf_path

    def set_run_context(self, context: RunContext | None) -> None:
        """Attach the local app's cooperative cancellation context."""
        self._app_run_context = context

    def _check_app_cancellation(self) -> None:
        """Raise before the next driver command after app cancellation."""
        if self._app_run_context is not None:
            self._app_run_context.raise_if_cancelled()

    def _validate_profile_target(
        self, target_joints: np.ndarray | list[float]
    ) -> list[float]:
        """Validate app-profile joint targets before sending them to Trossen."""
        values = self._validate_joint_target(target_joints)
        if self._calibration_config is None:
            return values
        for index, (value, bounds) in enumerate(
            zip(values, self._calibration_config.joint_limits_rad, strict=True)
        ):
            if not bounds[0] <= value <= bounds[1]:
                raise ValueError(
                    f"Joint {index} target is outside the reviewed profile limits."
                )
        return values

    def get_joint_state_sample(self) -> ArmJointStateSample:
        """Read one app-profile sample with the controller's native clock."""
        if self._calibration_config is None:
            return super().get_joint_state_sample()
        output = self._require_connected_arm().get_robot_output()
        q = np.asarray(output.joint.arm.positions, dtype=float)
        qd = np.asarray(output.joint.arm.velocities, dtype=float)
        tau = np.asarray(output.joint.arm.efforts, dtype=float)
        if any(values.shape != (self.num_joints,) for values in (q, qd, tau)):
            raise RuntimeError(
                "Trossen joint-state dimensions do not match the URDF model."
            )
        if not all(np.all(np.isfinite(values)) for values in (q, qd, tau)):
            raise RuntimeError("Trossen joint state contains a non-finite value.")
        timestamp = NativeArmTimestamp(
            raw_ticks=int(output.header.timestamp),
            source_unit="us",
            session_id=self._app_session_id,
            configuration_epoch=self._app_configuration_epoch,
            mapping=ClockMapping(),
        )
        return ArmJointStateSample(
            q=q.tolist(), qd=qd.tolist(), tau=tau.tolist(), native_timestamp=timestamp
        )

    def set_position_mode(self, settle_s: float = 1.0) -> None:
        """Select position mode and make the settle wait cooperatively cancellable."""
        self.enter_position_mode()
        if self._app_run_context is None:
            if settle_s > 0.0:
                time.sleep(settle_s)
        elif self._app_run_context.wait_for_cancellation(max(0.0, settle_s)):
            raise RunCancelled("Run cancellation was requested during mode settling.")

    def set_servo_mode(self, settle_s: float = 1.0) -> None:
        """Select Trossen's position-stream mode with a cancellable settle wait."""
        self.enter_servo_mode()
        if self._app_run_context is None:
            if settle_s > 0.0:
                time.sleep(settle_s)
        elif self._app_run_context.wait_for_cancellation(max(0.0, settle_s)):
            raise RunCancelled("Run cancellation was requested during mode settling.")

    def _validate_joint_target(
        self, target_joints: np.ndarray | list[float]
    ) -> list[float]:
        """Return a finite six-joint target in Trossen's native radian units."""
        joints = np.asarray(target_joints, dtype=float)
        if joints.shape != (self.num_joints,):
            raise ValueError(
                f"Expected {self.num_joints} joint targets, received {joints.shape}."
            )
        if not np.all(np.isfinite(joints)):
            raise ValueError("Joint targets must contain only finite values.")
        if IS_DEGREES:
            joints = np.rad2deg(joints)
        return joints.tolist()

    @staticmethod
    def _goal_time_from_speed(speed: float) -> float:
        """Map the interface speed percentage to Trossen's goal duration."""
        speed_value = float(speed)
        if not 0.0 < speed_value <= 100.0:
            raise ValueError("speed must be in the range (0, 100].")
        return float(
            np.clip(TROSSEN_DEFAULT_MOVE_TIME_S * 50.0 / speed_value, 0.2, 10.0)
        )

    def command_move_j(
        self,
        target_joints: np.ndarray | list[float],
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
        self._check_app_cancellation()
        arm = self._require_connected_arm()
        arm.set_arm_positions(
            self._validate_profile_target(target_joints),
            self._goal_time_from_speed(speed),
            wait,
        )
        return 0

    def command_move_pose(
        self,
        target_quat: np.ndarray | list[float],
        target_xyz: np.ndarray | list[float],
        *,
        speed: float = 50.0,
        wait: bool = True,
    ) -> int:
        """Send a blocking/non-blocking point-to-point pose command using the
        robot's native position control interface.

        Args:
            target_quat: Target TCP orientation as a quaternion `[qx, qy, qz, qw]` [-] in the robot's base frame.
            target_xyz: Target TCP position `[x, y, z]` [m] in the robot's base frame.
            speed: Speed percentage for the motion, if supported by the robot. Default is 50%.
            wait: If `True`, block until the motion is complete. If `False`, return immediately after sending the command.

        Returns:
            An integer status code from the robot's command interface, if applicable.
            If the robot does not provide a status code, return 0 for success or raise an exception for failure.
        """
        self._check_app_cancellation()
        if self._calibration_config is not None:
            xyz = np.asarray(target_xyz, dtype=float)
            quat = np.asarray(target_quat, dtype=float)
            if xyz.shape != (3,) or not np.all(np.isfinite(xyz)):
                raise ValueError("target_xyz must be a finite three-vector in meters.")
            if (
                quat.shape != (4,)
                or not np.all(np.isfinite(quat))
                or np.linalg.norm(quat) <= np.finfo(float).eps
            ):
                raise ValueError("target_quat must be a finite nonzero quaternion.")
            target_pose = np.concatenate((xyz, quat / np.linalg.norm(quat)))
            current = np.asarray(self.get_joint_state_sample().q, dtype=float)
            solution, report = self.model.get_inverse_kinematics(
                target_pose,
                current,
                joint_limits=self._calibration_config.joint_limits_rad,
                get_report=True,
            )
            if not report.converged:
                raise RuntimeError(
                    "Trossen Cartesian target could not be solved within reviewed limits."
                )
            return self.command_move_j(solution, speed=speed, wait=wait)
        arm = self._require_connected_arm()
        xyz = np.asarray(target_xyz, dtype=float)
        quat = np.asarray(target_quat, dtype=float)
        if xyz.shape != (3,) or not np.all(np.isfinite(xyz)):
            raise ValueError("target_xyz must be a finite three-vector in meters.")
        if quat.shape != (4,) or not np.all(np.isfinite(quat)):
            raise ValueError("target_quat must be a finite quaternion [x, y, z, w].")
        quat_norm = float(np.linalg.norm(quat))
        if quat_norm <= np.finfo(float).eps:
            raise ValueError("target_quat must have non-zero magnitude.")
        rotvec = Rotation.from_quat(quat / quat_norm).as_rotvec()
        from trossen_arm import InterpolationSpace

        arm.set_cartesian_positions(
            np.concatenate((xyz, rotvec)).tolist(),
            InterpolationSpace.joint,
            self._goal_time_from_speed(speed),
            wait,
        )
        return 0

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
        self._check_app_cancellation()
        arm = self._require_connected_arm()
        arm.set_arm_positions(
            self._validate_profile_target(target_joints),
            0.0,
            wait,
        )
        return 0

    def enter_position_mode(self) -> Optional[int | None]:
        """
        Ensure the controller is in point-to-point position mode before issuing queued P2P moves.

        Returns:
            the mode/state codes so they can be inspected when debugging.
        """
        self._check_app_cancellation()
        arm = self._require_connected_arm()
        current_joints = self._validate_joint_target(self.get_joint_state()[0])
        if self._calibration_config is not None:
            tolerance_rad = 0.1
            for index, (value, bounds) in enumerate(
                zip(
                    current_joints,
                    self._calibration_config.joint_limits_rad,
                    strict=True,
                )
            ):
                if not bounds[0] - tolerance_rad <= value <= bounds[1] + tolerance_rad:
                    raise ValueError(
                        f"Measured joint {index} is outside reviewed limits by more than "
                        f"{tolerance_rad} rad."
                    )
        arm.set_arm_positions(current_joints, 0.0, False)
        from trossen_arm import Mode

        arm.set_arm_modes(Mode.position)
        return 0

    def enter_servo_mode(self) -> Optional[int | None]:
        """Ensure the controller is set to servo control mode.

        Returns:
            the mode/state codes so they can be inspected when debugging.
        """
        self._check_app_cancellation()
        arm = self._require_connected_arm()
        # Immediate set_arm_positions calls are Trossen's streamed position path.
        from trossen_arm import Mode

        arm.set_arm_modes(Mode.position)
        return 0

    def supports_teaching_mode(self) -> bool:
        """Return whether the Trossen backend can enable manual teaching mode.

        Returns:
            `bool` true for hardware connections and false for simulator mode.
        """
        return not self.in_sim_mode

    def enter_teaching_mode(self) -> int:
        """Make the arm backdrivable using Trossen gravity compensation.

        Returns:
            `int` zero success code.
        """
        arm = self._require_connected_arm()
        from trossen_arm import Mode

        arm.set_arm_modes(Mode.external_effort)
        arm.set_arm_external_efforts([0.0] * self.num_joints, 0.0, False)
        return 0

    def exit_teaching_mode(self) -> int:
        """Return the arm to position control after manual teaching.

        The current joint positions are first written as the position target so
        switching out of gravity compensation does not reuse a stale target.

        Returns:
            `int` zero success code.
        """
        return int(self.enter_position_mode() or 0)

    def enter_teach_mode(self) -> int:
        """Backward-compatible alias for `enter_teaching_mode()`.

        Returns:
            `int` zero success code.
        """
        return self.enter_teaching_mode()

    def exit_teach_mode(self) -> int:
        """Backward-compatible alias for `exit_teaching_mode()`.

        Returns:
            `int` zero success code.
        """
        return self.exit_teaching_mode()

    def command_gripper_position(
        self,
        position_m: float,
        *,
        move_time_s: float = TROSSEN_DEFAULT_MOVE_TIME_S,
        wait: bool = True,
    ) -> int:
        """Move the gripper to a fixed opening and hold it in position mode."""
        arm = self._require_connected_arm()
        position = float(position_m)
        move_time = float(move_time_s)
        if not np.isfinite(position):
            raise ValueError("Gripper position must be finite.")
        if not np.isfinite(move_time) or move_time <= 0.0:
            raise ValueError("Gripper move time must be finite and greater than zero.")

        limits = arm.get_joint_limits()
        if len(limits) <= TROSSEN_GRIPPER_JOINT_INDEX:
            raise RuntimeError(
                "Trossen controller did not report a gripper joint limit."
            )
        gripper_limit = limits[TROSSEN_GRIPPER_JOINT_INDEX]
        lower = float(gripper_limit.position_min)
        upper = float(gripper_limit.position_max)
        if not lower <= position <= upper:
            raise ValueError(
                f"Gripper position must be within [{lower}, {upper}] m; "
                f"received {position} m."
            )

        from trossen_arm import Mode

        arm.set_gripper_mode(Mode.position)
        arm.set_gripper_position(position, move_time, wait)
        return 0

    def get_gripper_position(self) -> float:
        """Return the current gripper opening in meters."""
        return float(self._require_connected_arm().get_gripper_position())

    def hold_gripper(self) -> int:
        """Hold the installed IMU at the measured fixed gripper position."""
        return self.command_gripper_position(TROSSEN_GRIPPER_HOLD_POSITION_M)

    def get_joint_state(self) -> tuple[list[float], list[float], list[float]]:
        """Return one joint state sample as ``(q, qd, tau)``.

        Returns:
            Tuple of three lists: joint positions `q` [rad], velocities `qd` [rad/s],
            and efforts/currents `tau` [SDK units].
        """
        arm = self._require_connected_arm()
        output = arm.get_robot_output()
        q = list(output.joint.arm.positions)
        qd = list(output.joint.arm.velocities)
        tau = list(output.joint.arm.efforts)
        lengths = (len(q), len(qd), len(tau))
        if lengths != (self.num_joints, self.num_joints, self.num_joints):
            raise RuntimeError(
                "Trossen joint-state dimensions do not match the URDF model: "
                f"q/qd/tau={lengths}, expected {self.num_joints}."
            )
        if IS_DEGREES:
            q = np.deg2rad(q).tolist()
            qd = np.deg2rad(qd).tolist()
        return q, qd, tau

    def get_tcp_pose(self) -> list[float]:
        """Return TCP pose as ``[x, y, z, qx, qy, qz, qw]``.

        Returns:
            List of 7 floats representing the TCP pose in meters for positions
            and unitless normalized for quaternions.
        """
        arm = self._require_connected_arm()
        pose = np.asarray(arm.get_cartesian_positions(), dtype=float)
        if pose.shape != (6,) or not np.all(np.isfinite(pose)):
            raise RuntimeError(
                f"Trossen returned an invalid Cartesian pose with shape {pose.shape}."
            )
        quat = Rotation.from_rotvec(pose[3:]).as_quat()
        return [*pose[:3].tolist(), *quat.tolist()]

    # {~.~} END OF REQUIRED METHODS

    # {~.~} OPTIONAL OVERRIDES
    def read_motor_gains(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Read the position-mode outer PID gains for the six arm joints.

        Normal and streamed motion both use ``Mode.position``. These values
        are Trossen's native loop gains; the velocity PID and gripper are not
        included. Reading does not change the active modes or motor parameters.

        Returns:
            Independent P, I, and D float arrays in arm-joint order.

        Raises:
            RuntimeError: If no driver is connected, the controller does not
                return seven joint parameter maps, or an arm gain is non-finite.
        """
        motor_parameters = self._require_connected_arm().get_motor_parameters()
        if len(motor_parameters) != TROSSEN_GRIPPER_JOINT_INDEX + 1:
            raise RuntimeError(
                "Trossen motor parameters must contain six arm joints and a gripper."
            )
        from trossen_arm import Mode

        position_pids = [
            parameters[Mode.position].position
            for parameters in motor_parameters[: self.num_joints]
        ]
        gains = np.array(
            [[pid.kp, pid.ki, pid.kd] for pid in position_pids],
            dtype=float,
        )
        if not np.all(np.isfinite(gains)):
            raise RuntimeError("Trossen position PID gains must be finite.")
        return gains[:, 0].copy(), gains[:, 1].copy(), gains[:, 2].copy()

    @staticmethod
    def _validate_motor_gain_array(
        gains: np.ndarray, gain_name: str, num_joints: int
    ) -> np.ndarray:
        """Validate and copy one native gain vector before driver access.

        Args:
            gains: Real numeric gains in arm-joint order.
            gain_name: PID component used in validation messages.
            num_joints: Required number of arm-joint values.

        Returns:
            A float array independent of the caller's storage.

        Raises:
            ValueError: If values have an invalid shape or type, are non-finite,
                or would overflow the driver's float32 wire representation.
        """
        values = np.asarray(gains)
        if values.shape != (num_joints,) or values.dtype.kind not in "iuf":
            raise ValueError(
                f"Trossen {gain_name} gains must be a real numeric array "
                f"with shape ({num_joints},)."
            )
        if not np.all(np.isfinite(values)):
            raise ValueError(f"Trossen {gain_name} gains must be finite.")
        if np.any(values < -TROSSEN_PID_WIRE_MAX) or np.any(
            values > TROSSEN_PID_WIRE_MAX
        ):
            raise ValueError(
                f"Trossen {gain_name} gains must fit the float32 wire representation."
            )
        return np.array(values, dtype=float, copy=True)

    def write_motor_gains(
        self,
        p_gains: np.ndarray | None = None,
        i_gains: np.ndarray | None = None,
        d_gains: np.ndarray | None = None,
    ) -> None:
        """Apply supplied position-mode outer PID gains for the six arm joints.

        Validate all supplied vectors before accessing the driver, then clone
        its complete motor-parameter tree and submit it once. Omitted gains,
        integral limits, velocity loops, other modes, and gripper parameters
        retain their current values. A no-argument call is a strict no-op.

        Changes take effect immediately and reset on controller reboot. Driver
        errors propagate without retry or rollback; a setter error cannot prove
        that no physical parameters changed. Float32 representability is a
        transport constraint, not a hardware-safe range or tuner search policy.
        The declared PD search bounds are a separate user-selected policy;
        the browser saves its PD result without calling this writer.

        Args:
            p_gains: Optional native proportional gains in arm-joint order.
            i_gains: Optional native integral gains in arm-joint order.
            d_gains: Optional native derivative gains in arm-joint order.

        Raises:
            ValueError: If any supplied vector is not real numeric, finite,
                correctly shaped, and representable on the float32 wire.
            RuntimeError: If no driver is connected or the controller does not
                return seven joint parameter maps.
            RunCancelled: If application cancellation is observed before apply.
        """
        if p_gains is None and i_gains is None and d_gains is None:
            return
        validated_gains = {
            field: self._validate_motor_gain_array(gains, name, self.num_joints)
            for field, name, gains in (
                ("kp", "P", p_gains),
                ("ki", "I", i_gains),
                ("kd", "D", d_gains),
            )
            if gains is not None
        }

        self._check_app_cancellation()
        arm = self._require_connected_arm()
        current_parameters = arm.get_motor_parameters()
        if len(current_parameters) != TROSSEN_GRIPPER_JOINT_INDEX + 1:
            raise RuntimeError(
                "Trossen motor parameters must contain six arm joints and a gripper."
            )

        from trossen_arm import Mode, MotorParameter

        # The 1.10.0 pybind value objects do not support copy/deepcopy. Rebuild
        # both PID loops of every mode so the getter's objects stay untouched.
        updated_parameters = []
        for joint_parameters in current_parameters:
            updated_joint = {}
            for mode, parameter in joint_parameters.items():
                updated_parameter = MotorParameter()
                for loop_name in ("position", "velocity"):
                    original_loop = getattr(parameter, loop_name)
                    updated_loop = getattr(updated_parameter, loop_name)
                    for field in ("kp", "ki", "kd", "imax"):
                        setattr(updated_loop, field, getattr(original_loop, field))
                updated_joint[mode] = updated_parameter
            updated_parameters.append(updated_joint)

        for index in range(self.num_joints):
            position_pid = updated_parameters[index][Mode.position].position
            for field, gains in validated_gains.items():
                setattr(position_pid, field, float(gains[index]))

        self._check_app_cancellation()
        arm.set_motor_parameters(updated_parameters)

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

    # {~.~} END OF OPTIONAL OVERRIDES

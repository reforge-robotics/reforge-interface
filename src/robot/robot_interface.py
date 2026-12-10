# src/robot/robot_interface.py
# Author: Reforge Robotics (Nosa Edoimioya)
# Description: Specific code to create calibration interface for any Python Robot.
# Version: 2.0

import argparse
from collections.abc import Iterator, Mapping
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

# ------NOTES-----
# 1. Where you see the #{~.~} symbol, you need to make a change. Use Ctrl+F to find all instances.
# The general flow will be the following:
#   a. Import the robot's Python SDK
#   b. Change the BOT_ID, URDF_PATH, ROBOT_MAX_FREQ, and
#      FULL_STRETCH_SHOULDER_ANGLE, FULL_STRETCH_XYZ, FULL_STRETCH_QUAT, and FULL_STRETCH_JOINTS constants
#   c. Change the IS_DEGREES constant if the robot uses degrees instead of radians
#   d. Change the code in the REQUIRED METHODS section to use the robot's SDK
#   e. If the robot has independently selected subsystems, configure subsystem_id and subsystem_id_values below.
# 2. The REQUIRED METHODS section contains methods that must be implemented for the robot to work with the
#    system identification and calibration workflow. The rest of the methods are pre-defined and should not
#    need to be changed.
# 3. The code contains examples for Standard Bots' robots, which can be used as a reference.
# 4. If you opt to use ROS for publishing joint positions, you can use the ros_manager.py file
# in the robots folder. See detailed instructions in that file.

# {~.~} Import robot's Python SDK with required modules here

# ------------------------------- EXAMPLE -------------------------------
# from standardbots import StandardBotsRobot, models
# https://docs.standardbots.com/docs/latest/-/rest/intro/configuring-sdk
# -----------------------------------------------------------------------


# User constants - EDITS REQUIRED
INTEGRATION_ID = "template"
# {~.~} [CHANGE TO ROBOT's ID PER SUBSYSTEM, IF NECESSARY] - e.g. {"left": "ID1", "right": "ID2"}
# CLI override: --robot_id ID1 ID2 (see run.py --help)
BOT_ID: dict[str | None, str] = {None: ""}
URDF_PATH = "urdf/test_robot.urdf"  # {~.~} [CHANGE TO YOUR ROBOT'S URDF FILE PATH]
ROBOT_MAX_FREQ = 250  # {~.~} [CHANGE TO ROBOT'S MAX SAMPLING FREQUENCY] in [Hz]

# Fully stretched position of the robot for calibration.
FULL_STRETCH_XYZ = [1.28989, 0.36866, 0.171]  # {~.~} [m]
FULL_STRETCH_QUAT = [0.499, 0.499, 0.499, 0.499]  # {~.~} [1]
FULL_STRETCH_JOINTS = [0.0, np.pi / 2, 0.0, 0.0, 0.0, 0.0]  # {~.~} [rad]
FULL_STRETCH_POSE_OVERRIDE = None  # {~.~} list of home pose (xyz and quaternion) to override additional height not in base height

# General constants
IS_DEGREES = False  # {~.~} [CHANGE TO TRUE IF ROBOT USES DEGREES]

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


# {~.~} OPTIONAL: Derive side-specific settings in this function from the selected ID.
# subsystem_path() must start from unscoped base roots.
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
    # {~.~} Set the hardware channel and local joint names/order for this ID.
    # {~.~} Set the selected model/TCP and calibration start poses.
    # {~.~} Derive data and sim roots from unscoped bases via subsystem_path().


_configure_subsystem(DEFAULT_SUBSYSTEM_ID)  # Initialize direct/static callers.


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
        # {~.~} Prepare the selected URDF and its meshes, registering resources here.

        def create_interface(**kwargs: Any) -> RobotInterface:
            """Create a robot interface for this CLI session.

            Args:
                **kwargs: Constructor arguments supplied by the robot launcher.

            Returns:
                The initialized interface for the selected subsystem.

            Raises:
                NotImplementedError: Until robot-specific construction is added.
            """
            # {~.~} Construct the interface, register its idempotent close with
            # resources.callback immediately after construction, then return it.
            raise NotImplementedError(
                "Implement the robot-specific CLI interface factory."
            )

        yield create_interface, model_path


DATA_LOCATION_PREFIX = str(
    subsystem_path("src/robot/data", subsystem_id, subsystem_id_values)
)  # {~.~} [CHANGE TO LOCATION DESIRED - will be robot/DATA_LOCATION_PREFIX/*]
SIM_DATA_LOCATION_PREFIX = str(
    subsystem_path(
        Path(__file__).resolve().parent / "data" / "sim",
        subsystem_id,
        subsystem_id_values,
    )
)
DEFAULT_TCP_PAYLOAD = 0.0  # {~.~} [CHANGE IF THE DEFAULT PAYLOAD IS NON_ZERO]
TCP_LINK_NAME: str | None = None  # {~.~} [SET TO THE URDF LINK AT THE PHYSICAL TCP]

MAX_ROBOT_JOINTS_BANDWIDTH = (
    5.0  # {~.~} Servo motor bandwidth. Leave as is if you don't know [Hz]
)

# {~.~} IMU information
USE_REFORGE_IMU = True
DEFAULT_IMU_COMM_MODE: Literal["ble", "usb", "virtual"] = "virtual"
DEFAULT_IMU_RECORD_MODE: Literal["streaming", "logging"] = "streaming"
DEFAULT_IMU_RECORD_FREQUENCY_HZ = ROBOT_MAX_FREQ


class RobotInterface(ArmClient):
    """Provide a concrete robot implementation for system identification and calibration.

    ``subsystem_id`` and ``subsystem_id_values`` mirror the module-level
    declarations above. Use ``None``/``None`` for legacy unscoped operation;
    for a multi-subsystem robot, derive hardware and model selection from the
    same selected ID so local calibration paths and Cloud identity stay aligned.
    Joint indices are local to the selected subsystem, not global robot indices.

    Args:
        robot_ip: Live robot internet protocol address.
        tcp_payload: Optional payload of the robot for NN prediction of
            payload changes.
        tcp_payload_com: Optional 3x1 center of mass location of the
            payload, defined relative to the origin of the TCP [meters].
        local_ip: Local internet protocol address for networked setups.
        ext_token: Robot maker SDK credential, from ``REFORGE_EXT_TOKEN``.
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
    ) -> None:
        """Initialize the robot interface and load the URDF model.

        Args:
            robot_ip: Live robot IP address.
            local_ip: Local machine IP address if required by the SDK.
            ext_token: Robot maker SDK credential, from ``REFORGE_EXT_TOKEN``.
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
            tcp_link_name: Optional URDF link to use as the default TCP frame.
            urdf_path: Optional filesystem path overriding the bundled robot model.

        Side Effects:
            Loads the URDF model and connects to robot hardware.

        Raises:
            ValueError: If the simulator sentinel, configured TCP link, payload,
                or reported joint count is invalid.
            RuntimeError: If the robot connection fails.

        Preconditions:
            The URDF file is available and the SDK is installed.
        """
        if robot_ip == "sim":
            raise ValueError(
                "RobotInterface is hardware-only; construct simulator mode "
                "through reforge_core.calibration.run_helpers."
            )

        super().__init__(
            name="My Robot", recording_data_frequency_hz=ROBOT_MAX_FREQ
        )  # {~.~} [Edit with your robot's name and sampling frequency]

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

        # Reforge API and robot ID token is needed for "joint_tracker" product
        # Add it in the CLI with `--identify`
        self.reforge_api_token = api_token
        try:
            # {~.~} Instantiate live robot mode
            self.robot = None  # [CHANGE THIS LINE]

            # ------------------- EXAMPLE --------------------
            # self.robot = StandardBotsRobot(
            #     url=robot_ip,
            #     token=ext_token,
            #     robot_kind=StandardBotsRobot.RobotKind.Live,
            # )
            # ------------------------------------------------

            # {~.~} Enable ROS control, if necessary
            # [YOUR CODE HERE]

            # ------------------------------ EXAMPLE -------------------------------
            # with self.robot.connection():
            #     ## Set teleoperation/ROS control state
            #     self.robot.ros.control.update_ros_control_state(
            #         models.ROSControlUpdateRequest(
            #             action=models.ROSControlStateEnum.Enabled,
            #             # to disable: action=models.ROSControlStateEnum.Disabled,
            #         )
            #     )

            #     # Get teleoperation state
            #     self.state = self.robot.ros.status.get_ros_control_state().ok()
            #     # Enable the robot, make sure the E-stop is released before enabling
            #     print("Enabling live robot...")
            # -----------------------------------------------------------------------

            # {~.~} Unbrake the robot if not operational
            # [YOUR CODE HERE]

            # --------------- EXAMPLE -----------------
            # self.robot.movement.brakes.unbrake().ok()
            # -----------------------------------------

            # Set ID for robot
            self.id = BOT_ID[subsystem_id] if robot_id is None else robot_id

            # Should be equivalent to Dynamics model joints
            num_joints_sdk = len(self._get_joint_positions())
            if num_joints_sdk != self.num_joints:
                raise RuntimeError(
                    f"Number of robot joints in URDF ({self.num_joints}) is not equivalent to the number"
                    f"of joints returned by the robot SDK ({num_joints_sdk})."
                )
            self.pose_length = len(self.get_tcp_pose())

        except Exception as e:
            # Print exception error message
            raise RuntimeError(f"Error getting {robot_ip} operational: {str(e)}")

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

    # {~.~} REQUIRED METHODS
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
        if IS_DEGREES:
            target_joints = list(np.rad2deg(angle) for angle in target_joints)

        arm = self._require_connected_arm()  # noqa: F841
        # ------------------------------------ EXAMPLE -------------------------------------
        # update_request = models.ArmPositionUpdateRequest(
        #     kind=models.ArmPositionUpdateRequestKindEnum.JointRotation,
        #     joint_rotation=models.ArmJointRotations(
        #         joints=target_joint)
        # )

        # response = arm.movement.position.set_arm_position(body=update_request).ok()
        # ----------------------------------------------------------------------------------

        # {~.~} Return 0 for success - edit after implementation and testing
        return 1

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

        arm = self._require_connected_arm()  # noqa: F841

        # ---------------------------------- EXAMPLE ------------------------------------
        # quatx, quaty, quatz, quatw = target_quat
        # move_quat = models.Orientation(
        #                 kind=models.OrientationKindEnum.Quaternion,
        #                 quaternion=models.Quaternion(x=quatx,
        #                                              y=quaty,
        #                                              z=quatz,
        #                                              w=quatw
        #                                              ),
        #             )
        # x, y, z = target_xyz
        # move_xyz = models.Position(
        #                 unit_kind=models.LinearUnitKind.Meters,
        #                 x=x,
        #                 y=y,
        #                 z=z
        #             )

        # update_request = models.ArmPositionUpdateRequest(
        #     kind=models.ArmPositionUpdateRequestKindEnum.TooltipPosition,
        #     tooltip_position=models.PositionAndOrientation(
        #         position=move_xyz,
        #         orientation=move_quat)
        # )

        # response = arm.movement.position.set_arm_position(body=update_request).ok()
        # ----------------------------------------------------------------------------------

        # {~.~} Return 0 for success - edit after implementation and testing
        return 1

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
        arm = self._require_connected_arm()  # noqa: F841

        # {~.~} Publish joint positions to the robot
        # [YOUR CODE HERE -- see example below]

        # ------------------------------ EXAMPLE ------------------------------
        # cmd_q = list(q)
        # if IS_DEGREES:
        #     cmd_q = [np.rad2deg(value) for value in cmd_q]

        # code = arm.set_servo_angle_j(
        #     angles=cmd_q,
        #     wait=wait,
        # )
        # ---------------------------------------------------------------------

        # {~.~} Return 0 for success - edit after implementation and testing
        return 1

    def enter_position_mode(self) -> Optional[int | None]:
        """
        Ensure the controller is in point-to-point position mode before issuing queued P2P moves.

        Returns:
            the mode/state codes so they can be inspected when debugging.
        """
        arm = self._require_connected_arm()  # noqa: F841

        # ------------------------------ EXAMPLE ------------------------------
        # arm.clean_error()
        # arm.clean_warn()
        # code_mode = arm.set_mode(0) # 0 = position mode
        # code_state = arm.set_state(0) # start
        # ----------------------------------------------------------------------

        # {~.~} Return 0 for success - edit after implementation and testing
        return 1

    def enter_servo_mode(self) -> Optional[int | None]:
        """Ensure the controller is set to servo control mode.

        Returns:
            the mode/state codes so they can be inspected when debugging.
        """
        arm = self._require_connected_arm()  # noqa: F841

        # ------------------------------ EXAMPLE ------------------------------
        # code_en = arm.motion_enable(enable=True)
        # code_mode = arm.set_mode(1)  # 1 = servo mode
        # code_state = arm.set_state(0)  # start
        # ----------------------------------------------------------------------

        # {~.~} Return 0 for success - edit after implementation and testing
        return 1

    def supports_teaching_mode(self) -> bool:
        """Return whether the robot supports manual teaching mode.

        Override this method when the robot SDK supports hand-guided teaching.

        Returns:
            `bool` indicating whether manual teaching mode is implemented.
        """
        return False

    def enter_teaching_mode(self) -> Optional[int | None]:
        """Ensure the controller is set to manual teaching mode.

        Override this method with the robot SDK's teaching-mode command.

        Returns:
            Vendor-specific mode/state code when available.
        """
        arm = self._require_connected_arm()  # noqa: F841

        # {~.~} Enable manual teaching mode using the robot SDK.
        # [YOUR CODE HERE]

        # {~.~} Return 0 for success - edit after implementation and testing
        return 1

    def supports_flange_button(self) -> bool:
        """Return whether the robot exposes a readable flange button.

        Override this method when the robot SDK exposes a button or equivalent
        operator input near the tool flange.

        Returns:
            `bool` indicating whether flange-button reads are implemented.
        """
        return False

    def read_flange_button_pressed(self) -> bool:
        """Return whether the flange button is currently pressed.

        Override this method with the robot SDK's flange-button read.

        Returns:
            `bool` indicating the current flange-button state.
        """
        arm = self._require_connected_arm()  # noqa: F841

        # {~.~} Read the flange-button state using the robot SDK.
        # [YOUR CODE HERE]

        return False

    def supports_close_gripper(self) -> bool:
        """Return whether gripper opening and closing are implemented.

        Override this method once hardware motion in ``gripper_closed`` is
        implemented.

        Returns:
            False until this integration implements gripper motion.
        """
        return False

    def gripper_closed(self, closed: bool) -> None:
        """Close or fully open the gripper and wait for motion to finish.

        Implementations must set ``self.gripper_used = True`` at the first
        accepted gripper actuation, or during bring-up if the gripper is found
        holding a payload. Once used, shutdown should require an explicit
        operator choice to release the grasp. Bring-up may move the gripper only if
        the vendor SDK does so while enabling the arm; document that motion and its
        empty-jaw requirement.

        Args:
            closed: True closes until the endpoint or until holding an object;
                False fully opens the gripper.

        Raises:
            NotImplementedError: Until this integration implements gripper motion.
        """
        raise NotImplementedError("Gripper motion is unavailable in this integration.")

    def get_joint_state(self) -> tuple[list[float], list[float], list[float]]:
        """Return one joint state sample as ``(q, qd, tau)``.

        Returns:
            Tuple of three lists: joint positions `q` [rad], velocities `qd` [rad/s],
            and efforts/currents `tau` [SDK units].
        """
        arm = self._require_connected_arm()  # noqa: F841
        q: list[float] = []
        qd: list[float] = []
        tau: list[float] = []

        # ------------------------------ EXAMPLE ------------------------------
        # code, payload = arm.get_joint_states()
        # if code != 0:
        #     raise RuntimeError(f"get_joint_states returned code {code}")
        # q, qd, tau = payload
        # q = list(q[: self.num_joints])
        # qd = list(qd[: self.num_joints])
        # tau = list(tau[: self.num_joints])
        # ----------------------------------------------------------------------

        if not IS_DEGREES:
            q = [np.deg2rad(value) for value in q]
            qd = [np.deg2rad(value) for value in qd]

        return q, qd, tau

    def get_tcp_pose(self) -> list[float]:
        """Return TCP pose as ``[x, y, z, qx, qy, qz, qw]``.

        Returns:
            List of 7 floats representing the TCP pose in meters for positions
            and unitless normalized for quaternions.
        """
        position: list[float] = []
        quat: list[float] = []
        arm = self._require_connected_arm()  # noqa: F841

        # ------------------------------ EXAMPLE ------------------------------
        # code, pose = arm.get_position_aa()

        # if code != 0:
        #     raise Exception(f"Unreliable TCP pose! Return code {code}")

        # # Additional operations may be needed depending on pose return style
        # # Decompose pose if necessary
        # position, axang = pose[:3], pose[3:]

        # # Convert position coordinates to meters
        # position = [coord / 1000.0 for coord in position]

        # # Convert rotation coordinates to radians, if necessary
        # if not IS_DEGREES:
        #     axang = [np.deg2rad(coord) for coord in axang]

        # # Convert axis-angle to quaternion
        # from scipy.spatial.transform import Rotation as R
        # quat = R.from_rotvec(axang).as_quat().tolist()
        # ----------------------------------------------------------------------

        # Return tooltip pose as a list
        return [*position, *quat]

    # {~.~} END OF REQUIRED METHODS

    # {~.~} OPTIONAL OVERRIDES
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

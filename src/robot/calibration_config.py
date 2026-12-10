"""Load and validate an offline Trossen Reforge calibration profile.

The profile schema and validation policy are ported from the authoritative
Trossen vendor overlay's ``reforge_calibration/config.py`` so this integration
owns its runtime parser instead of relying on an external checkout.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import ipaddress
import math
import os
from pathlib import Path
from typing import Any
import xml.etree.ElementTree as ET

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10 support for config-only validation.
    import tomli as tomllib  # type: ignore[no-redef]


_MODELS = {"wxai_v0", "vxai_v0_right", "vxai_v0_left"}
_END_EFFECTORS = {
    "wxai_v0_base",
    "wxai_v0_leader",
    "wxai_v0_follower",
    "vxai_v0_base",
    "no_gripper",
}


class CalibrationType(str, Enum):
    """Calibration workflows available through the Trossen adapter."""

    JOINT_TRACKER = "joint_tracker"
    SHAPER = "shaper"
    BACKLASH = "backlash"
    PD_TUNER = "pd_tuner"


_ROOT_KEYS = {"robot_id", "robot", "calibration", "imu", "output"}
_ROBOT_KEYS = {
    "model",
    "end_effector",
    "urdf_path",
    "joint_names",
    "start_joints_rad",
    "joint_limits_rad",
}
_CALIBRATION_KEYS = {
    "sample_frequency_hz",
    "max_displacement_rad",
    "max_velocity_rad_s",
    "max_acceleration_rad_s2",
    "start_pose",
    "start_axis",
    "sysid_type",
    "num_angles",
    "num_radii",
}
_IMU_KEYS = {
    "record_mode",
    "communication_mode",
    "record_frequency_hz",
    "to_tcp_xyz_m",
    "to_tcp_quaternion_xyzw",
}
_OUTPUT_KEYS = {"root"}


@dataclass(frozen=True, slots=True)
class ReforgeCalibrationConfig:
    """Hold validated, non-secret inputs for one Trossen calibration.

    Paths are resolved relative to the profile file. Joint values and limits
    are in native arm order and radians; the controller reports efforts in Nm.
    """

    robot_id: str
    model: str
    end_effector: str
    urdf_path: Path
    joint_names: tuple[str, ...]
    start_joints_rad: tuple[float, ...]
    joint_limits_rad: tuple[tuple[float, float], ...]
    sample_frequency_hz: float
    max_displacement_rad: float
    max_velocity_rad_s: float
    max_acceleration_rad_s2: float
    start_pose: int
    start_axis: int
    sysid_type: CalibrationType
    num_angles: int
    num_radii: int
    imu_record_mode: str
    imu_communication_mode: str
    imu_record_frequency_hz: float
    imu_to_tcp_xyz_m: tuple[float, float, float]
    imu_to_tcp_quaternion_xyzw: tuple[float, float, float, float] | None
    output_root: Path


def _table(value: Any, name: str, allowed: set[str]) -> dict[str, Any]:
    """Require a table with no unknown keys."""
    if not isinstance(value, dict):
        raise ValueError(f"{name} must be a TOML table.")
    unknown = set(value) - allowed
    if unknown:
        raise ValueError(f"Unknown {name} key(s): {', '.join(sorted(unknown))}.")
    return value


def _finite_number(value: Any, name: str, *, positive: bool = False) -> float:
    """Return a finite numeric value, optionally requiring positivity."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number.")
    result = float(value)
    if not math.isfinite(result) or (positive and result <= 0.0):
        qualifier = "finite and greater than zero" if positive else "finite"
        raise ValueError(f"{name} must be {qualifier}.")
    return result


def _vector(value: Any, length: int, name: str) -> tuple[float, ...]:
    """Validate one fixed-size finite numeric vector."""
    if not isinstance(value, list) or len(value) != length:
        raise ValueError(f"{name} must contain exactly {length} values.")
    return tuple(
        _finite_number(item, f"{name}[{index}]") for index, item in enumerate(value)
    )


def _validate_urdf(path: Path, joint_names: tuple[str, ...]) -> None:
    """Require an existing URDF whose six movable joints match configured order."""
    if not path.is_file():
        raise ValueError(f"URDF file does not exist: {path}")
    try:
        root = ET.parse(path).getroot()
    except (ET.ParseError, OSError) as error:
        raise ValueError(f"Unable to read URDF file: {path}") from error
    movable = tuple(
        element.attrib.get("name", "")
        for element in root.findall("joint")
        if element.attrib.get("type") not in {None, "fixed"}
    )
    if len(movable) != 6 or movable != joint_names:
        raise ValueError(
            "URDF movable-joint order must exactly match the six configured "
            f"Trossen arm joints; found {movable!r}."
        )


def load_config(path: str | Path) -> ReforgeCalibrationConfig:
    """Read TOML and validate every static input before driver construction.

    Relative URDF and output paths resolve from the configuration file's
    directory. This function performs no network, cloud, or driver operation.
    """
    config_path = Path(path).expanduser().resolve()
    try:
        with config_path.open("rb") as source:
            raw = tomllib.load(source)
    except (OSError, tomllib.TOMLDecodeError) as error:
        raise ValueError(f"Unable to load configuration: {config_path}") from error

    root = _table(raw, "root", _ROOT_KEYS)
    robot = _table(root.get("robot"), "robot", _ROBOT_KEYS)
    calibration = _table(root.get("calibration"), "calibration", _CALIBRATION_KEYS)
    imu = _table(root.get("imu"), "imu", _IMU_KEYS)
    output = _table(root.get("output"), "output", _OUTPUT_KEYS)

    robot_id = root.get("robot_id")
    if not isinstance(robot_id, str) or not robot_id.strip():
        raise ValueError("robot_id must be a non-empty stable Reforge identity.")
    if robot_id in {".", ".."} or "/" in robot_id or "\\" in robot_id:
        raise ValueError("robot_id must be one path-safe identity component.")
    model = robot.get("model")
    if not isinstance(model, str) or model not in _MODELS:
        raise ValueError(f"robot.model must be one of {sorted(_MODELS)}.")
    end_effector = robot.get("end_effector")
    if not isinstance(end_effector, str) or end_effector not in _END_EFFECTORS:
        raise ValueError(f"robot.end_effector must be one of {sorted(_END_EFFECTORS)}.")
    if model.startswith("wxai") and end_effector not in {
        "wxai_v0_base",
        "wxai_v0_leader",
        "wxai_v0_follower",
        "no_gripper",
    }:
        raise ValueError("End effector is incompatible with the selected WXAI model.")
    if model.startswith("vxai") and end_effector not in {"vxai_v0_base", "no_gripper"}:
        raise ValueError("End effector is incompatible with the selected VXAI model.")

    names = robot.get("joint_names")
    if (
        not isinstance(names, list)
        or len(names) != 6
        or any(not isinstance(n, str) or not n for n in names)
    ):
        raise ValueError(
            "robot.joint_names must name exactly six arm joints in Trossen order."
        )
    joint_names = tuple(names)
    if len(set(joint_names)) != 6:
        raise ValueError("robot.joint_names must be unique.")
    start_joints = _vector(robot.get("start_joints_rad"), 6, "robot.start_joints_rad")
    raw_limits = robot.get("joint_limits_rad")
    if not isinstance(raw_limits, list) or len(raw_limits) != 6:
        raise ValueError("robot.joint_limits_rad must contain six [min, max] pairs.")
    joint_limits: list[tuple[float, float]] = []
    for index, pair in enumerate(raw_limits):
        bounds = _vector(pair, 2, f"robot.joint_limits_rad[{index}]")
        if bounds[0] >= bounds[1] or not bounds[0] <= start_joints[index] <= bounds[1]:
            raise ValueError(
                f"Joint {index} limits must be ordered and contain the start pose."
            )
        joint_limits.append((bounds[0], bounds[1]))

    urdf_value = robot.get("urdf_path")
    if not isinstance(urdf_value, str) or not urdf_value.strip():
        raise ValueError("robot.urdf_path must be a non-empty path.")
    urdf_path = (config_path.parent / urdf_value).resolve()
    _validate_urdf(urdf_path, joint_names)
    output_root_value = output.get("root")
    if not isinstance(output_root_value, str) or not output_root_value.strip():
        raise ValueError("output.root must be a non-empty path.")
    output_root = (config_path.parent / output_root_value).resolve()
    if output_root.exists() and not output_root.is_dir():
        raise ValueError("output.root must resolve to a directory path.")
    writable_parent = output_root if output_root.exists() else output_root.parent
    while not writable_parent.exists() and writable_parent != writable_parent.parent:
        writable_parent = writable_parent.parent
    if not writable_parent.is_dir() or not os.access(writable_parent, os.W_OK):
        raise ValueError(f"Output location is not writable: {writable_parent}")

    sysid_type_value = calibration.get(
        "sysid_type", CalibrationType.JOINT_TRACKER.value
    )
    try:
        sysid_type = CalibrationType(sysid_type_value)
    except (ValueError, TypeError) as error:
        raise ValueError(
            "calibration.sysid_type must be joint_tracker, shaper, backlash, or pd_tuner."
        ) from error
    sample_frequency_hz = _finite_number(
        calibration.get("sample_frequency_hz", 200),
        "calibration.sample_frequency_hz",
        positive=True,
    )
    if not 1.0 <= sample_frequency_hz <= 200.0:
        raise ValueError(
            "calibration.sample_frequency_hz must be within the supported "
            "1–200 Hz Trossen recording range."
        )
    max_displacement = _finite_number(
        calibration.get("max_displacement_rad", 0.2),
        "calibration.max_displacement_rad",
        positive=True,
    )
    max_velocity = _finite_number(
        calibration.get("max_velocity_rad_s", 0.5),
        "calibration.max_velocity_rad_s",
        positive=True,
    )
    max_acceleration = _finite_number(
        calibration.get("max_acceleration_rad_s2", 1.0),
        "calibration.max_acceleration_rad_s2",
        positive=True,
    )

    for key in ("start_pose", "start_axis", "num_angles", "num_radii"):
        value = calibration.get(
            key,
            {"start_pose": 0, "start_axis": 0, "num_angles": 5, "num_radii": 3}[key],
        )
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError(f"calibration.{key} must be a non-negative integer.")
    if calibration.get("num_angles", 5) == 0 or calibration.get("num_radii", 3) == 0:
        raise ValueError(
            "calibration.num_angles and num_radii must be greater than zero."
        )
    if calibration.get("start_axis", 0) != 0:
        raise ValueError(
            "calibration.start_axis must be zero when commanding all six arm joints."
        )
    if calibration.get("start_pose", 0) >= (
        calibration.get("num_angles", 5) * calibration.get("num_radii", 3)
    ):
        raise ValueError("calibration.start_pose must identify a configured pose.")

    record_mode = imu.get("record_mode", "streaming")
    communication_mode = imu.get("communication_mode", "virtual")
    if not isinstance(record_mode, str) or record_mode not in {"streaming", "logging"}:
        raise ValueError("imu.record_mode must be 'streaming' or 'logging'.")
    if not isinstance(communication_mode, str) or communication_mode not in {
        "ble",
        "usb",
        "virtual",
    }:
        raise ValueError("imu.communication_mode must be 'ble', 'usb', or 'virtual'.")
    imu_xyz = _vector(imu.get("to_tcp_xyz_m", [0.0, 0.0, 0.043]), 3, "imu.to_tcp_xyz_m")
    raw_quaternion = imu.get("to_tcp_quaternion_xyzw")
    quaternion = (
        None
        if raw_quaternion is None
        else _vector(raw_quaternion, 4, "imu.to_tcp_quaternion_xyzw")
    )
    if quaternion is not None and math.isclose(
        math.sqrt(sum(v * v for v in quaternion)), 0.0
    ):
        raise ValueError("imu.to_tcp_quaternion_xyzw must have non-zero magnitude.")
    imu_frequency = _finite_number(
        imu.get("record_frequency_hz", sample_frequency_hz),
        "imu.record_frequency_hz",
        positive=True,
    )

    try:
        start_pose = int(calibration.get("start_pose", 0))
        start_axis = int(calibration.get("start_axis", 0))
        num_angles = int(calibration.get("num_angles", 5))
        num_radii = int(calibration.get("num_radii", 3))
    except (TypeError, ValueError) as error:
        raise ValueError("Calibration count settings must be integers.") from error

    return ReforgeCalibrationConfig(
        robot_id=robot_id,
        model=model,
        end_effector=end_effector,
        urdf_path=urdf_path,
        joint_names=joint_names,
        start_joints_rad=start_joints,
        joint_limits_rad=tuple(joint_limits),
        sample_frequency_hz=sample_frequency_hz,
        max_displacement_rad=max_displacement,
        max_velocity_rad_s=max_velocity,
        max_acceleration_rad_s2=max_acceleration,
        start_pose=start_pose,
        start_axis=start_axis,
        sysid_type=sysid_type,
        num_angles=num_angles,
        num_radii=num_radii,
        imu_record_mode=record_mode,
        imu_communication_mode=communication_mode,
        imu_record_frequency_hz=imu_frequency,
        imu_to_tcp_xyz_m=(imu_xyz[0], imu_xyz[1], imu_xyz[2]),
        imu_to_tcp_quaternion_xyzw=(
            None
            if quaternion is None
            else (quaternion[0], quaternion[1], quaternion[2], quaternion[3])
        ),
        output_root=output_root,
    )


def validate_session_ip(value: str) -> str:
    """Return a normalized session IP address without using it as identity."""
    try:
        return str(ipaddress.ip_address(value))
    except ValueError as error:
        raise ValueError("--ip must be a valid IPv4 or IPv6 address.") from error


@dataclass(frozen=True, slots=True)
class EffectiveCalibrationConfig:
    """Hold one validated, non-secret profile and selected controller address.

    CLI and browser hosts render this same object before allowing a run. A
    credential is never stored here; `cloud_ready` records only readiness.
    """

    profile: ReforgeCalibrationConfig
    session_ip: str
    selected_type: CalibrationType
    cloud_ready: bool

    def summary(self) -> str:
        """Return the operator review text without credentials."""
        profile = self.profile
        if self.selected_type is CalibrationType.JOINT_TRACKER:
            cloud_status = "ready" if self.cloud_ready else "host credential required"
        else:
            cloud_status = "not required for capture"
        return (
            "Trossen Reforge profile:\n"
            f"  Calibration type: {self.selected_type.value}\n"
            f"  Reforge robot ID: {profile.robot_id}\n"
            f"  Session IP: {self.session_ip}\n"
            f"  Model / end effector: {profile.model} / {profile.end_effector}\n"
            f"  URDF: {profile.urdf_path}\n"
            f"  Arm joints: {', '.join(profile.joint_names)}\n"
            f"  Safe start [rad]: {list(profile.start_joints_rad)}\n"
            f"  Motion envelope [rad]: {list(profile.joint_limits_rad)}\n"
            f"  Requested rate: {profile.sample_frequency_hz:g} Hz (Trossen target: 200 Hz)\n"
            f"  IMU: Reforge/{profile.imu_record_mode} over {profile.imu_communication_mode}\n"
            f"  Output root: {profile.output_root}\n"
            f"  Cloud readiness: {cloud_status}"
        )


def preflight_config(
    config_path: str | Path,
    session_ip: str,
    selected_type: CalibrationType | str,
    *,
    cloud_ready: bool = False,
    require_run_ready: bool = False,
) -> EffectiveCalibrationConfig:
    """Validate effective Trossen settings without opening a driver.

    `selected_type` must agree with the profile's type, so a stale browser
    choice or CLI override cannot silently run another workflow. The caller
    checks host credential availability and passes only its boolean result.

    Args:
        config_path: TOML profile path.
        session_ip: Current controller IP, separate from robot identity.
        selected_type: Explicitly reviewed calibration workflow.
        cloud_ready: Whether the host has a usable Reforge credential.
        require_run_ready: Block a Joint Tracker run if its credential is absent.

    Returns:
        One immutable configuration shared by CLI and browser composition.

    Raises:
        ValueError: If any profile, selection, address, or readiness check fails.
    """
    profile = load_config(config_path)
    ip = validate_session_ip(session_ip)
    try:
        selection = CalibrationType(selected_type)
    except (ValueError, TypeError) as error:
        raise ValueError(
            "Selected calibration type must be joint_tracker, shaper, backlash, or pd_tuner."
        ) from error
    if selection is not profile.sysid_type:
        raise ValueError(
            "Selected calibration type does not match calibration.sysid_type."
        )
    if (
        require_run_ready
        and selection is CalibrationType.JOINT_TRACKER
        and not cloud_ready
    ):
        raise ValueError(
            "Joint Tracker requires a host REFORGE_API_KEY before opening a driver."
        )
    return EffectiveCalibrationConfig(profile, ip, selection, cloud_ready)

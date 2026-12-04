"""Local-app provider and capture for the canonical Trossen ArmClient."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import fields, replace
from hashlib import sha256
import math
from pathlib import Path
from types import ModuleType
from typing import Any, cast

import numpy as np

from reforge_core.app import (
    ArmClientLease,
    ArmClientOpenError,
    ArmClientProvider,
    ArmDataField,
    Capability,
    ReviewedAppSettings,
    RetryableCleanup,
    RunContext,
    RunRequest,
    RunResult,
    TelemetryDeclaration,
    WorkflowDeclaration,
)
from reforge_core.calibration.runner import CalibrationRequest
from reforge_core.hw_interfaces.arm_client import ArmClient
from robot.app_composition import (
    SharedCalibrationCapture,
    _JointPositionTelemetryReader,
)


_MODEL_BY_NAME = {
    "wxai_v0": "wxai_v0",
    "vxai_v0_right": "vxai_v0_right",
    "vxai_v0_left": "vxai_v0_left",
}
_EFFECTOR_BY_NAME = {
    value: value
    for value in (
        "wxai_v0_base",
        "wxai_v0_leader",
        "wxai_v0_follower",
        "vxai_v0_base",
        "no_gripper",
    )
}


class TrossenAppProvider(ArmClientProvider):
    """Review Trossen profile inputs and lazily open the canonical integration."""

    def __init__(
        self,
        profile_loader: Callable[[Path], Any],
        *,
        module: ModuleType,
        profile_path: str | Path,
        driver_factory: Callable[[], Any] | None = None,
        api_token: str | None = None,
        allow_workflow_override: bool = False,
        use_reforge_imu: bool = True,
        tcp_payload: float | None = None,
        tcp_payload_com: tuple[float, float, float] | None = None,
    ) -> None:
        """Keep profile parsing and driver construction behind explicit hooks.

        Args:
            profile_loader: Offline parser supplied by the Trossen launcher.
            module: Explicit canonical or flattened Trossen robot-interface module.
            profile_path: Profile file whose bytes participate in review identity.
            driver_factory: Lazy Trossen driver constructor, primarily for tests.
            api_token: Optional host credential, held outside reviewed settings.
            use_reforge_imu: Whether the canonical interface uses its Reforge IMU.
            tcp_payload: Optional TCP payload mass [kg] override.
            tcp_payload_com: Optional TCP payload center of mass [m] override.
        """
        if not isinstance(module.RobotInterface, type):
            raise TypeError("The selected module must export RobotInterface.")
        self._module = module
        self._profile_loader = profile_loader
        self._profile_path = Path(profile_path).expanduser().resolve()
        self._driver_factory = driver_factory
        self._api_token = api_token
        self._allow_workflow_override = allow_workflow_override
        self._use_reforge_imu = use_reforge_imu
        self._tcp_payload = tcp_payload
        self._tcp_payload_com = tcp_payload_com
        self._profiles_by_identity: dict[str, tuple[Any, str]] = {}

    def review(self, settings: Mapping[str, object]) -> ReviewedAppSettings:
        """Validate profile selection and expose only safe, stable review data."""
        session_ip = settings.get("session_ip")
        selected_type = settings.get("selected_type")
        if not isinstance(session_ip, str) or not isinstance(selected_type, str):
            raise ValueError("Trossen review requires session_ip and selected_type.")
        from .calibration_config import validate_session_ip

        session_ip = validate_session_ip(session_ip)
        profile = self._profile_loader(self._profile_path)
        if str(profile.sysid_type.value) != selected_type:
            if not self._allow_workflow_override:
                raise ValueError(
                    "Selected workflow must match calibration.sysid_type in the reviewed profile."
                )
            from .calibration_config import CalibrationType

            profile = replace(profile, sysid_type=CalibrationType(selected_type))

        digest = sha256()
        digest.update(self._profile_path.read_bytes())
        digest.update(Path(profile.urdf_path).read_bytes())
        digest.update(
            repr(
                tuple(getattr(profile, field.name) for field in fields(profile))
            ).encode()
        )
        digest.update(session_ip.encode())
        digest.update(selected_type.encode())
        cloud_ready = bool(self._api_token and self._api_token.strip())
        digest.update(str(cloud_ready).encode())
        identity = digest.hexdigest()
        self._profiles_by_identity.clear()
        self._profiles_by_identity[identity] = (profile, session_ip)

        config: dict[str, object] = {
            "robot_id": profile.robot_id,
            "session_ip": session_ip,
            "selected_type": selected_type,
            "model": profile.model,
            "end_effector": profile.end_effector,
            "urdf_path": str(profile.urdf_path),
            "joint_names": list(profile.joint_names),
            "start_joints_rad": list(profile.start_joints_rad),
            "joint_limits_rad": [list(pair) for pair in profile.joint_limits_rad],
            "sample_frequency_hz": profile.sample_frequency_hz,
            "max_displacement_rad": profile.max_displacement_rad,
            "max_velocity_rad_s": profile.max_velocity_rad_s,
            "max_acceleration_rad_s2": profile.max_acceleration_rad_s2,
            "start_pose": profile.start_pose,
            "start_axis": profile.start_axis,
            "num_angles": profile.num_angles,
            "num_radii": profile.num_radii,
            "imu_record_mode": profile.imu_record_mode,
            "imu_communication_mode": profile.imu_communication_mode,
            "imu_record_frequency_hz": profile.imu_record_frequency_hz,
            "imu_to_tcp_xyz_m": list(profile.imu_to_tcp_xyz_m),
            "imu_to_tcp_quaternion_xyzw": (
                list(profile.imu_to_tcp_quaternion_xyzw)
                if profile.imu_to_tcp_quaternion_xyzw is not None
                else None
            ),
            "output_root": str(profile.output_root),
            "cloud_ready": cloud_ready,
        }
        workflows = {
            "trossen_connect": WorkflowDeclaration(
                Capability.CONNECT_TEST,
                frozenset({ArmDataField.JOINT_POSITION}),
                telemetry=TelemetryDeclaration(
                    "Trossen controller output", "new native sample within 100 ms"
                ),
            )
        }
        capabilities = {Capability.CONNECT_TEST}
        if selected_type != "joint_tracker" or cloud_ready:
            workflows["trossen_calibration"] = WorkflowDeclaration(
                Capability.CALIBRATION,
                frozenset(
                    {
                        ArmDataField.JOINT_POSITION,
                        ArmDataField.JOINT_VELOCITY,
                        ArmDataField.JOINT_EFFORT,
                        ArmDataField.IMU_SAMPLE,
                    }
                ),
                imu_source=(
                    f"Reforge {profile.imu_record_mode} IMU over "
                    f"{profile.imu_communication_mode}"
                ),
                requires_native_timestamp=True,
            )
            capabilities.add(Capability.CALIBRATION)
        return ReviewedAppSettings(identity, config, frozenset(capabilities), workflows)

    def open(self, reviewed: ReviewedAppSettings) -> ArmClientLease:
        """Configure the selected controller only after app admission."""
        try:
            profile, session_ip = self._profiles_by_identity[reviewed.identity]
        except KeyError as error:
            raise ValueError(
                "Trossen review is stale or belongs to another provider."
            ) from error
        import trossen_arm

        driver_factory = self._driver_factory or trossen_arm.TrossenArmDriver
        driver = driver_factory()
        module = self._module
        client = object.__new__(module.RobotInterface)
        partial_cleanup = _TrossenPartialOpenCleanup(client, driver)
        cleanup = RetryableCleanup(partial_cleanup.close)
        try:
            model = getattr(trossen_arm.Model, _MODEL_BY_NAME[profile.model])
            end_effector = getattr(
                trossen_arm.StandardEndEffector, _EFFECTOR_BY_NAME[profile.end_effector]
            )
            driver.configure(model, end_effector, session_ip, False)
            _validate_open_controller(driver, profile)
            constructor_options: dict[str, object] = {
                "robot_ip": session_ip,
                "api_token": self._api_token or "",
                "robot_id": profile.robot_id,
                "calibration_config": profile,
                "configured_driver": driver,
                "use_reforge_imu": self._use_reforge_imu,
            }
            if self._tcp_payload is not None:
                constructor_options["tcp_payload"] = self._tcp_payload
            if self._tcp_payload_com is not None:
                constructor_options["tcp_payload_com"] = self._tcp_payload_com
            module.RobotInterface.__init__(client, **constructor_options)
        except Exception as error:
            try:
                cleanup.close()
            except Exception:
                raise ArmClientOpenError(error, cleanup) from None
            raise

        telemetry = _JointPositionTelemetryReader(
            cast(ArmClient, client),
            joint_count=len(profile.joint_names),
            thread_name="trossen-app-joint-telemetry",
        )
        return ArmClientLease(
            client,
            lambda: _close_trossen_session(telemetry, cleanup),
            subscribe_joint_positions=telemetry.subscribe,
        )


def _validate_open_controller(driver: Any, profile: Any) -> None:
    """Require six finite measured joints and controller limits containing review."""
    limits = tuple(driver.get_joint_limits())
    if len(limits) not in (6, 7):
        raise ValueError("Trossen controller did not report six arm joints.")
    for index, limit in enumerate(limits[:6]):
        lower = float(limit.position_min)
        upper = float(limit.position_max)
        requested_lower, requested_upper = profile.joint_limits_rad[index]
        if (
            not math.isfinite(lower)
            or not math.isfinite(upper)
            or lower > requested_lower
            or upper < requested_upper
        ):
            raise ValueError("Reviewed joint limits exceed controller limits.")
    positions = np.asarray(driver.get_robot_output().joint.arm.positions, dtype=float)
    if positions.shape != (6,) or not np.all(np.isfinite(positions)):
        raise ValueError("Trossen returned invalid initial arm positions.")


def _close_trossen_session(
    telemetry: _JointPositionTelemetryReader, cleanup: RetryableCleanup
) -> None:
    """Quiesce live telemetry before retryable controller transport cleanup."""
    telemetry.close()
    cleanup.close()


class _TrossenPartialOpenCleanup:
    """Retain Trossen client/driver ownership across partial-open retries."""

    def __init__(self, client: Any, driver: Any) -> None:
        """Hold the canonical instance before its initializer may acquire resources."""
        self._client = client
        self._driver = driver
        self._arm_recorder_stopped = False
        self._imu_recorders_stopped = False
        self._driver_closed = False

    def close(self) -> None:
        """Stop completed client resources, then perform non-reboot driver cleanup."""
        if not self._arm_recorder_stopped:
            if hasattr(self._client, "_record_thread"):
                if not getattr(self._client, "recording_quiesced", False):
                    status = self._client.stop_recording()
                    if not status.ok and status.running:
                        raise RuntimeError("Trossen arm recorder did not stop cleanly.")
            self._arm_recorder_stopped = True

        if not self._imu_recorders_stopped:
            manager = getattr(self._client, "arm_imu_manager", None)
            if manager is not None and not manager.recorders_quiesced:
                manager.stop_recording()
            self._imu_recorders_stopped = True

        if not self._driver_closed:
            self._driver.cleanup(reboot_controller=False)
            self._driver_closed = True


class TrossenCalibrationCapture(SharedCalibrationCapture):
    """Preserve the Trossen profile while reusing shared capture ownership."""

    def __init__(
        self,
        arm: Any,
        profile: Any,
        *,
        api_token: str | None,
        capability: Capability,
    ) -> None:
        """Map the validated Trossen profile into the shared runner request."""
        if capability is Capability.CALIBRATION:
            request = CalibrationRequest(
                sample_frequency_hz=profile.sample_frequency_hz,
                axes_to_command=6,
                max_displacement_rad=profile.max_displacement_rad,
                max_velocity_rad_s=profile.max_velocity_rad_s,
                max_acceleration_rad_s2=profile.max_acceleration_rad_s2,
                sysid_type=profile.sysid_type,
                num_angles=profile.num_angles,
                num_radii=profile.num_radii,
                start_pose=profile.start_pose,
                start_axis=profile.start_axis,
                imu_to_tcp_x_m=profile.imu_to_tcp_xyz_m[0],
                imu_to_tcp_y_m=profile.imu_to_tcp_xyz_m[1],
                imu_to_tcp_z_m=profile.imu_to_tcp_xyz_m[2],
                imu_to_tcp_quaternion_xyzw=profile.imu_to_tcp_quaternion_xyzw,
                identify_cloud_action=(profile.sysid_type.value == "joint_tracker"),
                robot_id=profile.robot_id,
            )
            super().__init__(
                arm,
                request,
                output_root=profile.output_root,
                robot_id=profile.robot_id,
                api_token=api_token,
                integration_id="trossen_arm",
            )
        else:
            # The connect workflow has no acquisition request, but keeps the
            # same instance attributes used by the legacy workflow host.
            self._arm = arm
            self._profile = profile
            self._api_token = api_token
            self._capability = capability
        self._profile = profile
        self._api_token = api_token
        self._capability = capability

    def run(self, context: RunContext) -> RunResult:
        """Keep Trossen's read-only connect check and share calibration cleanup."""
        if self._capability is Capability.CONNECT_TEST:
            context.raise_if_cancelled()
            self._arm.get_joint_state_sample()
            context.report_status("Trossen arm connection preflight passed")
            return RunResult("Trossen arm connection test passed")
        if self._capability is not Capability.CALIBRATION:
            raise ValueError(f"Unsupported Trossen capability: {self._capability}.")
        return super().run(context)


def make_trossen_capture(
    arm_client: ArmClient,
    request: RunRequest,
    declaration: WorkflowDeclaration,
) -> TrossenCalibrationCapture:
    """Create one capture for a pre-open admitted Trossen workflow."""
    del declaration
    config = getattr(arm_client, "_calibration_config", None)
    if config is None:
        raise RuntimeError(
            "Canonical Trossen app profile is not attached to the client."
        )
    return TrossenCalibrationCapture(
        arm_client,
        config,
        api_token=getattr(arm_client, "reforge_api_token", None),
        capability=request.capability,
    )

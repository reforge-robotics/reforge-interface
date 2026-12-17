"""Compose a local calibration provider from one canonical adapter module.

The app host stays vendor-neutral. This module binds its selected canonical
``RobotInterface`` explicitly and keeps credentials out of reviewed settings.
"""

from __future__ import annotations

from collections.abc import Callable, Mapping
from dataclasses import asdict, fields, is_dataclass, replace
from hashlib import sha256
from importlib import import_module
import inspect
import json
import math
from pathlib import Path, PurePosixPath
import posixpath
import shutil
import threading
from types import ModuleType
from typing import Any, Protocol, cast
import uuid
import xml.etree.ElementTree as ET
import tomllib

from importlib.resources import files

from reforge_core.app import (
    ArmClientLease,
    ArmClientOpenError,
    ArmClientProvider,
    ArmDataField,
    ArmWorkflowCapture,
    ArtifactReference,
    Capability,
    ReviewedAppSettings,
    RetryableCleanup,
    RunCancelled,
    RunContext,
    RunRequest,
    RunResult,
    TelemetryDeclaration,
    WorkflowDeclaration,
)
from reforge_core.calibration.backlash_planning import BacklashRangeBounds
from reforge_core.calibration.base_joint_planning import BaseJointLimit
from reforge_core.calibration.credentials import resolve_reforge_api_key
from reforge_core.calibration.pd_tuner_result import (
    PD_GAINS_SAVED,
    PDTunerOutcome,
    PD_TUNER_NO_BETTER_GAINS_MESSAGE,
)
from reforge_core.app.run_export import RunExportError, validate_export
from reforge_core.calibration.runner import (
    CalibrationRequest,
    CalibrationRunError,
    pd_tuner_capture_unavailable_reason,
    run_calibration,
)
from reforge_core.calibration.paths import validate_subsystem_identity
from reforge_core.calibration.run_helpers import resolve_robot_id
from reforge_core.control.pd_tuner import (
    PD_GAINS_APPLIED,
    apply_pd_tuner_gains,
)
from reforge_core.hw_interfaces.arm_client import ArmClient
from reforge_core.util.utility import SysIdType
from robot.app_settings import RobotAppSettings, inspect_local_urdf


_WORKFLOW_TYPES: dict[str, SysIdType] = {
    "joint_tracker": SysIdType.JOINT_TRACKER,
    "shaper": SysIdType.SHAPER,
    "backlash": SysIdType.BACKLASH,
    "pd_tuner": SysIdType.PD_TUNER,
}
_CONNECT_TEST_WORKFLOW = "connect_test"
_LOCAL_APP_JOINT_TELEMETRY_PERIOD_S = 0.1
_LOCAL_APP_TELEMETRY_STOP_TIMEOUT_S = 2.0


class CloudFollowupError(RuntimeError):
    """Report uncertain Cloud completion while retaining captured evidence."""


class PDGainApplicationError(CloudFollowupError):
    """Report failed gain application after retaining the validated JSON."""


class _JointPositionSubscription(Protocol):
    """Expose an integration-owned measured-position stream to the app."""

    def subscribe_joint_positions(
        self, listener: Callable[[list[float]], None]
    ) -> Callable[[], None]:
        """Subscribe to one measured position stream and return its stop hook.

        Args:
            listener: Receives finite measured joint positions [rad].

        Returns:
            Idempotent unsubscribe callback that quiesces the source.
        """


class _JointPositionTelemetryReader:
    """Publish finite measured positions from an ArmClient's shared state cache.

    The app prefers the ArmClient's latest-state snapshot. During a standard
    calibration recording this reads the recorder's existing cache; while idle,
    ``get_state`` makes one ordinary adapter feedback read per poll.
    Integrations with a consumable asynchronous stream can provide their own
    subscription instead.
    """

    def __init__(
        self,
        arm: ArmClient,
        *,
        joint_count: int,
        thread_name: str,
    ) -> None:
        """Bind one opened adapter and the joint-vector length from its review.

        Args:
            arm: Open canonical adapter whose latest-state cache is observed.
            joint_count: Expected length of the reviewed joint-position vector.
            thread_name: Diagnostic name for the owned reader thread.
        """
        self._arm = arm
        self._joint_count = joint_count
        self._thread_name = thread_name
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._listener: Callable[[list[float]], None] | None = None

    def subscribe(self, listener: Callable[[list[float]], None]) -> Callable[[], None]:
        """Start one bounded-rate reader and return its retryable stop hook.

        Args:
            listener: Receives finite measured joint positions [rad].

        Returns:
            Callback that stops the reader before the client lease closes.

        Raises:
            RuntimeError: If this reader already owns a subscriber.
        """
        with self._lock:
            if self._thread is not None:
                raise RuntimeError("Joint telemetry already has a subscriber.")
            self._listener = listener
            self._stop.clear()
            self._thread = threading.Thread(
                target=self._read,
                name=self._thread_name,
                daemon=True,
            )
            self._thread.start()

        def unsubscribe() -> None:
            """Stop and join telemetry before the session releases its client."""
            self.close()

        return unsubscribe

    def _read(self) -> None:
        """Forward finite, correctly sized measured vectors until stopped."""
        last_sample_identity: object = None
        while not self._stop.is_set():
            try:
                # The cache is refreshed by the base recorder only while its
                # worker is alive. Outside that interval, read fresh feedback
                # instead of replaying the last completed recording forever.
                state = (
                    self._arm.get_state()
                    if self._arm.recording_quiesced
                    else self._arm.get_latest_state()
                )
                positions = tuple(float(value) for value in state.q)
                native_timestamp = getattr(state, "native_timestamp", None)
                # Prefer source identity when supplied: an adapter can return
                # the same native packet with a new host receipt on every poll.
                # Equality also permits a fresh session or reset counter.
                sample_identity = (
                    (
                        native_timestamp.session_id,
                        native_timestamp.configuration_epoch,
                        native_timestamp.raw_ticks,
                    )
                    if native_timestamp is not None
                    else getattr(state, "receipt_monotonic_ns", None)
                )
            except Exception:
                return
            if (
                (sample_identity is None or sample_identity != last_sample_identity)
                and len(positions) == self._joint_count
                and all(math.isfinite(value) for value in positions)
            ):
                with self._lock:
                    listener = None if self._stop.is_set() else self._listener
                if listener is None:
                    return
                try:
                    listener(list(positions))
                except Exception:
                    return
                last_sample_identity = sample_identity
            self._stop.wait(_LOCAL_APP_JOINT_TELEMETRY_PERIOD_S)

    def close(self) -> None:
        """Quiesce the reader or retain ownership when a read is still blocked."""
        self._stop.set()
        thread = self._thread
        if thread is None:
            return
        thread.join(timeout=_LOCAL_APP_TELEMETRY_STOP_TIMEOUT_S)
        if thread.is_alive():
            raise TimeoutError("Joint telemetry reader did not stop in time.")
        with self._lock:
            if self._thread is thread:
                self._thread = None
                self._listener = None


def _close_canonical_session(
    telemetry: _JointPositionTelemetryReader, cleanup: RetryableCleanup
) -> None:
    """Stop the shared-state reader before retryable canonical client cleanup.

    Args:
        telemetry: App-owned measured-position reader for the client lease.
        cleanup: Retryable vendor client cleanup retained by the provider.
    """
    telemetry.close()
    cleanup.close()


_CAPTURE_ONLY_WORKFLOWS = frozenset({"joint_tracker", "shaper"})


def _capture_only_action_settings(
    workflow: SysIdType, calibration_values: Mapping[str, object]
) -> dict[str, object]:
    """Force data-only settings and refuse any Cloud, MPC or test-mode request.

    The browser may send arbitrary calibration values, so this is the backend
    guard that keeps an offline capture deployment from reaching Cloud code.
    """
    if workflow not in {SysIdType.JOINT_TRACKER, SysIdType.SHAPER}:
        raise ValueError("Capture-only mode supports only Joint Tracker and Shaper.")
    if any(
        calibration_values.get(key)
        for key in (
            "identify_cloud_action",
            "fine_tune_cloud_action",
            "should_use_joint_tracker_mpc",
            "test_mode",
        )
    ):
        raise ValueError(
            "Capture-only mode does not support Cloud identification, "
            "fine-tuning, MPC, or test mode."
        )
    return {
        "identify_cloud_action": False,
        "fine_tune_cloud_action": False,
        "should_use_joint_tracker_mpc": False,
        "test_mode": False,
        "capture_only": True,
    }


def _workflow_action_settings(
    workflow: SysIdType, calibration_values: Mapping[str, object]
) -> dict[str, object]:
    """Keep optional Cloud/MPC selectors scoped to their supported workflow."""
    is_shaper = workflow is SysIdType.SHAPER
    if workflow in {SysIdType.BACKLASH, SysIdType.PD_TUNER}:
        if any(
            calibration_values.get(key)
            for key in (
                "fine_tune_cloud_action",
                "should_use_joint_tracker_mpc",
                "test_mode",
            )
        ):
            raise ValueError(
                f"{workflow.value} does not support fine-tuning, MPC, or test mode."
            )
    if (
        workflow is SysIdType.PD_TUNER
        and calibration_values.get("identify_cloud_action") is False
    ):
        raise ValueError("PD Tuner requires Cloud identification.")
    return {
        "identify_cloud_action": (
            workflow in {SysIdType.JOINT_TRACKER, SysIdType.PD_TUNER}
            or (
                workflow is SysIdType.BACKLASH
                and calibration_values.get("identify_cloud_action", True)
            )
            or (is_shaper and bool(calibration_values.get("identify_cloud_action")))
        ),
        "fine_tune_cloud_action": (
            is_shaper and bool(calibration_values.get("fine_tune_cloud_action"))
        ),
        "should_use_joint_tracker_mpc": (
            is_shaper and bool(calibration_values.get("should_use_joint_tracker_mpc"))
        ),
        "test_mode": is_shaper and bool(calibration_values.get("test_mode")),
    }


_REQUEST_FIELDS = frozenset(field.name for field in fields(CalibrationRequest)) - {
    "sysid_type",
    "robot_id",
    "pd_tuner_gains",
    # Only the launcher-selected provider mode may set this; never the browser.
    "capture_only",
}
_COMMON_SETTING_KEYS = frozenset(
    {
        "robot_ip",
        "workflow",
        "local_ip",
        "robot_id",
        "urdf_path",
        "output_root",
        "use_reforge_imu",
        "imu_record_mode",
        "imu_comm_mode",
        "imu_record_frequency_hz",
        "tcp_payload",
        "tcp_payload_com",
        "tcp_payload_com_x",
        "tcp_payload_com_y",
        "tcp_payload_com_z",
        "calibration",
        "constructor_options",
        "profile_path",
        "sdk_token",
        "api_token",
    }
)
_CREDENTIAL_KEY_PARTS = (
    "token",
    "secret",
    "password",
    "credential",
    "api_key",
    "private_key",
)
_PROVIDER_OWNED_CONSTRUCTOR_OPTIONS = frozenset(
    {
        "robot_ip",
        "local_ip",
        "sdk_token",
        "api_token",
        "robot_id",
        "use_reforge_imu",
        "imu_record_mode",
        "imu_comm_mode",
        "imu_record_frequency_hz",
        "tcp_payload",
        "tcp_payload_com",
        "urdf_path",
        "resource_urdf_path",
    }
)

_APP_SETTING_LABELS: dict[str, tuple[str, str, str]] = {
    "robot_ip": ("Robot endpoint", "text", "setup"),
    "robot_id": ("Robot identity", "text", "setup"),
    "local_ip": ("Local network interface", "text", "advanced"),
    "output_root": ("Calibration data folder", "text", "advanced"),
    "urdf_path": ("Robot model path", "text", "advanced"),
    "use_reforge_imu": ("Use Reforge IMU", "boolean", "advanced"),
    "imu_record_mode": ("IMU recording mode", "text", "advanced"),
    "imu_comm_mode": ("IMU connection mode", "text", "advanced"),
    "imu_record_frequency_hz": ("IMU recording rate (Hz)", "number", "advanced"),
    "tcp_payload": ("TCP payload mass (kg)", "number", "advanced"),
    "tcp_payload_com_x": ("Payload center X (m)", "number", "advanced"),
    "tcp_payload_com_y": ("Payload center Y (m)", "number", "advanced"),
    "tcp_payload_com_z": ("Payload center Z (m)", "number", "advanced"),
    "profile_path": ("Trossen profile path", "text", "advanced"),
}


def canonical_app_defaults(
    module: ModuleType, integration_id: str
) -> dict[str, object]:
    """Return editable, nonsecret settings derived from one canonical adapter.

    The endpoint remains blank until the operator supplies it. An adapter with
    no configured identity also starts blank, allowing the local settings page
    to open before the first review.

    Args:
        module: Explicit canonical or flattened adapter module.
        integration_id: Stable integration identifier for profile-specific fields.

    Returns:
        Fresh mapping of scalar settings used by the app's Setup and Advanced tabs.
    """
    constructor_signature = inspect.signature(module.RobotInterface.__init__)
    payload_com_parameter = constructor_signature.parameters.get("tcp_payload_com")
    payload_com_default = (
        payload_com_parameter.default if payload_com_parameter is not None else None
    )
    if isinstance(payload_com_default, (tuple, list)) and len(payload_com_default) == 3:
        payload_com = tuple(float(value) for value in payload_com_default)
    else:
        payload_com = (0.0, 0.0, 0.0)
    defaults: dict[str, object] = {
        "robot_ip": "",
        "robot_id": resolve_robot_id(
            getattr(module, "BOT_ID", ""), getattr(module, "subsystem_id", None)
        ),
        "local_ip": "",
        "output_root": str(module.DATA_LOCATION_PREFIX),
        "urdf_path": "",
        "use_reforge_imu": bool(getattr(module, "USE_REFORGE_IMU", True)),
        "imu_record_mode": str(getattr(module, "DEFAULT_IMU_RECORD_MODE", "streaming")),
        "imu_comm_mode": str(getattr(module, "DEFAULT_IMU_COMM_MODE", "virtual")),
        "imu_record_frequency_hz": float(
            getattr(module, "DEFAULT_IMU_RECORD_FREQUENCY_HZ", module.ROBOT_MAX_FREQ)
        ),
        "tcp_payload": float(module.DEFAULT_TCP_PAYLOAD),
        "tcp_payload_com_x": payload_com[0],
        "tcp_payload_com_y": payload_com[1],
        "tcp_payload_com_z": payload_com[2],
    }
    if integration_id == "trossen_arm":
        defaults["profile_path"] = ""
    return defaults


def app_settings_fields(
    module: ModuleType, integration_id: str
) -> tuple[dict[str, str], ...]:
    """Describe the exact editable fields returned by canonical defaults.

    Args:
        module: Explicit canonical or flattened adapter module.
        integration_id: Stable integration identifier for profile-specific fields.

    Returns:
        Field labels, input types, and Setup/Advanced section names.
    """
    return tuple(
        {
            "name": name,
            "label": _APP_SETTING_LABELS[name][0],
            "type": _APP_SETTING_LABELS[name][1],
            "section": _APP_SETTING_LABELS[name][2],
        }
        for name in canonical_app_defaults(module, integration_id)
    )


def create_app_settings(
    module: ModuleType,
    integration_id: str,
    path: Path,
    *,
    profile_path: str | Path | None = None,
    trossen_profile_loader: Callable[[Path], Any] | None = None,
) -> RobotAppSettings:
    """Load the sparse app settings store for an explicit canonical adapter.

    Args:
        module: Explicit canonical or flattened adapter module.
        integration_id: Stable integration identifier.
        path: User-local TOML override file.

    Returns:
        Validated store with defaults, startup issues, and atomic Save behavior.
    """
    defaults = canonical_app_defaults(module, integration_id)
    selected_profile_path = _configured_profile_path(path, profile_path)
    if selected_profile_path and integration_id == "trossen_arm":
        try:
            profile_loader = trossen_profile_loader or _trossen_profile_loader(module)
            profile = profile_loader(Path(selected_profile_path))
        except (OSError, TypeError, ValueError, ImportError):
            # Let the store's normal load validation report malformed profile
            # references while preserving their original TOML bytes.
            pass
        else:
            defaults.update(_profile_setting_defaults(profile))

    profile_selection: tuple[str, str] | None = None
    profile_selection_initialized = False

    def selected_profile_identity(value: object) -> tuple[str, str] | None:
        """Return a profile's resolved path and current byte fingerprint."""
        if not isinstance(value, str) or not value.strip():
            return None
        selected_path = Path(value).expanduser().resolve()
        try:
            profile_digest = sha256(selected_path.read_bytes()).hexdigest()
        except OSError:
            profile_digest = ""
        return str(selected_path), profile_digest

    def validate(values: Mapping[str, object]) -> None:
        """Validate one complete settings candidate against the selected model."""
        if profile_selection_initialized:
            candidate_selection = selected_profile_identity(
                values.get("profile_path", "")
            )
            if candidate_selection != profile_selection:
                raise ValueError(
                    "Trossen profile changes require restarting the local app."
                )
        validate_app_settings(
            module,
            integration_id,
            values,
            trossen_profile_loader=trossen_profile_loader,
        )

    initial_overrides = (
        {"profile_path": selected_profile_path}
        if profile_path is not None and selected_profile_path
        else None
    )
    store = RobotAppSettings(
        defaults, path, validate, initial_overrides=initial_overrides
    )
    profile_selection = selected_profile_identity(store.values.get("profile_path", ""))
    profile_selection_initialized = True
    return store


def _configured_profile_path(
    settings_path: Path, explicit_profile_path: str | Path | None
) -> str:
    """Choose a Trossen profile from a CLI override or existing flat TOML."""
    if explicit_profile_path is not None:
        return str(Path(explicit_profile_path).expanduser().resolve())
    try:
        with Path(settings_path).expanduser().open("rb") as source:
            values = tomllib.load(source)
    except (OSError, UnicodeDecodeError, tomllib.TOMLDecodeError):
        return ""
    profile_path = values.get("profile_path", "")
    if isinstance(profile_path, str) and profile_path.strip():
        return str(Path(profile_path).expanduser().resolve())
    return ""


def _trossen_profile_loader(module: ModuleType) -> Callable[[Path], Any]:
    """Load the selected Trossen adapter's offline profile parser lazily."""
    package_name = getattr(module, "__package__", None)
    if not isinstance(package_name, str) or not package_name:
        raise ValueError("The selected Trossen adapter has no package context.")
    return import_module(f"{package_name}.calibration_config").load_config


def _profile_setting_defaults(profile: Any) -> dict[str, object]:
    """Map fields owned by a legacy Trossen profile into editable defaults."""
    return {
        "robot_id": profile.robot_id,
        "output_root": str(profile.output_root),
        "imu_record_mode": profile.imu_record_mode,
        "imu_comm_mode": profile.imu_communication_mode,
        "imu_record_frequency_hz": float(profile.imu_record_frequency_hz),
    }


def validate_app_settings(
    module: ModuleType,
    integration_id: str,
    values: Mapping[str, object],
    *,
    trossen_profile_loader: Callable[[Path], Any] | None = None,
) -> None:
    """Validate editable settings without constructing or connecting a robot.

    Args:
        module: Explicit canonical or flattened adapter module.
        integration_id: Stable integration identifier.
        values: Complete effective app settings.

    Raises:
        TypeError: If editable values have unsupported types.
        ValueError: If endpoint, identity, model, IMU, or payload values conflict.
    """
    defaults = canonical_app_defaults(module, integration_id)
    unsupported = set(values) - set(defaults)
    if unsupported:
        raise ValueError(f"Unknown app setting(s): {', '.join(sorted(unsupported))}.")
    candidate = {**defaults, **values}
    for key, value in candidate.items():
        default = defaults[key]
        if isinstance(default, bool):
            valid = isinstance(value, bool)
        elif isinstance(default, float):
            valid = isinstance(value, (int, float)) and not isinstance(value, bool)
            if (
                isinstance(value, (int, float))
                and not isinstance(value, bool)
                and not math.isfinite(float(value))
            ):
                raise ValueError(f"{key} must be a finite number.")
        else:
            valid = isinstance(value, str)
        if not valid:
            raise TypeError(f"{key} has an invalid value type.")

    robot_ip = cast(str, candidate["robot_ip"]).strip()
    if robot_ip.lower() == "sim":
        raise ValueError("robot_ip must select a live canonical integration endpoint.")
    robot_id = cast(str, candidate["robot_id"]).strip()
    if robot_id and (robot_id in {".", ".."} or "/" in robot_id or "\\" in robot_id):
        raise ValueError("robot_id must be one path-safe identity component.")
    if cast(str, candidate["imu_record_mode"]) not in {"streaming", "logging"}:
        raise ValueError("imu_record_mode must be streaming or logging.")
    supported_imu_modes = tuple(
        getattr(module, "SUPPORTED_IMU_COMM_MODES", ("ble", "usb", "virtual"))
    )
    if cast(str, candidate["imu_comm_mode"]) not in supported_imu_modes:
        raise ValueError(
            "imu_comm_mode must be " + ", ".join(sorted(supported_imu_modes)) + "."
        )
    if (
        _finite_number(candidate["imu_record_frequency_hz"], "imu_record_frequency_hz")
        <= 0.0
    ):
        raise ValueError("imu_record_frequency_hz must be greater than zero.")
    if _finite_number(candidate["tcp_payload"], "tcp_payload") < 0.0:
        raise ValueError("tcp_payload must be non-negative.")
    if not cast(str, candidate["output_root"]).strip():
        raise ValueError("output_root must be a non-empty path.")
    profile_path = cast(str, candidate.get("profile_path", "")).strip()
    if profile_path and integration_id != "trossen_arm":
        raise ValueError("profile_path is only valid for the Trossen integration.")
    profile = None
    if profile_path:
        profile_loader = trossen_profile_loader or _trossen_profile_loader(module)
        profile = profile_loader(Path(profile_path))
    selected_urdf = cast(str, candidate["urdf_path"]).strip()
    if selected_urdf:
        expected_joint_names = (
            tuple(profile.joint_names)
            if profile is not None
            else tuple(
                cast(
                    tuple[str, ...],
                    _canonical_resource_review(
                        integration_id,
                        module,
                        cast(str, getattr(module, "__package__", "robot")),
                    )["joint_names"],
                )
            )
        )
        _validate_selected_urdf(
            selected_urdf,
            expected_joint_names,
            _finite_number(candidate["tcp_payload"], "tcp_payload"),
            (
                _finite_number(candidate["tcp_payload_com_x"], "tcp_payload_com_x"),
                _finite_number(candidate["tcp_payload_com_y"], "tcp_payload_com_y"),
                _finite_number(candidate["tcp_payload_com_z"], "tcp_payload_com_z"),
            ),
        )


def _validate_selected_urdf(
    path: str,
    expected_joint_names: tuple[str, ...],
    tcp_payload_kg: float,
    tcp_payload_com_m: tuple[float, float, float],
) -> str:
    """Validate local model resources, joint order, and Dynamics loadability.

    Args:
        path: Operator-selected local URDF path.
        expected_joint_names: Canonical actuated joint names in adapter order.
        tcp_payload_kg: Configured tool payload mass [kg].
        tcp_payload_com_m: Tool center of mass in TCP coordinates [m].

    Returns:
        Resolved path to the validated URDF.

    Raises:
        ValueError: If joint names/order do not match or Dynamics rejects the model.
    """
    inspection = inspect_local_urdf(path)
    resolved_path = str(inspection.path)
    selected_names = _actuated_joint_names(inspection.root)
    if selected_names != expected_joint_names:
        raise ValueError(
            "Selected URDF joint names and order must match the canonical adapter."
        )
    from reforge_core.simulate import SimKinematicModel

    try:
        model = SimKinematicModel(
            resolved_path,
            tcp_payload=tcp_payload_kg,
            tcp_payload_com=tcp_payload_com_m,
        )
    except Exception as error:
        raise ValueError(
            f"Selected URDF cannot be loaded as a robot model: {error}"
        ) from None
    if tuple(model.joint_names) != expected_joint_names:
        raise ValueError(
            "Selected URDF dynamics joint names and order must match the canonical adapter."
        )
    return resolved_path


def _actuated_joint_names(root: ET.Element) -> tuple[str, ...]:
    """Return declared non-fixed joint names, rejecting incomplete joints.

    Args:
        root: Parsed URDF robot element.

    Returns:
        Actuated joint names in document order.

    Raises:
        ValueError: If an actuated joint has no non-empty name.
    """
    names: list[str] = []
    for element in root.findall("joint"):
        if element.get("type") in {None, "fixed"}:
            continue
        name = element.get("name", "").strip()
        if not name:
            raise ValueError("Selected URDF has an actuated joint without a name.")
        names.append(name)
    return tuple(names)


def _local_urdf_fingerprint(path: str) -> str:
    """Hash a reviewed URDF and every local mesh or texture it references."""
    inspection = inspect_local_urdf(path)
    digest = sha256()
    digest.update(inspection.path.read_bytes())
    for _filename, resource_path in inspection.resources:
        digest.update(str(resource_path).encode("utf-8"))
        digest.update(resource_path.read_bytes())
    return digest.hexdigest()


def _safe_review_value(value: object) -> object:
    """Convert a public setting to JSON-safe data without hiding secrets."""
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("review settings must contain finite numbers.")
        return value
    if is_dataclass(value) and not isinstance(value, type):
        return _safe_review_value(asdict(value))
    if isinstance(value, Mapping):
        result: dict[str, object] = {}
        for key, item in value.items():
            if not isinstance(key, str):
                raise TypeError("review setting mapping keys must be strings.")
            if any(term in key.lower() for term in _CREDENTIAL_KEY_PARTS):
                raise ValueError("credentials cannot be included in reviewed settings.")
            result[key] = _safe_review_value(item)
        return result
    if isinstance(value, (tuple, list)):
        return tuple(_safe_review_value(item) for item in value)
    raise TypeError("review settings contain an unsupported value.")


def _normalize_calibration_values(values: Mapping[str, object]) -> dict[str, object]:
    """Normalize JSON-shaped advanced request fields into runner value objects."""
    normalized = dict(values)
    base_limits = normalized.get("base_joint_limits")
    if base_limits is not None:
        if not isinstance(base_limits, (tuple, list)):
            raise TypeError(
                "base_joint_limits must be a sequence of lower/upper pairs."
            )
        parsed_limits: list[BaseJointLimit] = []
        for limit in base_limits:
            if isinstance(limit, BaseJointLimit):
                parsed_limits.append(limit)
            elif isinstance(limit, Mapping) and set(limit) == {
                "lower_rad",
                "upper_rad",
            }:
                parsed_limits.append(
                    BaseJointLimit(
                        _finite_number(limit["lower_rad"], "base_joint_limits"),
                        _finite_number(limit["upper_rad"], "base_joint_limits"),
                    )
                )
            elif isinstance(limit, (tuple, list)) and len(limit) == 2:
                parsed_limits.append(
                    BaseJointLimit(
                        _finite_number(limit[0], "base_joint_limits"),
                        _finite_number(limit[1], "base_joint_limits"),
                    )
                )
            else:
                raise TypeError(
                    "each base_joint_limits item must provide lower_rad and upper_rad."
                )
        normalized["base_joint_limits"] = tuple(parsed_limits)

    backlash_range = normalized.get("backlash_range_fraction")
    if isinstance(backlash_range, Mapping):
        if set(backlash_range) != {"lower_fraction", "upper_fraction"}:
            raise TypeError(
                "backlash_range_fraction mapping requires "
                "lower_fraction and upper_fraction."
            )
        normalized["backlash_range_fraction"] = BacklashRangeBounds(
            _finite_number(backlash_range["lower_fraction"], "backlash_range_fraction"),
            _finite_number(backlash_range["upper_fraction"], "backlash_range_fraction"),
        )
    elif isinstance(backlash_range, list):
        normalized["backlash_range_fraction"] = tuple(backlash_range)

    for key in ("tcp_facing_vector", "imu_to_tcp_quaternion_xyzw"):
        vector = normalized.get(key)
        if vector is not None:
            if not isinstance(vector, (tuple, list)):
                raise TypeError(f"{key} must be a sequence of finite numbers.")
            expected_length = 3 if key == "tcp_facing_vector" else 4
            if len(vector) != expected_length:
                raise ValueError(f"{key} must contain {expected_length} values.")
            normalized[key] = tuple(_finite_number(value, key) for value in vector)
    return normalized


def _finite_number(value: object, name: str) -> float:
    """Return one finite numeric setting without accepting booleans or strings."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise TypeError(f"{name} must contain numeric values.")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{name} must contain finite numbers.")
    return result


def _sanitize_open_error(
    error: Exception, credentials: tuple[str | None, ...]
) -> Exception:
    """Remove host-held credentials from an integration exception message."""
    original_message = str(error)
    message = original_message
    for credential in credentials:
        if credential:
            message = message.replace(credential, "[redacted]")
    if message == original_message:
        return error
    return RuntimeError(message)


def _delegate_calibration_cloud_action(
    *,
    request: CalibrationRequest,
    data_folder: str,
    api_token: str,
    robot_id: str,
    subsystem_id: str | None,
    subsystem_id_values: tuple[str, ...] | None,
    robot_interface: ArmClient,
    context: RunContext,
) -> ArtifactReference | None:
    """Download accepted Cloud results using the selected adapter identity.

    PD copies the accepted installed JSON into the caller's owned capture
    directory, reports it as an artifact, then applies the gains through the
    connected adapter. A failed write retains the JSON and may leave controller
    gains partially changed.
    Cancellation interrupts local observation, not the remote job.

    Args:
        request: Validated capture and Cloud workflow settings.
        data_folder: Completed capture directory owned by this run.
        api_token: Host-held Reforge Cloud credential.
        robot_id: Reviewed robot identity for the Cloud request.
        subsystem_id: Selected adapter subsystem, if any.
        subsystem_id_values: Adapter-declared subsystem identities, if any.
        robot_interface: Connected adapter that owns the gain writer.
        context: Status and cooperative cancellation callbacks for this run.

    Returns:
        The saved PD JSON reference, or None when there is no PD result.

    Raises:
        ValueError: If the installed JSON differs from the accepted result.
        OSError: If the accepted JSON cannot be read or saved in the run folder.
        RunCancelled: If cancellation interrupts Cloud transport or observation.
    """
    if not (request.identify_cloud_action or request.fine_tune_cloud_action):
        return None
    from reforge_core.calibration import run_helpers

    api_manager = run_helpers.ReforgeAPIManager(
        reforge_api_token=api_token,
        robot_id=robot_id,
        subsystem_id=subsystem_id,
        subsystem_id_values=subsystem_id_values,
    )
    if request.sysid_type is SysIdType.PD_TUNER:
        gains_artifact = api_manager.run_cloud_pd_tuner(
            data_folder,
            progress_callback=context.report_status,
            cancellation_callback=context.raise_if_cancelled,
        )
        if gains_artifact is PDTunerOutcome.NO_BETTER_GAINS:
            return None
        saved_json = run_helpers.save_pd_tuner_result(
            api_manager, data_folder, gains_artifact
        )
        artifact = ArtifactReference(
            name="PD Tuner gains JSON",
            uri=str(saved_json),
            media_type="application/json",
        )
        context.report_artifact(artifact)
        try:
            context.raise_if_cancelled()
            apply_pd_tuner_gains(robot_interface, gains_artifact)
        except RunCancelled:
            raise
        except Exception as error:
            raise PDGainApplicationError(
                f"PD gains JSON was retained at {saved_json}; controller gain "
                "application failed and gains may have been partially changed. "
                "No rollback was attempted."
            ) from error
        return artifact
    run_helpers._run_model_generation_with_fine_tune_fallback(
        api_manager=api_manager,
        data_folder=data_folder,
        fine_tune=request.fine_tune_cloud_action,
        model_variant=request.sysid_type.value,
        progress_callback=context.report_status,
        cancellation_callback=context.raise_if_cancelled,
    )
    return None


def _canonical_resource_review(
    integration_id: str, module: Any, resource_package: str
) -> dict[str, object]:
    """Fingerprint the selected canonical URDF and its packaged mesh resources.

    Args:
        integration_id: Key selected from the existing private registry.
        module: Canonical integration module resolved by that registry.
        resource_package: Import package that owns the selected adapter resources.

    Returns:
        Safe model identity, actuated joint order, and mesh availability data.
    """
    urdf_name = getattr(module, "URDF_PATH", None)
    if not isinstance(urdf_name, str) or not urdf_name:
        raise ValueError("Selected integration does not export a URDF resource.")
    original_parts = PurePosixPath(urdf_name).parts
    if PurePosixPath(urdf_name).is_absolute() or ".." in original_parts:
        raise ValueError("Selected integration exports an unsafe URDF resource path.")
    integration_prefix = ("integrations", integration_id)
    package_name = resource_package
    package = files(resource_package)
    urdf_parts = original_parts
    if original_parts[: len(integration_prefix)] == integration_prefix:
        stripped_parts = original_parts[len(integration_prefix) :]
        if (
            not package.joinpath(*original_parts).is_file()
            and package.joinpath(*stripped_parts).is_file()
        ):
            urdf_parts = stripped_parts
    urdf = package.joinpath(*urdf_parts)
    if not urdf.is_file():
        raise FileNotFoundError("Selected integration URDF resource is missing.")
    urdf_bytes = urdf.read_bytes()
    root = ET.fromstring(urdf_bytes)
    joint_names = _actuated_joint_names(root)
    # Almond materializes a seven-joint view from its bimanual source inside
    # the canonical client's resource lease. Review that same controller order.
    selected_joint_names = getattr(module, "AXOL_URDF_JOINT_NAMES", None)
    if selected_joint_names is not None:
        selected_joint_names = tuple(selected_joint_names)
        if not selected_joint_names or not set(selected_joint_names) <= set(
            joint_names
        ):
            raise ValueError("Selected adapter joints are absent from its source URDF.")
        joint_names = selected_joint_names

    base_parts = list(PurePosixPath(*urdf_parts).parent.parts)
    mesh_hash = sha256()
    mesh_names: list[str] = []
    missing_mesh_names: list[str] = []
    for element in root.iter():
        if element.tag not in {"mesh", "texture"}:
            continue
        filename = element.attrib.get("filename")
        if not filename:
            continue
        is_package_uri = filename.startswith("package://")
        raw_path = filename.removeprefix("package://")
        path_parts = PurePosixPath(raw_path).parts
        if is_package_uri:
            if path_parts and path_parts[0] in {
                integration_id,
                "robot",
                package_name,
            }:
                path_parts = path_parts[1:]
            if len(path_parts) >= 2 and path_parts[:2] == (
                "integrations",
                integration_id,
            ):
                path_parts = path_parts[2:]
            joined = posixpath.normpath("/".join(path_parts))
        elif path_parts and path_parts[0] == package_name:
            path_parts = path_parts[1:]
            joined = posixpath.normpath("/".join(path_parts))
        else:
            joined = posixpath.normpath(posixpath.join(*base_parts, raw_path))
        if joined in {".", ".."} or joined.startswith("../") or joined.startswith("/"):
            raise ValueError("URDF references a mesh outside its integration package.")
        resource_parts = PurePosixPath(joined).parts
        resource = package.joinpath(*resource_parts)
        mesh_names.append(joined)
        if not resource.is_file():
            missing_mesh_names.append(joined)
            continue
        mesh_hash.update(joined.encode("utf-8"))
        mesh_hash.update(resource.read_bytes())

    robot_interface = module.RobotInterface
    subsystem_id, subsystem_id_values = validate_subsystem_identity(
        getattr(robot_interface, "subsystem_id", getattr(module, "subsystem_id", None)),
        getattr(
            robot_interface,
            "subsystem_id_values",
            getattr(module, "subsystem_id_values", None),
        ),
    )
    safe: dict[str, object] = {
        "integration_id": integration_id,
        "urdf_resource": f"{package_name}/{PurePosixPath(*urdf_parts)}",
        "canonical_urdf_path": str(Path(str(urdf)).resolve()),
        "urdf_sha256": sha256(urdf_bytes).hexdigest(),
        "mesh_resources": tuple(sorted(mesh_names)),
        "mesh_sha256": mesh_hash.hexdigest(),
        "missing_mesh_resources": tuple(sorted(missing_mesh_names)),
        "joint_names": joint_names,
        "joint_count": len(joint_names),
        "subsystem_id": subsystem_id,
        "subsystem_id_values": subsystem_id_values,
        "joint_position_unit": (
            "degrees" if getattr(module, "IS_DEGREES", False) else "radians"
        ),
        "robot_max_frequency_hz": int(module.ROBOT_MAX_FREQ),
        "data_location_prefix": str(module.DATA_LOCATION_PREFIX),
        "use_reforge_imu": bool(getattr(module, "USE_REFORGE_IMU", True)),
        "imu_communication_mode": getattr(module, "DEFAULT_IMU_COMM_MODE", None),
        "imu_record_mode": getattr(module, "DEFAULT_IMU_RECORD_MODE", None),
        "imu_record_frequency_hz": getattr(
            module, "DEFAULT_IMU_RECORD_FREQUENCY_HZ", int(module.ROBOT_MAX_FREQ)
        ),
        "arm_client_type": (
            f"{robot_interface.__module__}.{robot_interface.__qualname__}"
        ),
    }
    return safe


class _ArmClientCloseState:
    """Remember successful cleanup phases while retrying a partial close."""

    def __init__(self, arm: object, integration_id: str) -> None:
        """Retain the possibly partially initialized object and phase state."""
        self.arm = arm
        self.integration_id = integration_id
        self.recorders_stopped = False
        self.imu_stopped = False
        self.auxiliary_closed = False
        self.client_closed = False

    def close(self) -> None:
        """Close each phase once and leave failed phases owned for retry."""
        if not self.recorders_stopped:
            recorder = getattr(self.arm, "stop_recording", None)
            if callable(recorder) and hasattr(self.arm, "_record_thread"):
                status = recorder()
                if getattr(status, "ok", True) is False and getattr(
                    status, "running", True
                ):
                    raise RuntimeError("Robot recorder did not stop cleanly.")
            self.recorders_stopped = True

        if not self.imu_stopped:
            manager = getattr(self.arm, "arm_imu_manager", None)
            if manager is not None and not getattr(manager, "recorders_quiesced", True):
                manager.stop_recording()
            self.imu_stopped = True

        if not self.auxiliary_closed:
            teardown = getattr(self.arm, "_teardown_ros_servo_publisher", None)
            if self.integration_id == "standard_bots_sdk" and callable(teardown):
                teardown()
            self.auxiliary_closed = True

        if self.client_closed:
            return
        close = getattr(self.arm, "close", None)
        if callable(close):
            close()
            self.client_closed = True
            return
        disconnect = getattr(self.arm, "disconnect", None)
        if callable(disconnect):
            disconnect()
            self.client_closed = True
            return
        if self.integration_id == "trossen_arm":
            driver = getattr(self.arm, "robot", None)
            cleanup = getattr(driver, "cleanup", None)
            if callable(cleanup):
                cleanup(reboot_controller=False)
                self.client_closed = True
                return
        if self.integration_id == "standard_bots_sdk":
            client = getattr(self.arm, "robot", None)
            for method_name in ("close", "disconnect", "shutdown"):
                client_close = getattr(client, method_name, None)
                if callable(client_close):
                    client_close()
                    self.client_closed = True
                    return
            if client is None:
                self.client_closed = True
                return
        raise RuntimeError(
            f"Integration {self.integration_id!r} has no canonical app close operation."
        )


def _constructor_kwargs(
    module: Any,
    configuration: Mapping[str, object],
    *,
    sdk_token: str | None,
    api_token: str | None,
) -> dict[str, object]:
    """Build constructor arguments from canonical integration defaults.

    Args:
        module: Selected canonical integration module.
        configuration: Frozen, reviewed settings with no credentials.
        sdk_token: Host-held vendor token, when that adapter uses one.
        api_token: Host-held Reforge Cloud credential.

    Returns:
        Keyword arguments accepted by this integration's canonical constructor.
    """
    defaults: dict[str, object] = {
        "robot_ip": configuration["robot_ip"],
        "local_ip": configuration.get("local_ip", ""),
        "sdk_token": sdk_token or "",
        "api_token": api_token or "",
        "robot_id": configuration["robot_id"],
        "use_reforge_imu": configuration["use_reforge_imu"],
        "imu_record_mode": configuration["imu_record_mode"],
        "imu_comm_mode": configuration["imu_comm_mode"],
        "imu_record_frequency_hz": configuration["imu_record_frequency_hz"],
        "tcp_payload": configuration["tcp_payload"],
    }
    extra = configuration.get("constructor_options", {})
    if not isinstance(extra, Mapping):
        raise TypeError("constructor_options must be a mapping.")
    protected = set(extra) & _PROVIDER_OWNED_CONSTRUCTOR_OPTIONS
    if protected:
        raise ValueError(
            "constructor_options cannot override provider-owned setting(s): "
            f"{', '.join(sorted(protected))}."
        )
    signature = inspect.signature(module.RobotInterface.__init__)
    accepted = {
        name
        for name, parameter in signature.parameters.items()
        if name not in {"self", "args", "kwargs"}
        and parameter.kind is not inspect.Parameter.VAR_POSITIONAL
        and parameter.kind is not inspect.Parameter.VAR_KEYWORD
    }
    payload_com = configuration.get("tcp_payload_com")
    if isinstance(payload_com, (tuple, list)) and len(payload_com) == 3:
        parameter = signature.parameters.get("tcp_payload_com")
        constructor_default = parameter.default if parameter is not None else None
        default_vector = (
            tuple(constructor_default)
            if isinstance(constructor_default, (tuple, list))
            and len(constructor_default) == 3
            else (0.0, 0.0, 0.0)
        )
        if tuple(payload_com) != default_vector:
            defaults["tcp_payload_com"] = tuple(payload_com)
    selected_urdf = configuration.get("model_urdf_path")
    if isinstance(selected_urdf, str) and selected_urdf:
        for urdf_argument in ("resource_urdf_path", "urdf_path"):
            if urdf_argument in accepted:
                defaults[urdf_argument] = selected_urdf
                break
    unsupported = set(extra) - accepted
    if unsupported:
        raise ValueError(
            f"Unsupported {configuration['robot_id'] or 'robot'} constructor setting(s): "
            f"{', '.join(sorted(unsupported))}."
        )
    values = {key: value for key, value in defaults.items() if key in accepted}
    values.update(extra)
    return values


class CanonicalCalibrationProvider(ArmClientProvider):
    """Review settings and open one explicitly supplied canonical adapter.

    This class has no selector or discovery behavior. Private launchers resolve
    their selected module before construction; public single-integration
    packages pass their flattened ``robot_interface`` module directly.

    Args:
        module: Canonical adapter module selected by its owning launcher.
        integration_id: Stable selected integration identifier.
        resource_package: Package containing the module's declared URDF assets.
        api_token: Host-held Reforge Cloud credential, never serialized for review.
        sdk_token: Host-held integration credential, never serialized for review.
        trossen_profile_loader: Optional lazy profile parser for Trossen targets.
        trossen_driver_factory: Optional lazy Trossen driver constructor.
        capture_only: Offline capture deployment: refuses a supplied Cloud
            credential (it is never stored), never resolves one, offers only Joint Tracker and Shaper, and forces every
            run to record data only.
    """

    def __init__(
        self,
        module: ModuleType,
        integration_id: str,
        resource_package: str,
        *,
        api_token: str | None = None,
        sdk_token: str | None = None,
        trossen_profile_loader: Callable[[Path], Any] | None = None,
        trossen_provider_factory: Callable[..., Any] | None = None,
        trossen_driver_factory: Callable[[], Any] | None = None,
        capture_only: bool = False,
    ) -> None:
        """Bind one selected module and credentials without opening clients."""
        if not integration_id or not resource_package:
            raise ValueError("integration_id and resource_package must be non-empty.")
        if not isinstance(module.RobotInterface, type):
            raise TypeError("The selected module must export RobotInterface.")
        self._module = module
        self._integration_id = integration_id
        self._resource_package = resource_package
        if capture_only and api_token is not None:
            # Never hold a Cloud credential in a deployment that has no Cloud.
            raise ValueError("Capture-only mode must not be given a Cloud key.")
        self._api_token = api_token
        self._sdk_token = sdk_token
        self._trossen_profile_loader = trossen_profile_loader
        self._trossen_provider_factory = trossen_provider_factory
        self._trossen_driver_factory = trossen_driver_factory
        self._capture_only = capture_only
        self._canonical_preview_context: Any | None = None
        self._canonical_preview_path: str | None = None
        self._contexts: dict[str, dict[str, object]] = {}
        self._lock = threading.RLock()

    @property
    def integration_id(self) -> str:
        """Return the integration identifier supplied by the owning launcher."""
        return self._integration_id

    def _trossen_support(
        self,
    ) -> tuple[Callable[[Path], Any], Callable[..., Any]]:
        """Load optional Trossen profile helpers from the selected adapter package.

        Returns:
            Profile loader and provider constructor, both imported only when an
            operator supplies a Trossen profile.
        """
        package_name = getattr(self._module, "__package__", None)
        if not isinstance(package_name, str) or not package_name:
            raise ValueError("The selected Trossen adapter has no package context.")
        profile_loader = self._trossen_profile_loader or _trossen_profile_loader(
            self._module
        )
        provider_factory = self._trossen_provider_factory
        if provider_factory is None:
            provider_factory = import_module(
                f"{package_name}.app_provider"
            ).TrossenAppProvider
        return profile_loader, provider_factory

    def _action_settings(
        self, workflow: SysIdType, calibration_values: Mapping[str, object]
    ) -> dict[str, object]:
        """Select Cloud-capable or data-only action settings for this deployment."""
        if self._capture_only:
            return _capture_only_action_settings(workflow, calibration_values)
        return _workflow_action_settings(workflow, calibration_values)

    def close_resources(self) -> None:
        """Release provider-owned preview resource leases after the app stops."""
        with self._lock:
            context = self._canonical_preview_context
            self._canonical_preview_context = None
            self._canonical_preview_path = None
        if context is not None:
            context.__exit__(None, None, None)

    def _default_preview_path(self, resource_review: Mapping[str, object]) -> str:
        """Return a previewable canonical model path, retaining adapter resources.

        Args:
            resource_review: Canonical package review with mesh availability.

        Returns:
            A filesystem path usable by the SDK preview, or an empty string when
            the packaged model has unresolved resources.
        """
        if resource_review["missing_mesh_resources"]:
            return ""
        prepare_model = getattr(self._module, "prepare_urdf_for_validation", None)
        if callable(prepare_model):
            if self._canonical_preview_path is None:
                context = prepare_model()
                path = context.__enter__()
                self._canonical_preview_context = context
                self._canonical_preview_path = str(Path(path).resolve())
            return self._canonical_preview_path
        return cast(str, resource_review["canonical_urdf_path"])

    def review(self, settings: Mapping[str, object]) -> ReviewedAppSettings:
        """Validate calibration settings and fingerprint canonical resources.

        Args:
            settings: Non-secret robot endpoint, workflow, and request fields.

        Returns:
            Safe review containing the supported calibration declarations.

        Raises:
            TypeError: If settings contain unsupported values or credentials.
            ValueError: If endpoint, workflow, request, or model resources are invalid.
        """
        unknown = set(settings) - _COMMON_SETTING_KEYS
        if unknown:
            raise TypeError(
                f"Unsupported local-app setting(s): {', '.join(sorted(unknown))}."
            )
        if "sdk_token" in settings or "api_token" in settings:
            raise ValueError("Credentials must be supplied outside reviewed settings.")
        module = self._module
        defaults = canonical_app_defaults(module, self._integration_id)
        editable_values = {
            key: value for key, value in settings.items() if key in defaults
        }
        validate_app_settings(
            module,
            self._integration_id,
            editable_values,
            trossen_profile_loader=self._trossen_profile_loader,
        )
        robot_ip = settings.get("robot_ip", "")
        if not isinstance(robot_ip, str):
            raise TypeError("robot_ip must be a string.")
        robot_ip = robot_ip.strip()
        effective_api_token = None if self._capture_only else self._api_token
        api_token_ready = bool(effective_api_token and effective_api_token.strip())
        try:
            if not api_token_ready and not self._capture_only:
                effective_api_token = resolve_reforge_api_key(stdin_is_tty=False)
                api_token_ready = True
        except ValueError:
            effective_api_token = None
            api_token_ready = False
        trossen_profile: Any | None = None
        trossen_provider: Any | None = None
        trossen_review: ReviewedAppSettings | None = None
        profile_loader: Callable[[Path], Any] | None = None
        profile_provider_factory: Callable[..., Any] | None = None
        profile_path = str(settings.get("profile_path", "")).strip()
        if profile_path:
            profile_loader = self._trossen_profile_loader or _trossen_profile_loader(
                module
            )
            trossen_profile = profile_loader(Path(profile_path))
            default_workflow = trossen_profile.sysid_type.value
        else:
            default_workflow = "joint_tracker"
        requested_workflow = settings.get("workflow", default_workflow)
        connect_test_requested = requested_workflow == _CONNECT_TEST_WORKFLOW
        workflow_name = (
            default_workflow if connect_test_requested else requested_workflow
        )
        if not isinstance(workflow_name, str) or workflow_name not in _WORKFLOW_TYPES:
            raise ValueError(
                "workflow must be joint_tracker, shaper, backlash, or pd_tuner."
            )
        if self._capture_only and (
            trossen_profile is not None
            or (
                workflow_name not in _CAPTURE_ONLY_WORKFLOWS
                and not connect_test_requested
            )
        ):
            raise ValueError(
                "Capture-only mode supports only Joint Tracker and Shaper."
            )
        pd_unavailable = pd_tuner_capture_unavailable_reason(
            module.RobotInterface, require_gain_writer=False
        )

        robot_id = settings.get(
            "robot_id",
            (
                trossen_profile.robot_id
                if trossen_profile is not None
                else defaults["robot_id"]
            ),
        )
        if not isinstance(robot_id, str):
            raise TypeError("robot_id must be a string.")
        robot_id = robot_id.strip()
        if robot_id and (
            robot_id in {".", ".."} or "/" in robot_id or "\\" in robot_id
        ):
            raise ValueError("robot_id must be one path-safe identity component.")

        resource_review = _canonical_resource_review(
            self._integration_id, module, self._resource_package
        )
        profile_urdf_path: str | None = None
        custom_urdf_path = str(settings.get("urdf_path", "")).strip()
        if trossen_profile is not None:
            profile_urdf_path = str(
                Path(trossen_profile.urdf_path).resolve(strict=True)
            )
        if custom_urdf_path:
            expected_joint_names = (
                tuple(trossen_profile.joint_names)
                if trossen_profile is not None
                else tuple(
                    cast(
                        tuple[str, ...],
                        resource_review["joint_names"],
                    )
                )
            )
            custom_urdf_path = _validate_selected_urdf(
                custom_urdf_path,
                expected_joint_names,
                _finite_number(
                    settings.get("tcp_payload", module.DEFAULT_TCP_PAYLOAD),
                    "tcp_payload",
                ),
                (
                    _finite_number(
                        settings.get("tcp_payload_com_x", 0.0), "tcp_payload_com_x"
                    ),
                    _finite_number(
                        settings.get("tcp_payload_com_y", 0.0), "tcp_payload_com_y"
                    ),
                    _finite_number(
                        settings.get("tcp_payload_com_z", 0.0), "tcp_payload_com_z"
                    ),
                ),
            )
        model_urdf_path = (
            custom_urdf_path
            or profile_urdf_path
            or cast(str, resource_review["canonical_urdf_path"])
        )

        calibration_values = (
            {} if connect_test_requested else settings.get("calibration", {})
        )
        if not isinstance(calibration_values, Mapping):
            raise TypeError(
                "calibration must be a mapping of CalibrationRequest fields."
            )
        unsupported_request = set(calibration_values) - _REQUEST_FIELDS
        if unsupported_request:
            raise ValueError(
                "Unsupported calibration request field(s): "
                f"{', '.join(sorted(unsupported_request))}."
            )
        calibration_values = _normalize_calibration_values(calibration_values)
        for key in (
            "should_use_joint_tracker_mpc",
            "test_mode",
            "identify_cloud_action",
            "fine_tune_cloud_action",
        ):
            if key in calibration_values and not isinstance(
                calibration_values[key], bool
            ):
                raise TypeError(f"{key} must be a boolean.")
        calibration_defaults: dict[str, object] = {}
        if trossen_profile is not None:
            calibration_defaults = {
                "sample_frequency_hz": trossen_profile.sample_frequency_hz,
                "axes_to_command": 6,
                "max_displacement_rad": trossen_profile.max_displacement_rad,
                "max_velocity_rad_s": trossen_profile.max_velocity_rad_s,
                "max_acceleration_rad_s2": trossen_profile.max_acceleration_rad_s2,
                "num_angles": trossen_profile.num_angles,
                "num_radii": trossen_profile.num_radii,
                "start_pose": trossen_profile.start_pose,
                "start_axis": trossen_profile.start_axis,
                "imu_to_tcp_x_m": trossen_profile.imu_to_tcp_xyz_m[0],
                "imu_to_tcp_y_m": trossen_profile.imu_to_tcp_xyz_m[1],
                "imu_to_tcp_z_m": trossen_profile.imu_to_tcp_xyz_m[2],
                "imu_to_tcp_quaternion_xyzw": (
                    trossen_profile.imu_to_tcp_quaternion_xyzw
                ),
            }
        calibration_defaults.update(calibration_values)
        if workflow_name == "pd_tuner":
            # A PD capture snapshots every joint before motion. Preserve explicit
            # invalid requests for runner validation rather than silently fixing them.
            for field in ("axes_to_command", "start_axis"):
                if field not in calibration_values:
                    calibration_defaults[field] = 0
        calibration_values = calibration_defaults
        if self._integration_id == "trossen_arm" and settings.get(
            "constructor_options"
        ):
            raise ValueError(
                "Trossen constructor options are owned by its profile provider."
            )
        use_reforge_imu = settings.get(
            "use_reforge_imu", resource_review["use_reforge_imu"]
        )
        if not isinstance(use_reforge_imu, bool):
            raise TypeError("use_reforge_imu must be a boolean.")
        imu_mode = settings.get(
            "imu_record_mode",
            (
                trossen_profile.imu_record_mode
                if trossen_profile is not None
                else resource_review["imu_record_mode"] or "streaming"
            ),
        )
        imu_comm_mode = settings.get(
            "imu_comm_mode",
            (
                trossen_profile.imu_communication_mode
                if trossen_profile is not None
                else resource_review["imu_communication_mode"] or "virtual"
            ),
        )
        imu_frequency = settings.get(
            "imu_record_frequency_hz",
            (
                trossen_profile.imu_record_frequency_hz
                if trossen_profile is not None
                else resource_review["imu_record_frequency_hz"]
            ),
        )
        output_root = settings.get(
            "output_root",
            (
                trossen_profile.output_root
                if trossen_profile is not None
                else resource_review["data_location_prefix"]
            ),
        )
        if not isinstance(output_root, str) or not output_root.strip():
            raise ValueError("output_root must be a non-empty path.")
        local_ip = settings.get("local_ip", "")
        if not isinstance(local_ip, str):
            raise TypeError("local_ip must be a string.")
        local_ip = local_ip.strip()
        if imu_mode not in {"streaming", "logging"}:
            raise ValueError("imu_record_mode must be streaming or logging.")
        if imu_comm_mode not in {"ble", "usb", "virtual"}:
            raise ValueError("imu_comm_mode must be ble, usb, or virtual.")
        imu_frequency = _finite_number(imu_frequency, "imu_record_frequency_hz")
        if imu_frequency <= 0.0:
            raise ValueError("imu_record_frequency_hz must be greater than zero.")
        tcp_payload = _finite_number(
            settings.get("tcp_payload", module.DEFAULT_TCP_PAYLOAD), "tcp_payload"
        )
        if tcp_payload < 0.0:
            raise ValueError("tcp_payload must be non-negative.")
        tcp_payload_com = settings.get("tcp_payload_com")
        if tcp_payload_com is None:
            tcp_payload_com = (
                settings.get("tcp_payload_com_x", 0.0),
                settings.get("tcp_payload_com_y", 0.0),
                settings.get("tcp_payload_com_z", 0.0),
            )
        if tcp_payload_com is not None:
            if (
                not isinstance(tcp_payload_com, (tuple, list))
                or len(tcp_payload_com) != 3
            ):
                raise ValueError("tcp_payload_com must contain three values.")
            tcp_payload_com = tuple(
                _finite_number(value, "tcp_payload_com") for value in tcp_payload_com
            )
        constructor_options = settings.get("constructor_options", {})
        if not isinstance(constructor_options, Mapping):
            raise TypeError("constructor_options must be a mapping.")
        constructor_options = _safe_review_value(constructor_options)
        if not isinstance(constructor_options, Mapping):
            raise TypeError("constructor_options must be a mapping.")
        protected_options = (
            set(constructor_options) & _PROVIDER_OWNED_CONSTRUCTOR_OPTIONS
        )
        if protected_options:
            raise ValueError(
                "constructor_options cannot override provider-owned setting(s): "
                f"{', '.join(sorted(protected_options))}."
            )
        if self._integration_id == "trossen_arm" and constructor_options:
            raise ValueError(
                "Trossen constructor options are owned by its profile provider."
            )
        model_preview_path = (
            custom_urdf_path
            or profile_urdf_path
            or self._default_preview_path(resource_review)
        )
        model_validation_fingerprint = (
            _local_urdf_fingerprint(model_urdf_path)
            if custom_urdf_path or profile_urdf_path
            else ""
        )
        if model_validation_fingerprint:
            model_fingerprint = model_validation_fingerprint
        elif model_preview_path:
            canonical_model_identity = {
                key: resource_review[key]
                for key in (
                    "urdf_sha256",
                    "mesh_resources",
                    "mesh_sha256",
                    "missing_mesh_resources",
                )
            }
            model_fingerprint = sha256(
                json.dumps(
                    canonical_model_identity, sort_keys=True, separators=(",", ":")
                ).encode("utf-8")
            ).hexdigest()
        else:
            model_fingerprint = ""
        ready = bool(robot_ip and robot_id)
        readiness_reason = (
            "Enter the robot endpoint before reviewing a calibration."
            if not robot_ip
            else (
                "Enter a robot identity before reviewing a calibration."
                if not robot_id
                else ""
            )
        )
        if (
            trossen_profile is not None
            and ready
            and not (workflow_name == "pd_tuner" and pd_unavailable)
        ):
            profile_loader, profile_provider_factory = self._trossen_support()
            effective_profile = replace(
                trossen_profile,
                robot_id=robot_id,
                urdf_path=Path(model_urdf_path),
                output_root=Path(output_root).expanduser().resolve(),
                imu_record_mode=cast(str, imu_mode),
                imu_communication_mode=cast(str, imu_comm_mode),
                imu_record_frequency_hz=float(imu_frequency),
            )

            def load_effective_profile(_: Path) -> Any:
                """Return the reviewed profile after explicit app overrides."""
                return effective_profile

            trossen_provider = profile_provider_factory(
                load_effective_profile,
                profile_path=Path(profile_path),
                driver_factory=self._trossen_driver_factory,
                api_token=effective_api_token,
                allow_workflow_override=True,
                module=module,
                use_reforge_imu=use_reforge_imu,
                tcp_payload=tcp_payload,
                tcp_payload_com=(
                    cast(tuple[float, float, float], tcp_payload_com)
                    if tcp_payload_com is not None
                    else None
                ),
            )
            trossen_review = trossen_provider.review(
                {"session_ip": robot_ip, "selected_type": workflow_name}
            )
        safe_settings: dict[str, object] = {
            **resource_review,
            "robot_ip": robot_ip.strip(),
            "workflow": workflow_name,
            "local_ip": local_ip,
            "robot_id": robot_id,
            "output_root": str(Path(output_root).expanduser().resolve()),
            "use_reforge_imu": use_reforge_imu,
            "imu_record_mode": imu_mode,
            "imu_comm_mode": imu_comm_mode,
            "imu_record_frequency_hz": imu_frequency,
            "tcp_payload": tcp_payload,
            "tcp_payload_com": tcp_payload_com,
            "model_urdf_path": model_urdf_path,
            "model_fingerprint": model_fingerprint,
            "urdf_path": model_preview_path,
            "constructor_options": _safe_review_value(constructor_options),
            "calibration": _safe_review_value(calibration_values),
        }
        if readiness_reason:
            safe_settings["readiness_reason"] = readiness_reason
        if trossen_profile is not None:
            safe_settings["profile_path"] = str(
                Path(cast(str, settings["profile_path"])).expanduser().resolve()
            )
            safe_settings["trossen_profile_identity"] = (
                trossen_review.identity if trossen_review is not None else ""
            )
        request_base = CalibrationRequest(
            sample_frequency_hz=_finite_number(
                calibration_values.get("sample_frequency_hz", module.ROBOT_MAX_FREQ),
                "sample_frequency_hz",
            ),
            robot_id=robot_id or "incomplete-robot-identity",
            **cast(
                dict[str, Any],
                {
                    key: value
                    for key, value in calibration_values.items()
                    if key != "sample_frequency_hz"
                },
            ),
        )
        if request_base.sample_frequency_hz <= 0.0 or not math.isfinite(
            request_base.sample_frequency_hz
        ):
            raise ValueError(
                "sample_frequency_hz must be finite and greater than zero."
            )
        selected_request = replace(
            request_base,
            sysid_type=_WORKFLOW_TYPES[workflow_name],
            **self._action_settings(_WORKFLOW_TYPES[workflow_name], calibration_values),
            robot_id=robot_id or "incomplete-robot-identity",
        ).validated()
        selected_calibration = asdict(selected_request)
        selected_calibration.pop("sysid_type", None)
        selected_calibration.pop("robot_id", None)
        selected_calibration.pop("pd_tuner_gains", None)
        safe_settings["calibration"] = _safe_review_value(selected_calibration)
        safe_settings["workflow_availability"] = {
            workflow: {
                "available": not (workflow == "pd_tuner" and pd_unavailable),
                "reason": (
                    pd_unavailable if workflow == "pd_tuner" and pd_unavailable else ""
                ),
            }
            for workflow in _WORKFLOW_TYPES
        }
        prerequisite_check = getattr(module, "calibration_prerequisite_issues", None)
        prerequisite_reason = (
            " ".join(prerequisite_check()) if callable(prerequisite_check) else ""
        )
        connect_check = getattr(module, "connect_test_prerequisite_issues", None)
        connect_reason = " ".join(connect_check()) if callable(connect_check) else ""
        if prerequisite_reason:
            # Connect Test stays available; motion workflows are not admitted.
            prerequisite_availability = cast(
                dict[str, dict[str, object]], safe_settings["workflow_availability"]
            )
            for workflow, entry in prerequisite_availability.items():
                if entry["available"]:
                    prerequisite_availability[workflow] = {
                        "available": False,
                        "reason": prerequisite_reason,
                    }
        if connect_reason:
            cast(dict[str, dict[str, object]], safe_settings["workflow_availability"])[
                _CONNECT_TEST_WORKFLOW
            ] = {"available": False, "reason": connect_reason}
        if self._capture_only:
            safe_settings["capture_only"] = True
            availability = cast(
                dict[str, object], safe_settings["workflow_availability"]
            )
            for workflow in _WORKFLOW_TYPES:
                if workflow not in _CAPTURE_ONLY_WORKFLOWS:
                    availability[workflow] = {
                        "available": False,
                        "reason": "Not available in capture-only mode.",
                    }
            safe_settings["cloud_ready"] = False
        elif not api_token_ready:
            safe_settings["cloud_ready"] = False
        else:
            safe_settings["cloud_ready"] = True
        identity = sha256(
            json.dumps(safe_settings, sort_keys=True, separators=(",", ":")).encode()
        ).hexdigest()
        cloud_workflow = WorkflowDeclaration(
            Capability.CALIBRATION,
            frozenset(
                {
                    ArmDataField.JOINT_POSITION,
                    ArmDataField.JOINT_VELOCITY,
                    ArmDataField.JOINT_EFFORT,
                    ArmDataField.IMU_SAMPLE,
                }
            ),
            imu_source=_imu_source(safe_settings),
            telemetry=TelemetryDeclaration(
                "canonical ArmClient recorder",
                "recording lifecycle and sample alignment are owned by "
                "the selected integration",
            ),
        )
        workflows = dict.fromkeys(_WORKFLOW_TYPES, cloud_workflow) if ready else {}
        if pd_unavailable:
            workflows.pop("pd_tuner", None)
        if prerequisite_reason:
            workflows.clear()
        if self._capture_only:
            workflows = {
                name: value
                for name, value in workflows.items()
                if name in _CAPTURE_ONLY_WORKFLOWS
            }
        if ready and not connect_reason:
            workflows[_CONNECT_TEST_WORKFLOW] = WorkflowDeclaration(
                Capability.CONNECT_TEST,
                frozenset({ArmDataField.JOINT_POSITION}),
            )
        reviewed = ReviewedAppSettings(
            identity,
            safe_settings,
            (
                frozenset(set() if prerequisite_reason else {Capability.CALIBRATION})
                | (set() if connect_reason else {Capability.CONNECT_TEST})
                if ready
                else frozenset()
            ),
            workflows,
        )
        context: dict[str, object] = {
            "module": module,
            "resources": resource_review,
            "request": request_base,
            "settings": safe_settings,
            "api_token": effective_api_token,
            "trossen_provider": trossen_provider,
            "trossen_review": trossen_review,
            "model_validation_fingerprint": model_validation_fingerprint,
        }
        with self._lock:
            self._contexts[identity] = context
        return reviewed

    def open(self, reviewed: ReviewedAppSettings) -> ArmClientLease:
        """Open the selected canonical client after SDK workflow admission.

        Args:
            reviewed: Exact local-app review previously returned by this provider.

        Returns:
            Canonical ArmClient with an idempotent, retryable close lease.

        Raises:
            ArmClientOpenError: If construction fails and partial cleanup needs retry.
            ValueError: If the review is stale or belongs to another provider.
        """
        with self._lock:
            context = self._contexts.get(reviewed.identity)
        if context is None or dict(
            cast(Mapping[str, object], context["settings"])
        ) != dict(reviewed.configuration):
            raise ValueError("Selector review is stale or belongs to another provider.")
        readiness_reason = reviewed.configuration.get("readiness_reason")
        if readiness_reason:
            raise ValueError(str(readiness_reason))
        if not reviewed.configuration.get("robot_ip") or not reviewed.configuration.get(
            "robot_id"
        ):
            raise ValueError(
                "Enter the robot endpoint and identity before opening a client."
            )
        module = cast(Any, context["module"])
        current_resources = _canonical_resource_review(
            self._integration_id, module, self._resource_package
        )
        if current_resources != context["resources"]:
            raise ValueError("Selected integration resources changed; review again.")
        model_path = cast(str, reviewed.configuration.get("model_urdf_path", ""))
        if (
            context["model_validation_fingerprint"]
            and model_path
            and _local_urdf_fingerprint(model_path)
            != context["model_validation_fingerprint"]
        ):
            raise ValueError("Selected robot model resources changed; review again.")
        credentials = (self._sdk_token, cast(str | None, context["api_token"]))
        trossen_provider = context["trossen_provider"]
        trossen_review = context["trossen_review"]
        if trossen_provider is not None:
            assert isinstance(trossen_review, ReviewedAppSettings)
            try:
                return cast(Any, trossen_provider).open(trossen_review)
            except ArmClientOpenError as open_error:
                sanitized = _sanitize_open_error(open_error.open_error, credentials)
                if sanitized is open_error.open_error:
                    raise
                raise ArmClientOpenError(sanitized, open_error.cleanup) from None
            except Exception as open_error:
                sanitized = _sanitize_open_error(open_error, credentials)
                if sanitized is open_error:
                    raise
                raise sanitized from None
        robot_kwargs = _constructor_kwargs(
            module,
            reviewed.configuration,
            sdk_token=self._sdk_token,
            api_token=cast(str | None, context["api_token"]),
        )
        arm = object.__new__(module.RobotInterface)
        close_state = _ArmClientCloseState(arm, self._integration_id)
        cleanup = RetryableCleanup(close_state.close)
        try:
            module.RobotInterface.__init__(arm, **robot_kwargs)
            actual_identity = validate_subsystem_identity(
                getattr(arm, "subsystem_id", None),
                getattr(arm, "subsystem_id_values", None),
            )
            expected_identity = (
                reviewed.configuration["subsystem_id"],
                reviewed.configuration["subsystem_id_values"],
            )
            if actual_identity != expected_identity:
                raise ValueError("Selected adapter subsystem changed; review again.")
        except Exception as open_error:
            sanitized = _sanitize_open_error(open_error, credentials)
            try:
                cleanup.close()
            except Exception:
                raise ArmClientOpenError(sanitized, cleanup) from None
            if sanitized is not open_error:
                raise sanitized from None
            raise
        if self._integration_id == "dexterity_sdk":
            subscription = cast(
                _JointPositionSubscription, arm
            ).subscribe_joint_positions
            return ArmClientLease(
                arm,
                cleanup.close,
                subscribe_joint_positions=subscription,
            )

        telemetry = _JointPositionTelemetryReader(
            cast(ArmClient, arm),
            joint_count=int(cast(int, reviewed.configuration["joint_count"])),
            thread_name=f"{self._integration_id}-app-joint-telemetry",
        )
        return ArmClientLease(
            arm,
            lambda: _close_canonical_session(telemetry, cleanup),
            subscribe_joint_positions=telemetry.subscribe,
        )

    def handlers(
        self, reviewed: ReviewedAppSettings
    ) -> dict[
        str, Callable[[object, RunRequest, WorkflowDeclaration], ArmWorkflowCapture]
    ]:
        """Return explicit capture factories for each admitted workflow.

        Args:
            reviewed: Review whose request and output settings the captures use.

        Returns:
            Handler factories for the declared calibration and connect workflows.
        """
        if reviewed.identity not in self._contexts:
            raise ValueError("Selector review is stale or belongs to another provider.")
        return {
            workflow: self._make_handler(reviewed.identity)
            for workflow in reviewed.workflows
        }

    def _make_handler(
        self, identity: str
    ) -> Callable[[object, RunRequest, WorkflowDeclaration], ArmWorkflowCapture]:
        """Create one workflow factory pinned to the exact review identity."""

        def create(
            arm: object, request: RunRequest, declaration: WorkflowDeclaration
        ) -> ArmWorkflowCapture:
            """Bind an admitted run request to shared output and recorder ownership."""
            with self._lock:
                context = self._contexts.get(identity)
            if context is None:
                raise ValueError("Selector review expired before workflow creation.")
            if request.parameters.get("workflow") == _CONNECT_TEST_WORKFLOW:
                configuration = cast(Mapping[str, object], context["settings"])
                return SharedConnectTestCapture(
                    cast(ArmClient, arm),
                    joint_count=int(cast(int, configuration["joint_count"])),
                )
            configuration = cast(Mapping[str, object], context["settings"])
            base_request = cast(CalibrationRequest, context["request"])
            sysid_type = _WORKFLOW_TYPES.get(
                cast(str, request.parameters.get("workflow"))
            )
            if sysid_type is None:
                raise ValueError("Requested calibration workflow is unsupported.")
            requested_calibration = request.parameters.get("calibration")
            if requested_calibration is None:
                requested_calibration = dict(
                    cast(Mapping[str, object], configuration["calibration"])
                )
                requested_calibration.update(self._action_settings(sysid_type, {}))
            if not isinstance(requested_calibration, Mapping):
                raise ValueError("Requested calibration settings are unsupported.")
            normalized_calibration = _normalize_calibration_values(
                requested_calibration
            )
            normalized_calibration.update(
                self._action_settings(sysid_type, normalized_calibration)
            )
            run_request = replace(
                base_request,
                sysid_type=sysid_type,
                **cast(dict[str, Any], normalized_calibration),
                robot_id=cast(str, configuration["robot_id"]),
            ).validated()
            token = cast(str | None, context["api_token"])
            if self._capture_only:
                token = None
            elif (
                run_request.identify_cloud_action
                or run_request.fine_tune_cloud_action
                or run_request.should_use_joint_tracker_mpc
            ):
                token = token or resolve_reforge_api_key(stdin_is_tty=False)
            return SharedCalibrationCapture(
                cast(Any, arm),
                run_request,
                output_root=Path(cast(str, configuration["output_root"])),
                robot_id=cast(str, configuration["robot_id"]),
                api_token=token,
                integration_id=self._integration_id,
            )

        return create


def _imu_source(configuration: Mapping[str, object]) -> str:
    """Describe the selected canonical adapter's configured IMU recorder path."""
    if configuration.get("use_reforge_imu"):
        mode = configuration.get("imu_record_mode") or "integration default"
        transport = configuration.get("imu_comm_mode") or "integration default"
        return f"Reforge {mode} IMU over {transport}"
    return "canonical integration-native ArmClient recorder"


class SharedConnectTestCapture:
    """Read and validate one canonical joint-position feedback sample.

    The canonical client constructor retains its normal integration setup and
    the session still closes through the provider's lease. This run-local
    capture does not start a recorder, request Cloud work, command motion, or
    create an output directory.
    """

    def __init__(self, arm: ArmClient, *, joint_count: int) -> None:
        """Bind the admitted client and its reviewed position-vector length."""
        self._arm = arm
        self._joint_count = joint_count

    def run(self, context: RunContext) -> RunResult:
        """Read one finite position vector and return a no-artifact result."""
        context.raise_if_cancelled()
        context.report_status("Reading one joint-position feedback sample")
        sample = self._arm.get_joint_state_sample()
        try:
            positions = tuple(float(value) for value in sample.q)
        except (AttributeError, TypeError, ValueError, OverflowError):
            raise ValueError(
                "Selected adapter returned an invalid position sample."
            ) from None
        if len(positions) != self._joint_count or not all(
            math.isfinite(value) for value in positions
        ):
            raise ValueError("Selected adapter returned an invalid position sample.")
        context.raise_if_cancelled()
        return RunResult("Connect test read one joint-position feedback sample")

    def artifacts(self) -> tuple[ArtifactReference, ...]:
        """Report that this feedback-only operation created no artifacts."""
        return ()

    def stop(self, timeout_s: float) -> None:
        """Provide the session-required cleanup hook; this capture owns no recorder."""
        del timeout_s

    def cleanup(self) -> None:
        """Provide the session-required cleanup hook; this capture owns no resources."""


class SharedCalibrationCapture:
    """Run one calibration request while retaining output and recorder ownership.

    Args:
        arm: Open canonical integration client.
        request: Fully mapped request for the existing acquisition engine.
        output_root: Reviewed root that will contain this run's unique directory.
        robot_id: Path-safe robot identity used to group result directories.
        api_token: Host-held Cloud token, when the run requests Cloud work.
        integration_id: Selected integration label for operator-safe artifact names.
    """

    def __init__(
        self,
        arm: Any,
        request: CalibrationRequest,
        *,
        output_root: str | Path,
        robot_id: str,
        api_token: str | None,
        integration_id: str,
    ) -> None:
        """Store one request and initialize run-local cleanup ownership."""
        self._arm = arm
        self._request = request.validated()
        self._output_root = Path(output_root).expanduser().resolve()
        self._robot_id = robot_id
        self._api_token = api_token
        self._integration_id = integration_id
        self._run_root: Path | None = None
        self._run_root_identity: tuple[int, int] | None = None
        self._output_folder: Path | None = None
        self._cancelled = False
        self._cloud_handoff_started = False
        self._cloud_artifact: ArtifactReference | None = None
        self._stop_lock = threading.Lock()
        self._stop_thread: threading.Thread | None = None
        self._stop_error: BaseException | None = None
        self._had_stop_failure = False

    def run(self, context: RunContext) -> RunResult:
        """Execute the shared acquisition engine and retain its output folder."""
        set_context = getattr(self._arm, "set_run_context", None)
        if callable(set_context):
            set_context(context)
        try:
            context.raise_if_cancelled()
            if self._request.capture_only:
                if self._api_token:
                    raise ValueError("Capture-only runs must not hold a Cloud key.")
            elif self._api_token:
                self._arm.reforge_api_token = self._api_token
            elif (
                self._request.identify_cloud_action
                or self._request.fine_tune_cloud_action
                or self._request.should_use_joint_tracker_mpc
            ):
                token = resolve_reforge_api_key(stdin_is_tty=False)
                self._api_token = token
                self._arm.reforge_api_token = token
            # Shaper test mode only traverses poses and creates no dataset.
            if not self._request.test_mode:
                self._reserve_output()
            # Joint Tracker and MPC-compensated Shaper can submit during acquisition.
            if not self._request.capture_only and (
                self._request.sysid_type is SysIdType.JOINT_TRACKER
                or self._request.should_use_joint_tracker_mpc
            ):
                self._cloud_handoff_started = True
            pd_outcome = PD_GAINS_SAVED
            context.report_status("Preparing shared Reforge calibration workflow")
            output_folder = run_calibration(
                self._arm,
                self._request,
                progress_callback=context.report_status,
                cancellation_callback=context.raise_if_cancelled,
                require_gain_writer=False,
            )
            context.raise_if_cancelled()
            if self._request.test_mode and output_folder == "":
                return RunResult("Shaper test-mode traversal completed")
            path = Path(output_folder).resolve(strict=True)
            if self._run_root is None or not path.is_relative_to(self._run_root):
                raise RuntimeError(
                    "Calibration output escaped its owned run directory."
                )
            self._output_folder = path
            if self._request.capture_only:
                self._require_complete_capture(path)
            if self._request.sysid_type in {
                SysIdType.SHAPER,
                SysIdType.BACKLASH,
                SysIdType.PD_TUNER,
            } and (
                self._request.identify_cloud_action
                or self._request.fine_tune_cloud_action
            ):
                context.raise_if_cancelled()
                context.report_status(
                    "Handing captured data to Reforge Cloud identification"
                )
                token = self._api_token
                if not token:
                    raise ValueError("Reforge Cloud credentials are unavailable.")
                # Submission can succeed even when its response is lost. From
                # this boundary onward the capture may be remote-job evidence.
                self._cloud_handoff_started = True
                try:
                    cloud_result = _delegate_calibration_cloud_action(
                        request=self._request,
                        data_folder=str(path),
                        api_token=token,
                        robot_id=self._robot_id,
                        subsystem_id=getattr(self._arm, "subsystem_id", None),
                        subsystem_id_values=getattr(
                            self._arm, "subsystem_id_values", None
                        ),
                        robot_interface=self._arm,
                        context=context,
                    )
                except RunCancelled:
                    raise
                except PDGainApplicationError:
                    raise
                except Exception:
                    raise CloudFollowupError(
                        "Cloud follow-up failed; captured data retained. Review the remote job before submitting again."
                    ) from None
                if cloud_result is not None:
                    self._cloud_artifact = cloud_result
                    if self._request.sysid_type is SysIdType.PD_TUNER:
                        pd_outcome = PD_GAINS_APPLIED
                    else:
                        context.raise_if_cancelled()
                elif self._request.sysid_type is SysIdType.PD_TUNER:
                    pd_outcome = PD_TUNER_NO_BETTER_GAINS_MESSAGE
            artifact = self._artifact()
            if self._request.sysid_type is SysIdType.PD_TUNER:
                return RunResult(pd_outcome, self.artifacts())
            message = (
                "Calibration capture and Cloud identification completed"
                if self._cloud_handoff_started
                else "Calibration capture completed"
            )
            return RunResult(message, (artifact,))
        except RunCancelled:
            self._cancelled = True
            raise

    def _require_complete_capture(self, path: Path) -> None:
        """Fail a capture-only run whose measurements are skipped or incomplete.

        The owning acquisition record decides; partial files stay for review, and
        nothing is exported, retried or moved again.
        """
        try:
            validate_export(path, self._request.sysid_type.value)
        except RunExportError as error:
            raise CalibrationRunError(
                "acquisition",
                "capture_incomplete",
                f"Capture incomplete: {error} The partial data was kept for "
                "review and nothing was exported or retried.",
            ) from None

    def artifacts(self) -> tuple[ArtifactReference, ...]:
        """Return only non-empty artifacts that remain inside this owned run root."""
        artifact = self._artifact_or_none()
        captures = () if artifact is None else (artifact,)
        return captures + (
            () if self._cloud_artifact is None else (self._cloud_artifact,)
        )

    def stop(self, timeout_s: float) -> None:
        """Stop canonical arm and IMU recorders and verify their quiescence."""
        with self._stop_lock:
            thread = self._stop_thread
            if thread is not None and thread.is_alive():
                current = thread
            else:
                if thread is not None:
                    self._stop_thread = None
                    error = self._stop_error
                    self._stop_error = None
                    if error is None and self._recorders_quiesced():
                        return
                    self._had_stop_failure = self._had_stop_failure or error is not None
                current = threading.Thread(
                    target=self._stop_recorders,
                    name=f"{self._integration_id}-app-recorder-stop",
                    daemon=False,
                )
                self._stop_thread = current
                current.start()
        current.join(timeout=timeout_s)
        if current.is_alive():
            self._had_stop_failure = True
            raise TimeoutError("Robot recorder stop exceeded the app cleanup bound.")
        if self._stop_error is not None:
            self._had_stop_failure = True
            raise RuntimeError("Robot recorder cleanup failed.") from self._stop_error
        if not self._recorders_quiesced():
            self._had_stop_failure = True
            raise TimeoutError("Robot recorders have not quiesced.")

    def _stop_recorders(self) -> None:
        """Stop both canonical recorder layers and retain the first failure."""
        try:
            arm_status = self._arm.stop_recording()
            if not arm_status.ok and arm_status.running:
                raise RuntimeError(arm_status.message)
            manager = getattr(self._arm, "arm_imu_manager", None)
            if manager is not None and not manager.recorders_quiesced:
                manager.stop_recording()
        except BaseException as error:
            self._stop_error = error

    def _recorders_quiesced(self) -> bool:
        """Require every observable canonical recorder flag to be clear."""
        recording_quiesced = getattr(self._arm, "recording_quiesced", None)
        if recording_quiesced is False:
            return False
        manager = getattr(self._arm, "arm_imu_manager", None)
        return manager is None or getattr(manager, "recorders_quiesced", True)

    def cleanup(self) -> None:
        """Clear cancellation context and delete only clean, owned cancelled data."""
        thread = self._stop_thread
        if thread is not None and thread.is_alive():
            raise TimeoutError("Robot recorder stop is still running.")
        if not self._recorders_quiesced():
            raise RuntimeError("Robot recorder cleanup remains pending.")
        set_context = getattr(self._arm, "set_run_context", None)
        if callable(set_context):
            set_context(None)
        if (
            self._cancelled
            and not self._cloud_handoff_started
            and not self._had_stop_failure
            and self._run_root is not None
        ):
            assert self._run_root_identity is not None
            _discard_owned_run_root(
                self._run_root, self._run_root.resolve(), self._run_root_identity
            )

    def _reserve_output(self) -> None:
        """Create and retain one collision-safe directory below the reviewed root."""
        run_id = uuid.uuid4().hex
        parent = self._output_root / "calibrations" / self._robot_id
        subsystem_id = getattr(self._arm, "subsystem_id", None)
        if subsystem_id is not None:
            parent = parent / subsystem_id
        parent.mkdir(parents=True, exist_ok=True)
        if not parent.resolve().is_relative_to(self._output_root):
            raise ValueError("Calibration output parent escapes the reviewed root.")
        run_root = parent / run_id
        run_root.mkdir(exist_ok=False)
        stat = run_root.stat()
        self._run_root = run_root.resolve(strict=True)
        self._run_root_identity = (stat.st_dev, stat.st_ino)
        self._arm.data_folder_prefix = str(self._run_root)

    def _artifact(self) -> ArtifactReference:
        """Return the current owned output directory as an app artifact."""
        artifact = self._artifact_or_none()
        if artifact is None:
            raise RuntimeError("Calibration output was not created.")
        return artifact

    def _artifact_or_none(self) -> ArtifactReference | None:
        """Resolve non-empty output while refusing path or inode ownership drift."""
        root = self._run_root
        if root is None or not root.exists() or root.is_symlink():
            return None
        current = root.lstat()
        if self._run_root_identity != (current.st_dev, current.st_ino):
            return None
        path = self._output_folder or root
        if (
            not path.is_dir()
            or path.is_symlink()
            or not path.resolve().is_relative_to(root)
        ):
            return None
        if not any(path.iterdir()):
            return None
        return ArtifactReference(
            name=f"{self._integration_id} calibration data",
            uri=str(path),
            media_type="application/x-directory",
        )


def _discard_owned_run_root(
    run_root: Path, expected_root: Path, expected_identity: tuple[int, int]
) -> None:
    """Delete a cancelled run only while its path and inode still match ownership."""
    current_stat = run_root.lstat()
    if (
        run_root.is_symlink()
        or not run_root.is_dir()
        or run_root.resolve() != expected_root
        or run_root.parent.resolve() != expected_root.parent
        or (current_stat.st_dev, current_stat.st_ino) != expected_identity
    ):
        raise RuntimeError(
            "Current run data was not discarded because ownership changed."
        )
    shutil.rmtree(run_root)

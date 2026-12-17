"""Launch the local workflow UI with the private selector or a public adapter."""

from __future__ import annotations

import argparse
import os
from collections.abc import Sequence
from pathlib import Path
from types import ModuleType

from reforge_core.app.browser import resolve_advertise_host
from reforge_core.app.local_calibration import run_local_app
from reforge_core.app.settings import LocalAppSettings
from reforge_core.calibration.credentials import (
    CalibrationCredentialError,
    resolve_reforge_api_key,
)

from robot.app_composition import (
    CanonicalCalibrationProvider,
    app_settings_fields,
    create_app_settings,
)
from robot.app_settings import choose_local_urdf

_WORKFLOWS = ("joint_tracker", "shaper", "backlash", "pd_tuner")


def _default_settings_path(integration_id: str) -> Path:
    """Return this integration's per-user path for optional local settings."""
    config_home = Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config")
    return config_home / "reforge-robot" / integration_id / "app.toml"


def _settings_overrides(arguments: argparse.Namespace) -> dict[str, object]:
    """Collect explicit CLI overrides without replacing omitted file values."""
    overrides: dict[str, object] = {}
    for argument, setting in (
        ("robot_ip", "robot_ip"),
        ("profile", "profile_path"),
        ("robot_id", "robot_id"),
        ("output_root", "output_root"),
        ("local_ip", "local_ip"),
    ):
        value = getattr(arguments, argument)
        if value is not None:
            overrides[setting] = value
    return overrides


def main(
    argv: Sequence[str] | None = None,
    *,
    integration_id: str | None = None,
    canonical_module: ModuleType | None = None,
) -> int:
    """Run the shared local calibration UI for one explicit robot integration.

    Public exports pass their flattened canonical module and ID. The private
    launcher omits both and resolves its existing selector lazily.

    Args:
        argv: Optional launcher arguments.
        integration_id: Public target integration identity, when flattened.
        canonical_module: Public root ``robot_interface`` module, when flattened.

    Returns:
        SDK local app process status.

    Raises:
        SystemExit: If arguments are invalid or the Cloud credential is
            unavailable before app startup.
        ValueError: If explicit public identity/module inputs are incomplete or
            the selected integration rejects its initial settings.
    """
    parser = argparse.ArgumentParser(
        description="Run the local calibration UI for the selected robot integration."
    )
    parser.add_argument("--robot-ip", help="Selected robot endpoint")
    parser.add_argument(
        "--workflow",
        choices=_WORKFLOWS,
        help="Initial workflow",
    )
    parser.add_argument("--profile", help="Optional Trossen calibration profile TOML")
    parser.add_argument("--robot-id", help="Override the selected integration's ID")
    parser.add_argument(
        "--output-root", help="Root directory for local calibration data"
    )
    parser.add_argument("--local-ip", help="Optional local controller interface")
    parser.add_argument(
        "--settings",
        type=Path,
        help="Sparse local settings TOML (default: per-integration user config)",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="numeric bind address; non-loopback requires --advertise-host",
    )
    parser.add_argument(
        "--advertise-host",
        default=None,
        help="address browsers use to reach the app (IP or hostname)",
    )
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--viser-port", type=int, default=8080)
    parser.add_argument("--no-browser", action="store_true")
    parser.add_argument(
        "--capture-only",
        action="store_true",
        help=(
            "record Joint Tracker or Shaper data for download; no Cloud key, "
            "Cloud access, identification, or MPC"
        ),
    )
    args = parser.parse_args(argv)
    try:
        resolve_advertise_host(args.host, args.advertise_host)
    except ValueError as error:
        parser.error(str(error))

    if (canonical_module is None) != (integration_id is None):
        raise ValueError(
            "Public app composition requires both module and integration_id."
        )

    api_token: str | None = None
    if not args.capture_only:
        try:
            api_token = resolve_reforge_api_key()
        except CalibrationCredentialError as error:
            parser.error(str(error))

    if canonical_module is None:
        from robot.app_selector import (
            SelectorCalibrationProvider,
            create_selector_app_settings,
        )

        provider = SelectorCalibrationProvider(
            api_token=api_token,
            sdk_token=os.environ.get("REFORGE_SDK_TOKEN"),
            capture_only=args.capture_only,
        )
        selected_id, selected_module, settings_store = create_selector_app_settings(
            args.settings or _default_settings_path(provider.integration_id),
            integration_id=provider.integration_id,
            profile_path=args.profile,
        )
    else:
        assert integration_id is not None
        selected_id = integration_id
        selected_module = canonical_module
        settings_store = create_app_settings(
            module=selected_module,
            integration_id=selected_id,
            path=args.settings or _default_settings_path(selected_id),
            profile_path=args.profile,
        )
        provider = CanonicalCalibrationProvider(
            module=selected_module,
            integration_id=selected_id,
            # In-repo integrations own their URDF package; a flattened export is "robot".
            resource_package=str(selected_module.__package__ or "robot"),
            api_token=api_token,
            sdk_token=os.environ.get("REFORGE_SDK_TOKEN"),
            capture_only=args.capture_only,
        )

    initial_values: dict[str, object] = {
        key: value for key, value in settings_store.values.items()
    }
    initial_values.update(_settings_overrides(args))
    settings_store.validate(initial_values)
    fields = app_settings_fields(
        module=selected_module,
        integration_id=selected_id,
    )
    settings_controller = LocalAppSettings(
        values=initial_values,
        fields=fields,
        validate=settings_store.validate,
        save=settings_store.save,
        choose_urdf=choose_local_urdf,
        issues=settings_store.issues,
    )

    workflow = args.workflow or "joint_tracker"
    provider_settings = {**initial_values, "workflow": workflow}
    robot_id = initial_values.get("robot_id", "Robot")

    try:
        return run_local_app(
            provider=provider,
            settings=provider_settings,
            workflow_name=workflow,
            handlers={},
            handler_factory=provider.handlers,
            workflow_options=(
                tuple(w for w in _WORKFLOWS if w in ("joint_tracker", "shaper"))
                if args.capture_only
                else _WORKFLOWS
            ),
            connect_workflow_name="connect_test",
            settings_controller=settings_controller,
            host=args.host,
            advertise_host=args.advertise_host,
            port=args.port,
            viser_port=args.viser_port,
            preview_label=(
                robot_id if isinstance(robot_id, str) and robot_id else "Robot"
            ),
            open_browser=not args.no_browser,
        )
    finally:
        close_resources = getattr(provider, "close_resources", None)
        if callable(close_resources):
            close_resources()


if __name__ == "__main__":  # pragma: no cover - command entrypoint
    raise SystemExit(main())

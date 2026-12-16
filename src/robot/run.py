"""Shared entrypoint for Reforge Interface command-line operations."""

from __future__ import annotations

import sys
from collections.abc import Sequence
from importlib.resources import files
from pathlib import Path

from reforge_core.calibration import run_helpers, validate_robot_interface


def _select_integration(integration_id: str) -> None:
    """Apply an explicit per-run integration choice, or exit with status 2."""
    try:
        from robot import integration_registry
    except ImportError:
        print(
            "--integration is not available: this package ships one adapter.",
            file=sys.stderr,
        )
        raise SystemExit(2) from None
    try:
        integration_registry.request_integration(integration_id)
    except ValueError as error:
        print(error, file=sys.stderr)
        raise SystemExit(2) from None


def main(argv: Sequence[str] | None = None) -> int | None:
    """Parse robot CLI arguments and dispatch to the SDK-owned implementation.

    Adapters with a CLI session hook are parsed before preparation; the hook
    then owns selected-model and live-interface resources through dispatch.
    The ``app`` command delegates to the local app launcher. Other commands may
    connect to robot hardware, run calibration, or write model files. A leading
    ``--integration <id>`` selects a registered adapter for this run only.

    Args:
        argv: Optional command-line arguments. Uses `sys.argv` when omitted.

    Raises:
        SystemExit: If argument parsing fails.
        FileNotFoundError: If the selected adapter model is unavailable.
    """
    arguments = list(argv) if argv is not None else sys.argv[1:]
    if arguments[:1] == ["--integration"]:
        if len(arguments) < 2:
            print("--integration needs a registered name.", file=sys.stderr)
            raise SystemExit(2)
        _select_integration(arguments[1])
        arguments = arguments[2:]
    # Imported after the choice above, so only the selected adapter is loaded.
    from robot import robot_interface

    if arguments[:1] == ["app"]:
        # A public export has one flattened canonical adapter and supplies it
        # directly. The private checkout keeps resolving through its existing
        # selector inside robot.app_selector.
        from robot.local_app import main as run_local_app

        integration_id = getattr(robot_interface, "INTEGRATION_ID", None)
        if not isinstance(integration_id, str) or not integration_id:
            return run_local_app(arguments[1:])
        return run_local_app(
            arguments[1:],
            integration_id=integration_id,
            canonical_module=robot_interface,
        )

    return run_helpers.run_adapter_cli(
        adapter=robot_interface,
        package_resources=files("robot"),
        script_path=Path(__file__).resolve(),
        argv=arguments,
        application_routes=validate_robot_interface.get_application_routes(),
    )


if __name__ == "__main__":
    raise SystemExit(main())

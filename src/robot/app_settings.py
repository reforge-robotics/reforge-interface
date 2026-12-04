"""Sparse, integration-owned settings for the local robot application."""

from __future__ import annotations

from collections.abc import Callable, Mapping
from copy import deepcopy
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import re
import tempfile
import tomllib
from typing import TypeAlias
from urllib.parse import unquote, urlparse
from xml.etree import ElementTree


SettingValue: TypeAlias = str | bool | int | float | list["SettingValue"]
SettingsValidator: TypeAlias = Callable[[Mapping[str, object]], None]


@dataclass(frozen=True)
class LocalUrdfInspection:
    """Validated host-local URDF and the files it references.

    Attributes:
        path: Resolved source URDF path.
        root: Parsed robot element used for joint-order checks.
        resources: Referenced mesh or texture names and their resolved files,
            kept in document order so fingerprints remain deterministic.
    """

    path: Path
    root: ElementTree.Element
    resources: tuple[tuple[str, Path], ...]


_SAFE_TOML_KEY = re.compile(r"^[A-Za-z0-9_-]+$")
_CREDENTIAL_PARTS = (
    "token",
    "password",
    "secret",
    "credential",
    "apikey",
    "privatekey",
    "passphrase",
)


class RobotAppSettings:
    """Load and atomically save validated local overrides for app defaults.

    The TOML file contains only flat overrides. `defaults` defines the allowed
    setting names, while `validate` supplies integration-specific validation.
    Invalid files remain untouched and block saving until they are corrected or
    removed, so a normal Save action cannot erase a user's malformed file.

    Args:
        defaults: Nonsecret integration settings and their canonical defaults.
        path: Local TOML file used for sparse overrides.
        validate: Integration validator called with a complete settings mapping.
    """

    def __init__(
        self,
        defaults: Mapping[str, object],
        path: Path,
        validate: SettingsValidator,
        *,
        initial_overrides: Mapping[str, object] | None = None,
    ) -> None:
        """Initialize defaults, then load any valid local overrides.

        Args:
            defaults: Nonsecret integration settings and their canonical values.
            path: Local TOML file used for sparse overrides.
            validate: Integration callback for a complete candidate mapping.
        """
        self._defaults = self._normalize_settings(defaults)
        self._path = Path(path).expanduser()
        self._validator = validate
        self._initial_overrides = self._normalize_settings(initial_overrides or {})
        self._check_settings(self._initial_overrides)
        self._overrides: dict[str, SettingValue] = dict(self._initial_overrides)
        self._issues: list[str] = []
        self._load_failed = False

        self._check_settings(self._defaults)
        self._validator(deepcopy(self._defaults))
        initial_candidate = dict(self._defaults)
        initial_candidate.update(self._initial_overrides)
        self._validator(deepcopy(initial_candidate))
        self._load()

    @property
    def values(self) -> dict[str, SettingValue]:
        """Return an independent copy of defaults with valid overrides applied.

        Returns:
            A complete mapping safe for callers to edit.
        """
        return self._merge(self._overrides)

    @property
    def issues(self) -> list[str]:
        """Return actionable startup issues without exposing internal state.

        Returns:
            A copy of startup issue messages.
        """
        return list(self._issues)

    def validate(self, values: Mapping[str, object]) -> None:
        """Validate a partial or complete edit against allowed keys and defaults.

        The integration validator receives a complete mapping: omitted fields
        retain their current loaded or default values.

        Args:
            values: Edited values keyed by supported setting name.

        Raises:
            ValueError: If a key is unsupported, secret, or has an unsupported
                value type, or if integration validation rejects the result.
        """
        normalized = self._normalize_settings(values)
        self._check_settings(normalized)
        candidate = self._merge(self._overrides)
        candidate.update(normalized)
        self._validator(deepcopy(candidate))

    def save(self, values: Mapping[str, object]) -> None:
        """Atomically save only values that differ from their defaults.

        The temporary file is created beside the destination so replacement is
        atomic on the same filesystem. A failed replacement leaves the current
        settings file intact. Invalid startup files require manual correction or
        removal before this method will write anything.

        Args:
            values: Partial or complete edited settings.

        Raises:
            ValueError: If the edit is invalid or the existing file was invalid
                at startup and still needs remediation.
            OSError: If creating or replacing the settings file fails.
        """
        self.validate(values)
        if self._load_failed:
            issue = self._issues[0]
            raise ValueError(
                f"Cannot save app settings while the existing file is invalid. "
                f"{issue} Correct or remove the file, then restart the app."
            )

        candidate = self._merge(self._overrides)
        candidate.update(self._normalize_settings(values))
        sparse = {
            key: value
            for key, value in candidate.items()
            if value != self._defaults[key]
        }
        content = self._render_toml(sparse)

        self._path.parent.mkdir(parents=True, exist_ok=True)
        temporary_path: Path | None = None
        try:
            with tempfile.NamedTemporaryFile(
                mode="w",
                encoding="utf-8",
                newline="\n",
                dir=self._path.parent,
                prefix=f".{self._path.name}.",
                suffix=".tmp",
                delete=False,
            ) as temporary_file:
                temporary_path = Path(temporary_file.name)
                temporary_file.write(content)
                temporary_file.flush()
                os.fsync(temporary_file.fileno())
            os.replace(temporary_path, self._path)
        finally:
            if temporary_path is not None:
                temporary_path.unlink(missing_ok=True)

        self._overrides = sparse
        self._issues.clear()

    def _load(self) -> None:
        """Read and validate the optional flat TOML override file."""
        if not self._path.exists():
            return
        try:
            with self._path.open("rb") as settings_file:
                raw = tomllib.load(settings_file)
            normalized = self._normalize_settings(raw)
            self._check_settings(normalized)
            candidate = dict(self._defaults)
            candidate.update(normalized)
            candidate.update(self._initial_overrides)
            self._validator(deepcopy(candidate))
        except (
            OSError,
            UnicodeDecodeError,
            tomllib.TOMLDecodeError,
            TypeError,
            ValueError,
        ) as error:
            self._load_failed = True
            self._issues.append(
                f"App settings at {self._path} could not be loaded: {error}. "
                "Defaults are in use; correct or remove this file before saving."
            )
            return
        self._overrides = {**normalized, **self._initial_overrides}

    def _check_settings(self, values: Mapping[str, SettingValue]) -> None:
        """Reject unsupported names, credential-like names, and value types.

        Args:
            values: Normalized settings to check against the defaults schema.
        """
        for key, value in values.items():
            if not isinstance(key, str):
                raise ValueError("App setting names must be strings.")
            compact_key = re.sub(r"[^a-z0-9]", "", key.lower())
            if any(part in compact_key for part in _CREDENTIAL_PARTS):
                raise ValueError(
                    f"Credential setting {key!r} cannot be stored locally."
                )
            if key not in self._defaults:
                raise ValueError(f"Unknown app setting {key!r}.")
            default = self._defaults[key]
            if not self._compatible_value(value, default):
                raise ValueError(
                    f"App setting {key!r} must have the same value type as its default."
                )

    @classmethod
    def _normalize_settings(
        cls, values: Mapping[str, object]
    ) -> dict[str, SettingValue]:
        """Copy supported values, converting tuples to TOML lists.

        Args:
            values: Candidate settings mapping.

        Returns:
            A fresh mapping of TOML-compatible values.
        """
        if not isinstance(values, Mapping):
            raise TypeError("App settings must be supplied as a mapping.")
        normalized: dict[str, SettingValue] = {}
        for key, value in values.items():
            if not isinstance(key, str):
                raise ValueError("App setting names must be strings.")
            normalized[key] = cls._normalize_value(value, key)
        return normalized

    @classmethod
    def _normalize_value(cls, value: object, key: str) -> SettingValue:
        """Copy one scalar or flat sequence into TOML-compatible data.

        Args:
            value: Candidate value to normalize.
            key: Setting name included in any validation error.

        Returns:
            A supported scalar or flat list value.
        """
        if isinstance(value, (list, tuple)):
            normalized_list: list[SettingValue] = []
            for item in value:
                if isinstance(item, (list, tuple)):
                    raise ValueError(
                        f"App setting {key!r} cannot contain nested lists."
                    )
                normalized_list.append(cls._normalize_value(item, key))
            return normalized_list
        if isinstance(value, str) or isinstance(value, bool) or isinstance(value, int):
            return value
        if isinstance(value, float) and math.isfinite(value):
            return value
        raise ValueError(
            f"App setting {key!r} must be a string, boolean, integer, "
            "finite float, or a flat list of those values."
        )

    @staticmethod
    def _compatible_value(value: SettingValue, default: SettingValue) -> bool:
        """Require edits to retain the default's scalar or vector value type.

        Args:
            value: Normalized candidate setting.
            default: Canonical setting used to infer its value type.

        Returns:
            Whether both values have a compatible shape and type.
        """
        if isinstance(default, list):
            if not isinstance(value, list):
                return False
            if not default:
                return True
            return all(type(item) is type(default[0]) for item in value)
        if isinstance(default, float) and isinstance(value, (int, float)):
            return not isinstance(value, bool)
        return type(value) is type(default)

    def _merge(self, overrides: Mapping[str, SettingValue]) -> dict[str, SettingValue]:
        """Build an independent complete values mapping.

        Args:
            overrides: Sparse values to overlay on the defaults.

        Returns:
            A deep copy of defaults with overrides applied.
        """
        result = deepcopy(self._defaults)
        result.update(deepcopy(dict(overrides)))
        return result

    @staticmethod
    def _render_toml(values: Mapping[str, SettingValue]) -> str:
        """Render deterministic flat TOML from supported values.

        Args:
            values: Sparse settings to serialize.

        Returns:
            Flat TOML text with one key per setting.
        """
        lines = ["# Local overrides for the Reforge robot app."]
        for key, value in values.items():
            toml_key = key if _SAFE_TOML_KEY.fullmatch(key) else json.dumps(key)
            lines.append(f"{toml_key} = {RobotAppSettings._render_value(value)}")
        return "\n".join(lines) + "\n"

    @classmethod
    def _render_value(cls, value: SettingValue) -> str:
        """Render one validated scalar or flat list as TOML.

        Args:
            value: Setting value to serialize.

        Returns:
            TOML text for the value.
        """
        if isinstance(value, str):
            return json.dumps(value, ensure_ascii=False)
        if isinstance(value, bool):
            return "true" if value else "false"
        if isinstance(value, int):
            return str(value)
        if isinstance(value, float):
            if not math.isfinite(value):
                raise ValueError("TOML settings cannot contain non-finite floats.")
            return repr(value)
        if isinstance(value, list):
            return "[" + ", ".join(cls._render_value(item) for item in value) + "]"
        raise ValueError(f"Unsupported TOML setting value: {type(value).__name__}.")


def choose_local_urdf(current_path: str) -> str | None:
    """Choose and validate an existing host-local URDF without moving its files.

    Relative mesh paths remain relative to the selected URDF's original folder.
    The chooser is imported lazily so headless startup and offline tests do not
    require tkinter.

    Args:
        current_path: Current local URDF path used to seed the file dialog.

    Returns:
        The absolute selected path, or `None` when the user cancels.

    Raises:
        ValueError: If the selected file is missing, invalid, or references a
            mesh/texture that cannot be resolved locally.
    """
    selected_path = _show_local_urdf_dialog(current_path)
    if not selected_path:
        return None
    return validate_local_urdf(selected_path)


def validate_local_urdf(path: str | Path) -> str:
    """Validate a local URDF and its local mesh/texture resources.

    Relative resource filenames remain beside the source URDF. Package and
    network URIs are rejected because this host cannot resolve their files.

    Args:
        path: Path selected or manually entered for the robot model.

    Returns:
        The resolved absolute URDF path.

    Raises:
        ValueError: If the path is missing, not a URDF, invalid XML, or refers
            to a resource that cannot be resolved to a local file.
    """
    return str(inspect_local_urdf(path).path)


def inspect_local_urdf(path: str | Path) -> LocalUrdfInspection:
    """Parse a host-local URDF and resolve all referenced meshes and textures.

    Relative paths remain beside the source URDF. Absolute paths and local
    ``file:`` URIs are accepted; package and network URI schemes are rejected
    because this host has no resolver for them.

    Args:
        path: Local robot description selected by the operator.

    Returns:
        Parsed URDF, its resolved source path, and resolved referenced files.

    Raises:
        ValueError: If the URDF or any referenced resource is missing, invalid,
            or cannot be resolved to a local file.
    """
    urdf_path = Path(path).expanduser().resolve()
    if urdf_path.suffix.lower() != ".urdf" or not urdf_path.is_file():
        raise ValueError(f"Choose an existing .urdf file: {urdf_path}")
    try:
        root = ElementTree.parse(urdf_path).getroot()
    except (ElementTree.ParseError, OSError) as error:
        raise ValueError(f"Could not read URDF XML at {urdf_path}: {error}") from error
    if root.tag != "robot":
        raise ValueError(f"URDF XML at {urdf_path} must have a <robot> root element.")

    resources: list[tuple[str, Path]] = []
    for element in root.iter():
        if element.tag not in {"mesh", "texture"}:
            continue
        filename = element.get("filename")
        if not filename:
            raise ValueError(
                f"URDF at {urdf_path} has a {element.tag} without a filename."
            )
        resource_path = Path(filename)
        resource_uri = urlparse(filename)
        if resource_uri.scheme == "file":
            if resource_uri.netloc not in ("", "localhost"):
                raise ValueError(
                    f"URDF resource {filename!r} refers to unsupported host "
                    f"{resource_uri.netloc!r}; use a local relative path."
                )
            resource_path = Path(unquote(resource_uri.path))
        elif resource_uri.scheme:
            raise ValueError(
                f"URDF resource {filename!r} uses unsupported URI scheme "
                f"{resource_uri.scheme!r}; use a local relative path."
            )
        if not resource_path.is_absolute():
            resource_path = urdf_path.parent / resource_path
        resource_path = resource_path.resolve()
        if not resource_path.is_file():
            raise ValueError(
                f"URDF resource {filename!r} does not exist relative to "
                f"{urdf_path.parent}."
            )
        resources.append((filename, resource_path))
    return LocalUrdfInspection(urdf_path, root, tuple(resources))


def _show_local_urdf_dialog(current_path: str) -> str | None:
    """Open a local native file dialog seeded from the current URDF path.

    Args:
        current_path: Current URDF path used to seed the chooser.

    Returns:
        Selected local path, or `None` if the user cancels.

    Raises:
        ValueError: If tkinter is unavailable or no desktop session exists.
    """
    try:
        import tkinter
        from tkinter import filedialog
    except ImportError as error:
        raise ValueError(
            "Tkinter is unavailable. Install tkinter on the app host or enter "
            "the local URDF path in app settings."
        ) from error

    existing_path = Path(current_path).expanduser()
    initial_directory = (
        existing_path.parent if existing_path.parent.is_dir() else Path.cwd()
    )
    initial_filename = existing_path.name if existing_path.is_file() else ""
    root = None
    try:
        root = tkinter.Tk()
        root.withdraw()
        selected_path = filedialog.askopenfilename(
            parent=root,
            title="Choose a local robot URDF",
            initialdir=str(initial_directory),
            initialfile=initial_filename,
            filetypes=(("URDF files", "*.urdf"), ("All files", "*")),
        )
    except tkinter.TclError as error:
        raise ValueError(
            "The local URDF chooser needs an interactive desktop session. "
            "Set the URDF path in app settings when running headless."
        ) from error
    finally:
        if root is not None:
            try:
                root.destroy()
            except tkinter.TclError:
                pass
    return selected_path or None

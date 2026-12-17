# Reforge robot interface

This repository contains one generated, public robot adapter package and its
reviewed configuration, robot description, mesh, license, and example assets.
The included adapter is a software integration bundle; this documentation does
not claim that a particular robot, controller, or hardware setup is supported.

## Target status

The Yaskawa NEX7 adapter, Reforge-owned ACU bridge client, and Yaskawa-supplied NEX07C00 model are an unqualified customer-review candidate. Public redistribution approval for the model was reported by the user on 2026-09-28. Production publication and hardware motion remain disabled pending controller/model and trajectory qualification.

## Install

Use CPython 3.12 or 3.13 on Linux. The package requires Reforge Core SDK
3.1.5 or later. Run these commands from the repository root:

```bash
python -m pip install --only-binary=reforge-core -r src/robot/requirements.txt
python -m pip install --only-binary=reforge-core -e src/robot
```

To use the local browser app, install its optional dependencies and start the
selected adapter's app command:

```bash
python -m pip install --only-binary=reforge-core -e "src/robot[app]"
reforge-interface app
```

The first run can open with incomplete endpoint or robot identity settings.
Enter them in Setup before reviewing a workflow. Local overrides are stored in
the per-integration user config file; `--settings PATH` selects another sparse
TOML file. The starter at `src/robot/config/app_settings.toml` is an example to
copy, not the writable default. The default path is
`${XDG_CONFIG_HOME:-~/.config}/reforge-robot/<integration_id>/app.toml`.
Use Advanced for supported local-interface, output, IMU, payload, and model
settings. Apply changes for later reviews and Save to persist nonsecret values.
Credentials do not belong in the settings file. Before the app opens, it reads
`REFORGE_API_KEY` or securely prompts for it with hidden terminal input. A
non-interactive launch must set the variable; the key stays in host process
memory and is never saved or sent to the browser. For model selection, the host
retains the chosen URDF path and resolves relative meshes and textures beside
that file. The app validates joint names/order and model loadability before
review; package and network resource URIs are unsupported.


The installed command is `reforge-interface`; the former `reforge-robot`
command has no compatibility alias. The existing `reforge-robot` settings
directory is preserved, so saved settings need no migration.

The Calibrate view offers Joint Tracker, Shaper, Backlash, and PD Tuner
according to the selected adapter's capabilities.
Backlash defaults to capture plus Cloud identification for the Zero product,
with capture-only available; its API model family remains `backlash`. This app
does not offer Backlash fine tuning or activate compensation. PD Tuner captures
all joints from axis zero, runs base Cloud identification, downloads and
validates the gains bundle, and saves `pd_tuner_gains.json` in that run's output
directory. The host terminal prints its full path and Runs lists the JSON
artifact. Both the browser and CLI then apply P/D gains through
`write_motor_gains()`. A failed write retains the JSON and fails the run. Trossen uses
user-selected PD search bounds P 1–200 and D 0–5. P/PI tuning is a separate
workflow. PD fine tuning, test mode, and MPC are unavailable.

Software stop is cooperative and is not an E-stop. Stopping local polling or
closing the browser does not cancel a remote Cloud job. Captures are retained
on failure or cancellation after Cloud handoff begins, and an uncertain
submission is never automatically resubmitted. Review retained evidence and
the remote job before starting another run. Download validation completes
before the per-run JSON is reported as saved. Keep that JSON with its complete
validated bundle for provenance; this workflow does not activate it on hardware.

Trossen accepts `--profile PATH` for its existing profile-based configuration.
The profile is pinned for the process lifetime, so restart the app to switch
profiles. Other adapters reject this option.

Run commands from the repository root. Calibration and identification data
are written below the repository-relative `src/robot/data/` directory, and
generated model artifacts are written below `src/robot/models/`. Container
helpers mount both directories at their matching paths inside the image.

## Offline help

After installation, inspect the available command routes without connecting to
hardware or running a trajectory:

```bash
python -m robot.run --help
```

Use `reforge-interface app --help` to inspect the local app options without opening
the browser or connecting to a controller.

The package's validation workflow performs source, package-data, and offline
smoke checks. Hardware connection, calibration, and controller compatibility
remain deployment-specific qualification work.

Optional native/C++ examples may require a separately installed native SDK and
its documented build prerequisites; they are not required for the Python
package's offline checks.

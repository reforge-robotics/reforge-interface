# Public robot package

This directory is an installable `robot` package containing one selected
adapter and its public resources. Use CPython 3.12 or 3.13 on Linux with
Reforge Core SDK 3.1.5 or later.

The Yaskawa NEX7 adapter, Reforge-owned ACU bridge client, and Yaskawa-supplied NEX07C00 model are an unqualified customer-review candidate. Public redistribution approval for the model was reported by the user on 2026-09-28. Production publication and hardware motion remain disabled pending controller/model and trajectory qualification.

```bash
python -m pip install --only-binary=reforge-core -r requirements.txt
python -m pip install --only-binary=reforge-core -e .
```

To use the local browser app, install its optional dependencies and start the
selected adapter's app command:

```bash
python -m pip install --only-binary=reforge-core -e ".[app]"
reforge-interface app
```

The first run can open with incomplete endpoint or robot identity settings.
Enter them in Setup before reviewing a workflow. Local overrides are stored in
the per-integration user config file; `--settings PATH` selects another sparse
TOML file. The starter at `config/app_settings.toml` is an example to copy, not
the writable default. The default path is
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

Run commands from the repository root. The adapter writes calibration and
identification data below `src/robot/data/` and generated model artifacts below
`src/robot/models/`. Copy configuration files to another writable location
when a run needs local changes; do not edit installed package resources.

For offline command discovery, use:

```bash
python -m robot.run --help
```

This package and its example assets do not by themselves claim hardware or
vendor compatibility. Hardware connection and motion qualification require the
selected adapter's separately reviewed prerequisites.

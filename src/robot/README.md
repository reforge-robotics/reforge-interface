# Robot Integration Template

Use this package as a starting point for a robot integration. Keep the package
import name `robot`, then adapt `robot_interface.py` to the vendor SDK.

For a robot with selectable subsystems, configure `subsystem_id` and
`subsystem_id_values` in `robot_interface.py`. The [subsystem data
contract](../../../../docs/calibration/subsystem-data-contract.md) explains
how to keep hardware, model, and data selection aligned.

Integrations with a gripper can implement `gripper_closed(closed)` and return
`True` from `supports_close_gripper()`. The motion call waits for the jaws
to settle at full opening or, on close, at the end stop or against an object.
Set `gripper_used` at the first accepted actuation, or at bring-up when the
robot is found holding a payload, and use it to require
operator confirmation before releasing a payload at shutdown. Bring-up may move
the gripper only if the vendor SDK does so while enabling the arm; if it does,
document that motion and any empty-jaw requirement.

Before opening a change:

1. Add the robot URDF and meshes under the package's `urdf/` directory.
2. Declare the vendor SDK in `requirements.txt`.
3. Set the robot constants and implement the required SDK methods.
4. Adjust the sample KineCal configuration for the robot's end-effector and
   probe links.
5. From the repository root, install the package using CPython 3.12 or 3.13:

   ```bash
   python -m pip install --only-binary=reforge-core -r src/robot/requirements.txt
   python -m pip install --only-binary=reforge-core -e src/robot
   ```

## Local calibration app

Install the optional app dependencies and launch the selected adapter's
browser-based local app:

```bash
python -m pip install --only-binary=reforge-core -e "src/robot[app]"
reforge-interface app
```

Set the endpoint and robot identity in Setup before reviewing a workflow.
Advanced settings include supported local-interface, output, IMU, payload, and
model values. Apply edits for later reviews and Save to persist nonsecret
overrides. Before the app opens, it reads `REFORGE_API_KEY` or securely prompts
for it with hidden terminal input. Non-interactive launches must set the
variable; the key is never saved in settings or sent to the browser. The
default file is
`${XDG_CONFIG_HOME:-~/.config}/reforge-robot/<integration_id>/app.toml`;
`--settings PATH` selects another sparse TOML file. The starter at
`src/robot/config/app_settings.toml` is an example, not the writable default.


The installed command is `reforge-interface`; the former `reforge-robot`
command has no compatibility alias. The existing `reforge-robot` settings
directory is preserved, so saved settings need no migration.

The Calibrate view offers Joint Tracker, Shaper, Backlash, and PD Tuner.
Backlash defaults to capture plus Cloud identification for the Zero product,
with capture-only available; its API model family remains `backlash`. This app
does not offer Backlash fine tuning or activate compensation. PD Tuner captures
all joints from axis zero, runs base Cloud identification, downloads and
validates the gains bundle, then applies accepted gains through the connected
adapter's implemented writer. Starting the reviewed workflow authorizes that
application; there is no extra Apply Gains action or alternate mode. Whether
the writer also persists gains is an integration implementation choice. PD
requires implemented gain reading, gain writing, and valid adapter-declared
bounds; currently only the private Almond adapter supplies all three, so current
public targets display a reason that PD is unavailable. PD fine tuning, test
mode, and MPC are not offered.

Software stop is cooperative and is not an E-stop. Stopping local polling or
closing the browser does not cancel a remote Cloud job. Captures are retained
on failure or cancellation after Cloud handoff begins, and an uncertain
submission is never automatically resubmitted. Review retained evidence and
the remote job before starting another run. Download validation completes
before PD applies the accepted gains. A completed writer call does not itself
verify the robot's physical response.

A selected custom URDF must be a local file whose actuated joint names and
order match this adapter. Relative meshes and textures resolve beside the
selected file; package and network URIs are unsupported. The optional profile
argument is supported by the Trossen export only; other adapters reject it.

6. Run `python -m py_compile src/robot/robot_interface.py` and
   `python -m robot.run --help` before testing with hardware.

The included URDF and configuration files are examples only. They do not
claim compatibility with a particular robot or vendor SDK.

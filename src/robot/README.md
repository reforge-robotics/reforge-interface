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
5. From the repository root, install the package with:

   ```bash
   pip install -r src/robot/requirements.txt
   pip install -e src/robot
   ```

6. Run `python -m py_compile src/robot/robot_interface.py` and
   `python -m robot.run --help` before testing with hardware.

The included URDF and configuration files are examples only. They do not
claim compatibility with a particular robot or vendor SDK.

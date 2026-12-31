"""View the six-axis YAM Pro with its vendor-supplied visual meshes."""

import argparse
import signal
from pathlib import Path
from threading import Event, Lock

from reforge_core.simulate.kinematic_model import SimKinematicModel
from reforge_core.visualization.session import ViserSession


def pose_readout(joints, pose):
    """Format a matched joint and TCP pose in Reforge scaffold units."""
    def vector(values):
        return "[" + ", ".join(f"{value:.9f}" for value in values) + "]"

    reach_m = max(abs(pose[0]), abs(pose[1]))
    return (
        f"### Calibration pose\nShaper horizontal reach reference: **{reach_m:.3f} m**.\n\n"
        "Base-frame TCP uses the SDK model default (`gripper` in the supplied URDF). "
        "Joint angles are in rad, XYZ is in m, and quaternion order is `[qx, qy, qz, qw]`.\n\n"
        "```python\n"
        f"FULL_STRETCH_JOINTS = {vector(joints)}\n"
        f"FULL_STRETCH_XYZ = {vector(pose[:3])}\n"
        f"FULL_STRETCH_QUAT = {vector(pose[3:])}\n"
        "```"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18765, help="Local Viser port")
    args = parser.parse_args()

    urdf = Path(__file__).with_name("yam_pro_shaper.urdf")
    model = SimKinematicModel(urdf)
    finished = Event()
    update_lock = Lock()

    def stop(_signal_number, _frame):
        finished.set()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    with ViserSession(
        host="127.0.0.1",
        port=args.port,
        camera_position=(0.85, -0.9, 0.65),
        camera_look_at=(0.1, 0.0, 0.24),
        grid_size_m=1.2,
    ) as session:
        robot = session.add_urdf_robot(
            urdf,
            configuration_joint_names=model.joint_names,
            root_node_name="/yam_pro",
        )
        session.server.gui.add_markdown(
            "### i2RT YAM Pro\nUse the joint sliders to extend the arm outward in its "
            "working direction. The TCP axes and the three scaffold values update together."
        )
        tcp_frame = session.server.scene.add_frame("/tcp", axes_length=0.075, axes_radius=0.003)
        readout = session.server.gui.add_markdown("")

        def display_pose(joints):
            pose = model.get_tcp_pose()
            robot.update(joints)
            tcp_frame.position = pose[:3]
            tcp_frame.wxyz = pose[[6, 3, 4, 5]]
            readout.content = pose_readout(joints, pose)

        display_pose(model.get_joint_state())

        for index, name in enumerate(model.joint_names):
            slider = session.server.gui.add_slider(
                name,
                min=float(model.lower_limits[index]),
                max=float(model.upper_limits[index]),
                step=0.001,
                initial_value=float(model.get_joint_state()[index]),
            )

            def update(event, joint_index=index):
                with update_lock:
                    joints = model.get_joint_state()
                    joints[joint_index] = event.target.value
                    display_pose(model.set_joint_state(joints))

            slider.on_update(update)

        print(f"Viser model viewer: http://127.0.0.1:{args.port}/", flush=True)
        finished.wait()


if __name__ == "__main__":
    main()

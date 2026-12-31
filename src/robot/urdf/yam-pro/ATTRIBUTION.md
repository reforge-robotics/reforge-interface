# i2RT YAM Pro v1 models

Source: [i2rt v1.4.10](https://github.com/i2rt-robotics/i2rt/tree/0ba03ab1bdcab1615c59a0033641fce0ddf665f2/i2rt/robot_models/arm/yam_pro/v1).
The included MIT license accompanies the vendor URDF and STL files.

- `yam_pro.urdf` is the vendor original.
- `yam_pro_shaper.urdf` is a six-arm-axis preview model. It fixes the two prismatic finger joints at their URDF zero positions and keeps their origins, visual geometry, and inertias. The first joint origin uses exact right angles in place of the vendor file's rounded angles so the Shaper planner recognizes the base axis as vertical. The other arm joint origins, axes and limits are unchanged.
- Keep `assets/` beside the URDF. The six-axis model is a starting point. Verify the mounted tool, TCP, and IMU geometry against the lab configuration before using it for live calibration.

## View the original visual meshes

With the exercise SDK and Viser installed, run `python view_yam_pro.py` from this folder and open the displayed local address. Move the six arm joint sliders to inspect the supplied i2RT meshes. The TCP axes and `FULL_STRETCH_JOINTS`, `FULL_STRETCH_XYZ`, and `FULL_STRETCH_QUAT` readout update together. Extend the simulated arm outward within its limits and copy the three values from the same pose to configure the Shaper preview. The viewer uses the SDK's default TCP frame, `gripper` in this URDF. Confirm the intended tool frame and pose separately for the live lab setup.

The nine vendor STL files contain geometry without embedded color. The viewer preserves the supplied URDF's opaque materials, which do not encode the physical arm's black-and-gray finish.

# Almond Axol integration provenance

## Runtime ox-cart model

`urdf/axol_ox_cart.urdf` and every mesh it references were copied byte-for-byte
from [almond-bot/axol](https://github.com/almond-bot/axol/tree/8ff513e667508750f98431db1f9f602de6319de1),
revision `8ff513e667508750f98431db1f9f602de6319de1`:

- Source URDF: `almond_axol/kinematics/urdf/axol_ox_cart.urdf`.
- Referenced meshes: `almond_axol/kinematics/urdf/meshes/`, retaining the
  `jelly/`, `ox_cart/`, and `standalone/` subdirectories and relative paths.
- License: [MIT](https://github.com/almond-bot/axol/blob/8ff513e667508750f98431db1f9f602de6319de1/LICENSE).

The source model retains its original frames, joint axes, geometry, and
inertial properties. The runtime adapter creates a temporary selected-arm
view; it fixes nonselected joints at zero and adds a fixed TCP alias. Those
runtime changes preserve the original source URDF.
No generated left/right URDF is a configured runtime input.

## Original integration resources

The adapter and original robot-owned resources were migrated from the
immutable `reforge-interface` revision
`ce004a59c4e393d7808bd954cf6d21f8128e2e9f`. The original adapter was its
`src/robot/robot_interface.py`; the KineCal configurations were
`src/robot/config/kinecal_config.toml` and `kinecal_config_default.toml`.
That repository's MIT license remains as `LICENSE`.

The legacy `urdf/axol.urdf`, `urdf/axol-left.urdf`, `urdf/axol-right.urdf`,
and the 18 meshes directly under `urdf/meshes/` are retained historical
assets and are unused by the runtime adapter. Those meshes were copied from
the same original revision. Its absolute mesh paths and
`package://assembly/meshes/` references were normalized to local relative
paths during the original migration. The legacy splitter remains available
as historical tooling; runtime preparation does not invoke it.

The original KineCal configurations named `right_gripper`. Their end-effector
setting now uses the generated `tool0` alias to follow `subsystem_id` without a
second arm-selection setting. This record states asset provenance and does
not claim hardware qualification or separate asset-specific redistribution
clearance.

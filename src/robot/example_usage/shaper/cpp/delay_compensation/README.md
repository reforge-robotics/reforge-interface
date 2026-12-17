# C++ delay-compensation example

Shapes one point-to-point six-joint move through the installed C++
`shaper_interface_core::ShaperInterface` with `delay_compensation=true`,
passing per-joint velocity and acceleration limits. The model folder is
`assets/designed_model/`. The example is hardware-free and connects to no
robot.

It is an installed-package consumer of the public `ReforgeShaper::interface`
target. No Reforge source checkout or build tree is needed.

## Build and run

Install the wheel and CMake as in the [main C++ example](../README.md), then from
this directory:

```bash
REFORGE_SHAPER_PREFIX="$(python -c \
  'from reforge_core import cmake_prefix; print(cmake_prefix())')"
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DReforgeShaper_ROOT="$REFORGE_SHAPER_PREFIX"
cmake --build build --parallel
./build/delay_compensation_example_usage
```

Shaper calls need a valid Shaper license, like every Shaper entry point.
Without one, construction fails with a `LicenseError`-style message that tells
you to run `reforge-license setup`. The default model folder is the copy placed
beside the executable by the build; pass another folder as the first argument.

Expected output (six joints, 250 Hz, limits 2.0 rad/s and 10.0 rad/s²):

```text
desired move end: 1.000 s
shaped samples: 254, joints: 6
shaped motion end: 1.000 s
peak velocity / limit: 0.389
peak acceleration / limit: 0.269
Validation: PASS
```

## What the example shows

- The model folder is chosen once, at construction; there is no model-family
  argument.
- Pass one velocity limit and one acceleration limit per joint.
- The command rows are samples at `0, dt, 2dt, ...` with `dt` equal to the
  `sample_time` given to the constructor.

See the Control documentation page (Example 1 with Delay Compensation) for the
calling interface.

The Python counterpart is `../../python/delay_compensation_example_usage.py` and uses a
byte-identical copy of the model folder.

# Python Shaper example

Use CPython 3.12 or 3.13 with Reforge Core SDK 3.1.5 or newer. Run the
hardware-free Python example from the repository root:

```bash
source .venv/bin/activate
python src/robot/example_usage/shaper/python/shaper_example_usage.py
```

The example demonstrates the four frozen controller modes and opens the two
interactive figures described in the Shaper documentation. It does
not connect to or command a robot.

The example uses the colocated `axis0_model.pt` bundle and `test_robot.urdf`.
To supply a different URDF, pass `--urdf-filepath /path/to/test_robot.urdf`.

## Delay compensation example

`delay_compensation_example_usage.py` shapes one point-to-point six-joint move with
`delay_compensation=True` and per-joint velocity and acceleration limits. Run it
from the repository root with an activated environment that has `reforge-core`
and a valid Shaper license:

```bash
python src/robot/example_usage/shaper/python/delay_compensation_example_usage.py
```

It uses the synthetic model folder `designed_model/`, connects to no robot and
prints `Validation: PASS`. The C++ counterpart is in `../cpp/delay_compensation/`, with a
byte-identical copy of the model folder. See the Control documentation page for
the calling interface.

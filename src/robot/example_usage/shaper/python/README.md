# Python Covalent Shaper Example

Install the SDK from the repository requirements using Python 3.11 or 3.12,
then run the hardware-free example from the repository root:

```bash
source .venv/bin/activate
python src/robot/example_usage/shaper/python/shaper_example_usage.py
```

The example demonstrates the four frozen controller modes and opens the two
interactive figures described in the Covalent Shaper documentation. It does
not connect to or command a robot.

The colocated `axis0_model.pt` and `test_robot.urdf` preserve the Phase 1
legacy Python-backend baseline. The frozen native C++ bundle is owned by the
sibling `../cpp/assets/` directory; the Python and C++ examples will consume
their respective generated/public bundles together when cross-language parity
is implemented.

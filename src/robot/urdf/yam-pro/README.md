# YAM Pro integration

Reforge adapter for the six arm axes of the I2RT YAM Pro, for Covalent Shaper
calibration. **Tested offline only:** no arm, CAN bus, or physical IMU yet.

> **Support the arm before a command ends or you press Ctrl-C.** It loses holding
> torque shortly after i2RT closes, including between qualification tests.

## Install

Linux x86-64 and Python 3.12, from the repository root. Minimal Ubuntu and WSL2
installs first need `sudo apt install -y libgomp1`.

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install --only-binary=reforge-core 'reforge-core[all]==3.1.6' 'viser[urdf]==1.0.30'
python -m pip install --only-binary=reforge-core -e src/robot pytest
python -m pip check
```

## Offline checks

```bash
python -m pytest src/robot/tests
reforge-interface test_robot_interface 192.0.2.1 --block pre-connection
reforge-interface calibrate sim --type shaper --test-mode \
  --sim-urdf src/robot/urdf/yam-pro/yam_pro_shaper.urdf \
  --sim-visualizer --sim-geometry urdf --nv 1 --nr 1 \
  --min_angle 0.6 --max_angle 0.7 --min_radius_scale 0.85 \
  --max_radius_scale 0.9 --tcp-facing-vector 0,0,1
```

Results on 2026-12-30: 65 tests passed, 2 pre-connection checks passed, and the
preview made six axis visits with no IK warnings. Short `--capture-only` runs
(1-1.4 Hz per joint, and 5-5.4 Hz for all six) also completed, using i2RT's
control loop with simulated motors and a virtual IMU. The full 1-20 Hz sweep has
not been run.

## Run in the lab

Clear the path to `[0, 3, 2.9, 0, 0, 0]` rad first. Moves are not checked for
collisions.

```bash
sudo ip link set can0 up type can bitrate 1000000
export YAM_PRO_GRIPPER=linear_4310   # required: match the fitted gripper

reforge-interface connect_test can0
reforge-interface test_robot_interface can0
reforge-interface calibrate can0 --type shaper --capture-only \
  --robot_id <CAPTURE_NAME> --imu-comm-mode usb --imu-usb-port /dev/ttyACM0 \
  --nv 1 --nr 1 --min_angle 0.9 --max_angle 1.0 \
  --min_radius_scale 0.85 --max_radius_scale 0.86 --tcp-facing-vector 0,0,1
```

- **Gripper:** a wrong value makes the arm sag. `linear_4310` moves while
  connecting. Use `no_gripper` for a bare arm.
- **IMU:** mount it rigidly and connect it by USB. It streams at 200 Hz.
- **Motor settings:** i2RT may correct a motor's control mode while connecting,
  and saves that to motor flash.
- **Shorter first capture:** add `--maxfreq 5`.
- **Grid pose:** do not use the preview's 0.6 rad pose here. Its joint 4 sweep
  needs 0.101 rad of room and has 0.054, which `--test-mode` cannot show. The
  SDK's default grid gives an IK warning on every visit.

## How it works

Reforge sends a target every 5 ms (200 Hz) through the SDK's
`command_joint_trajectory()`. i2RT's own threads repeat the newest target to the
motors and store the newest feedback. If Reforge stalls, i2RT holds the last
target. TCP pose is computed from the measured joints. Effort is i2RT's torque
estimate in Nm. Timestamps are host time, taken just after each read.

| Failure | What happens |
| --- | --- |
| Malformed target, past a joint limit, or a large jump | `ValueError`; nothing is sent. |
| No IK solution, or the arm does not arrive | `RuntimeError` |
| i2RT's control loop stops | Every later call raises `RuntimeError`. The arm may sink. Reconnect. |
| Connecting fails inside i2RT | `RuntimeError`. Motors may stay enabled: stop the process and power-cycle the arm. |

Not supported: gripper motion, teaching mode, flange button, PD gains, and a
robot-native IMU.

## Open issues

- Check in the lab: CAN rate, tracking error, effort accuracy, and TCP frame.
- Reforge to confirm: gripper, payload, motor timeout, and grid pose.

Model source and license: [ATTRIBUTION.md](ATTRIBUTION.md), [LICENSE](LICENSE).

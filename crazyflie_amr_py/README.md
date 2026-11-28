# Python pitch tuner

Build on the ROS 2 lab machine from the workspace root:

```bash
colcon build --packages-select crazyflie_amr_py --symlink-install
source install/setup.bash
```

## Measure before configuring thresholds

```bash
ros2 launch crazyflie_amr_py pid_tuner_py.launch.py
```

The default `measurement_only:=true` includes the external Crazyflie driver
launch but does not start this package's fly node, arm the drone, or write gains.
Measurement also works without thrust-command messages or calibration values.
The external driver launch is supplied by the lab and is not part of this repo.

To record from an already running server, start just the tuner:

```bash
ros2 run crazyflie_amr_py pid_tuner --ros-args -p measurement_only:=true -p csv_path:=./baseline.csv
```

A CSV is created in the working directory by default; its absolute location is
printed at startup. An explicit CSV filename must not already exist. Rows contain
raw XYZ gyro/acceleration samples and two-second summary metrics. Time is the
node's receipt time in seconds. Gyro units are deg/s; acceleration is in g.
Target-dependent acceleration error and cost are blank until configured. Gains
are blank in measurement mode because this node does not read the drone's gains.
Use raw level/stationary acceleration samples to establish the target, then
recompute tracking errors to choose thresholds. This is logging, not an automatic
calibration routine.

## Tuning

First configure the experimental settings in `src/pid_tuner.py`: target,
normalization scales, thresholds, reversal settings, gain steps and upper limits.
Verify `cf10`, XYZ gyro ordering, and the intended `pid_rate.pitch_*` parameters.
Then, on the prescribed tethered lab setup:

```bash
ros2 launch crazyflie_amr_py pid_tuner_py.launch.py measurement_only:=false
```

This explicitly starts the existing fly node, which arms and commands thrust,
and enables the tuner, which writes its initial zero gains. The existing
experimental settings remain unset until edited; no random gains are supplied.
The gain increment is an error-scaled staged search, not an estimated gradient.

The tuner has a 5-second service availability/request timeout. It requires a
positive thrust command received within the last 0.5 seconds; stale commands
discard the current window and confirmation counts. These durations are ROS
parameters (`service_timeout_s`, `command_timeout_s`) on the tuner node. Timeout
checks happen on its one-second timer, so detection may be delayed by a tick.
A request timeout stops tuning; cancelling the local future cannot undo a
request already received by the server. Actual drone gains may be unconfirmed.

`DONE`, `ERROR`, and `LIMIT_REACHED` stop gain updates, not thrust. The fly node
is independent. No automatic disarm or physical settling delay is added here.

## Offline checks

```bash
python3 test/test_tuner_offline.py
```

Requires numpy, but no ROS installation. Exercises the production class with
simulated subscriptions, clock, service responses, and CSV files. This does not
test real DDS transport, launch execution, radio communication, or hardware.

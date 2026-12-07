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
Acceleration error and cost use the provisional upright calibration. If the
target or scales are unset, the corresponding fields are blank. Gains
are blank in measurement mode because this node does not read the drone's gains.
Use raw level/stationary acceleration samples to establish the target, then
recompute tracking errors to choose thresholds. This is logging, not an automatic
calibration routine.

## Tuning

Review the provisional experimental settings in `src/pid_tuner.py` before use:
target, normalization scales, thresholds, reversal settings, steps and upper limits.
The initial oscillation variance floor is 1.0 (deg/s)^2, baseline multiplier 4.0,
and minimum reversal count 3 per two-second window. Gain steps are Kp=10 and
Kd=0.1, with search caps Kp=400 and Kd=5. These are editable starting estimates,
not validated motor-on thresholds or physical safety limits. Bitcraze CF2
[firmware defaults](https://github.com/bitcraze/crazyflie-firmware/blob/master/src/platform/interface/platform_defaults_cf2.h)
use rate Kp=250, Kd=2.5 and Ki=500; this lab keeps Ki=0, so those defaults do
not establish stability for the lab's PD search. Starting gains remain zero.
Verify `cf10`, XYZ gyro ordering, and the intended `pid_rate.pitch_*` parameters.
Then, on the prescribed tethered lab setup:

```bash
ros2 launch crazyflie_amr_py pid_tuner_py.launch.py measurement_only:=false thrust:=55000.0 max_run_s:=30.0
```

This explicitly starts the coordinated flight node and enables the tuner.
The tuner validates settings and writes its initial zero gains. Only after the
service confirms them and both IMU streams are fresh does it publish `READY`.
The flight node then requests arming through `/cf10/arm`, publishes zero thrust
for 0.5 seconds, and publishes the chosen constant thrust at 100 Hz. The existing
experimental settings now contain provisional values; refine them from measurements.
The gain increment is an error-scaled staged search, not an estimated gradient.

`thrust` defaults to the starter code's 55000 and is fixed during a run; it is
not a calibrated hover value. `max_run_s` defaults to 30 seconds, measured from
the start of nonzero thrust. This bounds an initial trial and may stop before
the tuning search completes. Use `max_run_s:=3.0` for a short motor-response
trial, not a full tuning run. Measurement-only mode remains the launch default.
Do not start a second driver if one is already running. For separate terminals,
source `~/crazyswarm_ws/install/setup.bash` in each, then run:

```bash
# Terminal 1
ros2 launch crazyflie launch_amr_lab.py
# Terminal 2: tuning is now the standalone node default; writes starting gains
ros2 run crazyflie_amr_py pid_tuner
# Terminal 3: fixed thrust 55000, maximum 30 seconds, waits for tuner READY
ros2 run crazyflie_amr_py fly_node
```

For recording without gain writes, explicitly pass `measurement_only:=true`
to the standalone tuner. The combined launch still defaults to measurement-only.
The flight node's initial "Waiting for tuner readiness" message is informational,
not a failure. Subsequent messages explain whether a heartbeat, READY status,
or the arming service is missing; the tuner reports missing/stale sensor streams
and pending initial gain confirmation. Restart both test nodes between runs.

The tuner has a 5-second service availability/request timeout. It requires a
positive thrust command received within the last 0.5 seconds; stale commands
discard the current window and confirmation counts. These durations are ROS
parameters (`service_timeout_s`, `command_timeout_s`) on the tuner node. Timeout
checks happen on its one-second timer, so detection may be delayed by a tick.
A request timeout stops tuning; cancelling the local future cannot undo a
request already received by the server. Actual drone gains may be unconfirmed.

The tuner publishes `/cf10/pid_tuner/status` every 0.2 seconds. The flight node
publishes `/cf10/motor_test/state`. `DONE`, `ERROR`, `LIMIT_REACHED`, or tuner
interruption cause zero thrust followed by disarm. The flight node also stops
on missing tuner heartbeats (3 seconds), loss of readiness, startup timeout
(20 seconds), or maximum run duration. Stale IMU streams during thrust cause
the tuner to request stop after 1 second. Flight-side stop makes the tuner
terminal too, so it cannot resume automatically when later data arrives.

Ctrl+C attempts the same zero/disarm sequence while ROS is still alive. Zero
commands continue while waiting for a pending arm call before disarming. A
shutdown timeout reports disarm as unconfirmed rather than claiming success.
Current Crazyswarm2 `Arm.srv` has an empty response: RPC completion is checked,
but it is not independent proof of physical armed/disarmed state. A killed
process, lost radio link, or server that exits before disarm cannot guarantee
motor shutdown through this software. No physical settling delay or automatic
restoration of previous gains is added; completed tuning retains its gains.

## Offline checks

```bash
python3 -m unittest discover -s test -p 'test_*offline.py'
```

Requires numpy, but no ROS installation. Exercises the production class with
simulated subscriptions, clock, service responses, and CSV files. This does not
test real DDS transport, launch execution, radio communication, or hardware.

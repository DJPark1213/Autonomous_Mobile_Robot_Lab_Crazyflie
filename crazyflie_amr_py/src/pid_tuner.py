#!/usr/bin/env python

import csv
from datetime import datetime
from pathlib import Path
import time

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.task import Future
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rclpy.signals import SignalHandlerOptions

from crazyflie_interfaces.srv import *
from crazyflie_interfaces.msg import LogDataGeneric

from rcl_interfaces.srv import *
from rcl_interfaces.msg import *


START_Kp = 75.0
START_Kd = 0.0

class PIDTunerNode(Node):
    def __init__(self, cf_name = 'cf10'):
        super().__init__('pid_tuner')
        self.cf = cf_name
        # Bare `ros2 run ... pid_tuner` is the lab tuning command. The launch
        # file still explicitly defaults to measurement-only for recording.
        self.measurement_only = self.declare_parameter('measurement_only', False).value
        self.last_readiness_reason = None
        self.service_timeout_s = self.declare_parameter('service_timeout_s', 5.0).value
        self.command_timeout_s = self.declare_parameter('command_timeout_s', 0.5).value
        if self.service_timeout_s <= 0 or self.command_timeout_s <= 0:
            raise ValueError('Timeouts must be positive')
        default_csv = str(Path.cwd() / ('imu_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.csv'))
        csv_path = Path(self.declare_parameter('csv_path', default_csv).value).expanduser()
        csv_path.parent.mkdir(parents=True, exist_ok=True)
        self.csv_file = csv_path.open('x', newline='', encoding='utf-8')
        self.csv_fields = ['kind', 'time_s', 'mode', 'phase', 'state', 'kp', 'kd',
                           'x', 'y', 'z', 'accel_error', 'pitch_variance',
                           'mean_pitch_rate', 'cost', 'gyro_count', 'accel_count']
        self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=self.csv_fields)
        self.csv_writer.writeheader()
        self.csv_file.flush()
        self.get_logger().info(f'CSV log: {csv_path}')
        self.last_command_time = None
        self.request_started_at = None
        self.setup_started_at = time.monotonic()
        self.initial_gains_confirmed = False
        self.last_gyro_time = None
        self.last_accel_time = None
        self.imu_timeout_s = 1.0
        self.status_pub = self.create_publisher(String, f'/{self.cf}/pid_tuner/status', 10)
        self.flight_sub = self.create_subscription(
            String, f'/{self.cf}/motor_test/state', self.flight_callback, 10)
        self.heartbeat_timer = self.create_timer(0.2, self.publish_status)

        qos_profile    = QoSProfile(depth=10, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.gyro_sub  = self.create_subscription(LogDataGeneric, f"/{self.cf}/gyro_data", self.gyro_callback, qos_profile)
        self.accel_sub = self.create_subscription(LogDataGeneric, f"/{self.cf}/accel_data", self.accel_callback, qos_profile)
        self.vel_sub   = self.create_subscription(Twist, f"/{self.cf}/cmd_vel_legacy", self.vel_callback, qos_profile)
        
        self.timer_period_s = 1.0
        self.setup_timer    = self.create_timer(self.timer_period_s, self.setup)
        self.cmd_timer      = None

        # Variables for Node
        self.pitch_kp = START_Kp
        self.pitch_kd = START_Kd

        self.vel_active = False
        self.ang_vel_received = False
        self.accel_received = False

        # IMU windows: each entry will be (timestamp_seconds, (x, y, z)).
        self.gyro_samples = []   # Angular velocity in deg/s
        self.accel_samples = []  # Acceleration in g
        self.window_duration_s = 2.0
        self.window_start_s = None  # Start after the applied gains are confirmed

        # Tuning phases: TUNE_KP -> TUNE_KD -> DONE.
        self.tuning_phase = 'MEASURE' if self.measurement_only else 'TUNE_KP'
        self.best_variance = None  # No stable measurement observed yet
        self.stable_window_count = 0
        self.required_stable_windows = 3
        self.oscillating_window_count = 0
        self.required_oscillating_windows = 2  # Provisional confirmation count

        # Provisional upright calibration; refine from tethered experiments.
        self.target_accel = (0.005716,0.001353,0.999608)
        self.accel_error_scale =  0.05 # Positive normalization scale in g
        self.gyro_variance_scale = 0.30  # Positive scale in (deg/s)^2
        # Stability limits: all three measurements must be below their limits.
        self.accel_error_threshold = 0.05  # g
        self.gyro_variance_threshold = 0.30  # (deg/s)^2
        self.mean_pitch_rate_threshold = 0.30  # Absolute mean rate, deg/s

        # Oscillation limit = max(absolute floor, ratio * best stable variance).
        # Quiet tethered variance was approximately 0.10-0.16 (deg/s)^2.
        # 1.0 provides initial separation; these are not validated motor-on limits.
        self.oscillation_variance_floor = 1.0  # (deg/s)^2; also used before a baseline
        self.oscillation_variance_ratio = 4.0  # Dimensionless baseline multiplier
        self.pitch_rate_deadband = 0.50 # deg/s; ignore reversals inside sensor noise
        self.min_pitch_reversals = 3  # Significant direction changes per 2 s window
        # Search choices, not measured gains or manufacturer-approved limits.
        # Scale reference: Bitcraze CF2 defaults Kp=250, Kd=2.5 (Ki=500).
        # https://github.com/bitcraze/crazyflie-firmware/blob/master/src/platform/interface/platform_defaults_cf2.h
        self.kp_step = 5.0  # Current cost rule gives increments of 5-10
        self.kd_step = 0.05  # Current cost rule gives increments of 0.05-0.1
        self.max_kp = 100.0  # Provisional search cap, not a physical safety guarantee
        self.max_kd = 2.0  # Reaching either cap stops gain updates, not motors

        # Clients to get/set parameters
        param_names = [
            f"{self.cf}.params.pid_rate.pitch_kp", 
            f"{self.cf}.params.pid_rate.pitch_kd",
            f"{self.cf}.params.pid_rate.pitch_ki"]

        self.kp_idx = 0
        self.kd_idx = 1
        self.ki_idx = 2

        self.set_client       = self.create_client(SetParameters, '/crazyflie_server/set_parameters')
        self.set_msg          = SetParameters.Request()
        self.param_set_params = [Parameter(name=nm, value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE)) for nm in param_names]
        self.set_future       = None
        self.get_logger().info(
            'Mode: recording only; no gain writes' if self.measurement_only
            else 'Mode: tuning; starting gains will be written, waiting for flight node')

        # ------------------------------------- #
        # Optional: Add variables you want here #
                
        # ------------------------------------- #
        

    def write_log(self, kind, timestamp, **values):
        row = dict(kind=kind, time_s=timestamp,
                   mode='measurement' if self.measurement_only else 'tuning',
                   phase=self.tuning_phase,
                   kp='' if self.measurement_only else self.pitch_kp,
                   kd='' if self.measurement_only else self.pitch_kd)
        row.update(values)
        self.csv_writer.writerow(row)
        self.csv_file.flush()

    def destroy_node(self):
        self.csv_file.close()
        return super().destroy_node()

    def send_gains(self):
        self.set_msg.parameters = self.param_set_params
        self.set_future = self.set_client.call_async(self.set_msg)
        self.request_started_at = time.monotonic()

    def settings_valid(self):
        positive = (self.accel_error_scale, self.gyro_variance_scale,
                    self.accel_error_threshold, self.gyro_variance_threshold,
                    self.mean_pitch_rate_threshold, self.oscillation_variance_floor,
                    self.pitch_rate_deadband, self.kp_step, self.kd_step,
                    self.max_kp, self.max_kd)
        if any(value is None or not np.isfinite(value) or value <= 0 for value in positive):
            return False
        target = np.asarray(self.target_accel, dtype=float)
        return (target.shape == (3,) and np.all(np.isfinite(target))
                and self.oscillation_variance_ratio is not None
                and np.isfinite(self.oscillation_variance_ratio)
                and self.oscillation_variance_ratio > 1
                and isinstance(self.min_pitch_reversals, int)
                and not isinstance(self.min_pitch_reversals, bool)
                and self.min_pitch_reversals >= 2
                and all(isinstance(count, int) and not isinstance(count, bool) and count > 0
                        for count in (self.required_stable_windows, self.required_oscillating_windows)))

    def flight_callback(self, msg):
        if (not self.measurement_only and msg.data in ('STOPPING', 'STOPPED', 'ERROR')
                and self.tuning_phase not in ('DONE', 'ERROR', 'LIMIT_REACHED', 'STOPPED')):
            self.tuning_phase = 'STOPPED'
            self.reset_window()
            self.publish_status()

    def publish_status(self):
        if self.measurement_only:
            state = 'MEASURE'
        elif self.tuning_phase in ('DONE', 'ERROR', 'LIMIT_REACHED', 'STOPPED'):
            state = self.tuning_phase
        else:
            now = time.monotonic()
            fresh = all(stamp is not None and now - stamp <= self.imu_timeout_s
                        for stamp in (self.last_gyro_time, self.last_accel_time))
            if self.initial_gains_confirmed and self.vel_active and not fresh:
                self.tuning_phase = 'ERROR'
                self.get_logger().error('IMU stream stale; requesting motor stop.')
                state = 'ERROR'
            elif self.initial_gains_confirmed and fresh:
                state = self.tuning_phase if self.vel_active else 'READY'
            else:
                state = 'INITIALIZING'
        if state == 'INITIALIZING':
            missing = []
            if not self.initial_gains_confirmed:
                missing.append('initial gain update not yet confirmed')
            now = time.monotonic()
            for name, stamp in (('gyro', self.last_gyro_time), ('acceleration', self.last_accel_time)):
                if stamp is None:
                    missing.append(f'no {name} messages received')
                elif now - stamp > self.imu_timeout_s:
                    missing.append(f'{name} messages are stale')
            reason = '; '.join(missing)
        else:
            reason = state
        if reason != self.last_readiness_reason:
            self.get_logger().info(f'Tuner status: {state}: {reason}')
            self.last_readiness_reason = reason
        self.status_pub.publish(String(data=state))

    def setup(self):
        if self.tuning_phase in ('DONE', 'ERROR', 'LIMIT_REACHED', 'STOPPED'):
            self.setup_timer.cancel()
            return
        if self.measurement_only:
            # Do not overwrite the drone's existing gains, even at startup.
            self.setup_timer.cancel()
            self.cmd_timer = self.create_timer(self.timer_period_s, self.control_func)
            return
        if not self.settings_valid():
            self.tuning_phase = 'ERROR'
            self.get_logger().error('Invalid tuner settings; refusing startup gain writes.')
            self.setup_timer.cancel()
            self.publish_status()
            return
        if time.monotonic() - self.setup_started_at >= self.service_timeout_s:
            self.get_logger().error('Parameter service unavailable; tuning stopped.')
            self.tuning_phase = 'ERROR'
            self.setup_timer.cancel()
            self.publish_status()
            return
        if self.set_client.service_is_ready():
            self.get_logger().warn("Parameter service ready!")

            self.param_set_params[self.kp_idx].value.double_value = self.pitch_kp
            self.param_set_params[self.kd_idx].value.double_value = self.pitch_kd
            self.param_set_params[self.ki_idx].value.double_value = 0.0

            self.send_gains()

            self.setup_timer.cancel()
            self.cmd_timer = self.create_timer(self.timer_period_s, self.control_func)

            # --------------------------------------- #
            # Optional: Additional Setup actions here #

            # --------------------------------------- #
        else:
            self.get_logger().info("Parameter service NOT ready")

    def reset_window(self, start_s=None):
        self.window_start_s = start_s
        self.gyro_samples.clear()
        self.accel_samples.clear()
        self.ang_vel_received = False
        self.accel_received = False

    def control_func(self):
        try:
            self.control_tick()
        except Exception as error:
            self.tuning_phase = 'ERROR'
            self.get_logger().error(f'Tuning failed; requesting motor stop: {error}')
            raise
        finally:
            self.publish_status()

    def control_tick(self):
        if self.tuning_phase in ('DONE', 'ERROR', 'LIMIT_REACHED', 'STOPPED'):
            return
        if self.measurement_only:
            now_s = self.get_clock().now().nanoseconds / 1e9
            if self.window_start_s is None or now_s < self.window_start_s:
                self.reset_window(now_s)
            elif now_s - self.window_start_s >= self.window_duration_s:
                metrics = self.compute_metrics(now_s)
                if metrics is not None:
                    self.write_log('metrics', now_s, state='UNCLASSIFIED',
                                   **{k: v for k, v in metrics.items() if k != 'pitch_rates'})
                self.reset_window(now_s)
            return
        # Always process service results, even before thrust/data become active.
        if self.set_future is not None:
            if not self.set_future.done():
                if time.monotonic() - self.request_started_at >= self.service_timeout_s:
                    self.set_future.cancel()
                    self.set_future = None
                    self.tuning_phase = 'ERROR'
                    self.reset_window()
                    self.get_logger().error('Parameter request timed out; actual gains are unconfirmed.')
                return
            try:
                response = self.set_future.result()
                successful = (response is not None
                              and len(response.results) == len(self.param_set_params)
                              and all(result.successful for result in response.results))
                if not successful:
                    reasons = ([result.reason for result in response.results]
                               if response is not None else ['No response'])
                    raise RuntimeError(str(reasons))
                self.initial_gains_confirmed = True
            except Exception as error:
                self.get_logger().error(f'Gain update failed; tuning stopped: {error}')
                self.tuning_phase = 'ERROR'
            self.set_future = None
            self.reset_window()

        if self.tuning_phase in ('DONE', 'ERROR', 'LIMIT_REACHED', 'STOPPED'):
            return
        command_fresh = (self.last_command_time is not None
                         and time.monotonic() - self.last_command_time <= self.command_timeout_s)
        if not self.vel_active or not command_fresh:
            self.reset_window()
            self.stable_window_count = 0
            self.oscillating_window_count = 0
            return
        settings = (self.kp_step, self.kd_step, self.max_kp, self.max_kd)
        if any(value is None or not np.isfinite(value) or value <= 0
               for value in settings):
            self.get_logger().warn('Configure positive gain steps and gain limits before tuning.')
            self.reset_window()
            return

        now_s = self.get_clock().now().nanoseconds / 1e9
        if self.window_start_s is None or now_s < self.window_start_s:
            self.reset_window(now_s)
            return
        if now_s - self.window_start_s < self.window_duration_s:
            return
        metrics = self.compute_metrics(now_s)
        state = self.classify_response(metrics)
        if metrics is not None:
            self.write_log('metrics', now_s, state=state or 'UNCLASSIFIED',
                           **{k: v for k, v in metrics.items() if k != 'pitch_rates'})
        # Consume each window once, even if samples/settings were insufficient.
        self.reset_window(now_s)
        if state is None:
            self.stable_window_count = 0
            self.oscillating_window_count = 0
            self.get_logger().warn('No classification: check calibration, thresholds and IMU samples.')
            return
        self.get_logger().info(
            f'{self.tuning_phase}: {state}, Kp={self.pitch_kp:.4g}, '
            f'Kd={self.pitch_kd:.4g}, J={metrics["cost"]:.4g}, '
            f'accel_error={metrics["accel_error"]:.4g}, '
            f'variance={metrics["pitch_variance"]:.4g}')
        if self.update_gains(state, metrics['cost']):
            self.param_set_params[self.kp_idx].value.double_value = self.pitch_kp
            self.param_set_params[self.kd_idx].value.double_value = self.pitch_kd
            self.send_gains()
            self.reset_window()  # Start measuring only after service success.

    def update_gains(self, state, cost):
        """Return True only when a new gain pair must be sent.

        Error-scaled, capped increments implement the prescribed staged search;
        they do not estimate a mathematical gradient.
        """
        self.stable_window_count = self.stable_window_count + 1 if state == 'STABLE' else 0
        self.oscillating_window_count = (self.oscillating_window_count + 1
                                         if state == 'OSCILLATING' else 0)
        if self.tuning_phase == 'TUNE_KP':
            if state == 'OSCILLATING':
                # Hold this Kp while confirming oscillation on fresh windows.
                if self.oscillating_window_count < self.required_oscillating_windows:
                    return False
                self.tuning_phase = 'TUNE_KD'
                self.stable_window_count = 0
            else:
                return self.increase_gain('pitch_kp', self.kp_step, self.max_kp, cost)
        if self.tuning_phase == 'TUNE_KD':
            if state == 'STABLE':
                # Hold gains while confirming stability.
                if self.stable_window_count >= self.required_stable_windows:
                    self.tuning_phase = 'DONE'
                    self.get_logger().info(
                        f'Tuning complete: Kp={self.pitch_kp}, Kd={self.pitch_kd}')
                return False
            return self.increase_gain('pitch_kd', self.kd_step, self.max_kd, cost)
        return False

    def increase_gain(self, name, step, limit, cost):
        current = getattr(self, name)
        if current >= limit:
            self.tuning_phase = 'LIMIT_REACHED'
            self.get_logger().warn(f'{name} reached configured limit; tuning stopped.')
            return False
        # Each increment is between half and one configured step.
        increment = step * (0.5 + 0.5 * min(max(cost, 0.0), 1.0))
        setattr(self, name, min(current + increment, limit))
        return True

    def compute_metrics(self, window_end_s):
        """Return metrics for a fresh, complete window, or None if not ready.

        The caller must set window_start_s after confirming the applied gains.
        This function only measures the response; it does not update gains.
        """
        if self.window_start_s is None:
            return None
        if window_end_s - self.window_start_s < self.window_duration_s:
            return None

        # Exclude data collected before this gain pair's measurement window.
        start_s = max(self.window_start_s, window_end_s - self.window_duration_s)
        gyro = np.asarray([xyz for stamp, xyz in self.gyro_samples
                           if start_s <= stamp <= window_end_s], dtype=float)
        accel = np.asarray([xyz for stamp, xyz in self.accel_samples
                            if start_s <= stamp <= window_end_s], dtype=float)
        # At the handout's nominal 10 Hz, require roughly 80% of a window.
        min_samples = max(2, int(np.ceil(0.8 * 10.0 * self.window_duration_s)))
        if len(gyro) < min_samples or len(accel) < min_samples:
            return None
        if not np.all(np.isfinite(gyro)) or not np.all(np.isfinite(accel)):
            return None
        accel_error = None
        if self.target_accel is not None:
            target = np.asarray(self.target_accel, dtype=float)
            if target.shape == (3,) and np.all(np.isfinite(target)):
                accel_error = float(np.mean(np.linalg.norm(accel - target, axis=1)))
        pitch_rates = gyro[:, 1]  # XYZ ordering; verify pitch axis in lab.
        pitch_variance = float(np.var(pitch_rates))
        cost = None
        scales = (self.accel_error_scale, self.gyro_variance_scale)
        if accel_error is not None and all(
                scale is not None and np.isfinite(scale) and scale > 0 for scale in scales):
            cost = float(accel_error / self.accel_error_scale
                         + pitch_variance / self.gyro_variance_scale)
        return {
            'accel_error': accel_error,
            'pitch_variance': pitch_variance,
            'mean_pitch_rate': float(np.mean(pitch_rates)),
            'cost': cost,
            'gyro_count': len(gyro),
            'accel_count': len(accel),
            'pitch_rates': pitch_rates.copy(),
        }

    def classify_response(self, metrics):
        """Classify one window without changing gains or confirmation counters.

        None means measurements/settings are unavailable, not UNSETTLED.
        The future tuning loop must count only fresh, non-overlapping windows.
        """
        if metrics is None or metrics['cost'] is None or metrics['accel_error'] is None:
            return None
        limits = (
            self.accel_error_threshold,
            self.gyro_variance_threshold,
            self.mean_pitch_rate_threshold,
            self.oscillation_variance_floor,
            self.pitch_rate_deadband,
        )
        if any(value is None or not np.isfinite(value) or value <= 0
               for value in limits):
            return None
        ratio = self.oscillation_variance_ratio
        reversals_required = self.min_pitch_reversals
        if ratio is None or not np.isfinite(ratio) or ratio <= 1:
            return None
        if (not isinstance(reversals_required, int)
                or isinstance(reversals_required, bool) or reversals_required < 2):
            return None

        # Ignore tiny rates before counting changes in direction. A single
        # sign change is not sufficient evidence of repeated rocking.
        rates = np.asarray(metrics['pitch_rates'], dtype=float)
        signs = np.sign(rates[np.abs(rates) > self.pitch_rate_deadband])
        reversals = int(np.count_nonzero(signs[1:] != signs[:-1]))

        oscillation_limit = self.oscillation_variance_floor
        if self.best_variance is not None:
            oscillation_limit = max(oscillation_limit, ratio * self.best_variance)

        variance = metrics['pitch_variance']
        if variance > oscillation_limit and reversals >= reversals_required:
            return 'OSCILLATING'

        stable = (
            metrics['accel_error'] < self.accel_error_threshold
            and variance < self.gyro_variance_threshold
            and abs(metrics['mean_pitch_rate']) < self.mean_pitch_rate_threshold
        )
        if stable:
            if self.best_variance is None or variance < self.best_variance:
                self.best_variance = variance
            return 'STABLE'
        return 'UNSETTLED'

    def gyro_callback(self, msg):
        if len(msg.values) < 3:
            self.get_logger().warn("Ignoring gyro message with fewer than 3 values")
            return

        timestamp = self.get_clock().now().nanoseconds / 1e9
        sample = tuple(msg.values[:3])
        if not np.all(np.isfinite(sample)):
            return
        self.write_log('gyro', timestamp, x=sample[0], y=sample[1], z=sample[2])
        self.last_gyro_time = time.monotonic()
        self.gyro_samples.append((timestamp, sample))
        cutoff = timestamp - self.window_duration_s
        self.gyro_samples[:] = [entry for entry in self.gyro_samples if entry[0] >= cutoff]
        self.ang_vel_received = True

        self.get_logger().info(f"Ang. Velocity X: {msg.values[0]}  deg/s")
        self.get_logger().info(f"Ang. Velocity Y: {msg.values[1]}  deg/s")
        self.get_logger().info(f"Ang. Velocity Z: {msg.values[2]}  deg/s")

    def accel_callback(self, msg):
        if len(msg.values) < 3:
            self.get_logger().warn("Ignoring acceleration message with fewer than 3 values")
            return

        timestamp = self.get_clock().now().nanoseconds / 1e9
        sample = tuple(msg.values[:3])
        if not np.all(np.isfinite(sample)):
            return
        self.write_log('accel', timestamp, x=sample[0], y=sample[1], z=sample[2])
        self.last_accel_time = time.monotonic()
        self.accel_samples.append((timestamp, sample))
        cutoff = timestamp - self.window_duration_s
        self.accel_samples[:] = [entry for entry in self.accel_samples if entry[0] >= cutoff]
        self.accel_received = True
        
        self.get_logger().info(f"Acceleration X: {msg.values[0]}  g")
        self.get_logger().info(f"Acceleration Y: {msg.values[1]}  g")
        self.get_logger().info(f"Acceleration Z: {msg.values[2]}  g")

    def vel_callback(self, msg):
        self.last_command_time = time.monotonic()
        self.vel_active = msg.linear.z > 0.0
        
def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    
    pid_tune_node = PIDTunerNode()
    try:
        rclpy.spin(pid_tune_node)
    except KeyboardInterrupt:
        pass
    finally:
        if not pid_tune_node.measurement_only:
            pid_tune_node.tuning_phase = 'STOPPED'
            pid_tune_node.publish_status()
        pid_tune_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()

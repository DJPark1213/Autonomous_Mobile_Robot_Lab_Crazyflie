#!/usr/bin/env python
"""Constant-thrust tether test coordinated with the PID tuner's heartbeat."""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from crazyflie_interfaces.srv import Arm


class FlyNode(Node):
    ACTIVE_TUNER_STATES = ('READY', 'TUNE_KP', 'TUNE_KD')

    def __init__(self, cf_name='cf10'):
        super().__init__('fly_node')
        self.cf = cf_name
        self.fly_active_thrust = float(self.declare_parameter('thrust', 55000.0).value)
        self.max_run_s = float(self.declare_parameter('max_run_s', 30.0).value)
        self.heartbeat_timeout_s = float(self.declare_parameter('heartbeat_timeout_s', 3.0).value)
        self.service_timeout_s = float(self.declare_parameter('service_timeout_s', 5.0).value)
        self.startup_timeout_s = float(self.declare_parameter('startup_timeout_s', 20.0).value)
        values = (self.max_run_s, self.heartbeat_timeout_s,
                  self.service_timeout_s, self.startup_timeout_s)
        if not math.isfinite(self.fly_active_thrust) or not 0 <= self.fly_active_thrust <= 60000:
            raise ValueError('thrust must be finite and between 0 and 60000')
        if any(not math.isfinite(value) or value <= 0 for value in values):
            raise ValueError('Timeouts must be finite and positive')
        self.arm_client = self.create_client(Arm, f'/{cf_name}/arm')
        self.vel_pub = self.create_publisher(Twist, f'/{cf_name}/cmd_vel_legacy', 10)
        self.state_pub = self.create_publisher(String, f'/{cf_name}/motor_test/state', 10)
        self.status_sub = self.create_subscription(
            String, f'/{cf_name}/pid_tuner/status', self.status_callback, 10)
        self.fly_cmd = Twist()
        self.state = 'WAITING'
        self.tuner_status = None
        self.last_heartbeat = None
        self.arm_future = None
        self.arm_requested = False
        self.request_started_at = None
        self.run_started_at = None
        self.created_at = time.monotonic()
        self.zero_started_at = None
        self.disarm_requested = False
        self.disarm_future = None
        self.stop_reason = ''
        self.last_wait_report = None
        self.last_reported_state = None
        self.ctrl_timer = self.create_timer(0.01, self.control_func)
        self.get_logger().info(
            f'Waiting for tuner readiness; fixed thrust={self.fly_active_thrust}, '
            f'maximum thrust duration={self.max_run_s}s')

    def publish_state(self):
        if self.state != self.last_reported_state:
            details = {
                'WAITING': 'waiting for tuner READY and arming service',
                'ARMING': f'arm request sent to /{self.cf}/arm; waiting for RPC response',
                'ZEROING': 'arm RPC completed; publishing zero thrust for 0.5 seconds',
                'RUNNING': f'publishing constant thrust {self.fly_active_thrust}; '
                           f'time limit {self.max_run_s}s (not physical motor feedback)',
                'STOPPING': f'zero thrust; stopping because: {self.stop_reason}',
                'STOPPED': 'zero thrust; stop/disarm RPC sequence completed',
                'ERROR': 'zero thrust; shutdown/disarm unconfirmed; check server output',
            }
            self.get_logger().info(f'Flight state {self.state}: {details.get(self.state, "")}')
            self.last_reported_state = self.state
        self.state_pub.publish(String(data=self.state))

    def status_callback(self, msg):
        self.tuner_status = msg.data
        self.last_heartbeat = time.monotonic()
        if msg.data not in self.ACTIVE_TUNER_STATES and msg.data != 'INITIALIZING':
            self.stop(f'Tuner reported {msg.data}')
        elif msg.data == 'INITIALIZING' and self.state in ('ARMING', 'ZEROING', 'RUNNING'):
            self.stop('Tuner lost readiness')

    def response_ok(self, future):
        # Current Arm.srv has an empty response: completion is RPC acknowledgement,
        # not physical armed-state feedback. Honor success fields on other versions.
        try:
            response = future.result()
            return response is not None and getattr(response, 'success', True)
        except Exception as error:
            self.get_logger().error(f'Arm/disarm service failed: {error}')
            return False

    def stop(self, reason):
        if self.state in ('STOPPING', 'STOPPED', 'ERROR'):
            return
        self.stop_reason = reason
        self.fly_cmd.linear.z = 0.0
        self.vel_pub.publish(self.fly_cmd)
        self.state = 'STOPPING'
        self.zero_started_at = time.monotonic()
        self.publish_state()
        self.get_logger().warn(f'Stopping thrust: {reason}')

    def control_func(self):
        now = time.monotonic()
        fresh = (self.last_heartbeat is not None
                 and now - self.last_heartbeat <= self.heartbeat_timeout_s)
        if self.state in ('ARMING', 'ZEROING', 'RUNNING') and not fresh:
            self.stop('Tuner heartbeat timed out')
        if self.state == 'WAITING':
            if not fresh:
                wait_reason = 'no fresh tuner heartbeat; start pid_tuner in another terminal'
            elif self.tuner_status != 'READY':
                wait_reason = f'tuner status is {self.tuner_status}; see tuner terminal for details'
            elif not self.arm_client.service_is_ready():
                wait_reason = f'arming service /{self.cf}/arm is unavailable'
            else:
                wait_reason = 'tuner ready; requesting arming'
            if wait_reason != self.last_wait_report:
                self.get_logger().info(wait_reason)
                self.last_wait_report = wait_reason
            if now - self.created_at >= self.startup_timeout_s:
                self.stop('Startup readiness timed out')
            elif fresh and self.tuner_status == 'READY' and self.arm_client.service_is_ready():
                try:
                    self.arm_future = self.arm_client.call_async(Arm.Request(arm=True))
                    self.arm_requested = True
                    self.request_started_at = now
                    self.state = 'ARMING'
                except Exception as error:
                    self.stop(f'Unable to request arming: {error}')
        elif self.state == 'ARMING':
            if self.arm_future.done():
                if self.response_ok(self.arm_future):
                    self.state = 'ZEROING'
                    self.zero_started_at = now
                else:
                    self.stop('Arming request failed')
            elif now - self.request_started_at >= self.service_timeout_s:
                self.stop('Arming request timed out')
        elif self.state == 'ZEROING' and now - self.zero_started_at >= 0.5:
            self.state = 'RUNNING'
            self.run_started_at = now
        elif self.state == 'RUNNING' and now - self.run_started_at >= self.max_run_s:
            self.stop('Maximum thrust duration reached')

        if self.state == 'STOPPING':
            # Keep zero commands flowing while awaiting a late arm response.
            # Send disarm only once the pending arm RPC finishes, to preserve order.
            arm_pending = self.arm_future is not None and not self.arm_future.done()
            if now - self.zero_started_at >= 0.25 and not arm_pending:
                if not self.arm_requested:
                    self.state = 'STOPPED'
                elif not self.disarm_requested and self.arm_client.service_is_ready():
                    try:
                        self.disarm_future = self.arm_client.call_async(Arm.Request(arm=False))
                        self.disarm_requested = True
                    except Exception as error:
                        self.get_logger().error(f'Unable to request disarming: {error}')
                        self.state = 'ERROR'
                elif self.disarm_future is not None and self.disarm_future.done():
                    self.state = 'STOPPED' if self.response_ok(self.disarm_future) else 'ERROR'
            if self.state == 'STOPPING' and now - self.zero_started_at >= self.service_timeout_s:
                self.state = 'ERROR'
                self.get_logger().error('Disarm unconfirmed; zero thrust continues. Check the drone.')
        self.fly_cmd.linear.z = self.fly_active_thrust if self.state == 'RUNNING' else 0.0
        self.vel_pub.publish(self.fly_cmd)
        self.publish_state()

    def shutdown_motors(self):
        self.stop('Keyboard interrupt or process shutdown')
        deadline = time.monotonic() + self.service_timeout_s + 0.5
        while rclpy.ok() and self.state not in ('STOPPED', 'ERROR') and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        if self.state != 'STOPPED':
            self.get_logger().error('Shutdown could not confirm disarming.')


def main(args=None):
    # Leave ROS alive on Ctrl+C long enough to publish zero and process disarm.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    fly_node = FlyNode()
    try:
        rclpy.spin(fly_node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            fly_node.shutdown_motors()
        finally:
            fly_node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()

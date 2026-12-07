"""Simulated topic/service integration; never connects to ROS or hardware."""
import ast
import copy
from pathlib import Path
import math
import tempfile
from types import SimpleNamespace as NS
import unittest

import test_tuner_offline as harness


class Bus:
    def __init__(self):
        self.subscribers = {}
        self.messages = []
        self.arm_requests = []
        self.arm_ready = True
        self.arm_success = True

    def publish(self, topic, msg):
        self.messages.append((topic, copy.deepcopy(msg)))
        for callback in self.subscribers.get(topic, []):
            callback(msg)


bus = None


class BusNode(harness.FakeNode):
    def create_publisher(self, message_type, topic, qos):
        return NS(publish=lambda msg: bus.publish(topic, msg))

    def create_subscription(self, message_type, topic, callback, qos):
        bus.subscribers.setdefault(topic, []).append(callback)
        return NS()

    def create_client(self, service_type, topic):
        if topic.endswith('/arm'):
            def call(request):
                bus.arm_requests.append(request.arm)
                future = harness.Future()
                future.ready = bus.arm_ready
                future.response = NS(success=bus.arm_success)
                bus.last_arm_future = future
                return future
            return NS(service_is_ready=lambda: True, call_async=call)
        return super().create_client(service_type, topic)


def twist():
    return NS(linear=NS(x=0., y=0., z=0.), angular=NS(x=0., y=0., z=0.))


namespace = dict(harness.namespace, Node=BusNode, math=math, Twist=twist,
                 Arm=NS(Request=lambda **kw: NS(**kw)))
exec(compile(ast.Module(body=harness.definitions, type_ignores=[]),
             str(harness.source), 'exec'), namespace)
Tuner = namespace['PIDTunerNode']
fly_path = harness.source.with_name('fly_node.py')
fly_class = next(n for n in ast.parse(fly_path.read_text()).body if isinstance(n, ast.ClassDef))
exec(compile(ast.Module(body=[fly_class], type_ignores=[]), str(fly_path), 'exec'), namespace)
Fly = namespace['FlyNode']


class CoordinationTests(unittest.TestCase):
    def setUp(self):
        global bus
        bus = Bus()
        harness.clock.value = 0.
        self.temp = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(self.temp.cleanup)
        BusNode.overrides = dict(measurement_only=False,
                                 csv_path=str(Path(self.temp.name) / 'log.csv'))
        self.tuner = Tuner()
        self.addCleanup(self.tuner.destroy_node)
        self.fly = Fly()

    def advance(self, seconds):
        harness.clock.value += seconds
        self.tuner.now = self.fly.now = harness.clock.value

    def sensors(self):
        self.tuner.gyro_callback(NS(values=[0., 0., 0.]))
        self.tuner.accel_callback(NS(values=[0., 0., 1.]))

    def start(self):
        self.sensors()
        self.tuner.setup()
        self.fly.control_func()
        self.assertEqual(bus.arm_requests, [])
        self.tuner.future.ready = True
        self.tuner.control_func()
        self.fly.control_func()
        self.assertEqual(bus.arm_requests, [True])
        self.fly.control_func()
        self.advance(.5)
        self.tuner.publish_status()
        self.fly.control_func()
        self.assertEqual(self.fly.state, 'RUNNING')

    def finish_stop(self):
        self.advance(.3)
        self.fly.control_func()
        self.fly.control_func()
        self.assertEqual(bus.arm_requests[-1], False)
        self.assertEqual(self.fly.state, 'STOPPED')
        self.assertEqual(self.fly.fly_cmd.linear.z, 0.)

    def test_waits_for_gain_confirmation_and_fresh_imu(self):
        self.tuner.setup()
        self.tuner.future.ready = True
        self.tuner.control_func()
        self.fly.control_func()
        self.assertEqual(bus.arm_requests, [])
        self.sensors()
        self.tuner.publish_status()
        self.fly.control_func()
        self.assertEqual(bus.arm_requests, [True])

    def test_constant_thrust_until_done_then_zero_and_disarm(self):
        self.start()
        for _ in range(5):
            self.advance(.1)
            self.sensors()
            self.tuner.publish_status()
            self.fly.control_func()
            self.assertEqual(self.fly.fly_cmd.linear.z, 55000.)
        self.tuner.tuning_phase = 'DONE'
        self.tuner.publish_status()
        self.assertEqual(self.fly.state, 'STOPPING')
        self.finish_stop()

    def test_error_limit_and_interrupt_status_stop(self):
        self.start()
        self.fly.status_callback(NS(data='ERROR'))
        self.finish_stop()

    def test_gain_limit_stops_motors(self):
        self.start()
        self.tuner.tuning_phase = 'LIMIT_REACHED'
        self.tuner.publish_status()
        self.finish_stop()

    def test_run_duration_timeout_stops_tuner_too(self):
        self.start()
        self.fly.max_run_s = .5
        self.advance(.6)
        self.sensors()
        self.tuner.publish_status()
        self.fly.control_func()
        self.assertEqual(self.tuner.tuning_phase, 'STOPPED')
        self.finish_stop()

    def test_missing_heartbeat_stops_motors(self):
        self.start()
        self.advance(self.fly.heartbeat_timeout_s + .1)
        self.fly.control_func()
        self.finish_stop()

    def test_stale_imu_requests_stop(self):
        self.start()
        self.advance(1.1)
        self.tuner.publish_status()
        self.assertEqual(self.tuner.tuning_phase, 'ERROR')
        self.finish_stop()

    def test_rejected_arming_never_applies_thrust(self):
        bus.arm_success = False
        self.sensors()
        self.tuner.setup()
        self.tuner.future.ready = True
        self.tuner.control_func()
        self.fly.control_func()
        self.fly.control_func()
        self.assertEqual(self.fly.state, 'STOPPING')
        self.assertEqual(self.fly.fly_cmd.linear.z, 0.)

    def test_arming_timeout_never_applies_thrust(self):
        bus.arm_ready = False
        self.sensors()
        self.tuner.setup()
        self.tuner.future.ready = True
        self.tuner.control_func()
        self.fly.control_func()
        self.advance(self.fly.service_timeout_s + .1)
        # Keep readiness alive to isolate the arming timeout from heartbeat loss.
        self.fly.last_heartbeat = harness.clock.value
        self.fly.control_func()
        self.assertEqual(self.fly.state, 'STOPPING')
        self.assertEqual(self.fly.fly_cmd.linear.z, 0.)

    def test_startup_timeout_never_arms(self):
        self.advance(self.fly.startup_timeout_s + .1)
        self.fly.control_func()
        self.assertEqual(bus.arm_requests, [])
        self.assertEqual(self.fly.fly_cmd.linear.z, 0.)
        self.advance(.3)
        self.fly.control_func()
        self.assertEqual(self.fly.state, 'STOPPED')

    def test_interrupt_stop_is_terminal_and_cannot_rearm(self):
        self.start()
        self.fly.stop('Keyboard interrupt or process shutdown')
        self.finish_stop()
        self.fly.status_callback(NS(data='READY'))
        self.fly.control_func()
        self.assertEqual(self.fly.state, 'STOPPED')
        self.assertEqual(bus.arm_requests, [True, False])

    def test_late_arm_is_followed_by_disarm(self):
        bus.arm_ready = False
        self.sensors()
        self.tuner.setup()
        self.tuner.future.ready = True
        self.tuner.control_func()
        self.fly.control_func()
        future = bus.last_arm_future
        self.fly.stop('Interrupt during arming')
        self.advance(.3)
        self.fly.control_func()
        self.assertEqual(bus.arm_requests, [True])
        bus.arm_ready = True
        future.ready = True
        self.finish_stop()

    def test_disarm_timeout_reports_error_and_keeps_zero(self):
        self.start()
        bus.arm_ready = False
        self.fly.stop('Test stop')
        self.advance(.3)
        self.fly.control_func()
        self.advance(self.fly.service_timeout_s)
        self.fly.control_func()
        self.assertEqual(self.fly.state, 'ERROR')
        self.assertEqual(self.fly.fly_cmd.linear.z, 0.)

    def test_unset_configuration_prevents_gain_writes_and_arming(self):
        self.tuner.kp_step = None
        self.tuner.setup()
        self.fly.control_func()
        self.assertEqual(self.tuner.requests, [])
        self.assertEqual(bus.arm_requests, [])


if __name__ == '__main__':
    unittest.main()

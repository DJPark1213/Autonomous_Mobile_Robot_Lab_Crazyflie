"""Run with Python + numpy; simulated ROS transport, no drone required."""
import ast
import copy
import csv
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

import numpy as np


class Future:
    def __init__(self):
        self.ready = False
        self.cancelled = False
        self.response = NS(results=[NS(successful=True, reason='') for _ in range(3)])

    def done(self):
        return self.ready

    def result(self):
        return self.response

    def cancel(self):
        self.cancelled = True


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.now = 0.0
        self.requests = []
        self.client = NS(service_is_ready=lambda: True, call_async=self.call_async)

    def call_async(self, request):
        self.requests.append(copy.deepcopy(request))
        self.future = Future()
        return self.future

    def declare_parameter(self, name, default):
        return NS(value=self.overrides.get(name, default))

    def create_subscription(self, *args):
        return NS()

    def create_publisher(self, *args):
        return NS(publish=lambda msg: None)

    def create_client(self, *args):
        return self.client

    def create_timer(self, *args):
        return NS(cancel=lambda: None)

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=round(self.now * 1e9)))

    def get_logger(self):
        return NS(info=lambda text: None, warn=lambda text: None, error=lambda text: None)

    def destroy_node(self):
        return True


# Execute the actual production class with transport/message dependencies replaced.
source = Path(__file__).resolve().parents[1] / 'src' / 'pid_tuner.py'
tree = ast.parse(source.read_text())
definitions = [node for node in tree.body
               if isinstance(node, (ast.ClassDef, ast.Assign))]
clock = NS(value=0.0)
namespace = dict(Node=FakeNode, np=np, csv=csv, Path=Path,
                 time=NS(monotonic=lambda: clock.value),
                 datetime=__import__('datetime').datetime,
                 QoSProfile=lambda **kw: NS(**kw),
                 QoSReliabilityPolicy=NS(BEST_EFFORT=1),
                 LogDataGeneric=object, Twist=object,
                 String=lambda **kw: NS(**kw),
                 SetParameters=NS(Request=lambda: NS(parameters=[])),
                 Parameter=lambda **kw: NS(**kw),
                 ParameterValue=lambda **kw: NS(**kw),
                 ParameterType=NS(PARAMETER_DOUBLE=3))
exec(compile(ast.Module(body=definitions, type_ignores=[]), str(source), 'exec'), namespace)
Tuner = namespace['PIDTunerNode']


class TunerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir=Path(__file__).resolve().parent)
        self.addCleanup(self.temp.cleanup)
        clock.value = 0.0

    def node(self, measurement=True):
        self.path = Path(self.temp.name) / 'log.csv'
        FakeNode.overrides = dict(measurement_only=measurement, csv_path=str(self.path))
        node = Tuner()
        self.addCleanup(node.destroy_node)
        return node

    def advance(self, node, seconds):
        node.now = round(node.now + seconds, 6)
        clock.value = node.now

    def window(self, node, oscillating=False, commands=True):
        for i in range(20):
            self.advance(node, 0.1)
            if commands:
                node.vel_callback(NS(linear=NS(z=55000.0)))
            node.gyro_callback(NS(values=[0., 3. if i % 2 else -3., 0.]
                                  if oscillating else [0., 0., 0.]))
            node.accel_callback(NS(values=[0., 0., 1.]))
        node.control_func()

    def configure(self, node):
        for name, value in dict(target_accel=(0, 0, 1), accel_error_scale=1.,
                gyro_variance_scale=1., accel_error_threshold=.2,
                gyro_variance_threshold=1., mean_pitch_rate_threshold=.5,
                oscillation_variance_floor=4., oscillation_variance_ratio=3.,
                pitch_rate_deadband=.1, min_pitch_reversals=2,
                kp_step=1., kd_step=1., max_kp=5., max_kd=5.).items():
            setattr(node, name, value)

    def confirm(self, node):
        node.gyro_callback(NS(values=[0., 0., 0.]))
        node.accel_callback(NS(values=[0., 0., 1.]))
        node.future.ready = True
        node.control_func()

    def test_measurement_without_calibration_or_commands(self):
        node = self.node()
        node.target_accel = None
        node.accel_error_scale = None
        node.gyro_variance_scale = None
        node.setup()
        node.control_func()
        self.window(node, commands=False)
        self.assertEqual(node.requests, [])  # Includes startup: no gain writes.
        with self.path.open(newline='') as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(sum(row['kind'] == 'gyro' for row in rows), 20)
        self.assertEqual(sum(row['kind'] == 'accel' for row in rows), 20)
        metrics = next(row for row in rows if row['kind'] == 'metrics')
        self.assertEqual(float(metrics['pitch_variance']), 0.)
        self.assertEqual(metrics['cost'], '')
        self.assertEqual(metrics['kp'], '')  # Existing drone gains are unknown.

    def test_bare_node_defaults_to_tuning(self):
        FakeNode.overrides = dict(csv_path=str(Path(self.temp.name) / 'default.csv'))
        node = Tuner()
        self.addCleanup(node.destroy_node)
        self.assertFalse(node.measurement_only)
        self.assertEqual(node.tuning_phase, 'TUNE_KP')
        self.assertEqual(node.requests, [])  # Setup callback has not run yet.

    def test_default_estimates_complete_simulated_tuning(self):
        node = self.node(False)
        node.setup()
        node.vel_callback(NS(linear=NS(z=55000.)))
        self.confirm(node)
        self.window(node)
        self.assertGreater(node.pitch_kp, 0.)
        self.assertLessEqual(node.pitch_kp, node.kp_step)
        self.confirm(node)
        self.window(node, True)
        self.window(node, True)
        self.assertEqual(node.tuning_phase, 'TUNE_KD')
        kp = node.pitch_kp
        self.assertGreater(node.pitch_kd, 0.)
        self.assertLessEqual(node.pitch_kd, node.kd_step)
        self.confirm(node)
        for _ in range(node.required_stable_windows):
            self.window(node)
        self.assertEqual(node.tuning_phase, 'DONE')
        self.assertEqual(node.pitch_kp, kp)

    def test_complete_tuning_flow(self):
        node = self.node(False)
        self.configure(node)
        node.setup()
        node.vel_callback(NS(linear=NS(z=55000.)))
        self.confirm(node)
        self.window(node)
        self.assertGreater(node.pitch_kp, 0.)
        self.assertEqual(len(node.requests), 2)
        self.confirm(node)
        self.window(node, True)
        self.assertEqual(node.tuning_phase, 'TUNE_KP')
        self.window(node, True)
        self.assertEqual(node.tuning_phase, 'TUNE_KD')
        kp = node.pitch_kp
        self.confirm(node)
        for _ in range(3):
            self.window(node)
        self.assertEqual(node.tuning_phase, 'DONE')
        self.assertEqual(node.pitch_kp, kp)
        self.assertEqual(len(node.requests), 3)

    def test_pending_request_timeout(self):
        node = self.node(False)
        node.setup()
        future = node.future
        self.advance(node, 5.1)
        node.control_func()
        self.assertTrue(future.cancelled)
        self.assertEqual(node.tuning_phase, 'ERROR')
        self.assertEqual(len(node.requests), 1)

    def test_stale_command_drops_window_and_confirmation(self):
        node = self.node(False)
        self.configure(node)
        node.setup()
        node.vel_callback(NS(linear=NS(z=55000.)))
        self.confirm(node)
        node.stable_window_count = 2
        self.window(node, commands=False)
        self.assertIsNone(node.window_start_s)
        self.assertEqual(node.stable_window_count, 0)
        self.assertEqual(len(node.requests), 1)

    def test_rejected_update_stops_tuning(self):
        node = self.node(False)
        node.setup()
        node.future.response.results[0].successful = False
        self.confirm(node)
        self.assertEqual(node.tuning_phase, 'ERROR')

    def test_unavailable_service_times_out_without_request(self):
        node = self.node(False)
        node.client.service_is_ready = lambda: False
        node.setup()
        self.advance(node, 5.1)
        node.setup()
        self.assertEqual(node.tuning_phase, 'ERROR')
        self.assertEqual(node.requests, [])

    def test_incomplete_window_does_not_change_gains(self):
        node = self.node(False)
        self.configure(node)
        node.setup()
        node.vel_callback(NS(linear=NS(z=55000.)))
        self.confirm(node)
        self.advance(node, 2.)
        node.vel_callback(NS(linear=NS(z=55000.)))
        node.gyro_callback(NS(values=[0., 0., 0.]))
        node.accel_callback(NS(values=[0., 0., 1.]))
        node.control_func()
        self.assertEqual(len(node.requests), 1)
        self.assertEqual(node.pitch_kp, 0.)


if __name__ == '__main__':
    unittest.main()

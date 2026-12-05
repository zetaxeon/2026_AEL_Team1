"""Behavior tests for grouped apply, stale state, restoration and durable profiles."""
import http.client
import json
from pathlib import Path
import tempfile
import threading
import unittest

from lidar_tuning.backend import DemoBackend, ProfileStore
from lidar_tuning.server import Console, make_server
from lidar_tuning.schema import defaults, validate
from lidar_tuning.ros_backend import RosBackend


class CornerConnectionTest(unittest.TestCase):
    def test_old_controller_reads_supported_parameters_only(self):
        from types import SimpleNamespace as NS
        class Client:
            def list_parameters(self):
                return NS(result=NS(names=['max_speed', 'algorithm']))
            def get_parameters(self, names):
                assert names == ['max_speed', 'algorithm']
                return NS(values=[NS(type=3, double_value=.5), NS(type=4, string_value='improved')])
        backend = RosBackend.__new__(RosBackend)
        backend._wait = lambda response: response
        self.assertEqual(backend._read(Client(), ['max_speed', 'corner_entry_speed', 'algorithm', 'max_speed']),
                         dict(max_speed=.5, corner_entry_speed=None, algorithm='improved'))

    def test_only_selected_namespaced_controller_is_exposed(self):
        class Graph:
            def get_node_names_and_namespaces(self):
                return [('gap_follow', '/'), ('gap_follow', '/corner_trial'),
                        ('preview_follow', '/preview'), ('gap_follow', '/other')]
        backend = RosBackend.__new__(RosBackend)
        backend.node = Graph()
        backend.target_node = '/corner_trial/gap_follow'
        self.assertEqual(backend.targets(), [dict(node='/corner_trial/gap_follow', kind='gap')])

    def test_corner_distance_pair_must_preserve_preparation_interval(self):
        with self.assertRaises(ValueError):
            validate('gap', defaults('gap'), dict(corner_detect_distance=1.6, corner_turn_distance=1.8))

    def test_corner_speed_and_steering_are_editable_but_hardware_is_fixed(self):
        current = defaults('gap')
        self.assertEqual(validate('gap', current, dict(corner_entry_speed=.3))['corner_entry_speed'], .3)
        self.assertEqual(validate('gap', current, dict(max_steering_angle_deg=30.))['max_steering_angle_deg'], 30.)
        for key in ('corner_speed', 'steering_angle_to_servo_gain', 'drive_topic'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                validate('gap', current, {key: 1.0})


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.console = Console(DemoBackend(), self.temp.name)
        self.node = '/preview_follow'

    def tearDown(self):
        self.temp.cleanup()

    def apply(self, values, state=None):
        state = state or self.console.state(self.node)
        return self.console.action('apply', dict(node=self.node, revision=state['revision'], changes=values))['state']

    def test_paired_speed_change_is_atomic(self):
        state = self.apply(dict(min_speed=.1, max_speed=.2))
        self.assertEqual(state['values']['min_speed'], .1)
        self.assertEqual(state['values']['max_speed'], .2)

    def test_rejected_group_does_not_partly_apply(self):
        before = self.console.state(self.node)
        with self.assertRaises(ValueError):
            self.apply(dict(max_speed=.1, pp_lookahead_max=1.2))
        self.assertEqual(before['values'], self.console.state(self.node)['values'])

    def test_nonfinite_wrong_type_and_unknown_field_rejected(self):
        for changes in [dict(max_speed=float('nan')), dict(max_speed=True),
                        dict(max_bridge=3.1), dict(drive_topic='/drive')]:
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.apply(changes)

    def test_undo_restores_previous_values(self):
        old = self.console.state(self.node)
        changed = self.apply(dict(max_speed=.7))
        restored = self.console.action('undo', dict(node=self.node, revision=changed['revision']))['state']
        self.assertEqual(restored['values'], old['values'])

    def test_external_update_rejects_stale_apply_and_undo(self):
        old = self.console.state(self.node)
        current = self.apply(dict(max_speed=.7))
        with self.assertRaises(ValueError):
            self.apply(dict(max_speed=.8), old)
        self.console.backend.values[self.node]['max_speed'] = .9
        current = self.console.state(self.node)
        with self.assertRaises(ValueError):
            self.console.action('undo', dict(node=self.node, revision=current['revision']))

    def test_saved_profile_survives_restart_and_yaml_is_ros_mapping(self):
        state = self.apply(dict(max_speed=.7, max_bridge=24))
        result = self.console.action('save', dict(node=self.node, revision=state['revision'], name='코너_완만'))
        content = Path(result['path']).read_text()
        self.assertIn('"/preview_follow":\n  ros__parameters:', content)
        self.assertIn('    max_bridge: 24\n', content)
        other = Console(DemoBackend(), self.temp.name)
        profiles = other.state(self.node)['profiles']
        self.assertEqual(profiles[0]['values']['max_speed'], .7)
        self.assertEqual(profiles[0]['values']['max_bridge'], 24)

    def test_profile_path_cannot_escape_store(self):
        state = self.console.state(self.node)
        with self.assertRaises(ValueError):
            self.console.action('save', dict(node=self.node, revision=state['revision'], name='../escape'))

    def test_targets_have_independent_values(self):
        self.apply(dict(max_speed=.4))
        self.assertEqual(self.console.state('/gap_follow')['values']['max_speed'], 1.)

    def test_gate_is_displayed_but_not_writable(self):
        state = self.apply(dict(max_speed=.8))
        self.assertEqual(state['effective_cap'], .5)
        with self.assertRaises(ValueError):
            self.apply(dict(gate_cap=.8))


class HTTPTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.server = make_server(Console(DemoBackend(), cls.temp.name), 0)
        cls.port = cls.server.server_port
        cls.thread = threading.Thread(target=cls.server.serve_forever, daemon=True)
        cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.server.shutdown(); cls.server.server_close(); cls.thread.join(); cls.temp.cleanup()

    def request(self, method, path, body=None, origin=True, host=None):
        connection = http.client.HTTPConnection('127.0.0.1', self.port)
        headers = {'Host': host or f'127.0.0.1:{self.port}'}
        if body is not None:
            headers['Content-Type'] = 'application/json'
        if origin:
            headers['Origin'] = f'http://127.0.0.1:{self.port}'
        connection.request(method, path, json.dumps(body) if body is not None else None, headers)
        response = connection.getresponse()
        result = response.status, response.read(), dict(response.getheaders())
        connection.close()
        return result

    def test_static_assets_and_state_are_served(self):
        for path in ['/', '/style.css', '/app.js', '/api/state']:
            with self.subTest(path=path):
                status, body, headers = self.request('GET', path)
                self.assertEqual(status, 200)
                self.assertGreater(len(body), 100)
                self.assertEqual(headers['Cache-Control'], 'no-store')

    def test_unrelated_origin_and_host_cannot_write(self):
        self.assertEqual(self.request('POST', '/api/apply', {}, origin=False)[0], 403)
        self.assertEqual(self.request('GET', '/', host='untrusted.example')[0], 403)

    def test_http_apply_conflict_then_readback(self):
        _, body, _ = self.request('GET', '/api/state')
        old = json.loads(body)
        payload = dict(node=old['node'], revision=old['revision'], changes=dict(max_speed=.65))
        status, body, _ = self.request('POST', '/api/apply', payload)
        self.assertEqual(status, 200)
        self.assertEqual(json.loads(body)['state']['values']['max_speed'], .65)
        self.assertEqual(self.request('POST', '/api/apply', payload)[0], 409)


if __name__ == '__main__':
    unittest.main()


class SharedGateTest(unittest.TestCase):
    def test_gate_range_and_shared_demo_state(self):
        backend = DemoBackend()
        before = backend.state('/gap_follow')
        after = backend.apply('/gap_follow', {'gate_max_speed': 5.0}, before['revision'])
        self.assertEqual(after['gate_cap'], 5.0)
        self.assertEqual(backend.state('/preview_follow')['values']['gate_max_speed'], 5.0)
        for value in (-.1, 5.01, float('nan')):
            with self.subTest(value=value), self.assertRaises(ValueError):
                validate('gap', after['values'], {'gate_max_speed': value})

    def test_saved_ros_yaml_routes_shared_limit_to_gate(self):
        with tempfile.TemporaryDirectory() as directory:
            state = DemoBackend().state('/gap_follow')
            path = ProfileStore(directory).save('shared', state, True)
            text = Path(path).read_text()
            self.assertNotIn('gate_max_speed:', text)
            self.assertIn('"/deadman_gate":\n  ros__parameters:\n    max_speed: 0.5', text)

    def test_rejected_gate_change_restores_controller(self):
        from types import SimpleNamespace as NS, ModuleType
        from unittest.mock import patch
        values = defaults('gap')
        initial = dict(values)
        calls = []
        class Parameter:
            def __init__(self, name, value):
                self.name, self.value = name, value
        class Client:
            def __init__(self, target):
                self.target = target
            def set_parameters_atomically(self, params):
                changes = {p.name:p.value for p in params}
                calls.append((self.target, changes))
                ok = not (self.target == '/deadman_gate' and changes.get('max_speed') == 5.)
                if ok:
                    if self.target == '/deadman_gate':
                        values['gate_max_speed'] = changes['max_speed']
                    else:
                        values.update(changes)
                return NS(result=NS(successful=ok, reason='test rejection'))
        backend = RosBackend.__new__(RosBackend)
        backend.lock = threading.RLock()
        backend._wait = lambda result: result
        backend._client = lambda target: Client(target)
        backend.state = lambda node: dict(values=dict(values), revision='same', can_apply=True,
            readonly=[], kind='gap', lower_lookahead=.5, front_stop_distance=.7)
        module = ModuleType('rclpy.parameter');module.Parameter = Parameter
        with patch.dict('sys.modules', {'rclpy':ModuleType('rclpy'), 'rclpy.parameter':module}):
            with self.assertRaisesRegex(ValueError, '복원'):
                backend.apply('/gap_follow', {'max_speed':2., 'gate_max_speed':5.}, 'same')
        self.assertEqual(values, initial)
        self.assertEqual(calls[-1], ('/gap_follow', {'max_speed': initial['max_speed']}))

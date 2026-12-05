import json
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest

from lidar_tuning.backend import DemoBackend, ProfileStore
from lidar_tuning.schema import defaults, fields_for, validate, values_match
from lidar_tuning.ros_backend import RosBackend


class StabilityConsoleTest(unittest.TestCase):
    def test_stability_fields_are_gap_only_and_typed(self):
        fields={f['key']:f for f in fields_for('gap')}
        self.assertTrue(fields['use_gap_stability']['boolean'])
        keys=['use_gap_stability','gap_switch_width_ratio','gap_switch_hold_s','gap_target_tau_s',
              'gap_reverse_small_deg','gap_reverse_confirm_s','gap_straight_release_s']
        for key in keys:
            self.assertEqual(fields[key]['group'],'고급')
            self.assertNotIn(key,{f['key'] for f in fields_for('preview')})
        result=validate('gap',defaults('gap'),dict(use_gap_stability=False,gap_target_tau_s=.4,gap_straight_release_s=.5))
        self.assertIs(result['use_gap_stability'],False)
        for invalid in [0,1,'false']:
            with self.assertRaises(ValueError):validate('gap',defaults('gap'),{'use_gap_stability':invalid})
        with self.assertRaises(ValueError):validate('gap',defaults('gap'),dict(gap_straight_release_s=3.))
        self.assertFalse(values_match(False,0))

    def test_apply_undo_values_and_profile_preserve_boolean(self):
        backend=DemoBackend();before=backend.state('/gap_follow')
        state=backend.apply('/gap_follow',dict(use_gap_stability=False,gap_target_tau_s=.4),before['revision'])
        self.assertIs(state['values']['use_gap_stability'],False)
        with tempfile.TemporaryDirectory() as d:
            store=ProfileStore(d);store.save('V2_off',state,True)
            self.assertIs(store.list('gap')[0]['values']['use_gap_stability'],False)
            self.assertIn('use_gap_stability: false',Path(d,'V2_off.yaml').read_text())

    def test_ros_state_accepts_boolean_false_without_numeric_coercion(self):
        raw={**defaults('gap'),'algorithm':'improved','use_pp_steer':True,'use_speed_control':True,
             'use_steer_rate_limit':True,'hole_mode':'bridge','pp_lookahead_min':.5,
             'front_stop_distance':.7,'use_corner_entry':True,'drive_topic':'/drive_auto',
             'use_gap_stability':False}
        def parameter(v):
            if isinstance(v,bool):return NS(type=1,bool_value=v)
            if isinstance(v,str):return NS(type=4,string_value=v)
            return NS(type=3,double_value=v)
        class Client:
            def services_are_ready(self):return True
            def list_parameters(self):return NS(result=NS(names=list(raw)))
            def get_parameters(self,names):return NS(values=[parameter(raw[n]) for n in names])
            def describe_parameters(self,names):return NS(descriptors=[NS(read_only=False) for _ in names])
        b=RosBackend.__new__(RosBackend);b.lock=threading.RLock();b.motion_lock=threading.Lock()
        b.node=NS(get_node_names_and_namespaces=lambda:[('gap_follow','/corner_trial')])
        b.target_node='/corner_trial/gap_follow';b._client=lambda _:Client();b._wait=lambda x:x
        b.odom=(0.,time.monotonic());b.joy=([],time.monotonic());b.servo_notice=''
        state=b.state('/corner_trial/gap_follow')
        self.assertIs(state['values']['use_gap_stability'],False)
        self.assertTrue(state['can_apply'])

"""Local HTTP/registry tests only. No ROS, tmux, SSH, or vehicle commands."""
import hashlib
import http.client
import json
from pathlib import Path
import tempfile
import threading
import unittest
import yaml
from lidar_tuning.runtime import TrialRuntime
from lidar_tuning.server import Console,make_server
from lidar_tuning.schema import defaults,revision,validate
from lidar_tuning.ros_backend import RosBackend
from register_version import prepare

class Backend:
    demo=False
    def __init__(self):
        self.target='/corner_trial/gap_follow'
        self.values={self.target:defaults('gap'),'/corner_trial/multistage_trial':defaults('multistage')}
    def set_target(self,node,servo):self.target=node
    def targets(self):return [dict(node=self.target,kind='multistage' if 'multistage' in self.target else 'gap')]
    def state(self,node):
        if node!=self.target:raise ValueError('Not selected')
        kind=self.targets()[0]['kind'];v=dict(self.values[node])
        return dict(node=node,kind=kind,values=v,revision=revision(node,v),readonly=[],stationary=True,
            can_apply=True,reason='',gate_cap=v['gate_max_speed'],effective_cap=min(v['max_speed'],v.get('autonomy_speed_cap',5),v['gate_max_speed']))
    def apply(self,node,changes,expected):
        state=self.state(node)
        if state['revision']!=expected:raise ValueError('stale')
        self.values[node]=validate(state['kind'],state['values'],changes);return self.state(node)

def workspace(root):
    (root/'team1_bringup/config').mkdir(parents=True)
    for name in ('run_lidar_auto.sh','stop_trial_drive.sh','stop_trial_drive.py'):(root/name).write_text('# fixture, never executed\n')
    (root/'team1_bringup/config/manual_10kph_vesc.yaml').write_text('/**:\n  ros__parameters:\n    corner_speed: 1.5\n')
    (root/'team1_bringup/config/multistage_drive.yaml').write_text('/corner_trial/multistage_trial:\n  ros__parameters:\n    corner_speed_cap: 1.0\n    autonomy_speed_cap: 1.0\n')

class SelectionHTTPTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name).resolve();entries={}
        for name in ('original','unified','multistage'):
            path=self.root/name;workspace(path);entries[name]=dict(root=str(path),label=name,hashes={})
        entries['multistage'].update(kind='multistage',target_node='/corner_trial/multistage_trial')
        self.registry=self.root/'site/code_versions.json';self.registry.parent.mkdir()
        self.registry.write_text(json.dumps(dict(versions=entries)))
        self.runtime=TrialRuntime(self.root/'unified',self.registry,'unified')
        self.runtime._running=lambda:False;self.runtime._hardware_busy=lambda:False
        self.console=Console(Backend(),self.root/'profiles',self.runtime)
        self.server=make_server(self.console,0);self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
    def tearDown(self):self.server.shutdown();self.server.server_close();self.thread.join();self.temp.cleanup()
    def request(self,path,payload=None):
        c=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=3)
        host=f'127.0.0.1:{self.server.server_port}'
        c.request('POST' if payload is not None else 'GET',path,json.dumps(payload) if payload is not None else None,
            {'Host':host,'Origin':'http://'+host,'Content-Type':'application/json'})
        r=c.getresponse();data=json.loads(r.read());c.close();return r.status,data
    def choose(self,name):
        rev=self.runtime.state()['version_revision']
        return self.request('/api/code-version',dict(version_id=name,revision=rev))
    def test_switch_rebinds_node_and_keeps_old_workspaces(self):
        old=(self.root/'original/team1_bringup/config/manual_10kph_vesc.yaml').read_bytes()
        self.assertEqual(self.runtime.selected_id,'unified')
        self.assertEqual(self.choose('multistage')[0],200)
        status,state=self.request('/api/state');self.assertEqual(status,200)
        self.assertEqual(state['kind'],'multistage');self.assertEqual(state['node'],'/corner_trial/multistage_trial')
        self.assertIn('guard_margin',{f['key'] for f in state['fields']});self.assertNotIn('min_speed',state['values'])
        self.assertEqual(self.choose('original')[0],200)
        self.assertEqual(self.console.backend.target,'/corner_trial/gap_follow')
        self.assertEqual((self.root/'original/team1_bringup/config/manual_10kph_vesc.yaml').read_bytes(),old)
    def test_running_blocks_switch(self):
        self.runtime._running=lambda:True
        self.assertEqual(self.choose('multistage')[0],409)
        self.assertEqual(self.runtime.selected_id,'unified')
    def test_corner_setting_targets_new_yaml_only(self):
        self.choose('multistage')
        old_driver=(self.root/'multistage/team1_bringup/config/manual_10kph_vesc.yaml').read_bytes()
        _,state=self.request('/api/corner-limit')
        self.assertEqual(state['max'],1.8)
        status,_=self.request('/api/corner-limit',dict(value=1.4,revision=state['revision']));self.assertEqual(status,200)
        config=yaml.safe_load((self.root/'multistage/team1_bringup/config/multistage_drive.yaml').read_text())
        self.assertEqual(config['/corner_trial/multistage_trial']['ros__parameters']['corner_speed_cap'],1.4)
        self.assertEqual((self.root/'multistage/team1_bringup/config/manual_10kph_vesc.yaml').read_bytes(),old_driver)
    def test_profiles_with_same_name_are_separate(self):
        self.console.sync_runtime_target();s=self.console.state('/corner_trial/gap_follow')
        self.console.action('save',dict(node=s['node'],revision=s['revision'],name='기준'))
        original=(self.root/'profiles/기준.json').read_bytes()
        self.choose('multistage');s=self.console.state('/corner_trial/multistage_trial')
        self.console.action('save',dict(node=s['node'],revision=s['revision'],name='기준'))
        self.assertEqual((self.root/'profiles/기준.json').read_bytes(),original)
        self.assertTrue((self.root/'profiles/multistage/기준.json').exists())
    def test_new_schema_limits_and_target_discovery(self):
        for changes in ({'max_steering_angle_deg':21.},{'autonomy_speed_cap':4.},{'guard_switch_distance':4.}):
            with self.assertRaises(ValueError):validate('multistage',defaults('multistage'),changes)
        backend=RosBackend.__new__(RosBackend)
        backend.node=type('Graph',(),{'get_node_names_and_namespaces':lambda s:[('gap_follow','/corner_trial'),('multistage_trial','/corner_trial')]})()
        backend.target_node='/corner_trial/multistage_trial'
        self.assertEqual(backend.targets(),[dict(node='/corner_trial/multistage_trial',kind='multistage')])

class RegistrationTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name).resolve()
        self.old=self.root/'old';workspace(self.old)
        self.registry=self.old/'code_versions.json';self.registry.write_text(json.dumps(dict(versions={'unified':dict(root=str(self.old),label='old',hashes={})})))
        (self.old/'selected_code_version.json').write_text('{"version_id":"unified"}')
        self.new=self.root/'new';workspace(self.new)
        source=self.new/'src/gap_follow/gap_follow';source.mkdir(parents=True);(source/'core.py').write_text('# test fixture')
        sha=hashlib.sha256((source/'core.py').read_bytes()).hexdigest()
        (self.new/'FROZEN_PLANNER.json').write_text(json.dumps(dict(source_hashes={'core.py':sha})))
        installed=self.new/'install/gap_follow/lib/python3.10/site-packages/gap_follow';installed.mkdir(parents=True);(installed/'core.py').write_text('# test fixture')
        entry=self.new/'install/gap_follow/lib/gap_follow';entry.mkdir();(entry/'multistage_node').write_text('# simulated build marker')
        for name in ('lidar_auto_launch.py','manual_launch.py','manual_drive_guard.py','trial_deadman_gate.py','trial_deadman_logic.py','check_hardware_idle.py','record_drive.py','verify_frozen_sources.py'):(self.new/name).write_text('# fixture')
        self.site=self.root/'site';(self.site/'lidar_tuning').mkdir(parents=True);(self.site/'lidar_tuning/server.py').write_text('# fixture')
    def tearDown(self):self.temp.cleanup()
    def test_registration_preserves_registry_and_selection(self):
        before={p.name:p.read_bytes() for p in [self.registry,self.old/'selected_code_version.json']}
        receipt=prepare(self.registry,self.new,self.site)
        self.assertEqual(receipt['selected_version_preserved'],'unified')
        merged=json.loads((self.site/'code_versions.json').read_text())['versions']
        self.assertEqual(merged['unified'],json.loads(before['code_versions.json'])['versions']['unified'])
        self.assertIn('multistage_1205',merged)
        for name,data in before.items():self.assertEqual((self.old/name).read_bytes(),data)
        with self.assertRaises(ValueError):prepare(self.registry,self.new,self.site)
    def test_no_registration_before_build_or_into_old_workspace(self):
        entry=self.new/'install/gap_follow/lib/gap_follow/multistage_node';entry.unlink()
        with self.assertRaises(ValueError):prepare(self.registry,self.new,self.site)
        self.assertFalse((self.site/'code_versions.json').exists())
        with self.assertRaises(ValueError):prepare(self.registry,self.new,self.old)

if __name__=='__main__':unittest.main()

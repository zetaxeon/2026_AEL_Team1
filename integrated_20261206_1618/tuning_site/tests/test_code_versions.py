import hashlib,json,tempfile,unittest
from pathlib import Path
from lidar_tuning.runtime import TrialRuntime

class CodeVersionTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.base=Path(self.temp.name).resolve()
        entries={}
        for name in ('original','unified'):
            root=self.base/name;root.mkdir()
            for script in ('run_lidar_auto.sh','stop_trial_drive.py','stop_trial_drive.sh'):
                (root/script).write_text('# '+name+'\n')
            entries[name]={'root':str(root),'label':name,'hashes':{'run_lidar_auto.sh':hashlib.sha256((root/'run_lidar_auto.sh').read_bytes()).hexdigest()}}
        self.registry=self.base/'code_versions.json';self.registry.write_text(json.dumps({'versions':entries}))
        self.runtime=TrialRuntime(self.base/'unified',self.registry,'unified')
        self.runtime._running=lambda:False;self.runtime._hardware_busy=lambda:False
    def tearDown(self):self.temp.cleanup()
    def payload(self,name='original'):return {'version_id':name,'revision':self.runtime.state()['version_revision']}
    def test_switch_persists_and_stale_request_rejected(self):
        old=self.payload();self.runtime.select_version(old)
        self.assertEqual(self.runtime.root,self.base/'original')
        self.assertEqual(TrialRuntime(self.base/'unified',self.registry,'unified').selected_id,'original')
        with self.assertRaises(ValueError):self.runtime.select_version(old)
    def test_switch_rejects_motion_ownership_and_pending(self):
        payload=self.payload()
        for kind in ('running','external','pending'):
            self.runtime._running=lambda:kind=='running'
            self.runtime._hardware_busy=lambda:kind=='external'
            self.runtime.pending='starting' if kind=='pending' else None
            with self.subTest(kind=kind),self.assertRaises(ValueError):self.runtime.select_version(payload)
        self.assertEqual(self.runtime.selected_id,'unified')
    def test_unknown_and_arbitrary_fields_rejected(self):
        for payload in (self.payload('/tmp/evil'),dict(self.payload(),root='/tmp/evil')):
            with self.assertRaises(ValueError):self.runtime.select_version(payload)
    def test_changed_code_rejected_at_selection_and_start(self):
        (self.base/'original/run_lidar_auto.sh').write_text('changed')
        with self.assertRaises(ValueError):self.runtime.select_version(self.payload())
        (self.base/'unified/run_lidar_auto.sh').write_text('changed')
        with self.assertRaises(ValueError):self.runtime.action('start')
        self.assertFalse(self.runtime.state()['versions'][1]['ready'])

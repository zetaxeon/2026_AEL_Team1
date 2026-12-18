import http.client,json,os,tempfile,threading,time,unittest
from pathlib import Path
from lidar_tuning.runtime import TrialRuntime
from lidar_tuning.backend import DemoBackend
from lidar_tuning.server import Console,make_server

class RuntimeHTTPTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();root=Path(self.temp.name)
        (root/'validation').mkdir()
        (root/'run_lidar_auto.sh').write_text('exec python3 -c "import signal; signal.pause()"\n')
        (root/'stop_trial_drive.py').write_text('# test stub: no hardware\n')
        (root/'stop_trial_drive.sh').write_text('echo test-stop-confirmed\n')
        self.runtime=TrialRuntime(root);self.runtime.session='codex_runtime_test_'+str(os.getpid())
        self.runtime._hardware_busy=lambda:False
        self.server=make_server(Console(DemoBackend(),root/'profiles',self.runtime),0)
        self.thread=threading.Thread(target=self.server.serve_forever,daemon=True);self.thread.start()
    def tearDown(self):
        import subprocess
        if self.runtime._running():
            subprocess.run(['tmux','kill-session','-t',self.runtime.session],capture_output=True)
        self.server.shutdown();self.server.server_close();self.thread.join();self.temp.cleanup()
    def req(self,path,payload=None,origin=True):
        c=http.client.HTTPConnection('127.0.0.1',self.server.server_port,timeout=5)
        host=f'127.0.0.1:{self.server.server_port}';headers={'Host':host,'Content-Type':'application/json'}
        if origin:headers['Origin']='http://'+host
        c.request('POST' if payload is not None else 'GET',path,json.dumps(payload) if payload is not None else None,headers)
        r=c.getresponse();result=r.status,json.loads(r.read());c.close();return result
    def settled(self):
        end=time.monotonic()+4
        while time.monotonic()<end:
            state=self.req('/api/runtime')[1]
            if not state['busy']:return state
            time.sleep(.05)
        self.fail('runtime did not settle')
    def test_start_stop_are_local_origin_and_own_session_only(self):
        self.assertEqual(self.req('/api/start',{},origin=False)[0],403)
        self.assertEqual(self.req('/api/start',{'command':'anything'})[0],409)
        self.assertFalse(self.runtime._running())
        self.assertEqual(self.req('/api/start',{})[0],200)
        self.assertTrue(self.settled()['running'])
        self.assertEqual(self.req('/api/start',{})[0],200) # idempotent
        self.assertEqual(self.req('/api/stop',{})[0],200)
        final=self.settled();self.assertFalse(final['running']);self.assertFalse(final['error'])
    def test_external_hardware_is_left_untouched(self):
        self.runtime._hardware_busy=lambda:True
        self.assertTrue(self.req('/api/runtime')[1]['external_running'])
        self.assertEqual(self.req('/api/start',{})[0],409)
        self.assertFalse(self.runtime._running())

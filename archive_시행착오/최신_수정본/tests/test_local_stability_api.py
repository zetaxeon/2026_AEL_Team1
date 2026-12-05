import http.client
import json
from pathlib import Path
import sys
import tempfile
import threading
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from offline_console import LocalBackend, LocalRuntime
from lidar_tuning.server import Console, make_server


class LocalStabilityApiTest(unittest.TestCase):
    def test_existing_settings_migrate_and_http_boolean_apply_survives_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory)/'settings.json'
            original={'values':{'max_speed':4.,'min_speed':1.,'gate_max_speed':3.5},'corner_speed':1.5}
            path.write_text(json.dumps(original))
            backend=LocalBackend(path)
            server=make_server(Console(backend,Path(directory)/'profiles',LocalRuntime(backend)),0)
            thread=threading.Thread(target=server.serve_forever,daemon=True);thread.start()
            def request(route,body=None):
                connection=http.client.HTTPConnection('127.0.0.1',server.server_port)
                headers={'Origin':f'http://127.0.0.1:{server.server_port}','Content-Type':'application/json'}
                connection.request('POST' if body is not None else 'GET',route,
                                   json.dumps(body) if body is not None else None,headers)
                response=connection.getresponse();data=json.loads(response.read());connection.close()
                return response.status,data
            try:
                _,state=request('/api/state')
                self.assertIs(state['values']['use_gap_stability'],True)
                self.assertEqual(state['values']['gap_straight_release_s'],.3)
                status,result=request('/api/apply',dict(node=state['node'],revision=state['revision'],
                                     changes=dict(use_gap_stability=False,gap_target_tau_s=.4,gap_straight_release_s=.5)))
                self.assertEqual(status,200,result)
                self.assertIs(result['state']['values']['use_gap_stability'],False)
                fresh=LocalBackend(path).state(state['node'])
                self.assertIs(fresh['values']['use_gap_stability'],False)
                self.assertEqual(fresh['values']['gap_target_tau_s'],.4)
                self.assertEqual(fresh['values']['max_speed'],4.)
                self.assertEqual(json.loads(path.read_text())['corner_speed'],1.5)
                status,_=request('/api/apply',dict(node=state['node'],revision=fresh['revision'],
                                 changes=dict(use_gap_stability=0,gap_target_tau_s=.7)))
                self.assertEqual(status,409)
                self.assertEqual(LocalBackend(path).state(state['node'])['values']['gap_target_tau_s'],.4)
            finally:
                server.shutdown();thread.join(timeout=2);server.server_close()

"""Mac-only persistent tuning console. No ROS, SSH, or vehicle commands."""
import json
import math
import os
from pathlib import Path
import sys
import threading

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'src/lidar_tuning'))
from lidar_tuning.backend import DemoBackend
from lidar_tuning.schema import FIELDS, revision, validate
from lidar_tuning.server import Console, make_server


class LocalBackend(DemoBackend):
    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.node_name = '/corner_trial/gap_follow'
        data = self.read()
        updated = {f['key']: f['gap'] for f in FIELDS if f.get('stability')}
        updated.update(data['values'])
        if updated != data['values']:
            data['values'] = updated
            self.write(data)

    def read(self):
        return json.loads(self.path.read_text())

    def write(self, data):
        temp = self.path.with_suffix('.tmp')
        with temp.open('w') as f:
            f.write(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
            f.flush()
            os.fsync(f.fileno())
        os.replace(temp, self.path)

    def targets(self):
        return [dict(node=self.node_name, kind='gap')]

    def state(self, node):
        with self.lock:
            if node != self.node_name:
                raise ValueError('로컬 주행 설정을 선택해 주세요.')
            values = self.read()['values']
            cap = values['gate_max_speed']
            return dict(node=node, kind='gap', values=values, revision=revision(node, values),
                        readonly=[], gate_cap=cap, effective_cap=min(cap, values['max_speed']),
                        stationary=True, can_apply=True,
                        reason='변경값은 맥의 local_data/settings.json에 저장됩니다.',
                        notice='맥 로컬 편집 · 백업 설정을 불러왔습니다. 젯슨 실시간 값이 아니며 실차에는 적용되지 않습니다.')

    def apply(self, node, changes, expected):
        with self.lock:
            state = self.state(node)
            if state['revision'] != expected:
                raise ValueError('현재값이 바뀌었습니다. 다시 읽어 주세요.')
            data = self.read()
            data['values'] = validate('gap', state['values'], changes)
            self.write(data)
            return self.state(node)


class LocalRuntime:
    def __init__(self, backend):
        self.backend = backend

    def state(self):
        return dict(enabled=False, running=False, busy=False, external_running=False, phase='stopped')

    def action(self, action):
        raise ValueError('맥 로컬 편집에서는 차량을 켤 수 없습니다.')

    def corner_limit_state(self):
        with self.backend.lock:
            data = self.backend.read()
            return dict(value=data['corner_speed'], min=.1, max=5.,
                        revision=revision('local_corner', data), can_save=True,
                        enter_angle_deg=3., exit_angle_deg=2., release_delay=.2,
                        reason='맥에만 저장됩니다. 젯슨에 적용하려면 연결 후 설정을 전달해야 합니다.')

    def save_corner_limit(self, payload):
        with self.backend.lock:
            before = self.corner_limit_state()
            if set(payload) != {'value', 'revision'} or payload['revision'] != before['revision']:
                raise ValueError('현재값을 다시 읽어 주세요.')
            value = payload['value']
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not .1 <= value <= 5.:
                raise ValueError('0.1~5.0 m/s 범위로 입력해 주세요.')
            data = self.backend.read()
            data['corner_speed'] = float(value)
            self.backend.write(data)
            return self.corner_limit_state()


if __name__ == '__main__':
    backend = LocalBackend(ROOT / 'local_data/settings.json')
    server = make_server(Console(backend, ROOT / 'local_data/profiles', LocalRuntime(backend)), 8766)
    print('맥 로컬 편집: http://127.0.0.1:8766 — 실차 미연결', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()

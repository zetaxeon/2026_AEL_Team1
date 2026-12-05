"""Demo backend and durable profiles. No ROS or extra pip packages required."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import re
import tempfile
import threading

from .schema import defaults, revision, validate


class DemoBackend:
    demo = True

    def __init__(self):
        self.gate_cap = .5
        self.values = {'/preview_follow': defaults('preview'), '/gap_follow': defaults('gap')}
        self.lock = threading.RLock()

    def targets(self):
        return [{'node': n, 'kind': 'preview' if 'preview' in n else 'gap'} for n in self.values]

    def state(self, node):
        with self.lock:
            if node not in self.values:
                raise ValueError('대상 주행기를 찾을 수 없습니다.')
            values = dict(self.values[node])
            values['gate_max_speed'] = self.gate_cap
            kind = 'preview' if 'preview' in node else 'gap'
            return dict(node=node, kind=kind, values=values, revision=revision(node, values),
                        readonly=[], gate_cap=self.gate_cap, effective_cap=min(values['max_speed'], self.gate_cap),
                        stationary=True, can_apply=True, reason='데모에서는 실차에 연결하지 않습니다.',
                        notice='화면 조작을 확인하는 데모입니다. 차량·시뮬레이터에는 반영되지 않습니다.')

    def apply(self, node, changes, expected):
        with self.lock:
            state = self.state(node)
            if state['revision'] != expected:
                raise ValueError('다른 작업에서 값이 바뀌었습니다. 현재값을 다시 읽어 주세요.')
            self.values[node] = validate(state['kind'], state['values'], changes)
            self.gate_cap = self.values[node]['gate_max_speed']
            return self.state(node)

    def close(self):
        pass


class ProfileStore:
    def __init__(self, directory):
        self.directory = Path(directory).expanduser()
        self.lock = threading.RLock()

    @staticmethod
    def name(value):
        if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z0-9가-힣_-]{1,40}', value):
            raise ValueError('설정 이름은 한글·영문·숫자·밑줄·하이픈 1~40자로 입력해 주세요.')
        return value

    def _write(self, path, content):
        self.directory.mkdir(parents=True, exist_ok=True)
        fd, temp = tempfile.mkstemp(dir=self.directory, prefix='.write_')
        try:
            with os.fdopen(fd, 'w', encoding='utf-8') as stream:
                stream.write(content)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp, path)
        finally:
            if os.path.exists(temp):
                os.unlink(temp)

    def list(self, kind):
        if not self.directory.exists():
            return []
        result = []
        for path in sorted(self.directory.glob('*.json')):
            try:
                profile = json.loads(path.read_text())
                if profile['kind'] == kind:
                    result.append(dict(name=path.stem, saved_at=profile['saved_at'],
                                       values=profile['values']))
            except (ValueError, KeyError, OSError):
                continue
        return result

    def save(self, name, state, demo):
        name = self.name(name)
        # YAML node names are server-discovered ROS names, never arbitrary text.
        if not re.fullmatch(r'/[A-Za-z0-9_/]+', state['node']):
            raise ValueError('잘못된 ROS 노드 이름입니다.')
        values = validate(state['kind'], state['values'], state['values'])
        profile = dict(version=1, kind=state['kind'], node=state['node'], values=values,
                       demo=demo, saved_at=datetime.now(timezone.utc).isoformat())
        yaml = json.dumps(state['node']) + ':\n  ros__parameters:\n'
        for key, value in values.items():
            if key == 'gate_max_speed':
                continue
            yaml += f'    {key}: {json.dumps(value, allow_nan=False)}\n'
        if 'gate_max_speed' in values:
            yaml += '"/deadman_gate":\n  ros__parameters:\n    max_speed: ' + json.dumps(values['gate_max_speed']) + '\n'
        with self.lock:
            # JSON is authoritative; the UI only lists a profile after both writes succeed.
            self._write(self.directory / (name + '.yaml'), yaml)
            self._write(self.directory / (name + '.json'),
                        json.dumps(profile, ensure_ascii=False, indent=2, allow_nan=False) + '\n')
        return str(self.directory / (name + '.yaml'))

    def record(self, entry):
        with self.lock:
            self.directory.mkdir(parents=True, exist_ok=True)
            with (self.directory / 'changes.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(dict(time=datetime.now(timezone.utc).isoformat(), **entry),
                                        ensure_ascii=False, allow_nan=False) + '\n')

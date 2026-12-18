"""Own only the explicitly configured trial tmux session; no HTTP command input."""
from pathlib import Path
import hashlib
import math
import os
import re
import tempfile
import shlex
import subprocess
import threading
import time


class TrialRuntime:
    def __init__(self, root, version_registry=None, default_version=None):
        import json
        self.root = Path(root).resolve()
        self.session = 'team1_integrated'
        self.lock = threading.RLock()
        self.pending = None
        self.error = ''
        self.versions = {}
        self.selected_id = None
        self.selection_file = None
        self.registry_digest = ''
        if version_registry:
            registry = Path(version_registry).resolve()
            raw = registry.read_bytes()
            self.versions = json.loads(raw)['versions']
            self.registry_digest = hashlib.sha256(raw).hexdigest()
            self.selection_file = registry.with_name('selected_code_version.json')
            selected = default_version
            if self.selection_file.exists():
                selected = json.loads(self.selection_file.read_text())['version_id']
            if selected not in self.versions:
                raise ValueError('등록된 기본 코드 버전이 없습니다.')
            self.selected_id = selected
            self.root = Path(self.versions[selected]['root']).resolve()
        self._validate_root(self.root)

    @staticmethod
    def _validate_root(root):
        for name in ('run_lidar_auto.sh', 'stop_trial_drive.py', 'stop_trial_drive.sh'):
            if not (root / name).is_file():
                raise ValueError(f'주행 실행 파일이 없습니다: {name}')

    def _version_ready(self, entry):
        root = Path(entry['root']).resolve()
        try:
            self._entry_binding(entry)
            self._validate_root(root)
            for relative, expected in entry.get('hashes', {}).items():
                path = (root / relative).resolve()
                if root not in path.parents:
                    return False, '등록 경로를 확인해야 합니다.'
                if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
                    return False, '등록 후 코드가 바뀌었습니다. 버전을 다시 확인해야 합니다.'
            return True, ''
        except (OSError, ValueError) as error:
            return False, str(error)

    @staticmethod
    def _entry_binding(entry):
        kind=entry.get('kind','gap')
        if kind not in ('gap','preview','multistage'):raise ValueError('지원하지 않는 코드 종류입니다.')
        node=entry.get('target_node','/corner_trial/multistage_trial' if kind=='multistage' else '/corner_trial/gap_follow')
        if not isinstance(node,str) or not re.fullmatch(r'/[A-Za-z0-9_/]+',node):raise ValueError('잘못된 주행 노드 이름입니다.')
        return dict(kind=kind,target_node=node,servo_config=str(Path(entry['root'])/'team1_bringup/config/manual_10kph_vesc.yaml'))

    def binding(self):
        with self.lock:
            entry=self.versions.get(self.selected_id,{'root':str(self.root)})
            return dict(version_id=self.selected_id,**self._entry_binding(entry))

    def _version_revision(self):
        return hashlib.sha256((self.registry_digest + str(self.selected_id)).encode()).hexdigest()

    def select_version(self, payload):
        import json
        with self.lock:
            if set(payload) != {'version_id', 'revision'}:
                raise ValueError('등록된 코드 버전과 현재 상태가 필요합니다.')
            selected = payload['version_id']
            if not isinstance(selected, str) or selected not in self.versions:
                raise ValueError('등록되지 않은 코드입니다.')
            if payload['revision'] != self._version_revision():
                raise ValueError('선택된 코드가 바뀌었습니다. 상태를 다시 읽어 주세요.')
            if self.pending or self._running() or self._hardware_busy():
                raise ValueError('주행기를 먼저 꺼야 코드를 전환할 수 있습니다.')
            ready, reason = self._version_ready(self.versions[selected])
            if not ready:
                raise ValueError(reason)
            root = Path(self.versions[selected]['root']).resolve()
            fd, temp = tempfile.mkstemp(dir=self.selection_file.parent, prefix='.code_version_')
            try:
                with os.fdopen(fd, 'w') as stream:
                    json.dump({'version_id': selected}, stream)
                    stream.flush(); os.fsync(stream.fileno())
                os.replace(temp, self.selection_file)
            finally:
                if os.path.exists(temp): os.unlink(temp)
            self.root, self.selected_id, self.error = root, selected, ''
            return self.state()

    def _running(self):
        return subprocess.run(['tmux', 'has-session', '-t', self.session],
                              capture_output=True, timeout=2).returncode == 0

    def _hardware_busy(self):
        # Do not start over a manual run owned by a different workspace.
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                executable = (proc / 'cmdline').read_bytes().split(b'\0')[0].decode()
                if executable.endswith('/vesc_driver_node'):
                    return True
            except (OSError, UnicodeError):
                pass
        return False

    def state(self):
        with self.lock:
            running = self._running()
            phase = self.pending or ('running' if running else 'stopped')
            versions = []
            for version_id, entry in self.versions.items():
                ready, reason = self._version_ready(entry)
                versions.append(dict(id=version_id, label=entry['label'], description=entry.get('description',''), ready=ready, reason=reason))
            selected = self.versions.get(self.selected_id, {})
            return dict(version_id=self.selected_id, version_label=selected.get('label'), versions=versions, version_revision=self._version_revision(),
                        enabled=True, phase=phase, running=running,
                        busy=self.pending is not None, error=self.error,
                        external_running=not running and self._hardware_busy())

    def action(self, action):
        if action not in ('start', 'stop'):
            raise ValueError('지원하지 않는 주행기 동작입니다.')
        with self.lock:
            if self.pending:
                raise ValueError('주행기를 켜거나 끄는 중입니다.')
            if action == 'start' and self.selected_id:
                ready, reason = self._version_ready(self.versions[self.selected_id])
                if not ready: raise ValueError(reason)
            if action == 'start' and not self._running() and self._hardware_busy():
                raise ValueError('다른 수동/주행 프로그램이 차량을 사용 중입니다. 현재 실행은 그대로 유지합니다.')
            if self._running() == (action == 'start'):
                return self.state()
            self.pending = 'starting' if action == 'start' else 'stopping'
            self.error = ''
            threading.Thread(target=self._work, args=(action,), daemon=True).start()
            return self.state()

    def _work(self, action):
        try:
            entry = self.versions.get(self.selected_id, {})
            if action == 'start':
                run_sh = entry.get('run_script') or str(self.root / 'run_lidar_auto.sh')
                script = shlex.quote(run_sh)
                log_path = self.root / 'validation/lidar_auto.log'
                log_path.parent.mkdir(parents=True, exist_ok=True)
                log = shlex.quote(str(log_path))
                subprocess.run(['tmux', 'new-session', '-d', '-s', self.session, '-n', 'drive',
                                f'exec bash {script} >> {log} 2>&1'],
                               capture_output=True, check=True, timeout=4)
                time.sleep(.4)
                if not self._running():
                    raise ValueError('주행기 시작에 실패했습니다. 장치 연결과 기존 실행 여부를 확인해 주세요.')
            else:
                stop_sh = entry.get('stop_script') or str(self.root / 'stop_trial_drive.sh')
                result = subprocess.run(['bash', stop_sh],
                                        capture_output=True, text=True, timeout=15)
                if result.returncode:
                    raise ValueError('정지 확인에 실패했습니다. RB/LB를 놓고 확인해 주세요. ' + result.stderr[-300:])
                subprocess.run(['tmux', 'send-keys', '-t', self.session, 'C-c'],
                               capture_output=True, check=False, timeout=2)
                deadline = time.monotonic() + 7
                while self._running() and time.monotonic() < deadline:
                    time.sleep(.1)
                if self._running():
                    raise ValueError('속도 0은 확인했지만 주행기 종료가 지연되고 있습니다.')
        except Exception as error:
            with self.lock:
                self.error = str(error)
        finally:
            with self.lock:
                self.pending = None

    def corner_limit_state(self):
        with self.lock:
            if self.binding()['kind']=='multistage':return self._multistage_corner_state()
            path = self.root / 'team1_bringup/config/manual_10kph_vesc.yaml'
            raw = path.read_bytes()
            import yaml
            config = yaml.safe_load(raw)['/**']['ros__parameters']
            value = float(config.get('corner_speed', .83))
            if not math.isfinite(value) or value <= 0:
                raise ValueError('코너 한계속도 설정이 올바르지 않습니다.')
            running = self._running()
            busy = self.pending is not None
            external = self._hardware_busy()
            return dict(value=value, min=.1, max=5., revision=hashlib.sha256(raw).hexdigest(),
                        can_save=not running and not busy and not external,
                        reason='주행기를 끈 상태에서 저장하면 다음 실행부터 적용됩니다.',
                        enter_angle_deg=math.degrees(float(config.get('corner_enter_angle', .05235987756))),
                        exit_angle_deg=math.degrees(float(config.get('corner_exit_angle', .03490658504))),
                        release_delay=float(config.get('corner_release_delay', .2)))

    def save_corner_limit(self, payload):
        with self.lock:
            if set(payload) != {'value', 'revision'}:
                raise ValueError('코너 한계속도와 현재 설정 버전이 필요합니다.')
            before = self.corner_limit_state()
            if not before['can_save']:
                raise ValueError('실행 중인 주행기를 먼저 꺼 주세요.')
            if payload['revision'] != before['revision']:
                raise ValueError('설정이 바뀌었습니다. 현재값을 다시 읽어 주세요.')
            value = payload['value']
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or not .1 <= value <= before['max']:
                raise ValueError(f"코너 한계속도는 0.1~{before['max']} m/s 범위입니다.")
            if self.binding()['kind']=='multistage':
                import yaml
                path=self.root/'team1_bringup/config/multistage_drive.yaml'
                parsed=yaml.safe_load(path.read_text())
                parsed[self.binding()['target_node']]['ros__parameters']['corner_speed_cap']=float(value)
                text=yaml.safe_dump(parsed,sort_keys=False,allow_unicode=True)
                fd,temp=tempfile.mkstemp(dir=path.parent,prefix='.multistage_corner_')
                try:
                    with os.fdopen(fd,'w') as stream:
                        stream.write(text);stream.flush();os.fsync(stream.fileno())
                    os.chmod(temp,path.stat().st_mode&0o777);os.replace(temp,path)
                finally:
                    if os.path.exists(temp):os.unlink(temp)
                return self._multistage_corner_state()
            path = self.root / 'team1_bringup/config/manual_10kph_vesc.yaml'
            text = path.read_text()
            # Only touch the exact global ROS parameter, preserving all servo settings.
            import yaml
            parsed = yaml.safe_load(text)
            if 'corner_speed' in parsed['/**']['ros__parameters']:
                text, count = re.subn(r'(?m)^    corner_speed:.*$', '    corner_speed: ' + str(float(value)), text)
                if count != 1:
                    raise ValueError('설정 파일의 코너 속도 항목을 확인해야 합니다.')
            else:
                marker = '  ros__parameters:\n'
                if not text.startswith('/**:\n' + marker):
                    raise ValueError('지원하지 않는 설정 파일 형식입니다.')
                text = text.replace(marker, marker + '    corner_speed: ' + str(float(value)) + '\n', 1)
            changed = yaml.safe_load(text)
            expected = yaml.safe_load(path.read_text())
            expected['/**']['ros__parameters']['corner_speed'] = float(value)
            if changed != expected:
                raise ValueError('다른 설정이 바뀌어 저장을 중단했습니다.')
            fd, temp = tempfile.mkstemp(dir=path.parent, prefix='.corner_')
            try:
                with os.fdopen(fd, 'w') as stream:
                    stream.write(text); stream.flush(); os.fsync(stream.fileno())
                os.chmod(temp, path.stat().st_mode & 0o777)
                os.replace(temp, path)
            finally:
                if os.path.exists(temp): os.unlink(temp)
            return self.corner_limit_state()

    def _multistage_corner_state(self):
        import yaml
        path=self.root/'team1_bringup/config/multistage_drive.yaml'
        raw=path.read_bytes()
        value=float(yaml.safe_load(raw)[self.binding()['target_node']]['ros__parameters']['corner_speed_cap'])
        if not math.isfinite(value) or not .1<=value<=1.8:raise ValueError('2단계 코너 상한은 0.1~1.8m/s입니다.')
        return dict(value=value,min=.1,max=1.8,revision=hashlib.sha256(raw).hexdigest(),
            can_save=not self._running() and not self.pending and not self._hardware_busy(),
            reason='2단계 주행기의 코너 상한입니다. 저장하면 다음 실행부터 적용됩니다. 드라이버 상한1.8m/s도 적용됩니다.',
            enter_angle_deg=3.,exit_angle_deg=2.,release_delay=.2)

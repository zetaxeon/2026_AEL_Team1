from . import camera_speed
"""Buildless browser UI, bound exclusively to this computer's loopback."""
import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import signal
import threading
from urllib.parse import parse_qs, urlsplit

from .backend import DemoBackend, ProfileStore
from .battery import BatteryTelemetry, read_idle_voltage
from .checklist import ChecklistStore
from .schema import fields_for


class Console:
    def __init__(self, backend, directory, runtime=None):
        self.runtime = runtime
        self.backend = backend
        self.store = ProfileStore(directory)
        self.undo = {}
        self.lock = threading.RLock()
        self.multistage_store=ProfileStore(Path(directory)/'multistage')
        self.checklist = ChecklistStore(Path(directory) / 'version_checklist.json')
        self.binding_id=None

    def sync_runtime_target(self):
        with self.lock:
            if not self.runtime or not hasattr(self.runtime,'binding') or self.backend.demo:return
            binding=self.runtime.binding()
            if binding==self.binding_id:return
            self.backend.set_target(binding['target_node'],binding['servo_config'])
            self.undo.clear()
            self.binding_id=binding

    def select_version(self,payload):
        with self.lock:
            result=self.runtime.select_version(payload)
            self.sync_runtime_target()
            return result

    def _runtime_versions(self):
        if self.runtime is None:
            return None
        return self.runtime.state().get('versions', [])

    def checklist_state(self):
        return self.checklist.state(self._runtime_versions())

    def update_checklist(self, payload):
        return self.checklist.update(payload, self._runtime_versions())

    def battery_state(self):
        method = getattr(self.backend, 'battery_state', None)
        result = method() if method else BatteryTelemetry().state()
        result['can_read'] = not self.backend.demo and self.runtime is not None
        return result

    def read_battery(self):
        if self.backend.demo or self.runtime is None:
            raise ValueError('실제 젯슨 연결에서 전압을 읽을 수 있습니다.')
        # The runtime start/stop path takes this same lock. A serial read is
        # never started while our runtime is running, starting or stopping.
        with self.runtime.lock:
            state = self.battery_state()
            if state['fresh'] and state['source'] == 'ros':
                return state
            if self.runtime.pending or self.runtime._running() or self.runtime._hardware_busy():
                raise ValueError('주행기가 장치를 사용 중입니다. 실시간 전압 메시지를 기다려 주세요.')
            voltage = read_idle_voltage()
            self.backend.battery.update(voltage, source='idle_read')
            return self.battery_state()

    def state(self, node):
        self.sync_runtime_target()
        state = self.backend.state(node)
        store=self.multistage_store if state['kind']=='multistage' else self.store
        state.update(demo=self.backend.demo, targets=self.backend.targets(),
                     fields=fields_for(state['kind']), profiles=store.list(state['kind']),
                     can_undo=node in self.undo)
        return state

    def action(self, action, payload):
        node = payload.get('node')
        with self.lock:
            self.sync_runtime_target()
            before = self.backend.state(node)
            store=self.multistage_store if before['kind']=='multistage' else self.store
            if payload.get('revision') != before['revision']:
                raise ValueError('현재값이 바뀌었습니다. 다시 읽은 뒤 적용해 주세요.')
            if action == 'save':
                path = store.save(payload.get('name'), before, self.backend.demo)
                return dict(state=self.state(node), message='적용된 값을 저장했습니다.', path=path)
            if action == 'apply':
                changes = payload.get('changes')
            elif action == 'undo':
                previous = self.undo.get(node)
                if not previous or previous['revision'] != before['revision']:
                    raise ValueError('복원할 직전 값이 없거나 외부에서 값이 바뀌었습니다.')
                changes = previous['values']
            else:
                raise ValueError('지원하지 않는 작업입니다.')
            after = self.backend.apply(node, changes, before['revision'])
            self.undo[node] = dict(values={k: before['values'][k] for k in changes},
                                   revision=after['revision'])
            message = '값을 적용하고 다시 읽어 확인했습니다.'
            try:
                store.record(dict(node=node, demo=self.backend.demo, action=action,
                                       before={k: before['values'][k] for k in changes},
                                       after={k: after['values'][k] for k in changes}))
            except OSError:
                message += ' 변경 기록 파일은 저장하지 못했습니다.'
            return dict(state=self.state(node), message=message)


def make_server(console, port=8765):
    web = Path(__file__).parent / 'web'

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, status, content, content_type='application/json; charset=utf-8'):
            body = content if isinstance(content, bytes) else json.dumps(
                content, ensure_ascii=False, allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy',
                             "default-src 'self'; style-src 'self'; script-src 'self'; "
                             "connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'")
            self.end_headers()
            self.wfile.write(body)

        def valid_host(self):
            return self.headers.get('Host') in (
                f'127.0.0.1:{self.server.server_port}', f'localhost:{self.server.server_port}')

        def do_GET(self):
            if not self.valid_host():
                self.send(403, dict(error='localhost 주소로 열어 주세요.'))
                return
            url = urlsplit(self.path)
            assets = {'/': ('index.html', 'text/html; charset=utf-8'),
                      '/app.js': ('app.js', 'text/javascript; charset=utf-8'),
                      '/style.css': ('style.css', 'text/css; charset=utf-8')}
            if url.path in assets:
                filename, mime = assets[url.path]
                self.send(200, (web / filename).read_bytes(), mime)
                return
            try:
                if url.path == '/api/camera-speed':
                    self.send(200, camera_speed.read_camera_speed()); return
                if url.path == '/api/gap-driver':
                    self.send(200, camera_speed.read_gap_driver()); return
                if url.path == '/api/checklist':
                    self.send(200, console.checklist_state())
                elif url.path == '/api/battery':
                    self.send(200, console.battery_state())
                elif url.path == '/api/corner-limit':
                    self.send(200, console.runtime.corner_limit_state() if console.runtime else dict(can_save=False, reason='시험용 주행기 연결이 필요합니다.'))
                elif url.path == '/api/runtime':
                    self.send(200, console.runtime.state() if console.runtime else dict(enabled=False))
                elif url.path == '/api/state':
                    console.sync_runtime_target()
                    targets = console.backend.targets()
                    node = parse_qs(url.query).get('node', [''])[0]
                    if not node:
                        if not targets:
                            self.send(200, dict(connected=False, demo=console.backend.demo,
                                                targets=[], error='실행 중인 라이다 주행기를 찾지 못했습니다.'))
                            return
                        node = targets[0]['node']
                    self.send(200, dict(connected=True, **console.state(node)))
                else:
                    self.send(404, dict(error='없는 주소입니다.'))
            except (ValueError, RuntimeError, KeyError) as error:
                self.send(409, dict(error=str(error), targets=console.backend.targets()))

        def do_POST(self):
            origin = self.headers.get('Origin')
            if not self.valid_host() or origin != 'http://' + self.headers.get('Host', ''):
                self.send(403, dict(error='이 화면에서 요청한 변경만 허용합니다.'))
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 32768 or self.headers.get('Content-Type', '').split(';')[0] != 'application/json':
                    raise ValueError('잘못된 요청 형식입니다.')
                payload = json.loads(self.rfile.read(size),
                                     parse_constant=lambda _: (_ for _ in ()).throw(ValueError('유한한 숫자가 필요합니다.')))
                if not isinstance(payload, dict):
                    raise ValueError('잘못된 요청 형식입니다.')
                if self.path == '/api/camera-speed':
                    self.send(200, camera_speed.write_camera_speed(payload)); return
                if self.path == '/api/gap-driver':
                    self.send(200, camera_speed.write_gap_driver(payload)); return
                if self.path == '/api/checklist':
                    self.send(200, console.update_checklist(payload))
                    return
                if self.path == '/api/code-version':
                    if console.runtime is None:
                        raise ValueError('코드 버전 전환을 지원하지 않습니다.')
                    self.send(200, console.select_version(payload))
                    return
                if self.path == '/api/battery/read':
                    if payload:
                        raise ValueError('No extra arguments are accepted for a voltage read.')
                    self.send(200, console.read_battery())
                    return
                if self.path == '/api/corner-limit':
                    if console.runtime is None:
                        raise ValueError('시험용 주행기 연결이 필요합니다.')
                    self.send(200, console.runtime.save_corner_limit(payload))
                    return
                if self.path in ('/api/start', '/api/stop'):
                    if payload:
                        raise ValueError('주행 실행 요청에는 추가 인자를 넣을 수 없습니다.')
                    if console.runtime is None:
                        raise ValueError('이 화면에서는 주행기 실행을 지원하지 않습니다.')
                    self.send(200, console.runtime.action(self.path.rsplit('/', 1)[1]))
                    return
                action = {'/api/apply': 'apply', '/api/undo': 'undo', '/api/save': 'save'}.get(self.path)
                if not action:
                    self.send(404, dict(error='없는 주소입니다.'))
                    return
                self.send(200, console.action(action, payload))
            except (ValueError, TypeError, KeyError, RuntimeError, OSError) as error:
                self.send(409, dict(error=str(error)))

    return ThreadingHTTPServer(('127.0.0.1', port), Handler)


def main():
    parser = argparse.ArgumentParser(description='LiDAR tuning console — never publishes vehicle commands')
    parser.add_argument('--version-registry')
    parser.add_argument('--default-version')
    parser.add_argument('--runtime-root', help='Enable start/stop only for this configured trial workspace')
    parser.add_argument('--demo', action='store_true', help='UI-only mode, no ROS or vehicle connection')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--profiles-dir', default='~/.config/team1/lidar_tuning')
    parser.add_argument('--odom-topic', default='/odom')
    parser.add_argument('--joy-topic', default='/joy')
    parser.add_argument('--target-node', help='Only expose this fully qualified ROS controller name')
    parser.add_argument('--servo-config', help='Read the trial servo configuration for display only')
    args = parser.parse_args()
    directory = Path(args.profiles_dir).expanduser() / ('demo' if args.demo else 'ros')
    if args.demo:
        backend = DemoBackend()
    else:
        try:
            from .ros_backend import RosBackend
            backend = RosBackend(args.odom_topic, args.joy_topic, args.target_node, args.servo_config)
        except ImportError as error:
            parser.exit(2, f'ROS 환경을 먼저 source 해 주세요. 화면만 확인하려면 --demo: {error}\n')
    try:
        runtime = None
        if args.runtime_root and not args.demo:
            from .runtime import TrialRuntime
            runtime = TrialRuntime(args.runtime_root, args.version_registry, args.default_version)
        server = make_server(Console(backend, directory, runtime), args.port)
    except (OSError, ValueError) as error:
        backend.close()
        parser.exit(2, f'포트를 열 수 없습니다. --port로 다른 번호를 선택해 주세요: {error}\n')
    print(f'LiDAR tuning: http://127.0.0.1:{server.server_port}', flush=True)
    print('MODE: ' + ('DEMO — 차량에 연결하지 않습니다.' if args.demo else 'ROS — 정지 상태에서 파라미터만 변경합니다.'), flush=True)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        backend.close()


if __name__ == '__main__':
    main()

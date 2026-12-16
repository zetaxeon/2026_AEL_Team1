"""Read ROS state and use parameter services only. Never publish drive/joy."""
import math
import threading
import time

from .battery import BatteryTelemetry

from .schema import fields_for, revision, validate


def value_of(value):
    names = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value'}
    return getattr(value, names[value.type]) if value.type in names else None


class ParameterClient:
    """Use Humble's parameter services without a newer rclpy client helper."""
    def __init__(self, node, name):
        from rcl_interfaces.srv import GetParameters, DescribeParameters, SetParametersAtomically, ListParameters
        self.types = (GetParameters, DescribeParameters, SetParametersAtomically, ListParameters)
        self.clients = [node.create_client(kind, name + '/' + suffix) for kind, suffix in zip(
            self.types, ('get_parameters', 'describe_parameters', 'set_parameters_atomically', 'list_parameters'))]

    def services_are_ready(self):
        return all(client.service_is_ready() for client in self.clients)

    def get_parameters(self, names):
        return self.clients[0].call_async(self.types[0].Request(names=names))

    def list_parameters(self):
        return self.clients[3].call_async(self.types[3].Request(depth=0))

    def describe_parameters(self, names):
        return self.clients[1].call_async(self.types[1].Request(names=names))

    def set_parameters_atomically(self, parameters):
        return self.clients[2].call_async(self.types[2].Request(
            parameters=[parameter.to_parameter_msg() for parameter in parameters]))


class RosBackend:
    demo = False

    def __init__(self, odom_topic='/odom', joy_topic='/joy', target_node=None, servo_config=None):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Joy
        from vesc_msgs.msg import VescStateStamped
        from rclpy.qos import qos_profile_sensor_data

        self.rclpy = rclpy
        self.target_node = target_node
        self.servo_notice = self._servo_notice(servo_config)
        rclpy.init()
        self.node = rclpy.create_node('lidar_tuning_ui')
        self.clients = {}
        self.lock = threading.RLock()
        self.motion_lock = threading.Lock()
        self.battery = BatteryTelemetry()
        self.odom = (0., -math.inf)
        self.joy = ([], -math.inf)
        self.node.create_subscription(Odometry, odom_topic, self._odom, qos_profile_sensor_data)
        self.node.create_subscription(Joy, joy_topic, self._joy, qos_profile_sensor_data)
        self.node.create_subscription(VescStateStamped, '/sensors/core', self._battery, qos_profile_sensor_data)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    @staticmethod
    def _servo_notice(servo_config):
        if not servo_config:return ''
        from pathlib import Path
        import yaml
        servo=yaml.safe_load(Path(servo_config).read_text())['/**']['ros__parameters']
        gain,offset=servo['steering_angle_to_servo_gain'],servo['steering_angle_to_servo_offset']
        limits=sorted(math.degrees((servo[k]-offset)/gain) for k in ('servo_min','servo_max'))
        return f' 서보 설정 환산 명령 범위 {limits[0]:.1f}°~{limits[1]:.1f}° (실제 바퀴 각도 측정값 아님).'

    def set_target(self,name,servo_config):
        notice=self._servo_notice(servo_config)
        with self.lock:
            self.target_node=name
            self.servo_notice=notice

    def _battery(self, msg):
        self.battery.update(msg.state.voltage_input)

    def battery_state(self):
        return self.battery.state()

    def _odom(self, msg):
        with self.motion_lock:
            self.odom = (float(msg.twist.twist.linear.x), time.monotonic())

    def _joy(self, msg):
        with self.motion_lock:
            self.joy = (list(msg.buttons), time.monotonic())

    def targets(self):
        result = []
        for name, namespace in self.node.get_node_names_and_namespaces():
            if name in ('preview_follow', 'gap_follow', 'multistage_trial'):
                full_name = namespace.rstrip('/') + '/' + name
                if self.target_node and full_name != self.target_node:
                    continue
                result.append(dict(node=full_name,
                                   kind='multistage' if name=='multistage_trial' else ('preview' if name == 'preview_follow' else 'gap')))
        return sorted(result, key=lambda x: x['node'])

    def _client(self, name):
        if name not in self.clients:
            self.clients[name] = ParameterClient(self.node, name)
        return self.clients[name]

    @staticmethod
    def _wait(future):
        ready = threading.Event()
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(3):
            raise ValueError('ROS 응답 시간이 초과됐습니다. 연결 상태를 확인해 주세요.')
        result = future.result()
        if result is None:
            raise ValueError('ROS 응답이 없습니다.')
        return result

    def _read(self, client, keys):
        # Older controllers do not declare corner-entry parameters. Humble may
        # reject the whole get request if even one name is undeclared.
        available = set(self._wait(client.list_parameters()).result.names)
        present = list(dict.fromkeys(k for k in keys if k in available))
        result = dict.fromkeys(keys)
        if present:
            values = self._wait(client.get_parameters(present)).values
            if len(values) != len(present):
                raise ValueError('주행기의 파라미터 응답이 완전하지 않습니다.')
            result.update((k, value_of(v)) for k, v in zip(present, values))
        return result

    def state(self, node):
        with self.lock:
            discovered = self.targets()
            if sum(t['node'] == node for t in discovered) > 1:
                raise ValueError('같은 이름의 주행기가 여러 개입니다. 하나만 실행해 주세요.')
            targets = {t['node']: t['kind'] for t in discovered}
            if node not in targets:
                raise ValueError('대상 주행기가 실행 중이 아닙니다.')
            kind = targets[node]
            client = self._client(node)
            if not client.services_are_ready():
                raise ValueError('주행기의 파라미터 서비스가 준비되지 않았습니다.')
            keys = [f['key'] for f in fields_for(kind)]
            extra = ['algorithm', 'use_pp_steer', 'use_speed_control', 'use_steer_rate_limit',
                     'hole_mode', 'pp_lookahead_min', 'front_stop_distance',
                     'use_corner_entry', 'max_steering_angle_deg', 'drive_topic']
            raw = self._read(client, keys + extra)
            values = {k: raw[k] for k in keys if raw.get(k) is not None}
            if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                       for v in values.values()):
                raise ValueError('주행기에서 유효하지 않은 파라미터를 받았습니다.')
            descriptors = self._wait(client.describe_parameters(list(values))).descriptors
            readonly = [k for k, d in zip(values, descriptors) if d.read_only]
            gate_cap, button = None, 5
            gate_name = '/deadman_gate'
            gate_exists = any(n == 'deadman_gate' and ns == '/'
                              for n, ns in self.node.get_node_names_and_namespaces())
            if gate_exists:
                gate = self._client(gate_name)
                if gate.services_are_ready():
                    g = self._read(gate, ['max_speed', 'button'])
                    cap = g.get('max_speed')
                    gate_cap = cap if isinstance(cap, (int, float)) and math.isfinite(cap) else None
                    button = g.get('button') if isinstance(g.get('button'), int) else -1
                    if gate_cap is not None:
                        values['gate_max_speed'] = gate_cap
                        descriptor = self._wait(gate.describe_parameters(['max_speed'])).descriptors
                        if not descriptor or descriptor[0].read_only:
                            readonly.append('gate_max_speed')
            with self.motion_lock:
                speed, odom_time = self.odom
                buttons, joy_time = self.joy
            now = time.monotonic()
            stationary = now - odom_time < .75 and math.isfinite(speed) and abs(speed) < .03
            released = (now - joy_time < .75 and 0 <= button < len(buttons)
                        and not buttons[button]) if gate_exists else True
            inactive = []
            if kind == 'gap':
                if not raw.get('use_pp_steer'):
                    inactive.append('pp_lookahead_max')
                if not raw.get('use_steer_rate_limit'):
                    inactive.append('max_steer_rate_deg')
                if not raw.get('use_speed_control'):
                    inactive += ['min_speed', 'front_slowdown_distance', 'side_slow_dist']
                if not raw.get('use_corner_entry'):
                    inactive += [k for k in values if k.startswith('corner_')]
            if raw.get('hole_mode') not in ('bridge', 'bridge_fill'):
                if 'max_bridge' in values: inactive.append('max_bridge')
            can_apply = stationary and released and raw.get('algorithm') == 'improved'
            reason = '정지 상태 확인 완료. 값을 적용할 수 있습니다.'
            if not stationary:
                reason = '신선한 /odom에서 정지 상태를 확인해야 적용할 수 있습니다.'
            elif not released:
                reason = 'RB를 놓고 조이스틱 연결을 확인해 주세요.'
            elif raw.get('algorithm') != 'improved':
                reason = 'improved 주행기에서 사용할 수 있습니다.'
            if len(readonly) == len(values):
                can_apply, reason = False, '이 주행기는 읽기 전용입니다. 새 버전으로 다시 실행해 주세요.'
            notice = '' if gate_cap is not None else '공통 deadman 상한을 읽지 못했습니다. 최종 차량 속도를 보장하지 않습니다.'
            if raw.get('drive_topic') == '/corner_trial/drive':
                notice = '시험용 계산 출력 · 차량 구동 입력에는 연결하지 않았습니다. ' + notice
            limit = raw.get('max_steering_angle_deg')
            if isinstance(limit, (int, float)):
                notice += f' 최대 조향 명령 {limit:g}°.'
            notice += self.servo_notice
            controller_cap=min(values['max_speed'],values.get('autonomy_speed_cap',math.inf))
            return dict(node=node, kind=kind, values=values, revision=revision(node, values),
                        readonly=readonly + inactive, gate_cap=gate_cap,
                        controller_cap=controller_cap,
                        effective_cap=min(controller_cap, gate_cap) if gate_cap is not None else None,
                        stationary=stationary, can_apply=can_apply, reason=reason, notice=notice,
                        lower_lookahead=raw.get('pp_lookahead_min'),
                        front_stop_distance=raw.get('front_stop_distance'))

    def apply(self, node, changes, expected):
        from rclpy.parameter import Parameter
        with self.lock:
            before = self.state(node)
            if before['revision'] != expected:
                raise ValueError('다른 작업에서 값이 바뀌었습니다. 현재값을 다시 읽어 주세요.')
            if not before['can_apply']:
                raise ValueError(before['reason'])
            merged = validate(before['kind'], before['values'], changes)
            if set(changes) & set(before['readonly']):
                raise ValueError('읽기 전용이거나 현재 꺼진 기능의 항목입니다.')
            if merged['pp_lookahead_max'] < (before.get('lower_lookahead') or .5):
                raise ValueError('조향 계산 거리 상한이 주행기의 하한보다 작습니다.')
            if 'front_slowdown_distance' in merged and merged['front_slowdown_distance'] <= (before.get('front_stop_distance') or 0):
                raise ValueError('감속 시작 거리는 감속 끝 거리보다 커야 합니다.')
            controller_changes = {k: v for k, v in changes.items() if k != 'gate_max_speed'}
            operations = []
            if controller_changes:
                operations.append((node, {k: merged[k] for k in controller_changes},
                                   {k: before['values'][k] for k in controller_changes}))
            if 'gate_max_speed' in changes:
                operation = ('/deadman_gate', {'max_speed': merged['gate_max_speed']},
                             {'max_speed': before['values']['gate_max_speed']})
                # Lower a shared cap first; raise it only after controller updates.
                if merged['gate_max_speed'] < before['values']['gate_max_speed']:
                    operations.insert(0, operation)
                else:
                    operations.append(operation)
            attempted = []
            try:
                for target, new, old in operations:
                    attempted.append((target, old))
                    response = self._wait(self._client(target).set_parameters_atomically(
                        [Parameter(k, value=v) for k, v in new.items()]))
                    if not response.result.successful:
                        raise ValueError(response.result.reason or '주행기가 변경을 거부했습니다.')
                after = self.state(node)
                if any(not math.isclose(after['values'][k], merged[k], abs_tol=1e-6) for k in changes):
                    raise ValueError('적용 응답과 현재값이 다릅니다.')
            except Exception as error:
                failures = []
                for target, old in reversed(attempted):
                    try:
                        response = self._wait(self._client(target).set_parameters_atomically(
                            [Parameter(k, value=v) for k, v in old.items()]))
                        if not response.result.successful:
                            failures.append(target)
                    except Exception:
                        failures.append(target)
                if failures:
                    raise ValueError('변경/복원 확인 실패: ' + ', '.join(failures) + '. 현재값을 다시 확인해 주세요.') from error
                raise ValueError(str(error) + ' 변경 전 값으로 복원했습니다.') from error
            return after

    def close(self):
        self.executor.shutdown(timeout_sec=2)
        self.thread.join(timeout=2)
        self.node.destroy_node()
        self.rclpy.try_shutdown()

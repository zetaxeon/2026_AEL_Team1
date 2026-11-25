# 노트북(WSL2) → Jetson ssh 진행 절차

시험 순서·통과 기준은 `car_day_checklist.md`, 여기는 **노트북에서 접속·복사·분석하는 법**만.

**원칙:** ROS 명령(launch, `ros2 topic`, `bag record`, scan_probe)은 전부 **ssh 로 Jetson 안에서** 실행.
노트북은 ssh 터미널 + bag 복사 + 오프라인 분석. WSL2 는 NAT(eth0 172.25.x)라 Jetson 의 DDS discovery(멀티캐스트)와
WSL 로 들어오는 UDP 가 막혀 토픽이 안 보인다고 보고 진행한다. ROS_DOMAIN_ID 를 맞춰도 해결되지 않는다.

## 1. 접속

노트북 Wi-Fi 를 **Jetson 과 같은 망**에 연결한 뒤, Wi-Fi IP 는 바뀌므로 **먼저 Jetson 화면에서 `hostname -I` 로 확인**한다.
여러 개가 나오면 학교 Wi-Fi 대역(172.16.x.x) 것을 쓴다 (192.168.x 는 유선 등 다른 망, 172.17.0.1 은 docker 기본값).
`~/.ssh/config` 의 HostName 과 다르면 **HostName 만** 고친다:
```
Host jetson
    HostName <hostname -I 로 확인한 IP>
    HostKeyAlias 172.16.66.193    # IP 가 아니라 저장된 호스트 키의 이름. IP 가 바뀌어도 그대로 둠
```
노트북 WSL 터미널:
```bash
ip r                          # WSL 이 172.16.x 대역이면 Jetson 과 겹침 → 사람에게 알리기
nc -zvw3 <Jetson IP> 22       # 열려 있어야 함
ssh jetson                    # ~/.ssh/config 의 hyu@HostName
```
키 등록 (**처음 한 번만**, 노트북 WSL 에서. 키는 `~/.ssh/id_ed25519` 로 만들어 둠):
```bash
ssh-copy-id -i ~/.ssh/id_ed25519.pub jetson     # Jetson 비밀번호 1회 입력
ssh -o BatchMode=yes jetson 'hostname; whoami'  # 비밀번호 없이 나오면 성공
```
- 공개키(`.pub`)만 Jetson 으로 간다. 개인키 `id_ed25519` 는 복사·커밋하지 않음
- 여전히 비밀번호를 물으면: `ssh -v jetson` 로그 확인, Jetson 의 `~/.ssh` 700 · `~/.ssh/authorized_keys` 600 확인

접속 문제:
- timeout: 망이 다름 / Jetson IP 가 바뀜 / AP 의 단말 간 차단. Jetson 모니터에서 `hostname -I` (인터페이스까지 보려면 `ip -br a`) → `~/.ssh/config` HostName 수정
- `REMOTE HOST IDENTIFICATION HAS CHANGED`: IP 를 다른 장비가 쓰고 있을 수 있음. known_hosts·HostKeyAlias 를 바로 지우지 말고 Jetson 인지 먼저 확인
- Windows 에서는 되고 WSL 에서만 안 되면: `ip r` 대역 겹침, VPN 확인

## 2. tmux (필수)

launch 를 ssh 셸에서 그냥 띄우면 **Wi-Fi 가 끊길 때 deadman_gate 까지 같이 죽을 수 있다**(체크리스트 ① d 상황). tmux 안에서 띄운다.
```bash
ssh jetson
command -v tmux               # 없으면 설치 여부를 사람에게 먼저 확인. 그동안은 Jetson 모니터/키보드로 launch
tmux new -A -s car            # 끊겨도 다시 ssh 후 같은 명령
```
Ctrl+b c 새 창(A/B/C 로 사용), Ctrl+b 0~2 이동, Ctrl+b d 빠져나오기. **창마다** 처음에:
```bash
source /opt/ros/humble/setup.bash; source ~/f1tenth_ws/install/setup.bash; source ~/team1_ws/install/setup.bash; export ROS_DOMAIN_ID=0
T=~/team1_ws/src/2026_AEL_Team1/team1_bringup/config
```
- 패드 수신기는 Jetson 에 꽂는다. ssh 가 끊겨도 RB/LB 는 동작해야 하고, **정지는 항상 RB 떼기**이지 ssh Ctrl+C 가 아니다
- ① d 의 `pkill -9 -f deadman_gate` 는 tmux 창 안에서. `ssh jetson 'pkill -f ...'` 는 자기 셸까지 죽일 수 있음

## 3. 가장 먼저: e0_room_static

```bash
ssh jetson 'ls -la ~/bags ~/bags/e0_room_static'
```
있으면 노트북에서:
```bash
mkdir -p ~/bags && rsync -avP jetson:bags/e0_room_static ~/bags/
ros2 bag info ~/bags/e0_room_static
cd ~/2026_AEL_Team1
python3 sim_tools/scan_holes.py ~/bags/e0_room_static --fov 120 --out sim_tools/results/holes_e0_room_static.csv
python3 sim_tools/analyze_car_bag.py ~/bags/e0_room_static --out sim_tools/results/car_e0_static
```
- `metadata.yaml` 이 없으면(비정상 종료) 복사본에서 `ros2 bag reindex ~/bags/e0_room_static -s sqlite3`
- `.mcap` 이면 노트북에 플러그인이 없음 → Jetson 에서 분석. `.zstd` 압축이면 스크립트가 직접 못 읽음 → 먼저 풀기
- 없으면 ② 다음 ③ 에서 정지 10초를 새로 녹화

읽을 때 주의:
- 기억하는 "절반이 0" 은 360° 전체 기준이면 **뒤 60° 사각(약 252점, 17 %)이 포함**된 값. 판단은 `--fov 120` 값으로
- 정지 bag 에서는 유리·먼 곳처럼 **장면 때문에 늘 비는 각도**도 빈도 1.0 이 된다. 게다가 상위 10개만 출력하므로 1.00 이 나와도 grid 확정이 아님.
  grid 라면 구멍 길이가 1~2점으로 고르고 움직인 bag(③ b)에서도 같은 인덱스가 빠져야 함
- `보간 비율` 이 높아도 안심 금지: 합성 random 50 % 는 89 % 가 덮이지만 시뮬은 0/5. **유효 비율과 함께** 본다.
  0.5 근처 random 이면 통과로 치지 않음 (30 % random 통과, 50 % 실패, 그 사이는 시험 안 함)
- 방 정지 bag 은 덕트와 재질·거리가 다름 → 예비 판단. ⑦ 진행 여부는 ③ 덕트 bag 으로

## 4. ③~⑦ 녹화·복사

녹화는 Jetson tmux 창 C 에서 (체크리스트 명령 그대로), **Ctrl+C 로 끝낸 뒤** 복사.
```bash
rsync -avP jetson:bags/duct_0 ~/bags/        # 노트북
```
급한 판단은 Jetson 에서 바로 분석해도 된다(체크리스트 ③). 결과 csv 커밋은 **한쪽에서만** — 분석 csv 는 노트북, 하드웨어 yaml 은 Jetson,
각자 커밋 전에 `git pull --rebase`.

## 5. 눈으로 보기

- 실시간 RViz: Jetson 모니터의 일반 터미널. 없으면 `scan_probe.py`(텍스트)와 bag 복사 후 재생
- 노트북 재생: `bag_replay_launch.py` (빌드 필요). `.bashrc` 가 수업 레포를 source 해서 **`gap_follow` 가 수업 패키지로 잡힌다** →
  반드시 우리 빌드를 나중에 source 하고 `ros2 pkg prefix gap_follow` 확인. 노트북 `~/f1tenth_ws` 의 레포·빌드는 예전 `brian/gap-follow` 라 쓰지 말 것

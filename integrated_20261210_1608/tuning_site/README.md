# 기존 주행본을 보존하는 사이트 연결 준비

이 폴더는 기존 젯슨 사이트의 로컬 보관본에서 분리한 사이트 코드다. 원래 주행본·사이트 파일을 덮어쓰지 않고 별도 사이트 디렉터리를 만든다. **현재 젯슨이 꺼져 있으므로 실제 설치·ROS 연결·사이트 전환은 완료되지 않았다.**

준비한 변경은 다음과 같다.

- 기존 `code_versions.json`의 모든 주행본과 현재 `selected_code_version.json` 선택을 보존하고 `1205 2단계 경로 예측 · 실차 테스트`를 추가한다. 루트 `DRIVING_VERSIONS.json`은 GitHub용 목록이며, 실제 사이트 등록은 이 별도 작업이 필요하다.
- 선택하면 `/corner_trial/multistage_trial` 노드의 파라미터를 본다. 기존 버전으로 돌아가면 기존 `/corner_trial/gap_follow`로 돌아간다. 선택만으로 주행기를 시작하지 않는다.
- 운행 중·시작/종료 중·다른 주행기가 하드웨어를 사용 중일 때 전환을 거부한다. 새 주행본의 빌드와 설치 모듈 해시가 확인돼야 등록한다.
- 새 버전은 자율 출력 상한·공통 gate·코너 상한·20도 이내 조향·원호 거리·차체 여유 등을 별도 항목으로 조절한다. 적용 시 기존 실차 어댑터가 정지/재무장을 요구한다.
- 새 버전의 프리셋은 `profiles/ros/multistage`에 따로 저장해 기존 프리셋과 이름이 같아도 덮어쓰지 않는다. 새 버전의 코너 설정은 새 `multistage_drive.yaml`만 변경한다.

## 젯슨이 켜진 뒤 준비

실제 장치의 사이트 실행 경로와 현재 registry를 먼저 확인한다. 로컬 보관본에서 마지막으로 확인한 경로는 `~/codex_1204_unified_ws_20261204/code_versions.json`이다. 현재 장치의 파일·사이트 코드가 그 뒤 변경됐으면 실제 내용을 비교한 뒤 연결해야 한다.

GitHub에서 받은 `1205_2단계_경로예측` 폴더에서 다음을 실행한다.

```bash
bash prepare_site.sh
# 현재 registry나 새 사이트 경로가 다를 때:
# bash prepare_site.sh /실제/기존/code_versions.json /별도/새사이트경로
```

이 스크립트는 기존 하드웨어 사용 여부를 검사하고 새 gap_follow만 빌드한다. 새 사이트는 기본 `~/codex_1205_tuning_site_20261205`에 복사한다. 기존 코드·registry·현재 선택 파일은 읽기만 하며, 새 사이트에도 현재 선택을 그대로 기록한다. 기존 경로와 겹치거나 새 사이트 디렉터리가 이미 있으면 덮어쓰지 않고 중단한다. 새 사이트의 `deployment_receipt.json`에서 보존한 ID와 현재 선택을 확인할 수 있다. 사이트나 주행기는 자동으로 시작하지 않는다.

## 사이트 연결 확인과 전환

기존 사이트 서버의 실제 실행 프로세스/세션부터 확인한다. 기존 주행 프로그램을 임의로 종료하거나 같은 포트의 프로세스를 일괄 종료하지 않는다. 새 사이트를 잠깐 다른 포트에서 읽어 확인할 수 있다.

```bash
bash ~/codex_1205_tuning_site_20261205/run_site.sh --port 8767
```

정상 등록·기존 선택 보존을 확인한 뒤, 기존 사이트 서버만 종료하고 새 사이트를8765에서 실행하면 기존 localhost SSH 포워딩 주소를 유지할 수 있다. 두 사이트를 동시에 조작하지 않는다. 기존 사이트 실행 파일은 그대로 남아 복귀할 수 있다. 사이트를 켜는 것은 주행기를 켜는 동작이 아니며, 실제 주행은 사이트의 실행 버튼과 RB를 별도로 사용한다.

```bash
bash ~/codex_1205_tuning_site_20261205/run_site.sh --port 8765
```

사이트는 localhost에만 바인딩한다. 기존과 같은 SSH 포워딩을 사용한다. 이 문서의 명령은 젯슨의 전원이 켜진 뒤 사용할 준비 절차이며, 현재 장치에 실행한 결과가 아니다.

## 로컬 검증

```bash
cd site_integration
PYTHONPATH=. python3 -m unittest discover -s tests -v
```

30개 검사에서 기존 동작 회귀, HTTP 버전 전환과 대상 노드 변경, 주행 중 거부, 프리셋 이름 충돌 방지, 기존 registry/선택 보존, 빌드 전 등록 거부를 확인했다. 임시 디렉터리·가짜 설치 파일·ROS 모형을 사용한 검사이며 실제 ROS 빌드나 젯슨 배포 증거가 아니다. 차량 코드는 이 사이트 변경으로 수정하지 않는다.


## Battery display (2026-12-05)
Read-only VESC voltage and approximate 3S/5250mAh percent are shown in the battery panel. Live readings use /sensors/core; when stopped the explicit read button sends COMM_GET_VALUES(4) only, serialized with runtime start/stop. ROS readings expire after2s; idle reads after30s. Full VESC reference12.7V was confirmed by the user. Percent is a rough voltage index between10.5V and12.7V, not a remaining-capacity measurement or a motor cutoff setting. No driving code, selected version or VESC settings were changed.

"""Create a NEW site's registry from the live registry. Never edit old workspaces."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import tempfile

VERSION_ID='multistage_1205'

def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def assert_isolated(versions,new_workspace,site_root):
    new_workspace=Path(new_workspace).resolve();site_root=Path(site_root).resolve()
    for entry in versions.values():
        protected=Path(entry['root']).resolve()
        for destination in (new_workspace,site_root):
            if destination==protected or protected in destination.parents or destination in protected.parents:
                raise ValueError('기존 주행본과 겹치는 설치 경로입니다.')
    if new_workspace==site_root or new_workspace in site_root.parents or site_root in new_workspace.parents:
        raise ValueError('새 주행본과 새 사이트는 별도 경로여야 합니다.')

def atomic_json(path,value):
    path.parent.mkdir(parents=True,exist_ok=True)
    fd,temp=tempfile.mkstemp(dir=path.parent,prefix='.prepare_')
    try:
        with os.fdopen(fd,'w') as stream:
            json.dump(value,stream,ensure_ascii=False,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
        os.replace(temp,path)
    finally:
        if os.path.exists(temp):os.unlink(temp)

def prepare(current_registry,new_workspace,site_root,default_version='unified'):
    current_registry=Path(current_registry).resolve();new_workspace=Path(new_workspace).resolve();site_root=Path(site_root).resolve()
    old_raw=current_registry.read_bytes();old=json.loads(old_raw)
    versions=old['versions']
    if not isinstance(versions,dict) or not versions:raise ValueError('기존 사이트 버전 목록이 없습니다.')
    if VERSION_ID in versions:raise ValueError('새 버전 ID가 이미 있습니다. 기존 목록을 덮어쓰지 않습니다.')
    assert_isolated(versions,new_workspace,site_root)
    if (site_root/'code_versions.json').exists() or (site_root/'selected_code_version.json').exists():
        raise ValueError('새 사이트에 이미 선택/등록 상태가 있습니다. 덮어쓰지 않습니다.')
    if not (site_root/'lidar_tuning/server.py').is_file():raise ValueError('새 사이트 코드 복사부터 완료해야 합니다.')
    selection=current_registry.with_name('selected_code_version.json')
    selection_raw=selection.read_bytes() if selection.exists() else None
    selected=json.loads(selection_raw)['version_id'] if selection_raw else default_version
    if selected not in versions:raise ValueError('기존 선택 버전을 확인할 수 없습니다.')
    source=new_workspace/'src/gap_follow/gap_follow'
    frozen=json.loads((new_workspace/'FROZEN_PLANNER.json').read_text())
    for name,expected in frozen['source_hashes'].items():
        if digest(source/name)!=expected:raise ValueError('선정 계획기 불일치: '+name)
    installed=list((new_workspace/'install/gap_follow/lib').glob('python*/site-packages/gap_follow'))
    if len(installed)!=1:raise ValueError('새 주행본의 colcon 빌드가 필요합니다.')
    files={}
    for path in sorted(source.glob('*.py')):
        counterpart=installed[0]/path.name
        if not counterpart.is_file() or digest(counterpart)!=digest(path):raise ValueError('설치 모듈 불일치: '+path.name)
        for file in (path,counterpart):
            if new_workspace not in file.resolve().parents:raise ValueError('설치 모듈이 다른 워크스페이스를 가리킵니다.')
            files[str(file.relative_to(new_workspace))]=digest(file)
    required=['run_lidar_auto.sh','stop_trial_drive.py','stop_trial_drive.sh','lidar_auto_launch.py',
        'manual_launch.py','manual_drive_guard.py','trial_deadman_gate.py','trial_deadman_logic.py',
        'check_hardware_idle.py','record_drive.py','verify_frozen_sources.py',
        'install/gap_follow/lib/gap_follow/multistage_node']
    for name in required:
        path=new_workspace/name
        if not path.is_file():raise ValueError('새 실행 파일이 없습니다: '+name)
        files[name]=digest(path)
    entry=dict(root=str(new_workspace),label='1205 2단계 경로 예측 · 실차 테스트',
        description='20도 회피·복귀 원호 검사 · 기본1m/s · 실차 검증 전',
        kind='multistage',target_node='/corner_trial/multistage_trial',hashes=files)
    merged=json.loads(old_raw);merged['versions'][VERSION_ID]=entry
    site_root.mkdir(parents=True,exist_ok=True)
    old_profiles=current_registry.parent/'profiles'
    if old_profiles.is_dir() and not (site_root/'profiles').exists():shutil.copytree(old_profiles,site_root/'profiles')
    atomic_json(site_root/'code_versions.json',merged)
    atomic_json(site_root/'selected_code_version.json',{'version_id':selected})
    atomic_json(site_root/'SITE_CONFIG.json',dict(runtime_root=versions[selected]['root'],default_version=selected))
    assert current_registry.read_bytes()==old_raw
    assert (selection.read_bytes() if selection.exists() else None)==selection_raw
    receipt=dict(existing_ids_preserved=list(versions),selected_version_preserved=selected,new_version=VERSION_ID,
        old_registry_sha256=hashlib.sha256(old_raw).hexdigest(),old_registry_modified=False,
        old_selection_modified=False,vehicle_started=False,site_started=False)
    atomic_json(site_root/'deployment_receipt.json',receipt)
    return receipt

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--current-registry',required=True);p.add_argument('--new-workspace',required=True)
    p.add_argument('--site-root',required=True);p.add_argument('--default-version',default='unified')
    a=p.parse_args();print(json.dumps(prepare(a.current_registry,a.new_workspace,a.site_root,a.default_version),ensure_ascii=False,indent=2))

if __name__=='__main__':main()

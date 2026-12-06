"""Per-version field verification checklist stored as local JSON (never touches vehicle)."""
from datetime import datetime, timezone
import json
import os
from pathlib import Path
import tempfile
import threading

VALID_STATUSES = ("pending", "testing", "passed", "rejected")

VERSION_GUIDES = {
    "latest_v2_reverse": {
        "order": 1,
        "tier": "1순위 추천",
        "tier_tone": "recommended",
        "summary": "V2 안정화 + 직진 방향 기억 해제(0.3s) + 보수적 후진 복구(기본 OFF) + 휠베이스 0.33m 통일",
        "tags": ["Gap Follow V2", "직진 해제 0.3s", "후진 복구(기본 OFF)", "휠베이스 0.33m"],
        "checks": [
            {"id": "bench", "text": "바퀴 띄운 상태 LB(수동) / RB(자율) 정지 확인"},
            {"id": "low_speed", "text": "저속(1.8~2.0 m/s) 1바퀴 — 코너 밀림·직선 흔들림 확인"},
            {"id": "full_bag", "text": "원래 속도(3.5 m/s) 주행 + 비교용 bag 녹화"},
            {"id": "reverse_opt", "text": "(선택) 뒤가 빈 공간에서 후진 복구 단독 테스트"},
        ],
    },
    "original": {
        "order": 2,
        "tier": "기준선 · 검증됨",
        "tier_tone": "baseline",
        "summary": "12/4 실차에서 잘 달렸던 원본(1204_2305_개야무짐). 비교 및 즉시 롤백용",
        "tags": ["기본 Gap Follow", "12/4 실차 검증", "롤백 기준선"],
        "checks": [
            {"id": "bench", "text": "바퀴 띄운 상태 LB(수동) / RB(자율) 정지 확인"},
            {"id": "baseline_run", "text": "오늘 트랙 배치에서 기준선 주행 감각 확인"},
            {"id": "compare", "text": "다른 버전과 직선 출렁임·코너 안정성 비교"},
        ],
    },
    "unified": {
        "order": 3,
        "tier": "2순위 대안",
        "tier_tone": "alt",
        "summary": "어제 V2 + 좁은 대체 후보(0.31m 미만) + 틈 소실 시 직전 조향 유지 (직진 해제·후진 없음)",
        "tags": ["Gap Follow V2+A", "좁은 틈 fallback", "틈 소실 방향 유지"],
        "checks": [
            {"id": "bench", "text": "바퀴 띄운 상태 LB(수동) / RB(자율) 정지 확인"},
            {"id": "narrow_gap", "text": "좁은 장애물 구간에서 틈 끊김 없이 통과 확인"},
            {"id": "stability", "text": "직선·코너 조향 안정성 및 bag 녹화 확인"},
        ],
    },
    "multistage_1205": {
        "order": 4,
        "tier": "별도 실험",
        "tier_tone": "experimental",
        "summary": "3m 앞까지 회피→복귀 원호를 차체 사각형과 충돌 검사하는 경로 예측형 (기본 1.0 m/s)",
        "tags": ["2단계 원호 예측", "기본 1.0 m/s", "경로 없으면 정지"],
        "checks": [
            {"id": "bench", "text": "바퀴 띄운 상태 LB/RB 및 /odom·서보 피드백 확인"},
            {"id": "slow_run", "text": "기본 1.0 m/s 저속 주행 — 불필요한 정지 여부 확인"},
            {"id": "corner_line", "text": "장애물 회피 후 복귀 라인·벽 여유 거리 확인"},
        ],
    },
    "candidate_v1": {
        "order": 5,
        "tier": "구버전",
        "tier_tone": "legacy",
        "summary": "좁은 대체 후보 + 방향 유지(V2 안정화 없음). 통합본(unified)에 이미 흡수됨",
        "tags": ["구버전 A", "unified에 흡수됨"],
        "checks": [
            {"id": "needed", "text": "unified 대신 굳이 단독 비교가 필요할 때만 테스트"},
        ],
    },
}

DEFAULT_CHECKS = [
    {"id": "bench", "text": "바퀴 띄운 상태 LB(수동) / RB(자율) 정지 확인"},
    {"id": "low_speed", "text": "저속 적응 주행 — 조향 반응·안정성 확인"},
    {"id": "full_bag", "text": "정상 속도 주행 + bag 녹화 완료"},
]


class ChecklistStore:
    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.RLock()

    def _read(self):
        if not self.path.is_file():
            return {}
        try:
            raw = json.loads(self.path.read_text(encoding="utf-8"))
            return raw if isinstance(raw, dict) else {}
        except (OSError, ValueError):
            return {}

    def _write(self, data):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(dir=self.path.parent, prefix=".checklist_")
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump(data, stream, ensure_ascii=False, indent=2)
                stream.write("\n")
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(tmp, self.path)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    def state(self, runtime_versions=None):
        with self.lock:
            saved = self._read()
            if runtime_versions:
                version_list = list(runtime_versions)
            else:
                version_list = [
                    {"id": vid, "label": vid, "description": "", "ready": True}
                    for vid in VERSION_GUIDES
                ]
            items = []
            for entry in version_list:
                vid = entry["id"]
                guide = VERSION_GUIDES.get(vid, {})
                checks = guide.get("checks", DEFAULT_CHECKS)
                valid_check_ids = {c["id"] for c in checks}
                rec = saved.get(vid, {}) if isinstance(saved.get(vid), dict) else {}
                status = rec.get("status") if rec.get("status") in VALID_STATUSES else "pending"
                checked = [cid for cid in rec.get("checked", []) if cid in valid_check_ids]
                note = rec.get("note", "") if isinstance(rec.get("note"), str) else ""
                items.append({
                    "id": vid,
                    "label": entry.get("label", vid),
                    "description": entry.get("description", ""),
                    "ready": bool(entry.get("ready", True)),
                    "order": guide.get("order", 99),
                    "tier": guide.get("tier", "등록 버전"),
                    "tier_tone": guide.get("tier_tone", "alt"),
                    "summary": guide.get("summary") or entry.get("description", ""),
                    "tags": guide.get("tags", []),
                    "checks": checks,
                    "status": status,
                    "checked": checked,
                    "note": note,
                    "updated_at": rec.get("updated_at", ""),
                })
            items.sort(key=lambda item: (item["order"], item["id"]))
            return {
                "items": items,
                "summary": {
                    "total": len(items),
                    "passed": sum(1 for i in items if i["status"] == "passed"),
                    "testing": sum(1 for i in items if i["status"] == "testing"),
                    "rejected": sum(1 for i in items if i["status"] == "rejected"),
                },
            }

    def update(self, payload, runtime_versions=None):
        if not isinstance(payload, dict):
            raise ValueError("잘못된 체크리스트 요청입니다.")
        vid = payload.get("version_id")
        if not isinstance(vid, str) or not vid.strip() or len(vid) > 64:
            raise ValueError("버전 ID가 올바르지 않습니다.")
        if runtime_versions is not None:
            known = {v["id"] for v in runtime_versions}
            if vid not in known:
                raise ValueError("등록되지 않은 코드 버전입니다.")
        with self.lock:
            saved = self._read()
            rec = dict(saved.get(vid, {})) if isinstance(saved.get(vid), dict) else {}
            if "status" in payload:
                status = payload["status"]
                if status not in VALID_STATUSES:
                    raise ValueError("지원하지 않는 검증 상태입니다.")
                rec["status"] = status
            if "checked" in payload:
                checked = payload["checked"]
                if not isinstance(checked, list) or not all(isinstance(c, str) and len(c) <= 64 for c in checked):
                    raise ValueError("체크 항목 형식이 올바르지 않습니다.")
                guide = VERSION_GUIDES.get(vid, {})
                valid_ids = {c["id"] for c in guide.get("checks", DEFAULT_CHECKS)}
                rec["checked"] = [c for c in dict.fromkeys(checked) if c in valid_ids]
            if "note" in payload:
                note = payload["note"]
                if not isinstance(note, str):
                    raise ValueError("메모 형식이 올바르지 않습니다.")
                rec["note"] = note.strip()[:200]
            rec["updated_at"] = datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
            saved[vid] = rec
            self._write(saved)
            return self.state(runtime_versions)

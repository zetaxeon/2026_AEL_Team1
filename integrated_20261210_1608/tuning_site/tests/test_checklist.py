import json
import threading
import unittest
from pathlib import Path
import tempfile
from urllib.request import Request, urlopen

from lidar_tuning.backend import DemoBackend
from lidar_tuning.checklist import ChecklistStore
from lidar_tuning.server import Console, make_server


class ChecklistTests(unittest.TestCase):
    def test_store_roundtrip_and_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            store = ChecklistStore(Path(tmp) / "version_checklist.json")
            versions = [
                {"id": "original", "label": "1204 원본", "description": "", "ready": True},
                {"id": "latest_v2_reverse", "label": "1205 최신", "description": "", "ready": True},
            ]
            initial = store.state(versions)
            self.assertEqual([i["id"] for i in initial["items"]], ["latest_v2_reverse", "original"])
            self.assertEqual(initial["summary"]["passed"], 0)

            updated = store.update(
                {"version_id": "latest_v2_reverse", "status": "passed", "checked": ["bench", "low_speed", "invalid_id"], "note": "  직선 매우 안정  "},
                versions,
            )
            latest = next(i for i in updated["items"] if i["id"] == "latest_v2_reverse")
            self.assertEqual(latest["status"], "passed")
            self.assertEqual(latest["checked"], ["bench", "low_speed"])
            self.assertEqual(latest["note"], "직선 매우 안정")
            self.assertEqual(updated["summary"]["passed"], 1)

            with self.assertRaises(ValueError):
                store.update({"version_id": "unknown_ver", "status": "passed"}, versions)
            with self.assertRaises(ValueError):
                store.update({"version_id": "original", "status": "bogus"}, versions)

    def test_http_checklist_endpoints(self):
        with tempfile.TemporaryDirectory() as tmp:
            console = Console(DemoBackend(), tmp)
            server = make_server(console, port=0)
            port = server.server_port
            t = threading.Thread(target=server.serve_forever, daemon=True)
            t.start()
            try:
                base = f"http://127.0.0.1:{port}"
                with urlopen(f"{base}/api/checklist") as resp:
                    self.assertEqual(resp.status, 200)
                    data = json.loads(resp.read())
                    self.assertGreaterEqual(len(data["items"]), 5)

                body = json.dumps({"version_id": "original", "status": "testing", "checked": ["bench"], "note": "확인 중"}).encode()
                req = Request(
                    f"{base}/api/checklist",
                    data=body,
                    method="POST",
                    headers={"Content-Type": "application/json", "Origin": base},
                )
                with urlopen(req) as resp:
                    self.assertEqual(resp.status, 200)
                    data = json.loads(resp.read())
                    orig = next(i for i in data["items"] if i["id"] == "original")
                    self.assertEqual(orig["status"], "testing")
                    self.assertEqual(orig["checked"], ["bench"])
                    self.assertEqual(orig["note"], "확인 중")
            finally:
                server.shutdown()
                server.server_close()


if __name__ == "__main__":
    unittest.main()

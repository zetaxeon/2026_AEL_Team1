"""Verify the exact selected simulation planner, without importing ROS."""
import hashlib
import json
from pathlib import Path

root=Path(__file__).resolve().parent
manifest=json.loads((root/'FROZEN_PLANNER.json').read_text())
for name,sha in manifest['source_hashes'].items():
    actual=hashlib.sha256((root/'src/gap_follow/gap_follow'/name).read_bytes()).hexdigest()
    if actual!=sha:raise SystemExit('Changed frozen planner: '+name)
print('Frozen planner hashes match simulation-selected 388e980 candidate')

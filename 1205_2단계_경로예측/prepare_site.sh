#!/usr/bin/env bash
# Target-side preparation only. Does not launch a UI or a vehicle.
set -e
trial_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
current_registry="${1:-$HOME/codex_1204_unified_ws_20261204/code_versions.json}"
site_root="${2:-$HOME/codex_1205_tuning_site_20261205}"
if [[ $# -gt 2 ]]; then echo 'Usage: bash prepare_site.sh [current-registry.json] [new-site-directory]' >&2; exit 2; fi
python3 - "$trial_root" "$current_registry" "$site_root" <<'PY'
import json,sys
from pathlib import Path
root,registry,site=map(Path,sys.argv[1:])
sys.path.insert(0,str(root/'site_integration'))
from register_version import assert_isolated
data=json.loads(registry.read_text())
assert_isolated(data['versions'],root,site)
if site.exists():raise SystemExit('Site directory already exists; it was not overwritten')
PY
python3 "$trial_root/check_hardware_idle.py"
bash "$trial_root/build_trial.sh"
cp -a -- "$trial_root/site_integration" "$site_root"
python3 "$site_root/register_version.py" --current-registry "$current_registry" \
  --new-workspace "$trial_root" --site-root "$site_root"
echo "Prepared $site_root. Current selection preserved; no site or vehicle was started."

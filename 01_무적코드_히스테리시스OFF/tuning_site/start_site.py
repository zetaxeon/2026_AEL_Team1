"""Start only the new localhost website; never starts a vehicle on its own."""
import argparse
import json
from pathlib import Path
import sys

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--port',type=int,default=8765);a=p.parse_args()
    root=Path(__file__).resolve().parent
    settings=json.loads((root/'SITE_CONFIG.json').read_text())
    from lidar_tuning.server import main as serve
    sys.argv=['lidar_tuning_ui','--runtime-root',settings['runtime_root'],
        '--version-registry',str(root/'code_versions.json'),'--default-version',settings['default_version'],
        '--profiles-dir',str(root/'profiles'),'--odom-topic','/odom','--joy-topic','/joy','--port',str(a.port)]
    serve()

if __name__=='__main__':main()

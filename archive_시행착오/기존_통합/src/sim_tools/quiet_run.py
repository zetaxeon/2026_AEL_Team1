#!/usr/bin/env python3
"""Run one verification at low priority with a bounded CPU duty cycle."""
import os
import signal
import subprocess
import sys
import time
if len(sys.argv)<2:
    raise SystemExit('usage: quiet_run.py COMMAND [ARGS...]')
os.nice(15)
env=dict(os.environ,OMP_NUM_THREADS='1',OPENBLAS_NUM_THREADS='1',MKL_NUM_THREADS='1',NUMBA_NUM_THREADS='1')
p=subprocess.Popen(sys.argv[1:],env=env,start_new_session=True)
try:
    while p.poll() is None:
        time.sleep(.16)
        if p.poll() is not None:break
        os.killpg(p.pid,signal.SIGSTOP)
        time.sleep(.08)
        os.killpg(p.pid,signal.SIGCONT)
    raise SystemExit(p.wait())
finally:
    if p.poll() is None:
        os.killpg(p.pid,signal.SIGCONT)
        os.killpg(p.pid,signal.SIGTERM)
        p.wait()

#!/usr/bin/env python3
"""Restart the pinned local PC Service after its active device disappeared."""
import os
from pathlib import Path
import signal
import subprocess
import time

ROOT = Path(__file__).resolve().parents[2]
SERVICE = (ROOT / "toolchains/pico/releases/v1.0.0-ubuntu24.04-amd64/opt/apps/roboticsservice/RoboticsServiceProcess").resolve()


def processes():
    found = []
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal():
            continue
        try:
            if (path / 'exe').resolve() == SERVICE:
                ticks = (path / 'stat').read_text().rsplit(')', 1)[1].split()[19]
                found.append((int(path.name), ticks))
        except (OSError, IndexError):
            continue
    return found


def main():
    existing = processes()
    if len(existing) > 1:
        raise RuntimeError('multiple PC Service processes require diagnosis')
    for pid, ticks in existing:
        path = Path('/proc') / str(pid)
        if (path / 'exe').resolve() != SERVICE or (path / 'stat').read_text().rsplit(')', 1)[1].split()[19] != ticks:
            raise RuntimeError('PC Service process identity changed')
        os.kill(pid, signal.SIGTERM)
    for _ in range(100):
        if not any(item in existing for item in processes()):
            break
        time.sleep(.1)
    else:
        raise RuntimeError('PC Service did not exit gracefully')
    time.sleep(1)
    if not processes():
        subprocess.Popen(['bash', str(ROOT / 'scripts/pico/run-pc-service.sh')],
                         stdin=subprocess.DEVNULL, start_new_session=True)
    print('PC Service connection state rebuilt', flush=True)


if __name__ == '__main__':
    main()

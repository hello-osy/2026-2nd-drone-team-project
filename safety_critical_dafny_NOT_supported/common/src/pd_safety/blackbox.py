"""JSON-lines black box. One file per process run, flushed on every line."""
import json
import os
import time
from datetime import datetime
from pathlib import Path


class Blackbox:
    def __init__(self, logs_dir, name):
        stamp = datetime.now().strftime('%Y%m%d-%H%M%S')
        self.path = Path(logs_dir) / f'{stamp}-{name}.jsonl'
        self.f = self.path.open('a', buffering=1)
        self.write('open', pid=os.getpid())

    def write(self, kind, **data):
        line = {'wall': datetime.now().isoformat(timespec='milliseconds'),
                'mono': round(time.monotonic(), 3), 'kind': kind, **data}
        self.f.write(json.dumps(line, default=str) + '\n')

    def close(self):
        self.write('close')
        self.f.close()


def write_pid(logs_dir, role):
    path = Path(logs_dir) / f'{role}.pid'
    path.write_text(str(os.getpid()))
    return path


def read_pid(logs_dir, role):
    try:
        pid = int((Path(logs_dir) / f'{role}.pid').read_text())
        os.kill(pid, 0)
    except (OSError, ValueError):
        return None
    # os.kill(pid, 0) also succeeds for a zombie (exited, parent has not reaped it yet), e.g. a
    # mission that exited after a latch under a background shell. Treat that as not running.
    try:
        stat = Path(f'/proc/{pid}/stat').read_text()
        if stat[stat.rindex(')') + 2] == 'Z':
            return None
    except (OSError, ValueError, IndexError):
        pass                                  # no /proc (not Linux): trust os.kill
    return pid

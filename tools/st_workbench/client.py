"""A local ST runner session. The Tk thread never waits for VM output."""

import json
import os
import queue
import subprocess
import tempfile
import threading
from pathlib import Path


class Runner:
    def __init__(self, executable, source):
        self.replies = queue.SimpleQueue()
        self.temp = tempfile.TemporaryDirectory(prefix="plcopen-st-")
        try:
            path = Path(self.temp.name) / "program.st"
            path.write_bytes(source.encode("utf-8"))
            self.process = subprocess.Popen(
                [str(executable), str(path)], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL, text=True, encoding="utf-8", bufsize=1,
                creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0,
            )
        except OSError:
            self.temp.cleanup()
            raise
        threading.Thread(target=self._read, name="st-runner-output").start()

    def _read(self):
        try:
            for line in self.process.stdout:
                reply = json.loads(line)
                if not isinstance(reply, dict) or "ok" not in reply:
                    raise ValueError("运行器返回了无效的会话状态")
                self.replies.put(reply)
        except (OSError, ValueError) as exc:
            self.replies.put({"ok": False, "state": "fault", "diagnostics": [{"message": str(exc)}]})
        finally:
            if self.process.poll() is None:
                self.process.kill()
            self.process.wait()
            self.process.stdout.close()
            self.process.stdin.close()
            self.temp.cleanup()
            self.replies.put(None)

    def send(self, command):
        self.process.stdin.write(command + "\n")
        self.process.stdin.flush()

    def close(self):
        if self.process.poll() is None:
            self.process.kill()

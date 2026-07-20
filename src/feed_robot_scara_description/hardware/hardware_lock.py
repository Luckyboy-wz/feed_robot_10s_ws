"""
Small PID lock files for exclusive CAN and RS485 ownership.
"""

from __future__ import annotations

import atexit
import os
from pathlib import Path
import re

from hardware_errors import HardwareError


class DeviceLock:
    """
    Exclusive lock which is safe across bridge processes.

    It is deliberately acquired only immediately before a real device is
    opened.  Plan-only and mock executions own no physical resource.
    """

    def __init__(self, path: str | Path, owner: str):
        self.path = Path(path)
        self.owner = owner
        self._held = False

    def acquire(self) -> None:
        # A bridge may be killed by a terminal/ROS shutdown before Python's
        # atexit callback removes its lock.  Reclaim only a well-formed lock
        # whose recorded PID is definitely gone; malformed, permission-denied,
        # or live-owner locks remain fail-closed.
        for _attempt in range(2):
            try:
                fd = os.open(self.path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o644)
                break
            except FileExistsError as exc:
                try:
                    held_by = self.path.read_text(encoding="utf-8").strip()
                except OSError:
                    held_by = "unknown owner"
                match = re.search(r"(?:^|\s)pid=(\d+)(?:\s|$)", held_by)
                stale_pid = int(match.group(1)) if match else None
                if stale_pid is not None and not self._pid_is_alive(stale_pid):
                    try:
                        self.path.unlink()
                    except FileNotFoundError:
                        pass
                    except OSError as unlink_exc:
                        raise HardwareError(
                            "DEVICE_LOCKED", f"{self.path}: unable to reclaim {held_by}"
                        ) from unlink_exc
                    continue
                raise HardwareError("DEVICE_LOCKED", f"{self.path}: {held_by}") from exc
        else:
            raise HardwareError("DEVICE_LOCKED", f"{self.path}: lock acquisition race")
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            stream.write(f"pid={os.getpid()} owner={self.owner}\n")
        self._held = True
        atexit.register(self.release)

    @staticmethod
    def _pid_is_alive(pid: int) -> bool:
        if pid <= 0:
            return True
        try:
            os.kill(pid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return True

    def release(self) -> None:
        if self._held:
            try:
                self.path.unlink(missing_ok=True)
            finally:
                self._held = False

    def __enter__(self):
        self.acquire()
        return self

    def __exit__(self, *_unused):
        self.release()

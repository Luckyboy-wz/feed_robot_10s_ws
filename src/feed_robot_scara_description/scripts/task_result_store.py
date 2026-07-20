#!/usr/bin/python3
"""Safe JSON persistence for online single-station task results."""

from __future__ import annotations

import json
from pathlib import Path
import time
import uuid


class TaskResultStore:
    """Store one immutable result JSON file per task execution."""

    def __init__(self, directory: Path | str):
        self.directory = Path(directory).expanduser()

    def new_run_id(self) -> str:
        return f"{time.time_ns()}_{uuid.uuid4().hex[:12]}"

    def write(self, payload: dict) -> Path:
        self.directory.mkdir(parents=True, exist_ok=True)
        run_id = str(payload["run_id"])
        destination = self.directory / f"{run_id}.json"
        if destination.exists():
            raise RuntimeError(f"RESULT_PATH_COLLISION path={destination}")
        temporary = self.directory / f".{run_id}.{uuid.uuid4().hex}.tmp"
        try:
            temporary.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2, sort_keys=True) + "\n",
                encoding="utf-8",
            )
            temporary.replace(destination)
        finally:
            if temporary.exists():
                temporary.unlink()
        return destination

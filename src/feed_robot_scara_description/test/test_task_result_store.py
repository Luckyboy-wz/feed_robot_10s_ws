from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).parents[1] / "scripts"))
from task_result_store import TaskResultStore  # noqa: E402


def test_result_store_creates_unique_immutable_json(tmp_path):
    store = TaskResultStore(tmp_path / "nested" / "results")
    first = store.write({"run_id": "run_a", "success": True})
    second = store.write({"run_id": "run_b", "success": False})
    assert first.exists()
    assert second.exists()
    assert '"run_a"' in first.read_text(encoding="utf-8")
    with pytest.raises(RuntimeError, match="RESULT_PATH_COLLISION"):
        store.write({"run_id": "run_a", "success": False})

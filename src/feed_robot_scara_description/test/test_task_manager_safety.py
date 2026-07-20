from pathlib import Path
import json
import sys
import threading

from control_msgs.action import FollowJointTrajectory
from std_msgs.msg import String

SCRIPTS = Path(__file__).parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))

from station_task_manager import StationTaskManager  # noqa: E402
from upper_arm1_hardware_bridge import UpperArm1HardwareBridge  # noqa: E402


class FakeGoalHandle:
    def __init__(self, *, cancel_requested=False):
        self.is_cancel_requested = cancel_requested
        self.transitions = []

    def succeed(self):
        self.transitions.append("succeed")

    def canceled(self):
        self.transitions.append("canceled")

    def abort(self):
        self.transitions.append("abort")


def test_bridge_local_stop_aborts_an_executing_action_instead_of_invalid_cancel():
    goal = FakeGoalHandle(cancel_requested=False)

    result = UpperArm1HardwareBridge._result(goal, False, "CANCELED: operator stop")

    assert goal.transitions == ["abort"]
    assert result.error_code == FollowJointTrajectory.Result.INVALID_GOAL
    assert result.error_string == "CANCELED: operator stop"


def test_client_requested_cancel_uses_the_ros_action_cancel_transition():
    goal = FakeGoalHandle(cancel_requested=True)

    UpperArm1HardwareBridge._result(goal, False, "CANCELED: requested by manager")

    assert goal.transitions == ["canceled"]


class BareGateWatch:
    def __init__(self, *, expected_disarm=False):
        self.backend = "hardware"
        self._lock = threading.Lock()
        self._hardware_status = {"hardware_motion_enabled": True}
        self._hardware_gate_watch_armed = True
        self._expected_motion_gate_disarm = expected_disarm
        self.cancellations = []

    def _request_task_cancel(self, detail):
        self.cancellations.append(detail)


def status_message(motion_enabled):
    message = String()
    message.data = json.dumps({"hardware_motion_enabled": motion_enabled})
    return message


def test_gate_close_cancels_task_even_when_no_action_is_active():
    manager = BareGateWatch()

    StationTaskManager._on_hardware_status(manager, status_message(False))

    assert manager.cancellations == [
        "hardware motion gate closed; task cancellation requested"
    ]


def test_expected_terminal_disarm_does_not_cancel_a_successful_task():
    manager = BareGateWatch(expected_disarm=True)

    StationTaskManager._on_hardware_status(manager, status_message(False))

    assert manager.cancellations == []


def test_queued_prearm_gate_status_does_not_cancel_a_new_task():
    manager = BareGateWatch()
    manager._hardware_gate_watch_not_before = float("inf")

    StationTaskManager._on_hardware_status(manager, status_message(False))

    assert manager.cancellations == []

from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import SimpleNamespace

import pytest


SCRIPT_PATH = Path(__file__).parents[1] / "scripts" / "execute_saved_trajectory.py"
SPEC = spec_from_file_location("execute_saved_trajectory", SCRIPT_PATH)
MODULE = module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)

DRIVER_PATH = Path(__file__).parents[1] / "scripts" / "rs04_usbcan_serial_driver.py"
DRIVER_SPEC = spec_from_file_location("rs04_usbcan_serial_driver", DRIVER_PATH)
DRIVER_MODULE = module_from_spec(DRIVER_SPEC)
DRIVER_SPEC.loader.exec_module(DRIVER_MODULE)


def make_executor(method="linear", speed_scale=0.5, rate=100.0):
    executor = MODULE.SavedTrajectoryExecutor.__new__(MODULE.SavedTrajectoryExecutor)
    executor.args = SimpleNamespace(
        hardware_interpolation_method=method,
        hardware_interpolation_rate=rate,
        speed_scale=speed_scale,
    )
    return executor


def trajectory_point(time_from_start, position, velocity=1.0):
    return {
        "time_from_start": time_from_start,
        "positions": [position],
        "velocities": [velocity],
    }


def sample_times(samples):
    return [float(point["time_from_start"]) for _, point in samples]


def assert_strictly_increasing(values):
    assert all(current > previous for previous, current in zip(values, values[1:]))


def test_piecewise_resampling_uses_one_uniform_segment_grid():
    executor = make_executor()
    points = [
        trajectory_point(0.0, 0.0),
        trajectory_point(0.103, 0.103),
        trajectory_point(0.207, 0.207),
    ]

    samples = executor.interpolate_hardware_points(points)
    times = sample_times(samples)

    assert times[:-1] == pytest.approx([index * 0.005 for index in range(42)])
    assert times[-1] == pytest.approx(0.207)
    assert all(abs(time_value - 0.103) > 1.0e-12 for time_value in times)
    assert_strictly_increasing(times)
    assert max(b - a for a, b in zip(times, times[1:])) <= 0.005 + 1.0e-12


@pytest.mark.parametrize("method", ["cubic", "quintic", "septic"])
def test_endpoint_smooth_resampling_does_not_duplicate_exact_endpoint(method):
    executor = make_executor(method=method)
    points = [
        trajectory_point(0.0, 0.0, 0.0),
        trajectory_point(0.2, 1.0, 0.0),
    ]

    times = sample_times(executor.interpolate_hardware_points(points))

    assert times == pytest.approx([index * 0.005 for index in range(41)])
    assert_strictly_increasing(times)


def test_endpoint_hold_does_not_duplicate_exact_endpoint():
    executor = make_executor()
    points = [trajectory_point(0.0, 0.0), trajectory_point(0.2, 1.0)]

    times = sample_times(executor.make_segment_endpoint_hold_points(points))

    assert times == pytest.approx([index * 0.005 for index in range(41)])
    assert_strictly_increasing(times)


def test_piecewise_resampling_rejects_duplicate_source_times():
    executor = make_executor()
    points = [
        trajectory_point(0.0, 0.0),
        trajectory_point(0.1, 0.1),
        trajectory_point(0.1, 0.2),
    ]

    with pytest.raises(RuntimeError, match="strictly increasing"):
        executor.interpolate_hardware_points(points)


def test_blocking_telemetry_is_deferred_while_csp_stream_is_active():
    guard_active = DRIVER_MODULE.Rs04UsbcanSerialDriver.telemetry_guard_active

    assert guard_active(10.0, 10.01, 0.05)
    assert not guard_active(10.0, 10.05, 0.05)
    assert not guard_active(None, 10.01, 0.05)
    assert not guard_active(10.0, 10.01, 0.0)

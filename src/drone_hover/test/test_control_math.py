import math

from drone_hover.hover_pid import HoldTimer, PID, rotate_world_to_body


def test_identity_and_yaw_rotation():
    assert rotate_world_to_body((1.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) == (1.0, 0.0, 0.0)
    out = rotate_world_to_body((0.0, 1.0, 0.0), (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)))
    assert abs(out[0] - 1.0) < 1e-9
    assert abs(out[1]) < 1e-9


def test_invalid_quaternion_rejected():
    try:
        rotate_world_to_body((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0))
    except ValueError:
        return
    raise AssertionError('zero quaternion should be invalid')


def test_pid_saturation_and_reset():
    pid = PID(2.0, 0.1, 0.2, 1.0, 0.5, 0.08)
    assert pid.step(10.0, 0.02) == 1.0
    assert abs(pid.integral) <= 0.5
    pid.reset()
    assert pid.integral == 0.0 and pid.previous_error is None


def test_hold_timer_resets_if_any_axis_leaves_tolerance():
    hold = HoldTimer(0.2)
    assert hold.update(1_000_000_000, [0.0, 0.0, 0.0]) == 0.0
    assert hold.update(6_000_000_000, [0.0, 0.0, 0.0]) == 5.0
    assert hold.update(7_000_000_000, [0.0, 0.21, 0.0]) == 0.0
    assert hold.update(20_000_000_000, [0.0, 0.0, 0.0]) == 0.0


def test_duplicate_dt_does_not_create_nonfinite_output():
    pid = PID(0.5, 0.0, 0.1, 1.0, 1.0, 0.08)
    first = pid.step(1.0, 0.0)
    same_stamp = pid.step(1.0, 0.0)
    assert math.isfinite(first) and math.isfinite(same_stamp)

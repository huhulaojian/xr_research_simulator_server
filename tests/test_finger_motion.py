"""Bound physical finger targets while leaving wrist protection upstream intact."""
import numpy as np
import pytest

from simulator_server.control.finger_motion import FingerMotionConfig, FingerTargetLimiter


@pytest.mark.parametrize("values", [None, {}, {"closing_velocity": 0, "opening_velocity": 6},
    {"closing_velocity": True, "opening_velocity": 6},
    {"closing_velocity": float("nan"), "opening_velocity": 6},
    {"closing_velocity": 3, "opening_velocity": -1},
    {"closing_velocity": 3, "opening_velocity": 6, "unexpected": 1}])
def test_invalid_motion_profile_is_rejected(values):
    with pytest.raises(ValueError):
        FingerMotionConfig.from_mapping(values)


def test_hands_move_independently_and_preserve_each_gestures_relative_motion():
    limiter = FingerTargetLimiter(FingerMotionConfig(3, 6), [[0, 1], [2, 3]], np.zeros(5))
    result = limiter.apply([1, .5, .2, .1, .8], .005)
    assert result == pytest.approx([.015, .0075, .015, .0075, .8])
    # A wrist target passes through unchanged; admission/tracking remain separate.
    for _ in range(100):
        result = limiter.apply([1, .5, .2, .1, .8], .005)
    assert result == pytest.approx([1, .5, .2, .1, .8])
    assert limiter.apply([0, 0, 0, 0, .7], .005) == pytest.approx([.97, .485, .17, .085, .7])


def test_reset_uses_measured_pose_and_does_not_replay_a_pre_stop_fist():
    limiter = FingerTargetLimiter(FingerMotionConfig(3, 6), [[0, 1]], [1, 1, .5])
    limiter.peak_torque = .8
    limiter.reset([.2, .1, .5])
    assert limiter.apply([0, 0, .6], .005) == pytest.approx([.17, .085, .6])
    assert limiter.peak_torque == 0


def test_target_limiter_does_not_mutate_the_command_or_invent_object_state():
    requested = np.array([1., .5, .7])
    initial = np.zeros(3)
    limiter = FingerTargetLimiter(FingerMotionConfig(3, 6), [[0, 1]], initial)
    limiter.apply(requested, .005)
    assert requested.tolist() == [1, .5, .7]
    assert initial.tolist() == [0, 0, 0]


def test_diagnostics_report_real_actuator_force_and_trial_peak():
    class Model:
        actuator_forcerange = np.array([[-1., 1.], [-1., 1.], [-300., 300.]])
    class Data:
        actuator_force = np.array([.4, -.8, 200.])
    limiter = FingerTargetLimiter(FingerMotionConfig(3, 6), [[0, 1]], np.zeros(3))
    first = limiter.diagnostics(Model(), Data())
    assert first["actuator_torque_limit_nm"] == 1
    assert first["peak_actuator_torque_nm"] == .8
    assert first["object_attachment"] is False
    Data.actuator_force = np.array([.1, -.2, 200.])
    assert limiter.diagnostics(Model(), Data())["peak_actuator_torque_nm"] == .8

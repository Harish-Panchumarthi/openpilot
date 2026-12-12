"""Low-speed "Turn Exceeds Steering Limit" warning.

Values come from a 2022 Santa Fe roundabout at ~13 mph: steering at 100% of its allowed torque,
asking for ~2 m/s^2 of turn and getting ~1-1.5, with the driver helping."""
import pytest

from openpilot.starpilot.lateral import low_speed_saturation as lss

DT = 0.01
ROUNDABOUT = {"active": True, "torque_control": True, "v_ego": 6.1, "output": 1.0,
              "desired_lat_accel": -1.95, "actual_lat_accel": -1.14, "steering_pressed": True, "driver_torque": 221.0}


def run(seconds: float, **overrides) -> bool:
  check = lss.LowSpeedSaturation(DT)
  fired = False
  for _ in range(round(seconds / DT)):
    fired = check.update(**{**ROUNDABOUT, **overrides})
  return fired


def test_warns_in_a_roundabout_after_the_hold_time_even_while_the_driver_helps():
  assert not run(lss.HOLD_S - 0.05)
  assert run(lss.HOLD_S + 0.01)
  assert run(1.0, steering_pressed=False, driver_torque=0.0)


def test_driver_steering_against_openpilot_silences_it():
  assert not run(1.0, driver_torque=-221.0)


@pytest.mark.parametrize("override", [
  {"active": False},
  {"torque_control": False},
  {"v_ego": 1.5},                                       # crawling
  {"v_ego": lss.MAX_SPEED},                             # openpilot's own check covers this
  {"output": 0.9},                                      # torque left in reserve
  {"desired_lat_accel": -0.9, "actual_lat_accel": -0.5},  # lane keeping, not a turn
  {"desired_lat_accel": -2.1, "actual_lat_accel": -1.9},  # close enough to the plan
  {"desired_lat_accel": -0.15, "actual_lat_accel": -0.71},  # unwinding: turning more than planned
])
def test_no_warning_without_a_low_speed_turn_at_the_limit(override):
  assert not run(1.0, **override)


def test_either_torque_sign_convention_warns():
  assert run(1.0, output=-1.0, driver_torque=-150.0)


def test_any_break_restarts_the_hold():
  check = lss.LowSpeedSaturation(DT)
  for _ in range(round((lss.HOLD_S - 0.1) / DT)):
    assert not check.update(**ROUNDABOUT)
  assert not check.update(**{**ROUNDABOUT, "output": 0.5})
  for _ in range(round((lss.HOLD_S - 0.1) / DT)):
    assert not check.update(**ROUNDABOUT)

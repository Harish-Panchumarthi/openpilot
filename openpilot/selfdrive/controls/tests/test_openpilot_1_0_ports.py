"""openpilot 1.0 fixes ported onto StarPilot: lane-change steering presses and excessive actuation false positives."""

from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.selfdrived.helpers import MIN_ENGAGE_BUFFER, ExcessiveActuationCheck, ExcessiveActuationType
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy


def car(**changes):
  values = {"vEgo": 30 * CV.MPH_TO_MS, "leftBlinker": False, "rightBlinker": False, "aEgo": 0.0,
            "steeringPressed": False, "steeringTorque": 0.0, "leftBlindspot": False, "rightBlindspot": False}
  values.update(changes)
  return SimpleNamespace(**values)


class LaneChangeSteeringPressTests(unittest.TestCase):
  def test_wheel_held_through_engage_does_not_start_lane_change(self):
    helper = DesireHelper(LaneChangePolicy())
    pushing_left = car(leftBlinker=True, steeringPressed=True, steeringTorque=1.0)
    helper.update(car(steeringPressed=True, steeringTorque=1.0), False, 1.0)  # pressed before engaging
    for _ in range(20):
      helper.update(pushing_left, True, 1.0)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)

  def test_fresh_press_after_engage_starts_lane_change(self):
    helper = DesireHelper(LaneChangePolicy())
    helper.update(car(leftBlinker=True), True, 1.0)
    helper.update(car(leftBlinker=True, steeringPressed=True, steeringTorque=1.0), True, 1.0)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_release_and_press_again_counts(self):
    helper = DesireHelper(LaneChangePolicy())
    pushing_left = car(leftBlinker=True, steeringPressed=True, steeringTorque=1.0)
    helper.update(car(steeringPressed=True, steeringTorque=1.0), False, 1.0)
    helper.update(pushing_left, True, 1.0)
    helper.update(car(leftBlinker=True), True, 1.0)
    helper.update(pushing_left, True, 1.0)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)


def pose(accel_x=0.0, yaw=0.0):
  return SimpleNamespace(acceleration=SimpleNamespace(x=accel_x), angular_velocity=SimpleNamespace(yaw=yaw))


def submaster(*, long_active=False, lat_active=False, curvature=0.0, params_valid=True):
  return {
    'carControl': SimpleNamespace(longActive=long_active, latActive=lat_active),
    'vehicleParameters': SimpleNamespace(roll=0.0, valid=params_valid),
    'controlsState': SimpleNamespace(curvature=curvature),
  }


def run(check, frames, sm, CS, calibrated):
  result = None
  for _ in range(frames):
    result = check.update(sm, CS, calibrated) or result
  return result


class ExcessiveActuationTests(unittest.TestCase):
  def test_longitudinal_ignores_first_second_after_engaging(self):
    CS = car(aEgo=-9.0)
    sm = submaster(long_active=True)
    check = ExcessiveActuationCheck()
    self.assertIsNone(run(check, MIN_ENGAGE_BUFFER, sm, CS, pose(accel_x=-9.0)))
    self.assertEqual(run(check, int(1 / DT_CTRL), sm, CS, pose(accel_x=-9.0)), ExcessiveActuationType.LONGITUDINAL)

  def test_lateral_needs_steering_to_agree_with_yaw(self):
    v = 20.0
    yaw = 0.35  # 7 m/s^2 of lateral acceleration, past twice the ISO limit
    CS = car(vEgo=v)
    frames = MIN_ENGAGE_BUFFER + int(1 / DT_CTRL)
    loose_mount = submaster(lat_active=True, curvature=0.0)
    self.assertIsNone(run(ExcessiveActuationCheck(), frames, loose_mount, CS, pose(yaw=yaw)))
    real_turn = submaster(lat_active=True, curvature=yaw / v)
    self.assertEqual(run(ExcessiveActuationCheck(), frames, real_turn, CS, pose(yaw=yaw)), ExcessiveActuationType.LATERAL)
    no_params = submaster(lat_active=True, curvature=yaw / v, params_valid=False)
    self.assertIsNone(run(ExcessiveActuationCheck(), frames, no_params, CS, pose(yaw=yaw)))


if __name__ == "__main__":
  unittest.main()

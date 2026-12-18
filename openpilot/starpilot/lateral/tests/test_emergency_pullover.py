"""Unresponsive driver: change to the far-right lane at speed, then openpilot's in-lane stop."""

from pathlib import Path
from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.lateral.emergency_pullover import (
  MOVE_MAX_S, SETTLE_S, EmergencyPullover, Phase, SignalRight, emergency_policy, hold_speed, right_lane_diverging,
  right_lane_usable,
)
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.lateral.tests.test_auto_lane_change import line, model

INTERSTATE = 31.0  # m/s, about 70 mph
MIN_SPEED = 20 * 0.44704


def step(pullover, **changes):
  values = {"no_response": True, "lateral_active": True, "blind_spot_available": True, "speed_mps": INTERSTATE,
                "lane_change_min_speed_mps": MIN_SPEED, "right_lane": True, "lane_change_active": False}
  values.update(changes)
  return pullover.update(**values)


def run(pullover, seconds, **changes):
  phase = None
  for _ in range(round(seconds / DT_MDL)):
    phase = step(pullover, **changes)
  return phase


class PhaseTests(unittest.TestCase):
  def test_idle_until_the_driver_ignores_the_terminal_alarm(self):
    pullover = EmergencyPullover(DT_MDL)
    self.assertEqual(step(pullover, no_response=False), Phase.IDLE)
    self.assertEqual(step(pullover), Phase.MOVING_RIGHT)

  def test_keeps_moving_right_while_a_lane_exists(self):
    pullover = EmergencyPullover(DT_MDL)
    self.assertEqual(run(pullover, 10.), Phase.MOVING_RIGHT)

  def test_stops_once_at_the_far_right(self):
    pullover = EmergencyPullover(DT_MDL)
    step(pullover)
    self.assertEqual(run(pullover, SETTLE_S - 0.2, right_lane=False), Phase.MOVING_RIGHT)
    self.assertEqual(run(pullover, 0.3, right_lane=False), Phase.STOPPING)

  def test_a_flickering_lane_does_not_count_as_the_far_right(self):
    pullover = EmergencyPullover(DT_MDL)
    for _ in range(10):
      run(pullover, SETTLE_S / 2, right_lane=False)
      self.assertEqual(step(pullover, right_lane=True), Phase.MOVING_RIGHT)

  def test_time_limit_starts_the_stop_anyway(self):
    pullover = EmergencyPullover(DT_MDL)
    self.assertEqual(run(pullover, MOVE_MAX_S - 1.), Phase.MOVING_RIGHT)
    self.assertEqual(run(pullover, 1.1), Phase.STOPPING)

  def test_a_lane_change_under_way_finishes_first(self):
    pullover = EmergencyPullover(DT_MDL)
    run(pullover, MOVE_MAX_S + 1., lane_change_active=True)
    self.assertEqual(pullover.phase, Phase.MOVING_RIGHT)
    self.assertEqual(step(pullover), Phase.STOPPING)

  def test_stops_in_lane_without_blind_spot_monitoring_or_below_lane_change_speed(self):
    self.assertEqual(run(EmergencyPullover(DT_MDL), 0.1, blind_spot_available=False), Phase.STOPPING)
    self.assertEqual(run(EmergencyPullover(DT_MDL), 0.1, speed_mps=MIN_SPEED - 1.), Phase.STOPPING)

  def test_stopping_is_not_undone_by_a_new_lane(self):
    pullover = EmergencyPullover(DT_MDL)
    run(pullover, SETTLE_S + 0.2, right_lane=False)
    self.assertEqual(run(pullover, 5.), Phase.STOPPING)

  def test_driver_response_or_disengagement_ends_it(self):
    pullover = EmergencyPullover(DT_MDL)
    run(pullover, 5.)
    self.assertEqual(step(pullover, no_response=False), Phase.IDLE)
    run(pullover, 5.)
    self.assertEqual(step(pullover, lateral_active=False), Phase.IDLE)


class SpeedHoldTests(unittest.TestCase):
  def test_speed_is_held_only_while_moving_right_on_a_fresh_model(self):
    self.assertTrue(hold_speed(True, Phase.MOVING_RIGHT, True))
    self.assertFalse(hold_speed(True, Phase.STOPPING, True))
    self.assertFalse(hold_speed(True, Phase.IDLE, True))
    self.assertFalse(hold_speed(True, Phase.MOVING_RIGHT, False))
    self.assertFalse(hold_speed(False, Phase.MOVING_RIGHT, True))

  def test_controls_wiring(self):
    root = Path(__file__).resolve().parents[3]
    controls = (root / "selfdrive" / "controls" / "controlsd.py").read_text(encoding="utf-8")
    self.assertIn("cs.forceDecel = bool((no_response and not moving_right) or", controls)
    modeld = (root / "selfdrive" / "modeld" / "modeld.py").read_text(encoding="utf-8")
    self.assertIn("modelv2_send.modelV2.meta.emergencyPullover = int(emergency_phase)", modeld)


def diverging(frame, extra_m):
  xs = ModelConstants.X_IDXS
  frame.laneLines[3] = SimpleNamespace(x=xs, y=[5.5 + extra_m * min(x / 60., 1.) for x in xs])
  frame.roadEdges[1] = SimpleNamespace(x=xs, y=[6.2 + extra_m * min(x / 60., 1.) for x in xs])
  return frame


class RightLaneTests(unittest.TestCase):
  def test_painted_parallel_lane_is_usable(self):
    self.assertTrue(right_lane_usable(model()))

  def test_exit_splitting_away_is_not(self):
    frame = diverging(model(), 3.0)
    self.assertTrue(right_lane_diverging(frame))
    self.assertFalse(right_lane_usable(frame))
    self.assertFalse(right_lane_diverging(diverging(model(), 0.5)))

  def test_unpainted_or_narrow_lane_is_not(self):
    faint = model()
    faint.laneLineProbs[3] = 0.3
    self.assertFalse(right_lane_usable(faint))
    narrow = model()
    narrow.laneLines[3] = line(4.5)
    narrow.roadEdges[1] = line(5.0)
    self.assertFalse(right_lane_usable(narrow))

  def test_shoulder_is_not(self):
    shoulder = model()
    shoulder.laneLines[3] = line(5.5)
    shoulder.roadEdges[1] = line(4.0)
    self.assertFalse(right_lane_usable(shoulder))


def car(**changes):
  values = {"vEgo": INTERSTATE, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False, "steeringTorque": 0.,
                "leftBlindspot": False, "rightBlindspot": False, "standstill": False}
  values.update(changes)
  return SimpleNamespace(**values)


class LaneChangeTests(unittest.TestCase):
  def setUp(self):
    self.helper = DesireHelper(emergency_policy(LaneChangePolicy()))

  def drive(self, seconds, **car_changes):
    states = []
    for _ in range(round(seconds / DT_MDL)):
      self.helper.update(SignalRight(car(**car_changes)), True, 0.0, auto_evidence=True, engaged=True)
      states.append(self.helper.lane_change_state)
    return states

  def test_policy_chains_automatic_changes(self):
    policy = emergency_policy(LaneChangePolicy(auto_delay_s=0.2))
    self.assertTrue(policy.auto_lane_change and policy.enabled)
    self.assertFalse(policy.one_per_signal or policy.auto_requires_cruise)
    self.assertEqual(policy.auto_delay_s, 1.0)
    self.assertEqual(emergency_policy(LaneChangePolicy(auto_delay_s=2.0)).auto_delay_s, 2.0)

  def test_signal_right_overrides_only_the_blinkers(self):
    state = SignalRight(car(leftBlinker=True, vEgo=12.))
    self.assertEqual((state.leftBlinker, state.rightBlinker, state.vEgo), (False, True, 12.))

  def test_blind_spot_blocks_the_change(self):
    states = self.drive(5., rightBlindspot=True)
    self.assertNotIn(log.LaneChangeState.laneChangeStarting, states)
    self.assertEqual(self.helper.auto_status, "blindspotWaiting")  # waits, then changes once clear

  def test_change_starts_after_the_blind_spot_stays_clear(self):
    self.drive(2., rightBlindspot=True)
    states = self.drive(0.9)
    self.assertNotIn(log.LaneChangeState.laneChangeStarting, states)
    states = self.drive(0.3)
    self.assertIn(log.LaneChangeState.laneChangeStarting, states)
    self.assertEqual(self.helper.desire, log.Desire.laneChangeRight)

  def test_a_second_change_follows_the_first(self):
    self.drive(1.2)
    self.assertEqual(self.helper.lane_change_state, log.LaneChangeState.laneChangeStarting)
    self.drive(1.0)  # model reports the change done (probability 0): back to waiting for the next lane
    self.assertIn(self.helper.lane_change_state, (log.LaneChangeState.preLaneChange, log.LaneChangeState.laneChangeStarting))
    self.assertEqual(self.helper.lane_change_direction, log.LaneChangeDirection.right)


if __name__ == "__main__":
  unittest.main()

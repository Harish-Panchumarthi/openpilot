"""Signalling toward a shoulder or a missing lane must not start a lane change."""

import copy
from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.starpilot.lateral.adjacent_lane_evidence import MIN_LANE_CHANGE_WIDTH_M, adjacent_lane_available
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.lateral.tests.test_auto_lane_change import line, model


def moving(frame, speed):
  frame.velocity = SimpleNamespace(x=[speed] * ModelConstants.IDX_N)
  return frame


def ending_at(y_open, y_closed, end_m):
  return SimpleNamespace(x=ModelConstants.X_IDXS, y=[y_open if x <= end_m else y_closed for x in ModelConstants.X_IDXS])


def car(**changes):
  state = SimpleNamespace(vEgo=20., leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.,
                          leftBlindspot=False, rightBlindspot=False, standstill=False)
  for key, value in changes.items():
    setattr(state, key, value)
  return state


def nudge_right(lane_available, **car_changes):
  helper = DesireHelper(LaneChangePolicy())
  helper.update(car(), True, 1.)
  for _ in range(5):
    helper.update(car(rightBlinker=True, steeringPressed=True, steeringTorque=-1., **car_changes), True, 1.,
                  lane_available=lane_available)
  return helper


class NoLaneTests(unittest.TestCase):
  def test_nudge_starts_a_lane_change_into_a_real_lane(self):
    self.assertEqual(nudge_right(True).lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_nudge_does_not_override_a_missing_lane(self):
    self.assertEqual(nudge_right(False).lane_change_state, log.LaneChangeState.preLaneChange)

  def test_missing_lane_is_reported_to_the_driver(self):
    self.assertEqual(nudge_right(False).auto_status, "noLane")
    self.assertEqual(nudge_right(True).auto_status, "manualRequired")
    # A car in the blind spot is the more urgent message.
    self.assertEqual(nudge_right(False, rightBlindspot=True).auto_status, "blindspotBlocked")

  def test_no_lane_wording(self):
    from openpilot.starpilot.lateral import lane_change_status_wire as wire
    status = wire.LaneChangeStatus("s", 1, 7, 100, 1_000, 2_000, wire.Phase.NO_LANE, wire.Direction.RIGHT, False, False)
    frame = SimpleNamespace(frameId=7, timestampEof=100, meta=SimpleNamespace(laneChangeDirection="right"))
    self.assertEqual(wire.alert_wording(status, frame, 1_050, 1_050), ("No Lane Detected", "Lane change blocked"))

  def test_faint_outer_line_beside_the_road_edge_is_a_shoulder(self):
    frame = model()
    frame.roadEdges[1] = line(6.0)  # right edge just past the 5.5 m outer line
    frame.laneLineProbs[3] = 0.05
    self.assertFalse(adjacent_lane_available(frame, 1, MIN_LANE_CHANGE_WIDTH_M))
    frame.laneLineProbs[3] = 0.95
    self.assertTrue(adjacent_lane_available(frame, 1, MIN_LANE_CHANGE_WIDTH_M))

  def test_faint_outer_line_with_more_road_beyond_is_a_lane(self):
    frame = model()
    frame.roadEdges[1] = line(9.0)
    frame.laneLineProbs[3] = 0.05
    self.assertTrue(adjacent_lane_available(frame, 1, MIN_LANE_CHANGE_WIDTH_M))


  def test_turn_lane_that_ends_at_the_intersection_is_a_lane(self):
    # Right-turn lane for the next 70 m, then the road ends at the cross street.
    frame = moving(model(), 12.)
    frame.laneLines[3] = ending_at(5.5, 1.8, 70.)
    frame.roadEdges[1] = ending_at(6.2, 2.0, 70.)
    self.assertTrue(adjacent_lane_available(frame, 1, MIN_LANE_CHANGE_WIDTH_M))
    # A lane ending 40 m ahead at highway speed ends inside the lane change: still blocked.
    short = moving(model(), 30.)
    short.laneLines[3] = ending_at(5.5, 1.8, 40.)
    short.roadEdges[1] = ending_at(6.2, 2.0, 40.)
    self.assertFalse(adjacent_lane_available(short, 1, MIN_LANE_CHANGE_WIDTH_M))
    # At city speed the same 40 m turn lane covers the whole change.
    self.assertTrue(adjacent_lane_available(moving(short, 10.), 1, MIN_LANE_CHANGE_WIDTH_M))

  def test_curb_bounded_turn_lane_at_city_speed(self):
    frame = moving(model(), 10.)
    frame.laneLineProbs[3] = 0.02   # no paint on the curb side
    frame.laneLines[3] = line(4.6)  # the model's guess for the missing line, just inside the curb
    frame.roadEdges[1] = line(5.3)  # curb 3.5 m from the dividing line
    self.assertTrue(adjacent_lane_available(frame, 1, MIN_LANE_CHANGE_WIDTH_M))
    with self.subTest("highway speed: treat as shoulder"):
      self.assertFalse(adjacent_lane_available(moving(copy.deepcopy(frame), 25.), 1, MIN_LANE_CHANGE_WIDTH_M))
    with self.subTest("dividing line not seen"):
      unseen = copy.deepcopy(frame)
      unseen.laneLineProbs[2] = 0.1
      self.assertFalse(adjacent_lane_available(unseen, 1, MIN_LANE_CHANGE_WIDTH_M))
    with self.subTest("narrow strip is a shoulder"):
      narrow = copy.deepcopy(frame)
      narrow.roadEdges[1] = line(4.2)
      self.assertFalse(adjacent_lane_available(narrow, 1, MIN_LANE_CHANGE_WIDTH_M))
    with self.subTest("uncertain curb"):
      fuzzy = copy.deepcopy(frame)
      fuzzy.roadEdgeStds[1] = 0.9
      self.assertFalse(adjacent_lane_available(fuzzy, 1, MIN_LANE_CHANGE_WIDTH_M))


if __name__ == '__main__':
  unittest.main()

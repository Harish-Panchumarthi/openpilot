"""Signalling toward a shoulder or a missing lane must not start a lane change."""

from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.starpilot.lateral.adjacent_lane_evidence import MIN_LANE_CHANGE_WIDTH_M, adjacent_lane_available
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.lateral.tests.test_auto_lane_change import line, model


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


if __name__ == '__main__':
  unittest.main()

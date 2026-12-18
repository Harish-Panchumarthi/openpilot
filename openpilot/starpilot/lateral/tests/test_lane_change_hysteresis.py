"""A flickering adjacent lane must not start a lane change or flip the driver alert."""

from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.starpilot.lateral.adjacent_lane_evidence import LANE_AVAILABLE_CONFIRM_FRAMES, LaneAvailabilityDebouncer
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy

N = LANE_AVAILABLE_CONFIRM_FRAMES
STARTING = log.LaneChangeState.laneChangeStarting
PRE = log.LaneChangeState.preLaneChange


def car(**changes):
  state = SimpleNamespace(vEgo=20., leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.,
                          leftBlindspot=False, rightBlindspot=False, standstill=False)
  for key, value in changes.items():
    setattr(state, key, value)
  return state


class DebouncerTests(unittest.TestCase):
  def test_confirm_window_is_about_a_third_of_a_second(self):
    self.assertGreaterEqual(N * 0.05, 0.25)
    self.assertLessEqual(N * 0.05, 0.4)

  def test_requires_consecutive_sightings(self):
    lane = LaneAvailabilityDebouncer()
    for _ in range(N - 1):
      self.assertFalse(lane.update(True, 1))
      self.assertTrue(lane.pending)
    self.assertTrue(lane.update(True, 1))
    self.assertFalse(lane.pending)

  def test_withdrawal_is_immediate_and_recovery_restarts(self):
    lane = LaneAvailabilityDebouncer()
    for _ in range(N):
      lane.update(True, 1)
    self.assertFalse(lane.update(False, 1))
    self.assertFalse(lane.pending)
    for _ in range(N - 1):
      self.assertFalse(lane.update(True, 1))
      self.assertFalse(lane.pending)  # a miss on this signal means the driver sees "No Lane" until confirmed
    self.assertTrue(lane.update(True, 1))

  def test_flicker_never_becomes_available(self):
    lane = LaneAvailabilityDebouncer()
    for frame in range(10 * N):
      self.assertFalse(lane.update(frame % 2 == 0, -1))
    for frame in range(10 * N):
      self.assertFalse(lane.update(frame % N != 0, -1))

  def test_direction_change_and_blinker_off_reset(self):
    lane = LaneAvailabilityDebouncer()
    for _ in range(N):
      lane.update(True, 1)
    self.assertFalse(lane.update(True, -1))
    self.assertTrue(lane.pending)
    for _ in range(N - 1):
      lane.update(True, -1)
    self.assertTrue(lane.available)
    self.assertFalse(lane.update(True, 0))
    self.assertFalse(lane.pending)
    self.assertFalse(lane.update(True, 1))
    self.assertFalse(lane.update(True, 7))
    self.assertFalse(lane.available)

  def test_numpy_style_truthy_values(self):
    lane = LaneAvailabilityDebouncer(confirm_frames=1)
    self.assertTrue(lane.update(1, 1))


class DesireHelperHysteresisTests(unittest.TestCase):
  def run_frames(self, raw_frames, **policy):
    helper, lane = DesireHelper(LaneChangePolicy(**policy)), LaneAvailabilityDebouncer()
    helper.update(car(), True, 1.)
    states = []
    for raw in raw_frames:
      available = lane.update(raw, 1)
      helper.update(car(rightBlinker=True, steeringPressed=True, steeringTorque=-1.), True, 1.,
                    lane_available=available, lane_pending=lane.pending)
      states.append((helper.lane_change_state, helper.auto_status))
    return states

  def test_single_true_frame_does_not_start_a_lane_change(self):
    states = self.run_frames([False, True, False, False])
    self.assertTrue(all(state != STARTING for state, _ in states))
    self.assertEqual(states[-1], (PRE, "noLaneWaiting"))  # the held nudge waits for a confirmed lane

  def test_flickering_lane_holds_no_lane_text(self):
    states = self.run_frames([False] + [True, False] * (2 * N))
    self.assertTrue(all(state != STARTING for state, _ in states))
    # The first signal frame only enters preLaneChange; every later frame keeps one message.
    self.assertEqual({status for _, status in states[1:]}, {"noLaneWaiting"})

  def test_clear_lane_starts_after_confirmation_without_flashing_no_lane(self):
    states = self.run_frames([True] * (N + 1))
    self.assertNotIn("noLane", [status for _, status in states])
    self.assertEqual([state for state, _ in states[:N - 1]], [PRE] * (N - 1))
    self.assertEqual(states[N - 1][0], STARTING)


if __name__ == '__main__':
  unittest.main()

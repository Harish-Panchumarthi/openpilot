"""Signalling toward a shoulder or a missing lane must not start a lane change."""

import copy
from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.common.realtime import DT_MDL
from openpilot.starpilot.lateral.adjacent_lane_evidence import MIN_LANE_CHANGE_WIDTH_M, adjacent_lane_available, opening_pocket_distance
from openpilot.starpilot.lateral.turn_pocket import LOST_S, MAX_HOLD_S, TurnPocketEntry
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
    self.assertEqual(nudge_right(False).auto_status, "noLaneWaiting")  # the nudge is kept for when a lane appears
    helper = DesireHelper(LaneChangePolicy())
    helper.update(car(), True, 1.)
    for _ in range(3):
      helper.update(car(rightBlinker=True), True, 1., lane_available=False)
    self.assertEqual(helper.auto_status, "noLane")  # signal only: a nudge is still needed
    self.assertEqual(nudge_right(True).auto_status, "manualRequired")
    # A car in the blind spot is the more urgent message.
    self.assertEqual(nudge_right(False, rightBlindspot=True).auto_status, "blindspotWaiting")  # the nudge is kept

  def test_no_lane_wording(self):
    from openpilot.starpilot.lateral import lane_change_status_wire as wire
    status = wire.LaneChangeStatus("s", 1, 7, 100, 1_000, 2_000, wire.Phase.NO_LANE, wire.Direction.RIGHT, False, False)
    frame = SimpleNamespace(frameId=7, timestampEof=100, meta=SimpleNamespace(laneChangeDirection="right"))
    self.assertEqual(wire.alert_wording(status, frame, 1_050, 1_050),
                     ("No Lane Detected", "Steer once to change lanes when a lane appears"))
    waiting = wire.LaneChangeStatus("s", 1, 7, 100, 1_000, 2_000, wire.Phase.NO_LANE_WAITING, wire.Direction.RIGHT, False, False)
    self.assertEqual(wire.alert_wording(waiting, frame, 1_050, 1_050),
                     ("No Lane Detected", "Waiting; will change lanes when a lane appears"))

  def test_waits_for_the_lane_after_a_nudge(self):
    helper = nudge_right(False)
    signal = car(rightBlinker=True)  # hands off the wheel, signal still on
    for _ in range(40):
      helper.update(signal, True, 1., lane_available=False)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)
    helper.update(signal, True, 1., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_waiting_still_respects_the_blind_spot(self):
    helper = nudge_right(False)
    helper.update(car(rightBlinker=True, rightBlindspot=True), True, 1., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)
    helper.update(car(rightBlinker=True), True, 1., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_signal_off_forgets_the_nudge(self):
    helper = nudge_right(False)
    helper.update(car(), True, 1.)
    for _ in range(3):
      helper.update(car(rightBlinker=True), True, 1., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)  # a new signal needs a new nudge
    helper = nudge_right(False)
    helper.update(car(leftBlinker=True), True, 1., lane_available=True)  # other direction
    self.assertNotEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_automatic_lane_change_waits_for_the_lane(self):
    helper = DesireHelper(LaneChangePolicy(auto_lane_change=True))
    helper.update(car(), True, 1., engaged=True)
    signal = car(rightBlinker=True)
    for _ in range(60):
      helper.update(signal, True, 1., auto_evidence=False, engaged=True, lane_available=False)
    self.assertEqual((helper.lane_change_state, helper.auto_status), (log.LaneChangeState.preLaneChange, "noLaneWaiting"))
    for _ in range(int(helper.policy.auto_delay_s / DT_MDL) + 2):
      helper.update(signal, True, 1., auto_evidence=True, engaged=True, lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)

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


  def test_left_turn_pocket_counts_once_it_opens(self):
    for direction in (-1, 1):
      with self.subTest(direction=direction):
        # Pocket reaches full width 12 m ahead at 12 m/s (1 s away): take it.
        self.assertTrue(adjacent_lane_available(pocket(12., 12., side=direction), direction, MIN_LANE_CHANGE_WIDTH_M))
        # Still 50 m away: not yet a lane to move into, but recognized as a pocket ahead.
        far = pocket(50., 12., side=direction)
        self.assertFalse(adjacent_lane_available(far, direction, MIN_LANE_CHANGE_WIDTH_M))
        self.assertAlmostEqual(opening_pocket_distance(far, direction, MIN_LANE_CHANGE_WIDTH_M), 47., delta=2.)

  def test_what_is_not_a_pocket(self):
    self.assertIsNone(opening_pocket_distance(pocket(30., 12., full_to_m=45.), -1, MIN_LANE_CHANGE_WIDTH_M), "short widening")
    self.assertIsNone(opening_pocket_distance(pocket(30., 26.), -1, MIN_LANE_CHANGE_WIDTH_M), "highway speed")
    faint = pocket(30., 12.)
    faint.laneLineProbs[0] = 0.3
    self.assertIsNone(opening_pocket_distance(faint, -1, MIN_LANE_CHANGE_WIDTH_M), "outer line not clearly painted")
    curbed = pocket(30., 12.)
    curbed.roadEdges[0] = line(-3.0)
    self.assertIsNone(opening_pocket_distance(curbed, -1, MIN_LANE_CHANGE_WIDTH_M), "curb before the pocket")
    self.assertIsNone(opening_pocket_distance(moving(model(), 12.), -1, MIN_LANE_CHANGE_WIDTH_M), "lane already beside the car")
    self.assertIsNone(opening_pocket_distance(pocket(30., 12.), 0, MIN_LANE_CHANGE_WIDTH_M))


def pocket(open_m, speed, *, full_to_m=None, side=-1):
  """Beside the car the outer line runs along the dividing line; 15 m before open_m it tapers out to a full lane."""
  frame = moving(model(), speed)
  inner, outer, edge = ((1, 0, 0) if side == -1 else (2, 3, 1))
  base = frame.laneLines[inner].y[0]
  ys = []
  for x in ModelConstants.X_IDXS:
    opened = min(1.0, max(0.0, (x - (open_m - 15.)) / 15.))
    if full_to_m is not None and x > full_to_m:
      opened = 0.0
    ys.append(base + side * (0.2 + 3.3 * opened))
  frame.laneLines[outer] = SimpleNamespace(x=ModelConstants.X_IDXS, y=ys)
  frame.roadEdges[edge] = line(base + side * 9.)  # oncoming lanes or the median curb beyond it
  return frame


class TurnPocketModeTests(unittest.TestCase):
  def run_frames(self, entry, frames, direction=-1, pocket_seen=True, lane_ready=False, state=None):
    state = log.LaneChangeState.off if state is None else state
    return [entry.update(direction, pocket_seen, lane_ready, state) for _ in range(frames)]

  def test_only_an_opening_pocket_starts_it(self):
    entry = TurnPocketEntry()
    self.assertFalse(any(self.run_frames(entry, 40, pocket_seen=False, lane_ready=True)))  # ordinary lane: never
    entry = TurnPocketEntry()
    self.assertEqual(self.run_frames(entry, 4), [False, False, True, True])

  def test_ends_once_in_the_pocket_and_not_again_for_this_signal(self):
    entry = TurnPocketEntry()
    self.run_frames(entry, 3)
    self.assertTrue(entry.update(-1, False, True, log.LaneChangeState.preLaneChange))  # opened beside the car
    self.assertTrue(entry.update(-1, False, True, log.LaneChangeState.laneChangeStarting))
    self.assertFalse(entry.update(-1, False, False, log.LaneChangeState.off))  # in the pocket: turn as usual
    self.assertFalse(any(self.run_frames(entry, 10)))
    self.run_frames(entry, 1, direction=0)  # a new signal may use the next pocket
    self.assertTrue(self.run_frames(entry, 3)[-1])

  def test_gives_up_when_the_pocket_is_lost_or_held_too_long(self):
    entry = TurnPocketEntry()
    self.run_frames(entry, 3)
    self.assertFalse(self.run_frames(entry, int(LOST_S / DT_MDL) + 2, pocket_seen=False)[-1])
    entry = TurnPocketEntry()
    self.run_frames(entry, 3)
    self.assertFalse(self.run_frames(entry, int(MAX_HOLD_S / DT_MDL) + 2, state=log.LaneChangeState.preLaneChange)[-1])

  def test_lane_change_into_the_pocket_below_20_mph(self):
    helper = DesireHelper()
    helper.policy = LaneChangePolicy(auto_lane_change=False)
    slow = car(vEgo=7., leftBlinker=True)  # ~16 mph, signal already on
    for _ in range(3):
      helper.update(slow, True, 0., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.off)  # without pocket mode the signal means a turn
    helper.update(slow, True, 0., lane_available=True, pocket=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)
    nudged = car(vEgo=7., leftBlinker=True, steeringPressed=True, steeringTorque=1.)
    helper.update(nudged, True, 0., lane_available=True, pocket=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)
    with self.subTest("blind spot still blocks it"):
      blocked = DesireHelper()
      blocked.policy = LaneChangePolicy(auto_lane_change=False)
      for state in (slow, car(vEgo=7., leftBlinker=True, leftBlindspot=True, steeringPressed=True, steeringTorque=1.)):
        blocked.update(state, True, 0., lane_available=True, pocket=True)
      self.assertEqual(blocked.lane_change_state, log.LaneChangeState.preLaneChange)
    with self.subTest("never below 10 mph"):
      crawl = DesireHelper()
      crawl.update(car(vEgo=3., leftBlinker=True), True, 0., lane_available=True, pocket=True)
      self.assertEqual(crawl.lane_change_state, log.LaneChangeState.off)


if __name__ == '__main__':
  unittest.main()

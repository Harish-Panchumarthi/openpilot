"""Lane ending warning, turn-lane-ahead status, and the wet-road following gap."""

from types import SimpleNamespace
import unittest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.starpilot.lateral import lane_ending
from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy
from openpilot.starpilot.lateral.lane_change_status_wire import Direction, LaneChangeStatus, Phase, alert_wording
from openpilot.starpilot.lateral.tests.test_auto_lane_change import model
from openpilot.starpilot.longitudinal import wet_road


def closing(start_m, end_m, y_from, y_to):
  ys = []
  for x in ModelConstants.X_IDXS:
    t = min(1.0, max(0.0, (x - start_m) / (end_m - start_m)))
    ys.append(y_from + (y_to - y_from) * t)
  return SimpleNamespace(x=ModelConstants.X_IDXS, y=ys)


def right_lane_drop():
  frame = model()
  frame.laneLines[2] = closing(40., 100., 1.8, -1.6)  # the right line sweeps across the lane
  return frame


class LaneEndingTests(unittest.TestCase):
  def test_detects_the_side_that_ends(self):
    self.assertEqual(lane_ending.ending_side(right_lane_drop(), 25.), 1)
    left = model()
    left.laneLines[1] = closing(40., 100., -1.8, 1.6)
    self.assertEqual(lane_ending.ending_side(left, 25.), -1)
    edge = model()
    edge.roadEdges[1] = closing(40., 100., 6.2, -1.0)  # the shoulder tapers into the lane
    self.assertEqual(lane_ending.ending_side(edge, 25.), 1)

  def test_ordinary_lanes_and_unclear_cases_are_quiet(self):
    self.assertEqual(lane_ending.ending_side(model(), 25.), 0)
    self.assertEqual(lane_ending.ending_side(right_lane_drop(), 8.), 0, "city speed")
    faint = right_lane_drop()
    faint.laneLineProbs[2] = 0.3
    self.assertEqual(lane_ending.ending_side(faint, 25.), 0, "line not clearly seen")
    far = model()
    far.laneLines[2] = closing(170., 190., 1.8, -1.6)
    self.assertEqual(lane_ending.ending_side(far, 25.), 0, "beyond a few seconds of travel")
    narrow = model()
    narrow.laneLines[2] = closing(0., 1., 0.5, 0.5)
    self.assertEqual(lane_ending.ending_side(narrow, 25.), 0, "not a normal lane beside the car")

  def test_warns_once_after_it_is_seen_for_a_while(self):
    warning = lane_ending.LaneEndingWarning()
    frame = right_lane_drop()
    steps = int(lane_ending.SUSTAIN_S / DT_MDL) + 2
    results = [warning.update(DT_MDL, enabled=True, model=frame, v_ego=25., signaling=False, lane_change_active=False)
               for _ in range(steps)]
    self.assertEqual([r for r in results if r], [1])
    self.assertEqual(results[0], 0)
    again = [warning.update(DT_MDL, enabled=True, model=frame, v_ego=25., signaling=False, lane_change_active=False)
             for _ in range(steps * 3)]
    self.assertFalse(any(again), "cooldown")

  def test_quiet_while_the_driver_is_already_moving_over(self):
    warning = lane_ending.LaneEndingWarning()
    frame = right_lane_drop()
    for signaling, active in ((True, False), (False, True)):
      results = [warning.update(DT_MDL, enabled=True, model=frame, v_ego=25., signaling=signaling, lane_change_active=active)
                 for _ in range(100)]
      self.assertFalse(any(results))
    self.assertFalse(any(warning.update(DT_MDL, enabled=False, model=frame, v_ego=25., signaling=False,
                                        lane_change_active=False) for _ in range(100)))


def car(**changes):
  state = SimpleNamespace(vEgo=12., leftBlinker=True, rightBlinker=False, steeringPressed=False, steeringTorque=0.,
                          leftBlindspot=False, rightBlindspot=False, standstill=False)
  for key, value in changes.items():
    setattr(state, key, value)
  return state


class TurnLaneAheadTests(unittest.TestCase):
  def test_pocket_mode_says_it_is_waiting_for_the_turn_lane(self):
    helper = DesireHelper(LaneChangePolicy())
    helper.update(car(leftBlinker=False), True, 0.)
    for _ in range(3):
      helper.update(car(), True, 0., lane_available=False, lane_pending=True, pocket=True)
    self.assertEqual((helper.lane_change_state, helper.auto_status), (log.LaneChangeState.preLaneChange, "pocketAhead"))
    helper.update(car(leftBlindspot=True), True, 0., lane_available=False, lane_pending=True, pocket=True)
    self.assertEqual(helper.auto_status, "blindspotBlocked")
    helper.update(car(), True, 0., lane_available=True, pocket=True)
    self.assertNotEqual(helper.auto_status, "pocketAhead")

  def test_wording(self):
    status = LaneChangeStatus("s", 1, 7, 100, 1_000, 2_000, Phase.POCKET_AHEAD, Direction.LEFT, False, True)
    frame = SimpleNamespace(frameId=7, timestampEof=100, meta=SimpleNamespace(laneChangeDirection="left"))
    self.assertEqual(alert_wording(status, frame, 1_050, 1_050), ("Turn Lane Ahead", "Moving over as it opens"))


class FakeSM(SimpleNamespace):
  def __getitem__(self, key):
    return self.values[key]


def submaster(now, wipers, *, alive=True, age_ns=50_000_000):
  return FakeSM(alive={'starpilotCarState': alive}, valid={'starpilotCarState': True},
                logMonoTime={'starpilotCarState': now - age_ns},
                values={'starpilotCarState': SimpleNamespace(wipersRunning=wipers)})


SANTA_FE = SimpleNamespace(brand='hyundai', openpilotLongitudinalControl=True, notCar=False, carFingerprint='HYUNDAI_SANTA_FE_2022')


class WetRoadTests(unittest.TestCase):
  def run(self, result=None):
    try:
      from opendbc.car.hyundai.carstate import WIPER_CARS  # noqa: F401
    except Exception as error:  # this host's opendbc build may not import
      self.skipTest(f"opendbc hyundai carstate unavailable: {error}")
    return super().run(result)

  def drive(self, follow, frames, wipers, base=1.45, start_ns=1_000_000_000):
    now = start_ns
    out = None
    for _ in range(frames):
      now += 50_000_000
      out = follow.update(SANTA_FE, submaster(now, wipers), now, base)
    return out, now

  def test_gap_eases_in_with_the_wipers_and_never_shortens(self):
    follow = wet_road.WetRoadFollow()
    first, now = self.drive(follow, 1, True)
    self.assertIsNone(first)  # first sample only starts the clock
    out, now = self.drive(follow, 20, True, start_ns=now)
    self.assertAlmostEqual(out, 1.45 + 0.1, places=2)  # 1 s in: 0.1 s of the 0.3 s extra
    out, now = self.drive(follow, 60, True, start_ns=now)
    self.assertAlmostEqual(out, 1.45 + wet_road.EXTRA_FOLLOW_S)
    self.assertEqual(follow.update(SANTA_FE, submaster(now + 50_000_000, True), now + 50_000_000, 2.9), wet_road.MAX_FOLLOW_S)

  def test_holds_between_wipes_then_eases_out(self):
    follow = wet_road.WetRoadFollow()
    _, now = self.drive(follow, 80, True)
    out, now = self.drive(follow, int(20 / 0.05), False, start_ns=now)  # 20 s dry: still within the hold
    self.assertAlmostEqual(out, 1.45 + wet_road.EXTRA_FOLLOW_S)
    out, now = self.drive(follow, int(15 / 0.05), False, start_ns=now)  # past the hold and the ramp
    self.assertIsNone(out)

  def test_only_the_checked_car_with_openpilot_longitudinal(self):
    self.assertTrue(wet_road.capable(SANTA_FE))
    self.assertFalse(wet_road.capable(SimpleNamespace(**{**vars(SANTA_FE), 'openpilotLongitudinalControl': False})))
    self.assertFalse(wet_road.capable(SimpleNamespace(**{**vars(SANTA_FE), 'carFingerprint': 'HYUNDAI_SONATA'})))
    follow = wet_road.WetRoadFollow()
    stale = [follow.update(SANTA_FE, submaster(n, True, age_ns=900_000_000), n, 1.45) for n in range(10**9, 5 * 10**9, 50_000_000)]
    self.assertEqual(set(stale), {None}, "an old reading is not rain")

  def test_wiper_bits(self):
    from opendbc.car.hyundai.carstate import front_wipers_running
    parked = {"CF_Gway_WiperParkPosition": 1}
    self.assertFalse(front_wipers_running({"CF_Gway_WiperLowSw": 0, "CF_Gway_WiperHighSw": 0}, parked))
    self.assertTrue(front_wipers_running({"CF_Gway_WiperLowSw": 1}, parked))
    self.assertTrue(front_wipers_running({"CF_Gway_WiperHighSw": 1}, parked))
    self.assertTrue(front_wipers_running({}, {"CF_Gway_WiperParkPosition": 0}))  # AUTO or intermittent mid-wipe



class BlindspotWaitTests(unittest.TestCase):
  def signal(self, **changes):
    return car(vEgo=25., leftBlinker=True, **changes)

  def start(self, policy=None, **inputs):
    helper = DesireHelper(policy or LaneChangePolicy())
    helper.update(car(vEgo=25., leftBlinker=False), True, 0., **inputs)
    helper.update(self.signal(), True, 0., lane_available=True, **inputs)
    return helper

  def test_a_nudge_while_blocked_waits_for_the_blind_spot_to_clear(self):
    helper = self.start()
    blocked = self.signal(leftBlindspot=True)
    helper.update(self.signal(leftBlindspot=True, steeringPressed=True, steeringTorque=1.), True, 0., lane_available=True)
    for _ in range(40):  # hands off; the car stays in the blind spot
      helper.update(blocked, True, 0., lane_available=True)
    self.assertEqual((helper.lane_change_state, helper.auto_status), (log.LaneChangeState.preLaneChange, "blindspotWaiting"))
    helper.update(self.signal(), True, 0., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.laneChangeStarting)

  def test_without_a_nudge_it_only_reports_the_car(self):
    helper = self.start()
    for _ in range(5):
      helper.update(self.signal(leftBlindspot=True), True, 0., lane_available=True)
    self.assertEqual(helper.auto_status, "blindspotBlocked")
    helper.update(self.signal(), True, 0., lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)

  def test_automatic_lane_change_waits_and_counts_down_after_it_clears(self):
    helper = self.start(LaneChangePolicy(auto_lane_change=True), engaged=True)
    for _ in range(40):
      helper.update(self.signal(leftBlindspot=True), True, 0., auto_evidence=True, engaged=True, lane_available=True)
    self.assertEqual(helper.auto_status, "blindspotWaiting")
    helper.update(self.signal(), True, 0., auto_evidence=True, engaged=True, lane_available=True)
    self.assertEqual(helper.lane_change_state, log.LaneChangeState.preLaneChange)  # the countdown starts over
    self.assertEqual(helper.auto_status, "waitingForDelay")

  def test_signal_off_forgets_it_and_the_wording(self):
    helper = self.start()
    helper.update(self.signal(leftBlindspot=True, steeringPressed=True, steeringTorque=1.), True, 0., lane_available=True)
    helper.update(car(vEgo=25., leftBlinker=False), True, 0.)
    self.assertFalse(helper.nudge_armed)
    status = LaneChangeStatus("s", 1, 7, 100, 1_000, 2_000, Phase.BLINDSPOT_WAITING, Direction.LEFT, False, True)
    frame = SimpleNamespace(frameId=7, timestampEof=100, meta=SimpleNamespace(laneChangeDirection="left"))
    self.assertEqual(alert_wording(status, frame, 1_050, 1_050),
                     ("Car Detected in Blindspot", "Waiting; will change lanes when clear"))


class MergingTrafficTests(unittest.TestCase):
  def test_the_lane_beside_ending_into_ours(self):
    right = model()
    right.laneLines[3] = closing(40., 100., 5.5, 2.0)
    self.assertEqual(lane_ending.merging_side(right, 25.), 1)
    left = model()
    left.laneLines[0] = closing(40., 100., -5.5, -2.0)
    self.assertEqual(lane_ending.merging_side(left, 25.), -1)
    self.assertEqual(lane_ending.merging_side(model(), 25.), 0)
    self.assertEqual(lane_ending.merging_side(right, 8.), 0)
    faint = model()
    faint.laneLines[3] = closing(40., 100., 5.5, 2.0)
    faint.laneLineProbs[3] = 0.2
    self.assertEqual(lane_ending.merging_side(faint, 25.), 0)

  def test_own_lane_ending_is_not_merging_traffic(self):
    self.assertEqual(lane_ending.merging_side(right_lane_drop(), 25.), 0)


class BreakReminderTests(unittest.TestCase):
  def drive(self, reminder, seconds, speed):
    shown = []
    for _ in range(int(seconds / 0.1)):
      hours = reminder.update(0.1, v_ego=speed)
      if hours:
        shown.append(hours)
    return shown

  def test_after_two_hours_then_hourly(self):
    from openpilot.starpilot.driver_break import BreakReminder
    reminder = BreakReminder()
    self.assertEqual(self.drive(reminder, 2 * 3600 - 10, 25.), [])
    self.assertEqual(self.drive(reminder, 20, 25.), [2])
    self.assertEqual(self.drive(reminder, 3600, 25.), [3])

  def test_short_stops_do_not_reset_but_a_real_break_does(self):
    from openpilot.starpilot.driver_break import BreakReminder
    reminder = BreakReminder()
    self.drive(reminder, 3600, 25.)
    self.drive(reminder, 5 * 60, 0.)  # traffic light, fuel
    self.assertEqual(self.drive(reminder, 3600 + 10, 25.), [2])
    self.drive(reminder, 20 * 60, 0.)  # a real break
    self.assertEqual(self.drive(reminder, 3600, 25.), [])


class WetCurveTests(WetRoadTests):
  def test_wet_hold_drives_the_curve_reduction(self):
    hold = wet_road.WetHold()
    self.assertTrue(hold.update(SANTA_FE, submaster(10**9, True), 10**9))
    self.assertTrue(hold.update(SANTA_FE, submaster(20 * 10**9, False), 20 * 10**9))
    self.assertFalse(hold.update(SANTA_FE, submaster(45 * 10**9, False), 45 * 10**9))
    other = SimpleNamespace(**{**vars(SANTA_FE), 'carFingerprint': 'HYUNDAI_SONATA'})
    self.assertFalse(wet_road.WetHold().update(other, submaster(10**9, True), 10**9))

  def test_wet_corners_are_planned_slower(self):
    from openpilot.starpilot.curve_speed.target import evaluate
    import inspect
    self.assertIn('weather_reduction', inspect.signature(evaluate).parameters)
    self.assertTrue(0 < wet_road.WET_CURVE_REDUCTION < 0.5)


if __name__ == '__main__':
  unittest.main()

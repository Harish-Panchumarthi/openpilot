import unittest

from openpilot.common.constants import CV
from openpilot.starpilot.car.hyundai.driver_prompts import (
  PASSING_COOLDOWN, PASSING_SUSTAIN_TIME, RETURN_CLEAR_TIME, RETURN_FALLBACK_TIME, RETURN_MIN_DELAY,
  PassingAssist, ReturnRightAssist, brake_to_stop_distance, brake_to_stop_needed, parking_close_zones,
  parking_obstacle_active,
)

DT = 0.05
SPEED = 60 * CV.MPH_TO_MS


def passing_step(assist, **changes):
  kwargs = dict(enabled=True, v_ego=50 * CV.MPH_TO_MS, target_speed=SPEED, lead_present=True, lead_distance=40.,
                lead_speed=50 * CV.MPH_TO_MS, left_lane_open=True, left_blindspot=False, blinker_on=False,
                lane_change_active=False)
  kwargs.update(changes)
  return assist.update(DT, **kwargs)


def run_passing(assist, seconds, **changes):
  return [passing_step(assist, **changes) for _ in range(round(seconds / DT))]


class PassingAssistTests(unittest.TestCase):
  def test_suggests_once_after_sustained_slow_lead(self):
    results = run_passing(PassingAssist(), PASSING_SUSTAIN_TIME + 1.)
    self.assertEqual(results.count(True), 1)

  def test_no_suggestion_without_left_lane_or_with_blindspot(self):
    self.assertFalse(any(run_passing(PassingAssist(), 20., left_lane_open=False)))
    self.assertFalse(any(run_passing(PassingAssist(), 20., left_blindspot=True)))

  def test_lead_not_slow_enough(self):
    self.assertFalse(any(run_passing(PassingAssist(), 20., lead_speed=SPEED - 2 * CV.MPH_TO_MS)))

  def test_cooldown_between_suggestions(self):
    assist = PassingAssist()
    self.assertEqual(run_passing(assist, PASSING_SUSTAIN_TIME + 1.).count(True), 1)
    self.assertFalse(any(run_passing(assist, PASSING_COOLDOWN - PASSING_SUSTAIN_TIME - 5.)))

  def test_signal_resets(self):
    assist = PassingAssist()
    run_passing(assist, PASSING_SUSTAIN_TIME - 1.)
    passing_step(assist, blinker_on=True)
    self.assertFalse(any(run_passing(assist, PASSING_SUSTAIN_TIME + 1.)))


def return_step(assist, **changes):
  kwargs = dict(enabled=True, v_ego=SPEED, right_lane_open=True, right_blindspot=False, left_blinker=False,
                right_blinker=False, left_lane_change_active=False)
  kwargs.update(changes)
  return assist.update(DT, **kwargs)


def run_return(assist, seconds, **changes):
  return [return_step(assist, **changes) for _ in range(round(seconds / DT))]


class ReturnRightTests(unittest.TestCase):
  def test_suggests_after_passed_vehicle_clears_blindspot(self):
    assist = ReturnRightAssist()
    run_return(assist, 2., left_lane_change_active=True)
    run_return(assist, RETURN_MIN_DELAY, right_blindspot=True)
    results = run_return(assist, RETURN_CLEAR_TIME + 1.)
    self.assertEqual(results.count(True), 1)

  def test_fallback_without_seeing_the_vehicle(self):
    assist = ReturnRightAssist()
    run_return(assist, 2., left_lane_change_active=True)
    self.assertFalse(any(run_return(assist, RETURN_FALLBACK_TIME - 1.)))
    self.assertEqual(run_return(assist, 2.).count(True), 1)

  def test_no_return_without_right_lane(self):
    assist = ReturnRightAssist()
    run_return(assist, 2., left_lane_change_active=True)
    self.assertFalse(any(run_return(assist, RETURN_FALLBACK_TIME + 5., right_lane_open=False)))

  def test_never_without_a_left_lane_change(self):
    self.assertFalse(any(run_return(ReturnRightAssist(), RETURN_FALLBACK_TIME + 5.)))


class ParkingTests(unittest.TestCase):
  def test_close_zones_closest_first(self):
    self.assertEqual(parking_close_zones([0, 3, 0, 0, 5, 1]), ["Rear Center", "Front Center"])

  def test_only_slow_or_reversing(self):
    levels = [0, 0, 0, 0, 4, 0]
    self.assertTrue(parking_obstacle_active(True, levels, 1.0, False))
    self.assertFalse(parking_obstacle_active(True, levels, 8.0, False))
    self.assertTrue(parking_obstacle_active(True, levels, 8.0, True))
    self.assertFalse(parking_obstacle_active(False, levels, 1.0, True))


class BrakeToStopTests(unittest.TestCase):
  def test_prompts_inside_the_comfortable_stopping_distance(self):
    v = 20 * CV.MPH_TO_MS
    need = brake_to_stop_distance(v)
    self.assertTrue(brake_to_stop_needed(True, v, need - 1.))
    self.assertFalse(brake_to_stop_needed(True, v, need + 5.))

  def test_no_light_or_stopped(self):
    self.assertFalse(brake_to_stop_needed(False, 9., 10.))
    self.assertFalse(brake_to_stop_needed(True, 0.5, 1.))
    self.assertFalse(brake_to_stop_needed(True, 9., None))

  def test_lead_stopped_before_the_line_lets_stock_scc_stop(self):
    self.assertFalse(brake_to_stop_needed(True, 9., 20., lead_distance=15.))
    self.assertTrue(brake_to_stop_needed(True, 9., 20., lead_distance=60.))


if __name__ == '__main__':
  unittest.main()

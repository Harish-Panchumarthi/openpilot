from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from openpilot.common.constants import CV
from openpilot.starpilot.car.hyundai.driver_prompts import (
  BRAKE_TO_STOP_EVENT, CURVE_COOLDOWN_S, CURVE_LAT_ACCEL_CLEAR, CURVE_LAT_ACCEL_TRIGGER, CURVE_MAX_DISPLAY_S,
  CURVE_MIN_SPEED, CURVE_SUSTAIN_S, PASSING_COOLDOWN, PASSING_SUSTAIN_TIME, RETURN_CLEAR_TIME, RETURN_FALLBACK_TIME,
  RETURN_MIN_DELAY, SHARP_CURVE_EVENT, SHARP_CURVE_KEY, TRAFFIC_STOPPED_COOLDOWN_S, TRAFFIC_STOPPED_EVENT,
  TRAFFIC_STOPPED_KEY, TRAFFIC_STOPPED_MAX_DISPLAY_S, PassingAssist, ReturnRightAssist, SharpCurveWarning,
  TrafficStoppedWarning, brake_to_stop_distance, brake_to_stop_needed, parking_close_zones, parking_obstacle_active,
  predicted_lateral_accel, stock_cruise_warning, time_to_reach,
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


class FakeSM(NS):
  def __getitem__(self, key):
    return self.messages[key]


class ParkingPromptUpdateTests(unittest.TestCase):
  NOW = 50_000_000_000

  def run_update(self, message_age_ns):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    prompts.next_refresh_ns = 2 ** 62  # keep the defaults: parking on, others off
    prompts.brake_to_stop_enabled = False
    state = NS(parkingSensorsAvailable=True, parkingSensorLevels=[0, 0, 0, 0, 4, 0])
    sm = FakeSM(messages={'starpilotCarState': state}, seen={'starpilotCarState': True},
                logMonoTime={'starpilotCarState': self.NOW - message_age_ns},
                valid={'modelV2': False, 'radarState': False})
    CS = NS(vEgo=0.5, gearShifter=None, canValid=True, canTimeout=False, cruiseState=NS(enabled=False))
    with patch.object(driver_prompts, "_alert", lambda *args: args[-1]):
      return prompts.update(sm, CS, engaged=False, now_ns=self.NOW)

  def test_fresh_parking_message_alerts(self):
    self.assertEqual(self.run_update(100_000_000), ["parkingObstacle"])

  def test_stale_parking_message_never_holds_the_alert(self):
    self.assertEqual(self.run_update(2_000_000_000), [])


def curve_model(rate, v=SPEED, peak_t=None):
  """33-point model path with constant yaw rate (or only at peak_t)."""
  times = [10. * (i / 32) ** 2 for i in range(33)]
  rates = [rate if peak_t is None or abs(t - peak_t) < 0.5 else 0. for t in times]
  return NS(orientationRate=NS(z=rates, t=times), velocity=NS(x=[v] * 33))


class PredictedLateralAccelTests(unittest.TestCase):
  def test_constant_curve_at_held_speed(self):
    v = 25.
    rate = 3.0 / v  # 3 m/s^2 at model speed v
    self.assertAlmostEqual(predicted_lateral_accel(curve_model(rate, v), v), 3.0, places=5)

  def test_held_speed_above_model_speed_raises_lateral_accel(self):
    # The model plans to slow to 20 m/s; factory cruise keeps 25 m/s.
    rate = 2.0 / 20.
    self.assertAlmostEqual(predicted_lateral_accel(curve_model(rate, 20.), 25.), 2.0 * (25 / 20) ** 2, places=5)

  def test_curve_beyond_lookahead_ignored(self):
    self.assertEqual(predicted_lateral_accel(curve_model(0.2, 25., peak_t=8.), 25.), 0.)
    self.assertGreater(predicted_lateral_accel(curve_model(0.2, 25., peak_t=3.), 25.), CURVE_LAT_ACCEL_TRIGGER)

  def test_invalid_model(self):
    self.assertIsNone(predicted_lateral_accel(NS(), 25.))
    bad = curve_model(0.1)
    bad.velocity.x = bad.velocity.x[:-1]
    self.assertIsNone(predicted_lateral_accel(bad, 25.))
    nan = curve_model(float('nan'))
    self.assertIsNone(predicted_lateral_accel(nan, 25.))


def run_curve(warning, seconds, **changes):
  kwargs = dict(enabled=True, v_ego=25., lat_accel=3.0, blinker_on=False)
  kwargs.update(changes)
  return [warning.update(DT, **kwargs) for _ in range(round(seconds / DT))]


class SharpCurveTests(unittest.TestCase):
  def test_warns_after_sustain_then_holds_with_hysteresis(self):
    warning = SharpCurveWarning()
    results = run_curve(warning, 1.)
    self.assertFalse(any(results[:round(CURVE_SUSTAIN_S / DT) - 1]))
    self.assertTrue(results[-1])
    # Between clear and trigger: still held.
    self.assertTrue(all(run_curve(warning, 1., lat_accel=(CURVE_LAT_ACCEL_TRIGGER + CURVE_LAT_ACCEL_CLEAR) / 2)))
    self.assertFalse(any(run_curve(warning, .2, lat_accel=CURVE_LAT_ACCEL_CLEAR - .1)))

  def test_below_trigger_never_warns(self):
    self.assertFalse(any(run_curve(SharpCurveWarning(), 10., lat_accel=CURVE_LAT_ACCEL_TRIGGER - .1)))

  def test_display_limit_and_cooldown(self):
    warning = SharpCurveWarning()
    results = run_curve(warning, CURVE_MAX_DISPLAY_S + 2.)
    self.assertFalse(results[-1])
    self.assertFalse(any(run_curve(warning, CURVE_COOLDOWN_S - 3.)))
    self.assertTrue(any(run_curve(warning, 4.)))

  def test_slow_blinker_or_disabled(self):
    self.assertFalse(any(run_curve(SharpCurveWarning(), 3., v_ego=CURVE_MIN_SPEED - 1.)))
    self.assertFalse(any(run_curve(SharpCurveWarning(), 3., blinker_on=True)))
    self.assertFalse(any(run_curve(SharpCurveWarning(), 3., enabled=False)))
    self.assertFalse(any(run_curve(SharpCurveWarning(), 3., lat_accel=None)))


def run_traffic(warning, seconds, **changes):
  # 20 m/s toward a stopped radar lead 120 m away: 6 s to reach.
  kwargs = dict(enabled=True, v_ego=20., lead_present=True, lead_radar=True, lead_distance=120., lead_speed=0.)
  kwargs.update(changes)
  return [warning.update(DT, **kwargs) for _ in range(round(seconds / DT))]


class TrafficStoppedTests(unittest.TestCase):
  def test_time_to_reach(self):
    self.assertAlmostEqual(time_to_reach(120., 20., 0.), 6.)
    self.assertIsNone(time_to_reach(120., 20., 20.))
    self.assertIsNone(time_to_reach(0., 20., 0.))

  def test_prompts_for_stopped_radar_lead_in_window(self):
    results = run_traffic(TrafficStoppedWarning(), 1.)
    self.assertFalse(results[0])
    self.assertTrue(results[-1])

  def test_outside_window(self):
    self.assertFalse(any(run_traffic(TrafficStoppedWarning(), 2., lead_distance=200.)))  # 10 s: too early
    self.assertFalse(any(run_traffic(TrafficStoppedWarning(), 2., lead_distance=60.)))  # 3 s: FCW range

  def test_drops_inside_fcw_range(self):
    warning = TrafficStoppedWarning()
    self.assertTrue(run_traffic(warning, 1.)[-1])
    self.assertFalse(any(run_traffic(warning, .2, lead_distance=70.)))  # 3.5 s

  def test_hysteresis_holds_slightly_beyond_window(self):
    warning = TrafficStoppedWarning()
    run_traffic(warning, 1.)
    self.assertTrue(all(run_traffic(warning, .5, lead_distance=170.)))  # 8.5 s
    self.assertFalse(any(run_traffic(warning, .2, lead_distance=190.)))  # 9.5 s

  def test_requires_stopped_radar_lead_and_speed(self):
    self.assertFalse(any(run_traffic(TrafficStoppedWarning(), 2., lead_speed=2.)))
    self.assertFalse(any(run_traffic(TrafficStoppedWarning(), 2., lead_radar=False)))
    self.assertFalse(any(run_traffic(TrafficStoppedWarning(), 2., lead_present=False)))
    self.assertFalse(any(run_traffic(TrafficStoppedWarning(), 2., v_ego=7., lead_distance=40.)))

  def test_display_limit_and_cooldown(self):
    warning = TrafficStoppedWarning()
    self.assertFalse(run_traffic(warning, TRAFFIC_STOPPED_MAX_DISPLAY_S + 1.)[-1])
    self.assertFalse(any(run_traffic(warning, TRAFFIC_STOPPED_COOLDOWN_S - 2.)))


class StockCruisePriorityTests(unittest.TestCase):
  def test_one_warning_at_a_time(self):
    self.assertEqual(stock_cruise_warning(True, True, True), BRAKE_TO_STOP_EVENT)
    self.assertEqual(stock_cruise_warning(False, True, True), TRAFFIC_STOPPED_EVENT)
    self.assertEqual(stock_cruise_warning(False, False, True), SHARP_CURVE_EVENT)
    self.assertIsNone(stock_cruise_warning(False, False, False))


class StockCruiseUpdateTests(unittest.TestCase):
  NOW = 50_000_000_000

  def make(self):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    prompts.next_refresh_ns = 2 ** 62
    prompts.parking_enabled = False
    return driver_prompts, prompts

  def run_updates(self, prompts, driver_prompts, *, brake, seconds=1., lead=None, model=None, cruise=True, cp_long=False):
    lead = lead or NS(present=True, radar=True, dRel=120., vLead=0.)
    sm = FakeSM(messages={'radarState': NS(leadOne=lead), 'modelV2': model or curve_model(3.0 / 20., 20.)},
                seen={'starpilotCarState': False}, logMonoTime={'starpilotCarState': 0},
                valid={'modelV2': True, 'radarState': True})
    CS = NS(vEgo=20., gearShifter=None, canValid=True, canTimeout=False, cruiseState=NS(enabled=cruise),
            leftBlinker=False, rightBlinker=False)
    cp = NS(openpilotLongitudinalControl=cp_long, carFingerprint='HYUNDAI_SANTA_FE_2022')
    stop_watch = NS(update=lambda *args: brake, reset=lambda: None)
    prompts.stock_stop = stop_watch
    out = []
    with patch.object(driver_prompts, "_alert", lambda *args: args[-1]):
      for i in range(round(seconds / DT)):
        out.append(prompts.update(sm, CS, engaged=True, now_ns=self.NOW + int(i * DT * 1e9), cp=cp))
    return out

  def test_brake_to_stop_wins_over_traffic_and_curve(self):
    driver_prompts, prompts = self.make()
    results = self.run_updates(prompts, driver_prompts, brake=True)
    self.assertTrue(all(r == [BRAKE_TO_STOP_EVENT] for r in results))

  def test_traffic_stopped_then_curve(self):
    driver_prompts, prompts = self.make()
    self.assertEqual(self.run_updates(prompts, driver_prompts, brake=False)[-1], [TRAFFIC_STOPPED_EVENT])
    driver_prompts, prompts = self.make()
    no_lead = NS(present=False, radar=False, dRel=0., vLead=0.)
    self.assertEqual(self.run_updates(prompts, driver_prompts, brake=False, lead=no_lead)[-1], [SHARP_CURVE_EVENT])

  def test_never_on_openpilot_longitudinal_or_without_cruise(self):
    driver_prompts, prompts = self.make()
    self.assertFalse(any(self.run_updates(prompts, driver_prompts, brake=False, cp_long=True)))
    driver_prompts, prompts = self.make()
    self.assertFalse(any(self.run_updates(prompts, driver_prompts, brake=False, cruise=False)))

  def test_settings_off(self):
    driver_prompts, prompts = self.make()
    prompts.traffic_stopped_enabled = prompts.sharp_curve_enabled = False
    self.assertFalse(any(self.run_updates(prompts, driver_prompts, brake=False)))


class WarningSettingsTests(unittest.TestCase):
  def test_new_warning_keys_registered(self):
    from openpilot.starpilot.car.hyundai.driver_prompt_settings import KEYS
    from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
    from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS
    for key in (SHARP_CURVE_KEY, TRAFFIC_STOPPED_KEY):
      self.assertIn(key, KEYS)
      self.assertIn(key, VEHICLE_BOOL_KEYS)
      self.assertIs(BOOL_DEFAULTS[key], True)

  def test_parking_setting_only_where_pas11_is_verified(self):
    from opendbc.car.hyundai.values import CAR
    from openpilot.starpilot.car.hyundai.driver_prompt_settings import parking_supported
    self.assertTrue(parking_supported(NS(carFingerprint=CAR.HYUNDAI_SANTA_FE_2022)))
    self.assertFalse(parking_supported(NS(carFingerprint=CAR.HYUNDAI_SONATA)))


if __name__ == '__main__':
  unittest.main()

from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from openpilot.common.constants import CV
from openpilot.starpilot.car.hyundai.driver_prompts import (
  BRAKE_TO_STOP_EVENT, MANUAL_STOP_EVENT, MANUAL_STOP_KEY, manual_stop_needed,
  CURVE_COOLDOWN_S, CURVE_LAT_ACCEL_CLEAR, CURVE_LAT_ACCEL_TRIGGER, CURVE_MAX_DISPLAY_S,
  CURVE_MIN_SPEED, CURVE_SUSTAIN_S, PASSING_COOLDOWN, PASSING_SUSTAIN_TIME, RETURN_CLEAR_TIME, RETURN_FALLBACK_TIME,
  RETURN_MIN_DELAY, SHARP_CURVE_EVENT, SHARP_CURVE_KEY, TRAFFIC_STOPPED_COOLDOWN_S, TRAFFIC_STOPPED_EVENT,
  NAV_MANEUVER_SUPPRESS_M, NAV_MAX_AGE_NS, STOP_SIGN_EVENT, STOP_SIGN_HOLD_NS, STOP_SIGN_KEY, StockStopSignWatch,
  nav_maneuver_near, navigation_maneuver_near, stop_sign_brake_needed, stop_sign_distance_now,
  TRAFFIC_STOPPED_KEY, TRAFFIC_STOPPED_MAX_DISPLAY_S, PassingAssist, ReturnRightAssist, SharpCurveWarning,
  TrafficStoppedWarning, brake_to_stop_distance, brake_to_stop_needed, parking_close_zones, parking_obstacle_active,
  predicted_lateral_accel, stock_cruise_warning, time_to_reach,
)

DT = 0.05
SPEED = 60 * CV.MPH_TO_MS


def passing_step(assist, **changes):
  kwargs = {"enabled": True, "v_ego": 50 * CV.MPH_TO_MS, "target_speed": SPEED, "lead_present": True, "lead_distance": 40.,
            "lead_speed": 50 * CV.MPH_TO_MS, "left_lane_open": True, "left_blindspot": False, "blinker_on": False,
            "lane_change_active": False}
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
  kwargs = {"enabled": True, "v_ego": SPEED, "right_lane_open": True, "right_blindspot": False, "left_blinker": False,
            "right_blinker": False, "left_lane_change_active": False}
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
  kwargs = {"enabled": True, "v_ego": 25., "lat_accel": 3.0, "blinker_on": False}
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
  kwargs = {"enabled": True, "v_ego": 20., "lead_present": True, "lead_radar": True, "lead_distance": 120., "lead_speed": 0.}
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
    CS = NS(vEgo=20., aEgo=0., gearShifter=None, canValid=True, canTimeout=False, cruiseState=NS(enabled=cruise),
            leftBlinker=False, rightBlinker=False)
    cp = NS(openpilotLongitudinalControl=cp_long, carFingerprint='HYUNDAI_SANTA_FE_2022')
    stop_watch = NS(update=lambda *args, **kwargs: brake, reset=lambda: None, light=False, horizon=None, lead_distance=None)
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

  def test_stop_sign_setting_registered_default_on(self):
    from pathlib import Path
    from openpilot.starpilot.car.hyundai.driver_prompt_settings import KEYS
    from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
    from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS, confirmation_question
    self.assertIn(STOP_SIGN_KEY, KEYS)
    self.assertIn(STOP_SIGN_KEY, VEHICLE_BOOL_KEYS)
    self.assertIs(BOOL_DEFAULTS[STOP_SIGN_KEY], True)  # switched on once at startup (autonomy_defaults)
    header = (Path(__file__).resolve().parents[4] / "common" / "params_keys.h").read_text()
    self.assertIn('{"StockStopSignAlerts", {PERSISTENT, BOOL, "1"}}', header)
    import sys
    # panda_wake_feature loads libusb at import; only its LABELS table is consulted here.
    with patch.dict(sys.modules, {'openpilot.starpilot.ui.panda_wake_feature': NS(LABELS={})}):
      for value in ("On", "Off"):
        self.assertIn("extra processing", confirmation_question(NS(key=STOP_SIGN_KEY, value=value)))

  def test_stop_sign_off_by_default_in_prompts(self):
    from openpilot.starpilot.car.hyundai import driver_prompts
    self.assertFalse(driver_prompts.DriverPrompts(params=None).stop_sign_enabled)
    with patch.object(driver_prompts, "read_saved", lambda params, key, limit: (None, True)):
      prompts = driver_prompts.DriverPrompts(params=None)
      prompts._preferences(1)
    self.assertFalse(prompts.stop_sign_enabled)
    with patch.object(driver_prompts, "read_saved",
                      lambda params, key, limit: (b'1', True) if key == STOP_SIGN_KEY else (None, True)):
      prompts = driver_prompts.DriverPrompts(params=None)
      prompts._preferences(1)
    self.assertTrue(prompts.stop_sign_enabled)


class ManualStopTests(unittest.TestCase):
  V = 15.  # m/s, about 34 mph

  def test_needs_braking_when_not_slowing_enough(self):
    d = brake_to_stop_distance(self.V) - 5.
    required = self.V ** 2 / (2 * d)
    self.assertTrue(manual_stop_needed(True, self.V, 0., d))  # coasting or on the gas
    self.assertTrue(manual_stop_needed(True, self.V, -0.5 * required, d))  # braking too gently
    self.assertFalse(manual_stop_needed(True, self.V, -required, d))  # already braking enough

  def test_far_away_no_light_or_lead_stopped_first(self):
    self.assertFalse(manual_stop_needed(True, self.V, 0., brake_to_stop_distance(self.V) + 10.))
    self.assertFalse(manual_stop_needed(False, self.V, 0., 20.))
    self.assertFalse(manual_stop_needed(True, self.V, 0., None))
    self.assertFalse(manual_stop_needed(True, self.V, 0., 30., lead_distance=20.))


class ManualStopUpdateTests(unittest.TestCase):
  NOW = 50_000_000_000

  def run_update(self, *, engaged=False, cruise=False, cp_long=True, a_ego=0., gear=None, enabled=True, light=True):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    prompts.next_refresh_ns = 2 ** 62
    prompts.parking_enabled = prompts.traffic_stopped_enabled = prompts.sharp_curve_enabled = False
    prompts.manual_stop_enabled = enabled
    calls = []
    prompts.stock_stop = NS(update=lambda *args, **kwargs: calls.append(kwargs) or False, reset=lambda: None,
                            light=light, horizon=20., lead_distance=None)
    sm = FakeSM(messages={'radarState': NS(leadOne=NS(present=False, radar=False, dRel=0., vLead=0.)),
                          'modelV2': curve_model(0., 15.)},
                seen={'starpilotCarState': False}, logMonoTime={'starpilotCarState': 0},
                valid={'modelV2': True, 'radarState': True})
    CS = NS(vEgo=15., aEgo=a_ego, gearShifter=gear, canValid=True, canTimeout=False, cruiseState=NS(enabled=cruise),
            leftBlinker=False, rightBlinker=False)
    cp = NS(openpilotLongitudinalControl=cp_long, carFingerprint='HYUNDAI_SANTA_FE_2022')
    with patch.object(driver_prompts, "_alert", lambda *args: args[-1]):
      return prompts.update(sm, CS, engaged=engaged, now_ns=self.NOW, cp=cp), calls

  def test_warns_while_driving_yourself(self):
    out, calls = self.run_update()  # openpilot off
    self.assertEqual(out, [MANUAL_STOP_EVENT])
    self.assertEqual(calls, [{'manual': True}])  # gas pedal is not treated as overriding a stop
    self.assertEqual(self.run_update(engaged=True)[0], [MANUAL_STOP_EVENT])  # lane centering only
    self.assertEqual(self.run_update(cp_long=False, cruise=True)[0], [MANUAL_STOP_EVENT])  # car's own cruise, openpilot off

  def test_quiet_when_braking_enough_or_no_light(self):
    self.assertEqual(self.run_update(a_ego=-6.)[0], [])
    self.assertEqual(self.run_update(light=False)[0], [])

  def test_quiet_when_starpilot_controls_speed_or_setting_off(self):
    self.assertEqual(self.run_update(engaged=True, cruise=True)[0], [])  # Enhanced Stop brakes for it
    self.assertEqual(self.run_update(enabled=False)[0], [])

  def test_quiet_in_reverse_or_park(self):
    from opendbc.car.structs import car
    for gear in (car.CarState.GearShifter.reverse, car.CarState.GearShifter.park):
      self.assertEqual(self.run_update(gear=gear)[0], [])

  def test_settings_default_on_and_lane_departure_default_on(self):
    from pathlib import Path
    from openpilot.starpilot.car.hyundai.driver_prompt_settings import KEYS
    from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
    from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS
    self.assertIn(MANUAL_STOP_KEY, KEYS)
    self.assertIn(MANUAL_STOP_KEY, VEHICLE_BOOL_KEYS)
    self.assertIs(BOOL_DEFAULTS[MANUAL_STOP_KEY], True)
    header = (Path(__file__).resolve().parents[4] / "common" / "params_keys.h").read_text()
    self.assertIn('{"ManualStopAlerts", {PERSISTENT, BOOL, "1"}}', header)
    self.assertIn('{"IsLdwEnabled", {PERSISTENT, BOOL, "1"}}', header)


NAV_NOW = 50_000_000_000


def nav_sm(kind='off ramp', modifier='right', distance=500., *, age_ns=500_000_000, status='guiding', enabled=True,
           valid=True, version=2):
  instruction = NS(maneuverType=kind, maneuverModifier=modifier, distanceMeters=distance)
  envelope = NS(navigation=NS(version=version, enabled=enabled, status=status, instruction=instruction))
  return FakeSM(messages={'starpilotNavigation': envelope}, valid={'starpilotNavigation': valid},
                logMonoTime={'starpilotNavigation': NAV_NOW - age_ns})


class NavigationManeuverTests(unittest.TestCase):
  def test_lane_dependent_maneuvers_within_range(self):
    for kind, modifier in (('off ramp', 'right'), ('fork', 'left'), ('turn', 'right'), ('end of road', 'left'),
                           ('roundabout', 'right'), ('exit roundabout', 'right'), ('on ramp', 'left'), ('arrive', 'right'),
                           ('merge', 'straight'), ('off_ramp', 'slight right')):
      with self.subTest(kind=kind):
        self.assertTrue(nav_maneuver_near(kind, modifier, 500.))
        self.assertTrue(nav_maneuver_near(kind, modifier, NAV_MANEUVER_SUPPRESS_M))
        self.assertFalse(nav_maneuver_near(kind, modifier, NAV_MANEUVER_SUPPRESS_M + 1.))

  def test_passive_or_invalid_maneuvers(self):
    for kind, modifier in (('continue', 'straight'), ('new name', 'straight'), ('depart', 'straight'),
                           ('notification', 'straight'), ('turn', 'straight'), ('', 'right')):
      with self.subTest(kind=kind):
        self.assertFalse(nav_maneuver_near(kind, modifier, 100.))
    for distance in (-1., float('nan'), float('inf'), None, 'x'):
      self.assertFalse(nav_maneuver_near('off ramp', 'right', distance))

  def test_fresh_guidance_only(self):
    self.assertTrue(navigation_maneuver_near(nav_sm(), NAV_NOW))
    self.assertFalse(navigation_maneuver_near(nav_sm(distance=2000.), NAV_NOW))
    self.assertFalse(navigation_maneuver_near(nav_sm(age_ns=NAV_MAX_AGE_NS + 1), NAV_NOW))
    self.assertFalse(navigation_maneuver_near(nav_sm(age_ns=-1), NAV_NOW))  # from the future
    self.assertFalse(navigation_maneuver_near(nav_sm(status='routing'), NAV_NOW))
    self.assertFalse(navigation_maneuver_near(nav_sm(enabled=False), NAV_NOW))
    self.assertFalse(navigation_maneuver_near(nav_sm(valid=False), NAV_NOW))
    self.assertFalse(navigation_maneuver_near(nav_sm(version=1), NAV_NOW))

  def test_missing_navigation_is_not_an_error(self):
    self.assertFalse(navigation_maneuver_near(FakeSM(messages={}, valid={}, logMonoTime={}), NAV_NOW))
    never_seen = FakeSM(messages={'starpilotNavigation': NS()}, valid={'starpilotNavigation': False},
                        logMonoTime={'starpilotNavigation': 0})
    self.assertFalse(navigation_maneuver_near(never_seen, NAV_NOW))

  def test_passing_suppressed_near_maneuver(self):
    self.assertFalse(any(run_passing(PassingAssist(), 20., maneuver_near=True)))
    assist = PassingAssist()
    run_passing(assist, PASSING_SUSTAIN_TIME - 1.)
    run_passing(assist, 1., maneuver_near=True)  # the sustain restarts after the maneuver
    self.assertFalse(any(run_passing(assist, PASSING_SUSTAIN_TIME - 1.)))
    self.assertEqual(run_passing(assist, 2.).count(True), 1)

  def test_return_right_dropped_near_maneuver(self):
    assist = ReturnRightAssist()
    run_return(assist, 2., left_lane_change_active=True)
    run_return(assist, 1., maneuver_near=True)
    self.assertFalse(any(run_return(assist, RETURN_FALLBACK_TIME + 5.)))

  def test_update_passes_maneuver_to_both_suggestions(self):
    from openpilot.cereal import log
    from openpilot.starpilot.car.hyundai import driver_prompts
    seen = []
    for sm_nav in (nav_sm(), nav_sm(distance=2000.)):
      prompts = driver_prompts.DriverPrompts(params=None)
      prompts.next_refresh_ns = 2 ** 62
      prompts.passing_enabled, prompts.parking_enabled = True, False
      prompts.brake_to_stop_enabled = prompts.sharp_curve_enabled = prompts.traffic_stopped_enabled = False
      calls = {}
      prompts.passing = NS(update=lambda dt, calls=calls, **kw: calls.setdefault('passing', kw['maneuver_near']) and False)
      prompts.return_right = NS(update=lambda dt, calls=calls, **kw: calls.setdefault('return', kw['maneuver_near']) and False)
      meta = NS(laneChangeState=log.LaneChangeState.off, laneChangeDirection=log.LaneChangeDirection.none)
      sm_nav.messages.update({'modelV2': NS(meta=meta), 'radarState': NS(leadOne=NS(present=True, dRel=40., vLead=20.))})
      sm_nav.valid.update({'modelV2': True, 'radarState': True})
      sm_nav.logMonoTime['starpilotCarState'] = 0
      sm_nav.seen = {'starpilotCarState': False}
      CS = NS(vEgo=22., vCruise=110., canValid=True, canTimeout=False, leftBlindspot=False, rightBlindspot=False,
              leftBlinker=False, rightBlinker=False, gearShifter=None, cruiseState=NS(enabled=True))
      with patch.object(driver_prompts, "adjacent_lane_available", lambda *args: True):
        self.assertEqual(prompts.update(sm_nav, CS, engaged=True, now_ns=NAV_NOW), [])
      seen.append(calls)
    self.assertEqual(seen, [{'passing': True, 'return': True}, {'passing': False, 'return': False}])


class StopSignTests(unittest.TestCase):
  def test_distance_carried_forward_then_stale(self):
    self.assertAlmostEqual(stop_sign_distance_now(10**9, 50., 10., 10**9 + 500_000_000), 45.)
    self.assertIsNone(stop_sign_distance_now(10**9, 50., 10., 10**9 + STOP_SIGN_HOLD_NS + 1))
    self.assertIsNone(stop_sign_distance_now(10**9, 50., 10., 10**9 - 1))
    self.assertIsNone(stop_sign_distance_now(0, 50., 10., 10**9))
    self.assertIsNone(stop_sign_distance_now(10**9, None, 10., 10**9))
    self.assertIsNone(stop_sign_distance_now(10**9, float('nan'), 10., 10**9))

  def test_brake_inside_comfortable_stop_distance_only(self):
    v = 25 * CV.MPH_TO_MS
    need = brake_to_stop_distance(v)
    self.assertTrue(stop_sign_brake_needed(need - 1., v))
    self.assertFalse(stop_sign_brake_needed(need + 5., v))
    self.assertFalse(stop_sign_brake_needed(None, v))
    self.assertFalse(stop_sign_brake_needed(5., 0.5))  # effectively stopped

  def test_car_stopped_before_the_sign(self):
    self.assertFalse(stop_sign_brake_needed(20., 9., lead_distance=15.))
    self.assertTrue(stop_sign_brake_needed(20., 9., lead_distance=60.))

  def test_priority_with_brake_to_stop_at_the_top(self):
    self.assertEqual(stock_cruise_warning(True, True, True, True), STOP_SIGN_EVENT)
    self.assertEqual(stock_cruise_warning(False, True, True, True), STOP_SIGN_EVENT)
    self.assertEqual(stock_cruise_warning(True, True, True, False), BRAKE_TO_STOP_EVENT)
    self.assertEqual(stock_cruise_warning(False, True, True, False), TRAFFIC_STOPPED_EVENT)

  def make_watch(self, confirmed_ns, distance_m):
    watch = StockStopSignWatch.__new__(StockStopSignWatch)
    watch.confirmation = NS(distance_m=distance_m, observe_message=lambda sm, **kw: confirmed_ns, reset=lambda: None)
    watch.confirmed_ns, watch.distance_m = 0, None
    return watch

  def watch_sm(self, lead=None):
    return FakeSM(messages={'deviceState': NS(startedMonoTime=1), 'radarState': NS(leadOne=lead or NS(present=False, dRel=0.))})

  def test_watch_uses_confirmed_range_and_holds_it(self):
    now = 10 ** 10
    watch = self.make_watch(now - 100_000_000, 20.)
    with patch.object(StockStopSignWatch, "_boot_offset_ns", staticmethod(lambda: 0)):
      self.assertTrue(watch.update(self.watch_sm(), NS(vEgo=13.), now))
      watch.confirmation.observe_message = lambda sm, **kw: 0  # one unmatched frame
      self.assertTrue(watch.update(self.watch_sm(), NS(vEgo=13.), now + 200_000_000))
      self.assertFalse(watch.update(self.watch_sm(), NS(vEgo=13.), now + STOP_SIGN_HOLD_NS + 1))
      watch = self.make_watch(now, 20.)
      self.assertFalse(watch.update(self.watch_sm(NS(present=True, dRel=12.)), NS(vEgo=13.), now))

  def test_watch_failure_is_contained(self):
    watch = self.make_watch(10 ** 10, 20.)
    with patch.object(StockStopSignWatch, "_boot_offset_ns", staticmethod(lambda: 0)):
      self.assertFalse(watch.update(FakeSM(messages={}), NS(vEgo=13.), 10 ** 10))
    with patch.object(StockStopSignWatch, "_boot_offset_ns", staticmethod(lambda: None)):
      self.assertFalse(self.make_watch(10 ** 10, 20.).update(self.watch_sm(), NS(vEgo=13.), 10 ** 10))


class StopSignUpdateTests(unittest.TestCase):
  NOW = StockCruiseUpdateTests.NOW

  def run_sign(self, *, sign, enabled=True, cp_long=False, brake=False):
    driver_prompts, prompts = StockCruiseUpdateTests.make(self)
    prompts.stop_sign_enabled = enabled
    prompts.stock_stop_sign = NS(update=lambda *args: sign, reset=lambda: None)
    return StockCruiseUpdateTests.run_updates(self, prompts, driver_prompts, brake=brake, cp_long=cp_long)

  def test_sign_wins_over_everything(self):
    self.assertTrue(all(r == [STOP_SIGN_EVENT] for r in self.run_sign(sign=True, brake=True)))

  def test_off_by_setting_or_on_openpilot_longitudinal(self):
    self.assertNotIn([STOP_SIGN_EVENT], self.run_sign(sign=True, enabled=False))
    self.assertFalse(any(self.run_sign(sign=True, cp_long=True)))

  def test_no_sign_falls_through(self):
    self.assertEqual(self.run_sign(sign=False)[-1], [TRAFFIC_STOPPED_EVENT])


if __name__ == '__main__':
  unittest.main()


class SteadyAlertTests(unittest.TestCase):
  """The 0000000c--312f40e3d3--10 drive: 'Stop Ahead' on at 609.41 s, off at 609.46 s, on again at 609.59 s."""
  def alert(self, event):
    return NS(event_type=event)

  def test_brief_gap_does_not_blink(self):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    stop = self.alert(MANUAL_STOP_EVENT)
    ms = 1_000_000
    shown = [bool(prompts._steady([stop] if want else [], t * ms))
             for t, want in ((609_410, True), (609_460, False), (609_510, False), (609_590, True), (609_640, True))]
    self.assertEqual(shown, [True] * 5)

  def test_minimum_on_time_then_clears(self):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    stop = self.alert(MANUAL_STOP_EVENT)
    self.assertTrue(prompts._steady([stop], 0))
    self.assertTrue(prompts._steady([], driver_prompts.ALERT_MIN_ON_NS - 1))
    self.assertEqual(prompts._steady([], driver_prompts.ALERT_MIN_ON_NS + 1), [])

  def test_one_shot_prompts_are_not_held(self):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    passing = self.alert(driver_prompts.PASSING_EVENT)
    prompts._steady([passing], 0)
    self.assertEqual(prompts._steady([], 100), [])

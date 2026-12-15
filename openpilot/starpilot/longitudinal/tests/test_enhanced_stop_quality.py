"""Late light alert (display only) and the opt-in smoother final approach."""
from dataclasses import replace
import math
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from openpilot.starpilot.longitudinal import enhanced_stop
from openpilot.starpilot.longitudinal.enhanced_stop import (
  LATE_LIGHT_ALERT_NS, LATE_LIGHT_DECEL_MPS2, MODEL_APPROACH_DECEL, SMOOTH_FINISH_DECEL, SMOOTH_FINISH_TAPER_M, STOP_KIND_LIGHT,
  EnhancedStop, StopFrame, approach_ceiling, late_light, required_stop_decel, vehicle_tune,
)
from openpilot.starpilot.longitudinal.enhanced_stop_alert import late_stop_alert_active
from openpilot.starpilot.longitudinal.missed_stop import StopContext, classify

BASE = 100_000_000_000
TICK = 50_000_000


def frame(tick, **changes):
  return replace(StopFrame(BASE + tick * TICK, 10., 80., True, False, False, False, True, False,
                           False, False, 200., 30., False, 0., False, 0.), **changes)


def approach(tune, *, speed, line_m, ticks=400, offset_ft=0, owner=None, frame_changes=None, brake=2.0):
  """Closed-loop-ish light approach: the car slows to the plan's ceiling at up to `brake` m/s^2."""
  owner = owner or EnhancedStop()
  plans, travelled = [], 0.
  for tick in range(ticks):
    horizon = max(0.5, line_m - travelled)
    plan = owner.step(frame(tick, speed_mps=speed, horizon_m=horizon, model_should_stop=horizon < 20.,
                            raw_model_stopped=horizon < 50., **(frame_changes(tick) if frame_changes else {})), tune, offset_ft)
    plans.append(plan)
    target = plan.speed_ceiling_mps if plan.speed_ceiling_mps is not None else speed
    speed = max(0., speed - brake * .05) if target < speed else speed
    travelled += speed * .05
    if speed == 0.:
      break
  return plans


def open_loop(tune, speeds, horizons, offset_ft=0):
  owner = EnhancedStop()
  return [owner.step(frame(tick, speed_mps=speed, horizon_m=horizon, model_should_stop=horizon < 20., raw_model_stopped=horizon < 50.),
                     tune, offset_ft)
          for tick, (speed, horizon) in enumerate(zip(speeds, horizons, strict=True))]


class LateLightDecisionTests(unittest.TestCase):
  def test_required_decel_is_v_squared_over_twice_distance(self):
    self.assertAlmostEqual(required_stop_decel(20., 50.), 4.)
    self.assertAlmostEqual(required_stop_decel(10., 0.), 100.)  # distance floored at 0.5 m
    self.assertEqual(required_stop_decel(0., 10.), 0.)
    self.assertEqual(required_stop_decel(math.nan, 10.), 0.)

  def test_threshold_and_low_speed_gate(self):
    self.assertEqual(LATE_LIGHT_DECEL_MPS2, 3.0)
    self.assertTrue(late_light(20., 60.))      # 3.33 m/s^2
    self.assertFalse(late_light(20., 70.))     # 2.86 m/s^2
    self.assertFalse(late_light(5., 2.))       # slow: not urgent even though 6.25 m/s^2
    self.assertFalse(late_light(20., math.nan))

  def test_late_light_commit_raises_short_display_flag(self):
    plans = approach(StopTune_default(), speed=20., line_m=45.)
    late = [plan for plan in plans if plan.late_light]
    self.assertTrue(late)
    first = next(i for i, plan in enumerate(plans) if plan.forcing)
    self.assertTrue(plans[first].late_light)
    self.assertEqual(plans[first].stop_kind, STOP_KIND_LIGHT)
    self.assertFalse(any(plan.late_light for plan in plans[:first]))
    self.assertTrue(all(plan.forcing for plan in late))
    span = late[-1].model_ns - late[0].model_ns
    self.assertLess(span, LATE_LIGHT_ALERT_NS)
    self.assertGreater(span, LATE_LIGHT_ALERT_NS - 2 * TICK)
    self.assertFalse(plans[-1].late_light)

  def test_alert_never_changes_braking(self):
    with_alert = approach(StopTune_default(), speed=20., line_m=45.)
    with patch.object(enhanced_stop, 'late_light', return_value=False):
      without = approach(StopTune_default(), speed=20., line_m=45.)
    self.assertTrue(any(plan.late_light for plan in with_alert))
    self.assertFalse(any(plan.late_light for plan in without))
    self.assertEqual([replace(plan, late_light=False) for plan in with_alert], without)

  def test_early_light_does_not_alert(self):
    for vehicle in ('HYUNDAI_SANTA_FE_2022', 'HYUNDAI_IONIQ_6', 'OTHER'):
      plans = approach(vehicle_tune(vehicle), speed=13., line_m=95.)
      self.assertTrue(any(plan.forcing for plan in plans), vehicle)
      self.assertFalse(any(plan.late_light for plan in plans), vehicle)

  def test_sign_stop_does_not_alert(self):
    plans = approach(StopTune_default(), speed=15., line_m=25., frame_changes=lambda _: {'light': False, 'sign': True})
    self.assertTrue(any(plan.forcing for plan in plans))
    self.assertFalse(any(plan.late_light for plan in plans))

  def test_driver_override_clears_alert(self):
    plans = approach(StopTune_default(), speed=20., line_m=45., ticks=40,
                     frame_changes=lambda tick: {'pedal_override': tick >= 14})
    self.assertTrue(any(plan.late_light for plan in plans[:14]))
    self.assertFalse(any(plan.late_light for plan in plans[14:]))

  def test_missed_stop_context_reports_late_light(self):
    ctx = StopContext(1, 15., True, True, True, False, 20., True, True, False, 20., .5, False, False, 0., False, False,
                      False, False, late_light=True)
    reason, detail = classify(ctx, -1.)
    self.assertEqual(reason, 'stopping_too_gently')
    self.assertTrue(detail['lateLight'])
    self.assertNotIn('lateLight', classify(replace(ctx, late_light=False), -1.)[1])


class LightStopBiasTests(unittest.TestCase):
  def test_santa_fe_light_stops_move_forward_but_sign_stops_do_not(self):
    tune = vehicle_tune('HYUNDAI_SANTA_FE_2022')
    self.assertEqual(tune.light_bias_m, 2.5)
    plain = replace(tune, light_bias_m=0.)
    first_light = EnhancedStop().step(frame(0, horizon_m=60.), tune, 0)
    first_plain = EnhancedStop().step(frame(0, horizon_m=60.), plain, 0)
    self.assertAlmostEqual(first_light.obstacle_m - first_plain.obstacle_m, 2.5, places=3)
    sign = {'light': False, 'sign': True}
    first_sign = EnhancedStop().step(frame(0, horizon_m=60., **sign), tune, 0)
    first_sign_plain = EnhancedStop().step(frame(0, horizon_m=60., **sign), plain, 0)
    self.assertEqual(first_sign.obstacle_m, first_sign_plain.obstacle_m)

  def test_other_cars_unchanged(self):
    self.assertEqual(vehicle_tune('OTHER').light_bias_m, 0.)


def StopTune_default():
  return vehicle_tune('HYUNDAI_SANTA_FE_2022')


class LateStopAlertPresentationTests(unittest.TestCase):
  def sm(self, *, late=True, stamp=1_000, valid=True, version=1):
    name = 'starpilotLongitudinalPlan'
    plan = SimpleNamespace(version=version, lateStopAlert=late)

    class SM(dict):
      pass
    sm = SM({name: plan})
    sm.seen, sm.valid, sm.alive, sm.logMonoTime = {name: True}, {name: valid}, {name: True}, {name: stamp}
    return sm

  cp = SimpleNamespace(openpilotLongitudinalControl=True, passive=False, dashcamOnly=False, notCar=False)

  def test_fresh_plan_drives_alert(self):
    self.assertTrue(late_stop_alert_active(self.sm(), self.cp, enabled=True, brake_pressed=False, now_ns=2_000))

  def test_alert_suppressed_when_stale_invalid_off_or_braking(self):
    now = 1_000 + 300_000_000
    self.assertFalse(late_stop_alert_active(self.sm(), self.cp, enabled=True, brake_pressed=False, now_ns=now))
    self.assertFalse(late_stop_alert_active(self.sm(valid=False), self.cp, enabled=True, brake_pressed=False, now_ns=2_000))
    self.assertFalse(late_stop_alert_active(self.sm(late=False), self.cp, enabled=True, brake_pressed=False, now_ns=2_000))
    self.assertFalse(late_stop_alert_active(self.sm(version=2), self.cp, enabled=True, brake_pressed=False, now_ns=2_000))
    self.assertFalse(late_stop_alert_active(self.sm(), self.cp, enabled=False, brake_pressed=False, now_ns=2_000))
    self.assertFalse(late_stop_alert_active(self.sm(), self.cp, enabled=True, brake_pressed=True, now_ns=2_000))
    self.assertFalse(late_stop_alert_active({}, self.cp, enabled=True, brake_pressed=False, now_ns=2_000))


class SmoothFinishTests(unittest.TestCase):
  def test_ceiling_profile_is_continuous_and_never_above_default(self):
    for decel in (MODEL_APPROACH_DECEL, 1.0):
      previous = None
      for step in range(0, 6001):
        remaining = step * .01
        default = approach_ceiling(decel, remaining)
        smooth = approach_ceiling(decel, remaining, SMOOTH_FINISH_TAPER_M, SMOOTH_FINISH_DECEL)
        self.assertLessEqual(smooth, default + 1e-12)
        if 0 < remaining <= SMOOTH_FINISH_TAPER_M:
          self.assertLess(smooth, default)
          self.assertAlmostEqual(smooth, math.sqrt(2 * SMOOTH_FINISH_DECEL * remaining))
        if previous is not None:
          self.assertLess(abs(smooth - previous), .1)  # no step at the taper boundary
        previous = smooth
      below = approach_ceiling(decel, SMOOTH_FINISH_TAPER_M - 1e-9, SMOOTH_FINISH_TAPER_M, SMOOTH_FINISH_DECEL)
      above = approach_ceiling(decel, SMOOTH_FINISH_TAPER_M + 1e-9, SMOOTH_FINISH_TAPER_M, SMOOTH_FINISH_DECEL)
      self.assertAlmostEqual(below, above, places=6)

  def test_disabled_taper_is_exactly_the_legacy_formula(self):
    for remaining in (-3., 0., .1, 5., 10., 37.5):
      self.assertEqual(approach_ceiling(.65, remaining), math.sqrt(2 * .65 * max(0, remaining)))
      self.assertEqual(approach_ceiling(.65, remaining, 0., SMOOTH_FINISH_DECEL), math.sqrt(2 * .65 * max(0, remaining)))
      self.assertEqual(approach_ceiling(.65, remaining, 10., .9), math.sqrt(2 * .65 * max(0, remaining)))  # never raises it

  def sample(self):
    speeds = [max(0., 13. - .06 * tick) for tick in range(260)]
    horizons, travelled = [], 0.
    for speed in speeds:
      horizons.append(max(.5, 70. - travelled))
      travelled += speed * .05
    return speeds, horizons

  def test_off_matches_legacy_ceiling_for_sample_approach(self):
    speeds, horizons = self.sample()
    for vehicle in ('HYUNDAI_SANTA_FE_2022', 'HYUNDAI_IONIQ_6', 'OTHER'):
      tune = vehicle_tune(vehicle)
      self.assertEqual(tune.final_taper_m, 0.)
      plans = open_loop(tune, speeds, horizons)
      self.assertEqual(plans, open_loop(replace(tune, final_decel=.1), speeds, horizons))
      checked = 0
      for plan in plans:
        if plan.forcing and plan.speed_ceiling_mps not in (None, 0.):
          floor = .5 if tune.distance_control else tune.handoff_m
          legacy = math.sqrt(2 * MODEL_APPROACH_DECEL * max(0, plan.tracked_distance_m + tune.light_bias_m - floor))
          self.assertAlmostEqual(plan.speed_ceiling_mps, legacy, msg=vehicle)
          checked += 1
      self.assertGreater(checked, 20, vehicle)

  def test_on_keeps_stop_point_and_lowers_final_ceiling(self):
    speeds, horizons = self.sample()
    for vehicle in ('HYUNDAI_SANTA_FE_2022', 'HYUNDAI_IONIQ_6', 'OTHER'):
      tune = vehicle_tune(vehicle)
      off = open_loop(tune, speeds, horizons)
      on = open_loop(replace(tune, final_taper_m=SMOOTH_FINISH_TAPER_M), speeds, horizons)
      lower = 0
      for a, b in zip(off, on, strict=True):
        self.assertEqual(replace(a, speed_ceiling_mps=None), replace(b, speed_ceiling_mps=None), vehicle)
        self.assertEqual(a.speed_ceiling_mps is None, b.speed_ceiling_mps is None)
        if a.speed_ceiling_mps is not None:
          self.assertLessEqual(b.speed_ceiling_mps, a.speed_ceiling_mps + 1e-12)
          if b.speed_ceiling_mps < a.speed_ceiling_mps - .05:
            lower += 1
      self.assertGreater(lower, 5, vehicle)
      ceilings = [plan.speed_ceiling_mps for plan in on if plan.forcing and plan.speed_ceiling_mps is not None]
      self.assertTrue(all(abs(x - y) < 1. for x, y in zip(ceilings, ceilings[1:], strict=False)), vehicle)


class SmoothFinishPreferenceTests(unittest.TestCase):
  def owner(self, values):
    from openpilot.starpilot.longitudinal import enhanced_stop_runtime as runtime
    owner = runtime.EnhancedStopRuntime.__new__(runtime.EnhancedStopRuntime)
    owner.params = None
    owner.next_refresh_ns = 0
    owner.sources = None
    owner.offset = 0
    owner.smooth_finish = False
    owner.enabled = False
    owner.takeoff_preferences_valid = False
    owner.reset = lambda: None
    with patch.object(runtime, 'read_saved', side_effect=lambda _params, key, _limit: values.get(key, (None, True))):
      owner._preferences(1)
    return owner

  def test_default_off_and_only_exact_one_enables(self):
    self.assertFalse(self.owner({'ForceStops': (b'1', True)}).smooth_finish)
    self.assertTrue(self.owner({'ForceStops': (b'1', True), 'EnhancedStopSmoothFinish': (b'1', True)}).smooth_finish)
    self.assertFalse(self.owner({'ForceStops': (b'1', True), 'EnhancedStopSmoothFinish': (b'0', True)}).smooth_finish)
    self.assertFalse(self.owner({'ForceStops': (b'1', True), 'EnhancedStopSmoothFinish': (b'1', False)}).smooth_finish)

  def test_bad_smooth_value_never_disables_enhanced_stop(self):
    owner = self.owner({'ForceStops': (b'1', True), 'EnhancedStopSmoothFinish': (b'garbage', False)})
    self.assertTrue(owner.enabled)
    self.assertFalse(owner.smooth_finish)


if __name__ == '__main__':
  unittest.main()

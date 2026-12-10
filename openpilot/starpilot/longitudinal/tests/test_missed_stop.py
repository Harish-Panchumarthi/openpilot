"""Missed-stop diagnostics and the display-only stop kind."""

import json
import tempfile
from pathlib import Path
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import STOP_KIND_LIGHT, STOP_KIND_NONE, EnhancedStop
from openpilot.starpilot.longitudinal.missed_stop import MissedStopMonitor, StopContext, classify
from openpilot.starpilot.longitudinal.tests.test_lead_beyond_stop import LIGHT_BEHIND_LEAD, approach

NOW = 100_000_000_000


def ctx(**changes):
  values = {'sample_ns': NOW, 'speed_mps': 12., 'enabled': True, 'perception': True, 'light': True, 'sign': False, 'horizon_m': 40.,
            'forcing': False, 'from_light': False, 'sign_confirmed': False, 'stop_distance_m': 0., 'commit_timer_s': .2,
            'overridden': False, 'lead_present': False, 'lead_distance_m': 0., 'lead_masked': False, 'stop_before_lead': False,
            'curve': False, 'blinker': False}
  values.update(changes)
  return StopContext(**values)


class ClassifyTests(unittest.TestCase):
  def test_reasons_most_specific_first(self):
    self.assertEqual(classify(ctx(forcing=True, stop_distance_m=20.), -1.)[0], 'stopping_too_gently')
    self.assertEqual(classify(ctx(enabled=False), 0.)[0], 'enhanced_stop_off')
    self.assertEqual(classify(ctx(perception=False), 0.)[0], 'perception_unavailable')
    self.assertEqual(classify(ctx(lead_masked=True, lead_present=True, lead_distance_m=55.), 0.)[0], 'lead_masked')
    self.assertEqual(classify(ctx(overridden=True), 0.)[0], 'driver_override_window')
    self.assertEqual(classify(ctx(curve=True), 0.)[0], 'curve_or_turn')
    self.assertEqual(classify(ctx(), 0.)[0], 'not_committed_yet')
    self.assertEqual(classify(ctx(light=False), 0.)[0], 'light_not_detected')

  def test_gentle_stop_reports_required_decel(self):
    _, detail = classify(ctx(forcing=True, speed_mps=10., stop_distance_m=25.), -.8)
    self.assertEqual(detail['requiredDecel'], 2.0)
    self.assertEqual(detail['measuredAccel'], -.8)


class MonitorTests(unittest.TestCase):
  def setUp(self):
    self.reports = []
    self.monitor = MissedStopMonitor(emit=self.reports.append)

  def brake(self, at_ns, *, speed=12., pressed=True):
    return self.monitor.on_sample(at_ns, brake_pressed=pressed, speed_mps=speed, accel_mps2=-1.)

  def test_reports_once_on_the_brake_edge(self):
    self.monitor.record(ctx(lead_masked=True))
    self.assertEqual(self.brake(NOW + 50_000_000)['reason'], 'lead_masked')
    self.assertIsNone(self.brake(NOW + 100_000_000))  # still held: not a new edge
    self.assertEqual(len(self.reports), 1)

  def test_ignores_non_stop_scenes_slow_speeds_and_old_context(self):
    self.monitor.record(ctx(light=False, horizon_m=150.))
    self.assertIsNone(self.brake(NOW + 50_000_000))
    self.monitor.reset()
    self.monitor.record(ctx())
    self.assertIsNone(self.brake(NOW + 50_000_000, speed=2.))
    self.monitor.reset()
    self.monitor.record(ctx())
    self.assertIsNone(self.brake(NOW + 4_000_000_000))
    self.assertEqual(self.reports, [])

  def test_cooldown(self):
    self.monitor.record(ctx())
    self.assertIsNotNone(self.brake(NOW))
    self.brake(NOW + 1, pressed=False)
    self.monitor.record(ctx(sample_ns=NOW + 2_000_000_000))
    self.assertIsNone(self.brake(NOW + 2_000_000_001))

  def test_writes_local_json_lines(self):
    with tempfile.TemporaryDirectory() as d:
      path = Path(d) / 'diag' / 'missed_stops.jsonl'
      monitor = MissedStopMonitor(emit=lambda report: None, path=path)
      monitor.record(ctx())
      monitor.on_sample(NOW, brake_pressed=True, speed_mps=12., accel_mps2=-1.)
      line = json.loads(path.read_text().strip())
      self.assertEqual(line['reason'], 'not_committed_yet')


class StopKindTests(unittest.TestCase):
  def test_light_approach_and_forcing_report_light(self):
    owner = EnhancedStop()
    plan = approach(owner, 40, speed_mps=12., horizon_m=45., light=True)
    self.assertTrue(plan.forcing)
    self.assertEqual(plan.stop_kind, STOP_KIND_LIGHT)

  def test_lead_masked_stop_reports_none_and_flags_the_mask(self):
    owner = EnhancedStop()
    plan = approach(owner, 40, **LIGHT_BEHIND_LEAD)
    self.assertEqual(plan.stop_kind, STOP_KIND_NONE)
    self.assertTrue(owner.lead_masked)


if __name__ == '__main__':
  unittest.main()

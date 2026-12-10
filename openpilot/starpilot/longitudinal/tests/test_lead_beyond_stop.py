"""A lead that already crossed the stop line must not veto or cancel a light stop."""

from dataclasses import replace
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import EnhancedStop, vehicle_tune
from openpilot.starpilot.longitudinal.tests.test_force_stop import frame


def approach(owner, ticks, start=0, **changes):
  tune = vehicle_tune('OTHER')
  plan = None
  for tick in range(start, start + ticks):
    plan = owner.step(frame(tick, **changes), tune)
  return plan


# Red light 45 m ahead; a lead 60 m out at our speed is inside the 75 m lead veto.
LIGHT_BEHIND_LEAD = {'speed_mps': 12., 'horizon_m': 45., 'light': True,
                     'lead_present': True, 'lead_distance_m': 60., 'lead_speed_mps': 11.}


class LeadBeyondStopTests(unittest.TestCase):
  def test_lead_before_the_line_still_vetoes(self):
    plan = approach(EnhancedStop(), 30, **LIGHT_BEHIND_LEAD)
    self.assertFalse(plan.forcing)

  def test_lead_past_the_line_does_not_veto(self):
    plan = approach(EnhancedStop(), 30, stop_before_lead=True, **LIGHT_BEHIND_LEAD)
    self.assertTrue(plan.forcing)

  def test_committed_stop_survives_losing_the_evidence_while_the_lead_stays_beyond(self):
    owner = EnhancedStop()
    self.assertTrue(approach(owner, 30, stop_before_lead=True, **LIGHT_BEHIND_LEAD).forcing)
    # Slowing for the line: the detector's evidence (> 5 m/s) is gone, the lead drove on.
    plan = approach(owner, 10, start=30, speed_mps=4., horizon_m=20., light=True,
                    lead_present=True, lead_distance_m=80., lead_speed_mps=11.)
    self.assertTrue(plan.forcing)

  def test_latch_releases_when_a_lead_is_inside_the_stop_point(self):
    owner = EnhancedStop()
    self.assertTrue(approach(owner, 30, stop_before_lead=True, **LIGHT_BEHIND_LEAD).forcing)
    plan = approach(owner, 2, start=30, speed_mps=8., horizon_m=30., light=True,
                    lead_present=True, lead_distance_m=5., lead_speed_mps=0.)
    self.assertFalse(owner.lead_beyond_stop)
    self.assertFalse(plan.forcing)


class LightDetectionTimeTests(unittest.TestCase):
  def test_enhanced_stop_keeps_detecting_with_the_cem_light_trigger_off(self):
    from openpilot.starpilot.conditional_mode.preferences import CEMOptions
    from openpilot.starpilot.longitudinal.enhanced_stop_runtime import ENHANCED_STOP_DETECTION_S, light_detection_time
    off = replace(CEMOptions(), stop_lights=False)
    self.assertEqual(light_detection_time(off, True, False), ENHANCED_STOP_DETECTION_S)
    self.assertEqual(light_detection_time(off, False, False), 0.0)
    on = replace(CEMOptions(), stop_lights=True, model_stop_s=7.7)
    self.assertEqual(light_detection_time(on, True, False), 7.7)


if __name__ == '__main__':
  unittest.main()

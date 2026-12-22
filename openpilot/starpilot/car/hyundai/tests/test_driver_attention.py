from types import SimpleNamespace as NS
import unittest

from openpilot.cereal import log
from openpilot.starpilot.car.hyundai.driver_prompts import (
  ATTENTION_GATED, AUTO_HOLD_EVENT, BRAKE_TO_STOP_EVENT, HIGH_BEAM_EVENT, LANE_ENDS_EVENT, MANUAL_STOP_EVENT,
  MERGING_EVENT, SHARP_CURVE_EVENT, STOP_SIGN_EVENT, TRAFFIC_STOPPED_EVENT, attention_filter, driver_attentive, late_stop,
)


def monitoring(policy='vision', face=True, distracted=False, awareness=100):
  dm = log.DriverMonitoringState.new_message()
  dm.activePolicy = policy
  dm.visionPolicyState.faceDetected = face
  dm.visionPolicyState.isDistracted = distracted
  dm.visionPolicyState.awarenessPercent = awareness
  return dm


class Sub(dict):
  def __init__(self, dm=None, seen=True, valid=True):
    super().__init__()
    if dm is not None:
      self['driverMonitoringState'] = dm
    self.seen = {'driverMonitoringState': seen and dm is not None}
    self.valid = {'driverMonitoringState': valid}


def alert(event_type):
  return NS(event_type=event_type)


class DriverAttentiveTests(unittest.TestCase):
  def test_watching_the_road(self):
    self.assertTrue(driver_attentive(Sub(monitoring())))

  def test_looking_away_or_no_face(self):
    self.assertFalse(driver_attentive(Sub(monitoring(distracted=True))))
    self.assertFalse(driver_attentive(Sub(monitoring(face=False))))
    self.assertFalse(driver_attentive(Sub(monitoring(awareness=60))))

  def test_unknown_counts_as_not_watching(self):
    self.assertFalse(driver_attentive(Sub()))
    self.assertFalse(driver_attentive(Sub(monitoring(), valid=False)))
    self.assertFalse(driver_attentive(Sub(monitoring(policy='wheeltouch'))))
    self.assertFalse(driver_attentive(None))


class AttentionFilterTests(unittest.TestCase):
  def test_road_heads_ups_held_back_while_watching(self):
    for event in (BRAKE_TO_STOP_EVENT, STOP_SIGN_EVENT, MANUAL_STOP_EVENT, TRAFFIC_STOPPED_EVENT, SHARP_CURVE_EVENT,
                  LANE_ENDS_EVENT, MERGING_EVENT, HIGH_BEAM_EVENT, AUTO_HOLD_EVENT):
      self.assertIn(event, ATTENTION_GATED)
      self.assertEqual(attention_filter([alert(event)], attentive=True, stop_is_late=False), [])
      self.assertEqual(len(attention_filter([alert(event)], attentive=False, stop_is_late=False)), 1)

  def test_safety_alerts_never_held_back(self):
    for event in ('parkingObstacle', 'turnBlindspot', 'rearBelt', 'slipperyRoad', None):
      self.assertEqual(len(attention_filter([alert(event)], attentive=True, stop_is_late=False)), 1)

  def test_late_stop_warns_even_when_watching(self):
    for event in (BRAKE_TO_STOP_EVENT, STOP_SIGN_EVENT, MANUAL_STOP_EVENT):
      self.assertEqual(len(attention_filter([alert(event)], attentive=True, stop_is_late=True)), 1)
    self.assertEqual(attention_filter([alert(SHARP_CURVE_EVENT)], attentive=True, stop_is_late=True), [])

  def test_late_stop_threshold(self):
    self.assertTrue(late_stop(20.0, 60.0))   # 3.3 m/s^2 needed
    self.assertFalse(late_stop(20.0, 100.0))  # 2.0 m/s^2
    self.assertFalse(late_stop(20.0, None))
    self.assertFalse(late_stop(0.0, 5.0))
    self.assertFalse(late_stop(20.0, float('nan')))


if __name__ == '__main__':
  unittest.main()

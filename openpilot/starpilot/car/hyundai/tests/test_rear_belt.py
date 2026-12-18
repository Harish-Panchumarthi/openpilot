from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from openpilot.starpilot.car.hyundai.rear_belt import (
  DRIVER_LEARN_S, KEY, REAR_BUCKLED_S, REAR_UNBUCKLED_S, RearBeltMonitor, requested, seat_text,
)

DT = 0.1
BUCKLED, OTHER = 2, 1


def run(monitor, seconds, **kwargs):
  values = {'available': True, 'driver_latched': True, 'driver_code': BUCKLED, 'rear_codes': (OTHER, OTHER, OTHER),
            'forward_gear': True, 'park': False}
  values.update(kwargs)
  out = ()
  for _ in range(round(seconds / DT)):
    out = monitor.update(DT, **values)
  return out


def learned():
  monitor = RearBeltMonitor()
  run(monitor, DRIVER_LEARN_S + .2)
  return monitor


class RearBeltMonitorTests(unittest.TestCase):
  def test_learns_buckled_value_from_driver(self):
    monitor = RearBeltMonitor()
    run(monitor, DRIVER_LEARN_S - .3)
    self.assertIsNone(monitor.buckled_code)
    run(monitor, .5)
    self.assertEqual(monitor.buckled_code, BUCKLED)

  def test_never_learns_while_driver_unlatched(self):
    monitor = RearBeltMonitor()
    run(monitor, 10., driver_latched=False)
    self.assertIsNone(monitor.buckled_code)
    self.assertEqual(run(monitor, 5., driver_latched=False, rear_codes=(BUCKLED, OTHER, OTHER)), ())

  def test_alerts_when_a_buckled_rear_belt_comes_undone_while_driving(self):
    monitor = learned()
    run(monitor, REAR_BUCKLED_S + .2, rear_codes=(BUCKLED, OTHER, BUCKLED))
    self.assertEqual(run(monitor, REAR_UNBUCKLED_S - .3, rear_codes=(OTHER, OTHER, BUCKLED)), ())
    self.assertEqual(run(monitor, .5, rear_codes=(OTHER, OTHER, BUCKLED)), (0,))
    self.assertEqual(run(monitor, .3, rear_codes=(BUCKLED, OTHER, BUCKLED)), ())  # buckled again

  def test_empty_or_never_buckled_seat_never_alerts(self):
    monitor = learned()
    self.assertEqual(run(monitor, 30.), ())

  def test_short_blip_and_not_in_forward_gear(self):
    monitor = learned()
    run(monitor, REAR_BUCKLED_S - .3, rear_codes=(BUCKLED, OTHER, OTHER))  # too short to count
    self.assertEqual(run(monitor, 5.), ())
    run(monitor, REAR_BUCKLED_S + .2, rear_codes=(OTHER, OTHER, BUCKLED))
    self.assertEqual(run(monitor, 5., forward_gear=False), ())
    self.assertEqual(run(monitor, .2), (2,))

  def test_park_clears_the_trip(self):
    monitor = learned()
    run(monitor, REAR_BUCKLED_S + .2, rear_codes=(BUCKLED, BUCKLED, OTHER))
    run(monitor, 1., park=True, forward_gear=False)
    self.assertEqual(run(monitor, 5.), ())

  def test_missing_data_never_alerts_or_counts(self):
    monitor = learned()
    run(monitor, REAR_BUCKLED_S + .2, rear_codes=(BUCKLED, OTHER, OTHER))
    self.assertEqual(run(monitor, 5., available=False), ())
    self.assertEqual(run(monitor, 5., rear_codes=(OTHER, OTHER)), ())

  def test_seat_text_and_requested(self):
    self.assertEqual(seat_text((0, 2)), "Rear Left, Rear Right")
    self.assertFalse(requested(None))
    with patch('openpilot.starpilot.car.hyundai.rear_belt.read_saved', lambda params, key, limit: (b'1', True)):
      self.assertTrue(requested(object()))
    with patch('openpilot.starpilot.car.hyundai.rear_belt.read_saved', lambda params, key, limit: (None, True)):
      self.assertFalse(requested(object()))


class FakeSM(NS):
  def __getitem__(self, key):
    return self.messages[key]


class RearBeltPromptTests(unittest.TestCase):
  NOW = 50_000_000_000

  def test_prompt_alerts_only_when_enabled(self):
    from opendbc.car.structs import car
    from openpilot.starpilot.car.hyundai import driver_prompts
    for enabled, expected in ((True, [driver_prompts.REAR_BELT_EVENT]), (False, [])):
      prompts = driver_prompts.DriverPrompts(params=None)
      prompts.next_refresh_ns = 2 ** 62
      prompts.parking_enabled = prompts.manual_stop_enabled = False
      prompts.rear_belt_enabled = enabled
      CS = NS(vEgo=10., aEgo=0., gearShifter=car.CarState.GearShifter.drive, canValid=True, canTimeout=False,
              cruiseState=NS(enabled=False), leftBlinker=False, rightBlinker=False, seatbeltUnlatched=False)
      out = []
      with patch.object(driver_prompts, "_alert", lambda *args: args[-1]):
        for i in range(75):
          rear = (2, 1, 1) if i < 40 else (1, 1, 1)
          now = self.NOW + i * 100_000_000
          sm = FakeSM(messages={'starpilotCarState': NS(rearBeltsAvailable=True, driverBeltIndicator=2,
                                                        rearBeltIndicators=list(rear), parkingSensorsAvailable=False,
                                                        parkingSensorLevels=[0] * 6)},
                      seen={'starpilotCarState': True}, logMonoTime={'starpilotCarState': now - 10_000_000},
                      valid={'modelV2': False, 'radarState': False})
          out = prompts.update(sm, CS, engaged=False, now_ns=now, cp=None)
      self.assertEqual(out, expected)

  def test_setting_registered_default_on(self):
    from pathlib import Path
    from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
    from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS
    self.assertIn(KEY, VEHICLE_BOOL_KEYS)
    self.assertIs(BOOL_DEFAULTS[KEY], True)  # switched on once at startup (autonomy_defaults)
    header = (Path(__file__).resolve().parents[4] / "common" / "params_keys.h").read_text()
    self.assertIn('{"RearSeatBeltAlerts", {PERSISTENT, BOOL, "1"}}', header)

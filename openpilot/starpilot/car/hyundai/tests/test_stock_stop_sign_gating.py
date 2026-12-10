"""Vision-process gating for the opt-in factory-cruise stop-sign warning.

openpilot-longitudinal cars must be gated exactly as before (ForceStops / SLC vision only).
"""
import os
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from opendbc.car.hyundai.values import HyundaiFlags

from openpilot.starpilot import feature_runtime
from openpilot.starpilot.car.hyundai.driver_prompt_settings import stock_stop_sign_supported


def car_params(*, op_long=False, brand='hyundai', flags=0, **changes):
  cp = NS(brand=brand, notCar=False, flags=flags, carFingerprint='HYUNDAI_SANTA_FE_2022', passive=False,
          dashcamOnly=False, openpilotLongitudinalControl=op_long)
  for key, value in changes.items():
    setattr(cp, key, value)
  return cp


def saved(values):
  return lambda params, key, limit=4096: (values[key], True) if key in values else (None, True)


NO_SLC = NS(enabled=False, display=False, selection=NS(slots=()))


class StockStopSignAdmissionTests(unittest.TestCase):
  def enabled(self, cp, values, feature='stock_stop_sign'):
    with patch.object(feature_runtime, '_read', saved(values)):
      return feature_runtime.enabled(None, cp, feature, {})

  def test_requested_only_when_opted_in_and_not_safe_mode(self):
    with patch.object(feature_runtime, '_read', saved({})):
      self.assertFalse(feature_runtime.requested(None, 'stock_stop_sign'))
    with patch.object(feature_runtime, '_read', saved({'StockStopSignAlerts': b'1'})):
      self.assertTrue(feature_runtime.requested(None, 'stock_stop_sign'))
    with patch.object(feature_runtime, '_read', saved({'StockStopSignAlerts': b'1', 'SafeMode': b'1'})):
      self.assertFalse(feature_runtime.requested(None, 'stock_stop_sign'))

  def test_factory_cruise_hyundai_only(self):
    on = {'StockStopSignAlerts': b'1'}
    self.assertTrue(self.enabled(car_params(), on))
    self.assertFalse(self.enabled(car_params(), {}))
    self.assertFalse(self.enabled(car_params(op_long=True), on))
    self.assertFalse(self.enabled(car_params(flags=int(HyundaiFlags.CANFD)), on))
    self.assertFalse(self.enabled(car_params(brand='toyota'), on))
    self.assertFalse(self.enabled(car_params(dashcamOnly=True), on))
    self.assertFalse(self.enabled(None, on))
    self.assertFalse(stock_stop_sign_supported(car_params(op_long=None)))

  def test_openpilot_longitudinal_vision_stop_unchanged(self):
    for values in ({}, {'StockStopSignAlerts': b'1'}):
      with self.subTest(values=values):
        self.assertFalse(self.enabled(car_params(op_long=True), values, 'vision_stop'))
        self.assertTrue(self.enabled(car_params(op_long=True), {**values, 'ForceStops': b'1'}, 'vision_stop'))
        # Factory cruise still never admits the ForceStops control task.
        self.assertFalse(self.enabled(car_params(), {**values, 'ForceStops': b'1'}, 'vision_stop'))


class ProducerTaskTests(unittest.TestCase):
  def tasks(self, cp, values):
    from openpilot.starpilot.speed_limits.vision import producer
    with patch.object(feature_runtime, '_read', saved(values)), \
         patch.object(feature_runtime, 'read_slc_settings', lambda params: NO_SLC), \
         patch.dict(os.environ, {}, clear=True):
      return producer._requested_tasks(None, cp)

  def test_stop_task_for_opted_in_factory_cruise(self):
    self.assertEqual(self.tasks(car_params(), {'StockStopSignAlerts': b'1'}), (False, True))
    self.assertEqual(self.tasks(car_params(), {}), (False, False))

  def test_openpilot_longitudinal_tasks_unchanged(self):
    for cp in (car_params(op_long=True), None):
      with self.subTest(cp=cp):
        self.assertEqual(self.tasks(cp, {'StockStopSignAlerts': b'1'}), (False, False))
        self.assertEqual(self.tasks(cp, {'StockStopSignAlerts': b'1', 'ForceStops': b'1'}), (False, True))
        self.assertEqual(self.tasks(cp, {'ForceStops': b'1'}), (False, True))


class ProcessGatingTests(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    # Windows test hosts lack some POSIX open flags that manager modules read at import time.
    missing = [name for name in ('O_DIRECTORY', 'O_NOFOLLOW', 'O_NONBLOCK') if not hasattr(os, name)]
    patches = [patch.object(os, name, 0, create=True) for name in missing]
    for p in patches:
      p.start()
    try:
      from openpilot.system.manager import process_config
    except Exception as error:
      raise unittest.SkipTest(f"process_config unavailable here: {error}") from error
    finally:
      for p in patches:
        p.stop()
    cls.process_config = process_config

  def runs(self, cp, values, started=True):
    with patch.object(feature_runtime, '_read', saved(values)), \
         patch.object(feature_runtime, 'read_slc_settings', lambda params: NO_SLC), \
         patch.dict(os.environ, {}, clear=True):
      return self.process_config.vision_slc_development(started, None, cp)

  def test_starts_for_opted_in_factory_cruise(self):
    self.assertTrue(self.runs(car_params(), {'StockStopSignAlerts': b'1'}))
    self.assertFalse(self.runs(car_params(), {'StockStopSignAlerts': b'1'}, started=False))
    self.assertFalse(self.runs(car_params(), {}))

  def test_openpilot_longitudinal_gating_unchanged(self):
    for extra in ({}, {'StockStopSignAlerts': b'1'}):
      with self.subTest(extra=extra):
        self.assertFalse(self.runs(car_params(op_long=True), extra))
        self.assertTrue(self.runs(car_params(op_long=True), {**extra, 'ForceStops': b'1'}))


if __name__ == '__main__':
  unittest.main()

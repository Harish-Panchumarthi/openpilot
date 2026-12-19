"""Tire pressure / wiper status for the app, and the per-drive trip report."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from openpilot.starpilot import vehicle_status
from openpilot.starpilot.galaxy.drive_analysis import TripReport
from openpilot.starpilot.galaxy.drive_stats import _valid_trip


def car_state(pressures=(38, 41, 40, 39), *, available=True, wipers=False, warning=False, low=(False,) * 4):
  return SimpleNamespace(tiresAvailable=available, tirePressures=list(pressures), tirePressureUnit=0, tireWarning=warning,
                         tiresLow=list(low), wipersRunning=wipers)


class FakeSM(SimpleNamespace):
  def __getitem__(self, key):
    return self.values[key]


def submaster(state, now_ns=10**10, age_ns=10**8):
  return FakeSM(seen={'starpilotCarState': True}, valid={'starpilotCarState': True},
                logMonoTime={'starpilotCarState': now_ns - age_ns}, values={'starpilotCarState': state})


class VehicleStatusTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    self.path = Path(temporary.name) / vehicle_status.FILENAME
    self.clock = [1_000_000.0]
    self.recorder = vehicle_status.VehicleStatusRecorder(self.path, wall=lambda: self.clock[0])

  def test_saves_the_reading_for_the_app(self):
    self.assertTrue(self.recorder.update(submaster(car_state(wipers=True)), 10**10))
    status = vehicle_status.read_status(self.path, now=self.clock[0] + 5)
    self.assertTrue(status['available'] and status['live'] and status['wipersRunning'])
    self.assertEqual([wheel['pressure'] for wheel in status['tires']['wheels']], [38, 41, 40, 39])
    self.assertEqual(status['tires']['unit'], 'psi')

  def test_parked_shows_the_last_reading_without_claiming_rain(self):
    self.recorder.update(submaster(car_state(wipers=True)), 10**10)
    status = vehicle_status.read_status(self.path, now=self.clock[0] + 3600)
    self.assertTrue(status['available'])
    self.assertFalse(status['live'])
    self.assertFalse(status['wipersRunning'])
    self.assertEqual(len(status['tires']['wheels']), 4)

  def test_writes_are_rate_limited(self):
    self.assertTrue(self.recorder.update(submaster(car_state()), 10**10))
    self.clock[0] += 5
    self.assertFalse(self.recorder.update(submaster(car_state((30, 41, 40, 39))), 10**10), "within 10 s")
    self.clock[0] += 10
    self.assertTrue(self.recorder.update(submaster(car_state((30, 41, 40, 39))), 10**10), "changed")
    self.clock[0] += 15
    self.assertFalse(self.recorder.update(submaster(car_state((30, 41, 40, 39))), 10**10), "unchanged")
    self.clock[0] += 60
    self.assertTrue(self.recorder.update(submaster(car_state((30, 41, 40, 39))), 10**10), "refresh")

  def test_stale_or_missing_data_is_not_saved(self):
    self.assertFalse(self.recorder.update(submaster(car_state(), age_ns=5 * 10**9), 10**10))
    self.assertFalse(self.recorder.update(submaster(car_state(available=False)), 10**10))
    self.assertEqual(vehicle_status.read_status(self.path), {'available': False})
    self.path.write_text("not json")
    self.assertEqual(vehicle_status.read_status(self.path), {'available': False})
    self.path.write_text(json.dumps({'version': 99, 'updatedAt': 1}))
    self.assertEqual(vehicle_status.read_status(self.path), {'available': False})

  def test_no_reading_255_is_never_shown(self):
    self.recorder.update(submaster(car_state((255, 255, 255, 255))), 10**10)
    self.assertIsNone(vehicle_status.read_status(self.path, now=self.clock[0]).get('tires'))
    self.clock[0] += 20
    self.assertTrue(self.recorder.update(submaster(car_state((39, 255, 40, 0))), 10**10))
    status = vehicle_status.read_status(self.path, now=self.clock[0])
    self.assertEqual([wheel['pressure'] for wheel in status['tires']['wheels']], [39, None, 40, None])

  def test_a_wheel_without_a_reading_keeps_its_last_one(self):
    self.recorder.update(submaster(car_state((38, 41, 40, 39))), 10**10)
    self.clock[0] += 20
    self.assertTrue(self.recorder.update(submaster(car_state((37, 255, 255, 39))), 10**10))
    status = vehicle_status.read_status(self.path, now=self.clock[0])
    self.assertEqual([wheel['pressure'] for wheel in status['tires']['wheels']], [37, 41, 40, 39])
    # Next startup, before the sensors report: the last drive's pressures stay.
    later = vehicle_status.VehicleStatusRecorder(self.path, wall=lambda: self.clock[0] + 600)
    self.assertTrue(later.update(submaster(car_state((255, 255, 255, 255), wipers=True)), 10**10))
    status = vehicle_status.read_status(self.path, now=self.clock[0] + 600)
    self.assertEqual([wheel['pressure'] for wheel in status['tires']['wheels']], [37, 41, 40, 39])

  def test_metric_units_are_shown_in_psi(self):
    self.assertEqual(vehicle_status.to_psi(27, 2), 39)   # 2.7 bar
    self.assertEqual(vehicle_status.to_psi(250, 1), 36)  # 250 kPa
    self.assertEqual(vehicle_status.to_psi(39, 0), 39)
    self.assertIsNone(vehicle_status.to_psi(255, 0))
    self.assertIsNone(vehicle_status.to_psi(120, 0))  # not a tire pressure

  def test_older_saved_files_with_255_are_cleaned(self):
    wheels = [{'wheel': w, 'pressure': p, 'low': False} for w, p in zip(vehicle_status.WHEELS, (255, 39, 255, 40), strict=True)]
    self.path.write_text(json.dumps({'version': 1, 'updatedAt': 1.0, 'tires': {'unit': 'psi', 'warning': False, 'wheels': wheels}}))
    status = vehicle_status.read_status(self.path, now=2.0)
    self.assertEqual([wheel['pressure'] for wheel in status['tires']['wheels']], [None, 39, None, 40])
    wheels = [dict(row, pressure=255) for row in wheels]
    self.path.write_text(json.dumps({'version': 1, 'updatedAt': 1.0, 'tires': {'unit': 'psi', 'warning': False, 'wheels': wheels}}))
    self.assertIsNone(vehicle_status.read_status(self.path, now=2.0)['tires'])

  def test_tpms_decoding(self):
    try:
      from opendbc.car.hyundai.carstate import decode_tpms11
    except Exception as error:  # this host's opendbc build may not import
      self.skipTest(f"opendbc hyundai carstate unavailable: {error}")
    # 0x593 from the Santa Fe's own log: 00 01 26 29 28 27
    signals = {"TPMS_W_LAMP": 0, "POS_FL_W_LAMP": 0, "POS_FR_W_LAMP": 0, "POS_RL_W_LAMP": 0, "POS_RR_W_LAMP": 1,
               "UNIT": 0, "PRESSURE_FL": 0x26, "PRESSURE_FR": 0x29, "PRESSURE_RL": 0x28, "PRESSURE_RR": 0x27}
    self.assertEqual(decode_tpms11(signals), ((38, 41, 40, 39), 0, False, (False, False, False, True)))


class TripReportTests(unittest.TestCase):
  def test_counts_lane_changes_and_holds(self):
    trip = TripReport()
    for text in ('', 'Auto Lane Change Left in 1.0 s', 'Auto Lane Change Left in 0.5 s', 'Changing Lanes', '',
                 'Steer Left to Start Lane Change Once Safe', 'Changing Lanes', 'Changing Lanes', '',
                 'Car Detected in Blindspot', 'Lane Clear', '', 'No Lane Detected', 'Lane Found', '',
                 'Lane Ends Ahead', '', 'Merging Traffic Ahead', '', 'Auto Lane Change Right in 1.0 s', ''):
      trip.alert(text)
    result = trip.result()
    self.assertEqual((result['laneChanges'], result['autoLaneChanges']), (4, 1))
    self.assertEqual((result['blindspotHolds'], result['noLaneHolds']), (1, 1))
    self.assertEqual((result['laneEndWarnings'], result['mergingWarnings']), (1, 1))
    self.assertTrue(_valid_trip(result))

  def test_rain_time_and_following_gap(self):
    trip = TripReport()
    for step in range(100):  # 10 s of wipers at 10 Hz, then off
      trip.wipers(step * 100_000_000, step < 50)
    self.assertAlmostEqual(trip.result()['rainSeconds'], 5.0, places=1)
    trip.enabled, trip.speed = True, 20.
    for _ in range(19):
      trip.lead(True, 36.)
    self.assertIsNone(trip.result()['averageGapSeconds'], "too few samples")
    trip.lead(True, 36.)
    trip.lead(False, 10.)
    self.assertEqual(trip.result()['averageGapSeconds'], 1.8)
    self.assertTrue(_valid_trip(trip.result()))

  def test_invalid_reports_are_rejected(self):
    good = TripReport().result()
    self.assertTrue(_valid_trip(good))
    self.assertFalse(_valid_trip({**good, 'autoLaneChanges': 1}))
    self.assertFalse(_valid_trip({**good, 'extra': 1}))
    self.assertFalse(_valid_trip({**good, 'averageGapSeconds': 9}))
    self.assertFalse(_valid_trip(None))


if __name__ == '__main__':
  unittest.main()

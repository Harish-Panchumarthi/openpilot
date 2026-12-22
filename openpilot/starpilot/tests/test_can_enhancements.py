"""Slippery road, high beams, Auto Hold, highway gate, wheel-speed tire check, smoothness and steering effort."""

import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from opendbc.car.hyundai.carstate import decode_car_extras, navi_posted_limit
from opendbc.car.hyundai.values import CAR
from openpilot.common.constants import CV
from openpilot.starpilot import vehicle_status
from openpilot.starpilot.driver_hints import AutoHoldHint, HighBeamReminder, HighwayGate
from openpilot.starpilot.galaxy.drive_analysis import TripReport
from openpilot.starpilot.galaxy.drive_stats import _valid_trip
from openpilot.starpilot.longitudinal.wet_road import SLIPPERY_HOLD_S, WetHold, axle_slip
from openpilot.starpilot.tire_check import CHECK_MIN_S, WheelTireCheck

DT = 0.05
SECOND = 1_000_000_000


def wheels(fl, fr, rl, rr):
  return SimpleNamespace(fl=fl, fr=fr, rl=rl, rr=rr)


class FakeSM(SimpleNamespace):
  def __getitem__(self, key):
    return self.values[key]


def submaster(now_ns, *, traction=False, extras=True, wipers=False):
  state = SimpleNamespace(carExtrasAvailable=extras, tractionActive=traction, wipersRunning=wipers)
  return FakeSM(alive={'starpilotCarState': True}, valid={'starpilotCarState': True},
                logMonoTime={'starpilotCarState': now_ns - 10_000_000}, values={'starpilotCarState': state}, data={})


SANTA_FE = SimpleNamespace(brand='hyundai', openpilotLongitudinalControl=True, notCar=False, carFingerprint=CAR.HYUNDAI_SANTA_FE_2022)


class CarSignalTests(unittest.TestCase):
  def test_decodes_lamps_intervention_and_imu(self):
    high, traction, lat, lon, brake = decode_car_extras({"CF_Gway_HeadLampHigh": 1}, {"TCS_CTL": 0, "ESP_CTL": 1, "ABS_ACT": 0},
                                                       {"LAT_ACCEL": 1.5, "LONG_ACCEL": -2.0, "CYL_PRES": 12.3})
    self.assertEqual((high, traction, lat, lon, brake), (True, True, 1.5, -2.0, 12.3))
    self.assertFalse(decode_car_extras({}, {}, {})[1])

  def test_posted_limit_in_car_units(self):
    self.assertAlmostEqual(navi_posted_limit(45, False), 45 * CV.MPH_TO_MS)
    self.assertAlmostEqual(navi_posted_limit(100, True), 100 * CV.KPH_TO_MS)
    self.assertEqual(navi_posted_limit(0, False), 0.0)  # head unit has no limit
    self.assertEqual(navi_posted_limit(255, False), 0.0)


class SlipperyRoadTests(unittest.TestCase):
  def test_traction_control_makes_the_road_slippery_for_five_minutes(self):
    hold, now = WetHold(), 100 * SECOND
    self.assertFalse(hold.update(SANTA_FE, submaster(now), now))
    self.assertTrue(hold.update(SANTA_FE, submaster(now, traction=True), now))
    self.assertTrue(hold.slippery)
    later = now + int((SLIPPERY_HOLD_S - 1) * SECOND)
    self.assertTrue(hold.update(SANTA_FE, submaster(later), later))
    later = now + int((SLIPPERY_HOLD_S + 1) * SECOND)
    self.assertFalse(hold.update(SANTA_FE, submaster(later), later))
    self.assertFalse(hold.slippery)

  def test_wheel_spin_counts_only_when_it_lasts(self):
    hold, now = WetHold(), 100 * SECOND
    spinning = SimpleNamespace(vEgo=10.0, wheelSpeeds=wheels(12.0, 12.0, 10.0, 10.0))
    self.assertAlmostEqual(axle_slip(spinning.wheelSpeeds, 10.0), 0.2)
    self.assertFalse(hold.update(SANTA_FE, submaster(now), now, spinning))
    now += int(0.4 * SECOND)
    self.assertTrue(hold.update(SANTA_FE, submaster(now), now, spinning))
    even = WetHold()
    steady = SimpleNamespace(vEgo=10.0, wheelSpeeds=wheels(10.1, 10.0, 10.0, 9.9))
    for step in range(20):
      self.assertFalse(even.update(SANTA_FE, submaster(now + step * SECOND), now + step * SECOND, steady))

  def test_nothing_without_openpilot_longitudinal(self):
    stock = SimpleNamespace(**{**vars(SANTA_FE), 'openpilotLongitudinalControl': False})
    self.assertFalse(WetHold().update(stock, submaster(SECOND, traction=True), SECOND))


class HighwayGateTests(unittest.TestCase):
  def test_posted_limit_decides(self):
    gate = HighwayGate()
    self.assertTrue(gate.update(DT, v_ego=15.0, posted_limit=65 * CV.MPH_TO_MS))  # slow traffic on a highway
    self.assertFalse(gate.update(DT, v_ego=25.0, posted_limit=45 * CV.MPH_TO_MS))  # fast on a 45 mph road

  def test_speed_without_a_posted_limit_and_a_short_slowdown_keeps_it(self):
    gate = HighwayGate()
    self.assertFalse(gate.update(DT, v_ego=15.0, posted_limit=0.0))
    self.assertTrue(gate.update(DT, v_ego=25.0, posted_limit=0.0))
    for _ in range(int(30 / DT)):
      self.assertTrue(gate.update(DT, v_ego=5.0, posted_limit=0.0))
    for _ in range(int(31 / DT)):
      highway = gate.update(DT, v_ego=5.0, posted_limit=0.0)
    self.assertFalse(highway)


class HighBeamTests(unittest.TestCase):
  def run_for(self, reminder, seconds, **inputs):
    return [reminder.update(DT, **inputs) for _ in range(int(seconds / DT))]

  def test_reminds_once_with_a_car_ahead(self):
    reminder = HighBeamReminder()
    shown = self.run_for(reminder, 30, high_beam=True, v_ego=20.0, lead_present=True, lead_distance=80.0)
    self.assertEqual(sum(shown), 1)
    self.assertFalse(any(self.run_for(HighBeamReminder(), 5, high_beam=True, v_ego=20.0, lead_present=True, lead_distance=300.0)))
    self.assertFalse(any(self.run_for(HighBeamReminder(), 5, high_beam=False, v_ego=20.0, lead_present=True, lead_distance=50.0)))

  def test_switching_high_beams_back_on_rearms(self):
    reminder = HighBeamReminder()
    self.run_for(reminder, 3, high_beam=True, v_ego=20.0, lead_present=True, lead_distance=80.0)
    self.run_for(reminder, 1, high_beam=False, v_ego=20.0, lead_present=True, lead_distance=80.0)
    self.assertEqual(sum(self.run_for(reminder, 3, high_beam=True, v_ego=20.0, lead_present=True, lead_distance=80.0)), 1)


class AutoHoldTests(unittest.TestCase):
  def test_hint_when_the_car_ahead_pulls_away(self):
    hint = AutoHoldHint()
    for _ in range(int(3 / DT)):
      self.assertFalse(hint.update(DT, hold_active=True, standstill=True, lead_present=True, lead_distance=6.0))
    shown = [hint.update(DT, hold_active=True, standstill=True, lead_present=True, lead_distance=12.0) for _ in range(int(5 / DT))]
    self.assertEqual(sum(shown), 1)

  def test_no_hint_while_the_car_ahead_stays_or_without_auto_hold(self):
    hint = AutoHoldHint()
    self.assertFalse(any(hint.update(DT, hold_active=True, standstill=True, lead_present=True, lead_distance=6.0) for _ in range(200)))
    off = AutoHoldHint()
    self.assertFalse(any(off.update(DT, hold_active=False, standstill=True, lead_present=False, lead_distance=0.0) for _ in range(200)))


class TireCheckTests(unittest.TestCase):
  def drive(self, check, speeds, seconds=CHECK_MIN_S + 10, **overrides):
    inputs = {'v_ego': 25.0, 'steering_angle_deg': 0.5, 'a_ego': 0.0, 'braking': False, **overrides}
    for _ in range(int(seconds / 0.5)):
      check.update(0.5, wheel_speeds=wheels(*speeds), **inputs)

  def test_finds_the_tire_that_turns_faster(self):
    check = WheelTireCheck()
    self.drive(check, (25.0, 25.0, 25.0, 25.4))
    result = check.result()
    self.assertEqual(result['suspect'], 'rearRight')
    self.assertAlmostEqual(result['percentFaster'][3], 1.6, places=1)

  def test_even_tires_and_too_little_driving(self):
    check = WheelTireCheck()
    self.drive(check, (25.0, 25.05, 24.98, 25.0))
    self.assertIsNone(check.result()['suspect'])
    short = WheelTireCheck()
    self.drive(short, (25.0, 25.0, 25.0, 25.4), seconds=60)
    self.assertIsNone(short.result())

  def test_curves_and_braking_are_ignored(self):
    check = WheelTireCheck()
    self.drive(check, (26.0, 24.0, 26.0, 24.0), steering_angle_deg=8.0)
    self.drive(check, (26.0, 24.0, 26.0, 24.0), braking=True)
    self.assertIsNone(check.result())

  def test_saved_for_the_app(self):
    with tempfile.TemporaryDirectory() as folder:
      path = Path(folder) / vehicle_status.FILENAME
      recorder = vehicle_status.VehicleStatusRecorder(path, wall=lambda: 1000.0)
      state = SimpleNamespace(tiresAvailable=True, tirePressures=[38, 41, 40, 39], tirePressureUnit=0, tireWarning=False,
                              tiresLow=[False] * 4, wipersRunning=False)
      sm = FakeSM(seen={'starpilotCarState': True}, valid={'starpilotCarState': True},
                  logMonoTime={'starpilotCarState': 10**10}, values={'starpilotCarState': state})
      check = {'percentFaster': [-0.5, -0.5, -0.5, 1.6], 'suspect': 'rearRight'}
      self.assertTrue(recorder.update(sm, 10**10, check))
      self.assertEqual(vehicle_status.read_status(path, now=1001.0)['wheelCheck'], check)


class SmoothnessTests(unittest.TestCase):
  def test_counts_a_hard_brake_once_and_scores_the_drive(self):
    trip = TripReport()
    stamp = SECOND
    events = []
    for long_accel in [0.0] * 21 + [-5.0] * 50 + [0.0] * 50 + [-5.0] * 50 + [0.0] * 50:
      stamp += 10_000_000
      events.append(trip.accel(stamp, True, long_accel, 0.0))
    self.assertEqual(events.count('hardBrakes'), 2)
    self.assertEqual(trip.imu_counts['hardBrakes'], 2)
    trip.drove(1800.0, 20.0)
    self.assertEqual(trip.smoothness(), 84)  # 2 hard brakes in half an hour
    result = trip.result()
    self.assertEqual((result['hardBrakes'], result['smoothnessScore']), (2, 84))
    self.assertTrue(_valid_trip(result))

  def test_no_score_without_imu_or_for_short_drives(self):
    trip = TripReport()
    trip.drove(1800.0, 20.0)
    result = trip.result()
    self.assertIsNone(result['smoothnessScore'])
    self.assertIsNone(result['hardBrakes'])
    self.assertTrue(_valid_trip(result))

  def test_older_trip_reports_stay_valid(self):
    old = {'laneChanges': 1, 'autoLaneChanges': 0, 'blindspotHolds': 0, 'noLaneHolds': 0, 'laneEndWarnings': 0,
           'mergingWarnings': 0, 'rainSeconds': 0.0, 'averageGapSeconds': None}
    self.assertTrue(_valid_trip(old))
    self.assertFalse(_valid_trip({**old, 'smoothnessScore': 50}))  # partial new fields are not a real report


class SteeringEffortTests(unittest.TestCase):
  def test_counts_sustained_effort_in_a_curve(self):
    trip = TripReport()
    trip.lat_active = True
    started = [trip.steering(SECOND + i * 100_000_000, True, 25.0, False) for i in range(20)]
    self.assertEqual([kind for kind in started if kind], ['steerEffort'])  # no torque reading: direction unknown
    self.assertEqual(trip.steer_efforts, 1)
    self.assertEqual(trip.result()['steerCorrections'], [])

  def test_torque_into_the_curve_means_openpilot_steered_too_little(self):
    trip = TripReport()
    trip.lat_active = True
    trip.speed = 20.0
    left = [trip.steering(SECOND + i * 100_000_000, True, 25.0, False, 1.5) for i in range(20)]
    trip.steering(20 * SECOND, False, 0.0, False)  # hands off between the two curves
    right = [trip.steering(30 * SECOND + i * 100_000_000, True, -25.0, False, -1.5) for i in range(20)]
    self.assertEqual([kind for kind in left + right if kind], ['steerTighter', 'steerTighter'])
    result = trip.result()
    self.assertEqual((result['steerTighter'], result['steerWider']), (2, 0))
    self.assertEqual(result['steerCorrections'][0], {'direction': 'tighter', 'speed': 20.0, 'angle': 25.0})
    self.assertTrue(_valid_trip(result))

  def test_torque_out_of_the_curve_means_openpilot_steered_too_much(self):
    trip = TripReport()
    trip.lat_active = True
    trip.speed = 12.0
    started = [trip.steering(SECOND + i * 100_000_000, True, 30.0, False, -1.0) for i in range(20)]
    self.assertEqual([kind for kind in started if kind], ['steerWider'])
    result = trip.result()
    self.assertEqual((result['steerTighter'], result['steerWider']), (0, 1))
    self.assertTrue(_valid_trip(result))

  def test_correction_list_is_bounded_and_checked(self):
    trip = TripReport()
    trip.lat_active = True
    for event in range(30):
      for i in range(10):
        trip.steering(event * 10 * SECOND + i * 100_000_000, True, 20.0, False, 1.0)
      trip.steering(event * 10 * SECOND + 2 * SECOND, False, 0.0, False)
    result = trip.result()
    self.assertEqual((result['steerTighter'], len(result['steerCorrections'])), (30, 20))
    self.assertTrue(_valid_trip(result))
    self.assertFalse(_valid_trip({**result, 'steerWider': result['steerEfforts']}))  # more directions than corrections
    self.assertFalse(_valid_trip({**result, 'steerCorrections': [{'direction': 'left', 'speed': 1.0, 'angle': 1.0}]}))

  def test_ignores_straight_roads_signals_and_openpilot_off(self):
    trip = TripReport()
    trip.lat_active = True
    self.assertFalse(any(trip.steering(SECOND + i * 100_000_000, True, 3.0, False) for i in range(20)))
    self.assertFalse(any(trip.steering(SECOND + i * 100_000_000, True, 25.0, True) for i in range(20)))
    trip.lat_active = False
    self.assertFalse(any(trip.steering(SECOND + i * 100_000_000, True, 25.0, False) for i in range(20)))
    self.assertTrue(math.isclose(trip.steer_efforts, 0))


class RadarLeadFieldTests(unittest.TestCase):
  def test_lead_present_is_the_logged_field(self):
    # radarState leads have 'present', not 'status': reading 'status' raised AttributeError, which stopped every drive's
    # analysis (1.1.1-1.1.6) and silently skipped the Hyundai high-beam and Auto Hold prompts (1.1.2-1.1.6).
    from openpilot.cereal import log
    radar = log.RadarState.new_message()
    radar.leadOne.present = True
    self.assertTrue(radar.leadOne.present)
    with self.assertRaises(AttributeError):
      _ = radar.leadOne.status
    root = Path(__file__).resolve().parents[1]
    for source in ('galaxy/drive_analysis.py', 'car/hyundai/driver_prompts.py'):
      self.assertNotIn('lead.status', (root / source).read_text())
      self.assertNotIn('leadOne.status', (root / source).read_text())


class VehicleNameTests(unittest.TestCase):
  def test_santa_fe_shows_all_its_model_years(self):
    from openpilot.starpilot.vehicle_selection import platform_label
    self.assertEqual(platform_label('HYUNDAI_SANTA_FE_2022'), 'Hyundai Santa Fe 2021-23')


if __name__ == "__main__":
  unittest.main()

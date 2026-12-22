import unittest

from openpilot.starpilot.galaxy.drive_analysis import CENTER_MIN_SECONDS, TripReport
from openpilot.starpilot.galaxy.drive_stats import _valid_centering

STEP = 500_000_000  # 0.5 s between model frames


def run(trip, seconds, left_y, right_y, prob=0.9):
  for i in range(int(seconds / 0.5) + 1):
    trip.lane(i * STEP, left_y, right_y, prob, prob)


def curve(angle=30.0, speed=10.0, active=True):
  trip = TripReport()
  trip.lat_active, trip.speed, trip.angle = active, speed, angle
  return trip


class CurveCenteringTests(unittest.TestCase):
  def test_centered(self):
    trip = curve()
    run(trip, 20, -1.8, 1.8)
    self.assertEqual(trip.centering(), {'seconds': 20.0, 'averageOffset': 0.0, 'wideShare': 0.0})

  def test_wide_in_left_curve(self):
    trip = curve(angle=30.0)
    run(trip, 20, -2.3, 1.3)  # lane center 0.5 m left of the car: the car sits right, outside a left curve
    result = trip.centering()
    self.assertEqual(result['averageOffset'], 0.5)
    self.assertEqual(result['wideShare'], 1.0)

  def test_inside_of_right_curve_is_not_wide(self):
    trip = curve(angle=-30.0)
    run(trip, 20, -2.3, 1.3)  # car right of center: inside of a right curve
    self.assertEqual(trip.centering()['wideShare'], 0.0)

  def test_only_slow_curves_with_openpilot_steering(self):
    for trip in (curve(speed=25.0), curve(angle=5.0), curve(active=False), curve(speed=1.0)):
      run(trip, 20, -1.8, 1.8)
      self.assertIsNone(trip.centering())

  def test_unsure_or_odd_lanes_skipped(self):
    trip = curve()
    run(trip, 20, -1.8, 1.8, prob=0.3)
    self.assertIsNone(trip.centering())
    trip = curve()
    run(trip, 20, -4.0, 4.0)  # 8 m: not one lane
    self.assertIsNone(trip.centering())

  def test_too_short_and_gaps(self):
    trip = curve()
    run(trip, CENTER_MIN_SECONDS - 2, -1.8, 1.8)
    self.assertIsNone(trip.centering())
    trip = curve()
    trip.lane(0, -1.8, 1.8, .9, .9)
    trip.lane(60 * 1_000_000_000, -1.8, 1.8, .9, .9)  # a minute apart counts nothing
    self.assertEqual(trip.center_s, 0.0)

  def test_in_result_and_valid(self):
    trip = curve()
    run(trip, 20, -1.9, 1.7)
    self.assertTrue(_valid_centering(trip.result()['curveCentering']))
    self.assertIsNone(TripReport().result()['curveCentering'])
    self.assertTrue(_valid_centering(None))
    for bad in ({'seconds': 5}, {'seconds': 10, 'averageOffset': -1, 'wideShare': 0},
                {'seconds': 10, 'averageOffset': .1, 'wideShare': 2}, {'seconds': 10, 'averageOffset': float('nan'), 'wideShare': 0}):
      self.assertFalse(_valid_centering(bad))


if __name__ == '__main__':
  unittest.main()

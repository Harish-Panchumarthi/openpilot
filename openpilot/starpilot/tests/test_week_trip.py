import unittest

from openpilot.starpilot.galaxy.drive_stats import _valid_trip, week_trip
from openpilot.starpilot.galaxy.drive_analysis import TripReport


def record(**trip_changes):
  trip = TripReport().result()
  trip.update(trip_changes)
  assert _valid_trip(trip)
  return {'trip': trip, 'moments': [{'kind': 'takeoverSteer'}, {'kind': 'collisionWarning'}, {'kind': 'noLane'}]}


class WeekTripTests(unittest.TestCase):
  def test_no_trips(self):
    self.assertIsNone(week_trip([]))
    self.assertIsNone(week_trip([{'moments': [{'kind': 'takeoverSteer'}]}]))

  def test_adds_up(self):
    a = record(laneChanges=4, autoLaneChanges=1, smoothnessScore=90, hardBrakes=1, rainSeconds=120.0, steerEfforts=2,
               steerTighter=2, steerCorrections=[{'direction': 'tighter', 'speed': 10.0, 'angle': 20.0}] * 2,
               curveCentering={'seconds': 30.0, 'averageOffset': 0.2, 'wideShare': 0.1})
    b = record(laneChanges=2, smoothnessScore=80, hardBrakes=2, steerEfforts=1, steerWider=1,
               steerCorrections=[{'direction': 'wider', 'speed': 12.0, 'angle': -25.0}],
               curveCentering={'seconds': 10.0, 'averageOffset': 0.6, 'wideShare': 0.5})
    week = week_trip([a, b, {'moments': [{'kind': 'takeoverBrake'}]}])  # a drive without a trip report counts nothing
    self.assertEqual(week['drives'], 2)
    self.assertEqual((week['laneChanges'], week['autoLaneChanges'], week['hardBrakes']), (6, 1, 3))
    self.assertEqual(week['smoothnessScore'], 85)
    self.assertEqual(week['rainSeconds'], 120.0)
    self.assertEqual(len(week['steerCorrections']), 3)
    self.assertEqual(week['curveCentering'], {'seconds': 40.0, 'averageOffset': 0.3, 'wideShare': 0.2})
    self.assertEqual((week['takeovers'], week['collisionWarnings']), (2, 2))

  def test_no_scores_or_centering(self):
    week = week_trip([record()])
    self.assertIsNone(week['smoothnessScore'])
    self.assertIsNone(week['curveCentering'])


if __name__ == '__main__':
  unittest.main()

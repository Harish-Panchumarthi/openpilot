"""The driver's curve corrections order, refuse and judge Auto Learn's changes; they never set a value themselves."""

import json
import tempfile
import unittest
from pathlib import Path

from openpilot.starpilot.flm import driver_corrections as dc

ZERO = {'ff_gain_left': 0.0, 'ff_gain_right': 0.0, 'turn_in_boost_left': 0.0, 'turn_in_boost_right': 0.0,
        'crawl_turn_in_ff_boost_left': 0.0, 'crawl_turn_in_ff_boost_right': 0.0, 'center_taper_max': 0.0}


def route(n):
  return f'{n:08x}--{n:010x}'


def rows(*pairs):
  return list(pairs)


LEFT_TIGHT = ('left', 'tighter')
LEFT_WIDE = ('left', 'wider')
RIGHT_WIDE = ('right', 'wider')


class PatternTests(unittest.TestCase):
  def test_repeated_same_way_over_two_drives_is_a_pattern(self):
    drives = {route(1): rows(LEFT_TIGHT, LEFT_TIGHT), route(2): rows(LEFT_TIGHT), route(3): rows()}
    found = dc.patterns(drives, route(3))
    self.assertEqual(found, {'left': {'direction': 'tighter', 'count': 3, 'drives': 3, 'per_drive': 1.0}})

  def test_one_drive_or_one_swerve_is_not_a_pattern(self):
    self.assertEqual(dc.patterns({route(1): rows(LEFT_TIGHT, LEFT_TIGHT, LEFT_TIGHT)}, route(1)), {})
    self.assertEqual(dc.patterns({route(1): rows(LEFT_TIGHT), route(2): rows(LEFT_TIGHT)}, route(2)), {})

  def test_mixed_corrections_are_not_a_pattern(self):
    drives = {route(1): rows(LEFT_TIGHT, LEFT_WIDE), route(2): rows(LEFT_TIGHT, LEFT_WIDE)}
    self.assertEqual(dc.patterns(drives, route(2)), {})

  def test_only_drives_up_to_the_reviewed_one_and_the_eight_newest(self):
    drives = {route(n): rows(LEFT_TIGHT) for n in range(1, 4)}
    drives.update({route(n): rows() for n in range(4, 12)})
    self.assertEqual(dc.patterns(drives, route(11)), {})  # the three are older than the eight newest
    self.assertIn('left', dc.patterns(drives, route(3)))
    self.assertEqual(dc.patterns(drives, route(2)), {})  # route 3 is after the reviewed drive


class OrderTests(unittest.TestCase):
  found = {'left': {'direction': 'tighter', 'count': 4, 'drives': 4, 'per_drive': 1.0}}

  def choice(self, **values):
    return (None, None, {'values': dict(ZERO, **values)})

  def test_answering_change_goes_first_and_opposing_change_is_dropped(self):
    neutral = self.choice(center_taper_max=0.01)
    less = self.choice(ff_gain_left=-0.01)
    more = self.choice(turn_in_boost_left=0.01)
    self.assertEqual(dc.order([neutral, less, more], ZERO, self.found), [more, neutral])

  def test_mixed_change_on_the_side_is_neutral(self):
    mixed = self.choice(ff_gain_left=0.01, turn_in_boost_left=-0.01)
    self.assertEqual(dc.agreement(self.found, ZERO, mixed[2]['values']), 0)

  def test_no_pattern_changes_nothing(self):
    choices = [self.choice(ff_gain_left=-0.01), self.choice(ff_gain_right=0.01)]
    self.assertEqual(dc.order(choices, ZERO, {}), choices)

  def test_wider_pattern_wants_less_steering(self):
    found = {'right': {'direction': 'wider', 'count': 3, 'drives': 2, 'per_drive': 1.5}}
    self.assertEqual(dc.targeted(found, ZERO, dict(ZERO, ff_gain_right=-0.01)), found)
    self.assertIsNone(dc.targeted(found, ZERO, dict(ZERO, ff_gain_right=0.01)))


class JudgeTests(unittest.TestCase):
  target = {'left': {'direction': 'tighter', 'count': 4, 'drives': 2, 'per_drive': 2.0}}
  accepted = {'outcome': 'accepted_after_drive', 'reason': 'independent_actual_tracking_improved'}

  def test_kept_when_corrections_drop(self):
    self.assertEqual(dc.judge(self.accepted, self.target, {route(5): rows(LEFT_TIGHT)}, route(5)), self.accepted)

  def test_not_kept_while_still_correcting_as_often(self):
    result = dc.judge(self.accepted, self.target, {route(5): rows(LEFT_TIGHT, LEFT_TIGHT)}, route(5))
    self.assertEqual((result['outcome'], result['reason']), ('pending', 'driver_still_correcting_same_way'))

  def test_undone_when_corrections_reverse(self):
    pending = {'outcome': 'pending', 'reason': 'trial_measurement_inconclusive'}
    result = dc.judge(pending, self.target, {route(5): rows(LEFT_WIDE, LEFT_WIDE)}, route(5))
    self.assertEqual((result['outcome'], result['reason']), ('rolled_back', 'driver_corrections_reversed_after_change'))

  def test_waits_for_the_trip_report_before_keeping(self):
    result = dc.judge(self.accepted, self.target, {}, route(5))
    self.assertEqual(result['outcome'], 'pending')
    pending = {'outcome': 'pending', 'reason': 'trial_measurement_inconclusive'}
    self.assertEqual(dc.judge(pending, self.target, {}, route(5)), pending)

  def test_rollbacks_and_untargeted_trials_are_left_alone(self):
    worse = {'outcome': 'rolled_back', 'reason': 'next_drive_observed_tracking_worse'}
    self.assertEqual(dc.judge(worse, self.target, {route(5): rows()}, route(5)), worse)
    self.assertEqual(dc.judge(self.accepted, None, {route(5): rows(LEFT_TIGHT, LEFT_TIGHT)}, route(5)), self.accepted)


class ReadTests(unittest.TestCase):
  def test_reads_directions_from_drive_stats(self):
    trip = {'steerCorrections': [{'direction': 'tighter', 'speed': 20.0, 'angle': 25.0},
                                 {'direction': 'wider', 'speed': 20.0, 'angle': -30.0},
                                 {'direction': 'sideways', 'speed': 1.0, 'angle': 5.0}]}
    data = {'schemaVersion': 1, 'routes': {route(1): {'routeId': route(1), 'trip': trip},
                                          route(2): {'routeId': route(2), 'trip': {'laneChanges': 0}},
                                          route(3): {'routeId': route(3), 'ignored': True, 'trip': trip},
                                          'not-a-route': {'trip': trip}}}
    with tempfile.TemporaryDirectory() as directory:
      path = Path(directory) / 'drive-stats.json'
      path.write_text(json.dumps(data))
      self.assertEqual(dc.read_drives(path), {route(1): [('left', 'tighter'), ('right', 'wider')]})
      path.write_text('{broken')
      self.assertEqual(dc.read_drives(path), {})
    self.assertEqual(dc.read_drives(Path(directory) / 'missing.json'), {})


if __name__ == "__main__":
  unittest.main()

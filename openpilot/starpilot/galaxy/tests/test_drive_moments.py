"""Drive review moments: takeovers and warnings found by the parked drive analysis."""
from contextlib import contextmanager
from pathlib import Path
import unittest
from unittest.mock import patch

import openpilot.cereal.messaging as messaging
from openpilot.starpilot.galaxy import drive_analysis
from openpilot.starpilot.galaxy.drive_stats import _valid_moments

SEGMENT = '00000010--dcd9a518c8--0'
START_NS = 1_000_000_000_000
WALL_START = 1_765_000_000.0


def at(seconds):
  return START_NS + int(seconds * 1e9)


def event(kind, seconds, **fields):
  msg = messaging.new_message(kind)
  msg.logMonoTime = at(seconds)
  msg.valid = True
  for key, value in fields.items():
    setattr(getattr(msg, kind), key, value)
  return msg.as_reader()


def drive():
  events = [event('clocks', 0, wallTimeNanos=int(WALL_START * 1e9))]
  for tenth in range(400):
    t = tenth / 10
    braking = 20.0 <= t < 21.0
    enabled = not (20.5 <= t < 25.0)
    events.append(event('carState', t, vEgo=10.0, brakePressed=braking))
    alert = 'No Lane Detected' if 30.0 <= t < 31.0 else ''
    events.append(event('selfdriveState', t, enabled=enabled, alertText1=alert))
    names = ['fcw'] if 12.0 <= t < 12.5 else []
    onroad = messaging.new_message('onroadEvents', len(names))
    onroad.logMonoTime = at(t)
    onroad.valid = True
    for i, name in enumerate(names):
      onroad.onroadEvents[i].name = name
    events.append(onroad.as_reader())
  sentinel = messaging.new_message('sentinel')
  sentinel.logMonoTime = at(40)
  sentinel.valid = True
  sentinel.sentinel.type = 'endOfRoute'
  events.append(sentinel.as_reader())
  return events


@contextmanager
def source(*_args, **_kwargs):
  yield b'x', 'zst', (lambda: True), ('evidence',)


class DriveMomentsTest(unittest.TestCase):
  def analyze(self):
    route = {'routeId': '00000010--dcd9a518c8', 'segmentCount': 1,
             'segments': [{'number': 0, 'segmentName': SEGMENT, 'files': {'qlog': True}}]}
    with patch.object(drive_analysis, '_route_names', return_value={SEGMENT}), \
         patch.object(drive_analysis, '_closed_source', source), \
         patch.object(drive_analysis, 'decode_segment', return_value=drive()):
      return drive_analysis.analyze_route(Path(__file__).resolve().parent, route, permitted=lambda: True)

  def test_takeover_warning_and_no_lane_are_listed_with_their_segment(self):
    result = self.analyze()
    kinds = [(m['kind'], m['driveSeconds']) for m in result['moments']]
    self.assertEqual([k for k, _ in kinds], ['collisionWarning', 'takeoverBrake', 'noLane'])
    for (_, seconds), expected in zip(kinds, (12.0, 20.5, 30.0), strict=True):
      self.assertAlmostEqual(seconds, expected, delta=0.15)
    self.assertTrue(all(m['segment'] == SEGMENT and m['segmentNumber'] == 0 for m in result['moments']))
    self.assertTrue(_valid_moments(result['moments']))

  def test_moment_records_are_validated(self):
    good = {'kind': 'noLane', 'segment': SEGMENT, 'segmentNumber': 0, 'driveSeconds': 3.0}
    self.assertTrue(_valid_moments([good]))
    self.assertFalse(_valid_moments([{**good, 'kind': 'other'}]))
    self.assertFalse(_valid_moments([{**good, 'segment': '../etc'}]))
    self.assertFalse(_valid_moments([good] * 41))


if __name__ == '__main__':
  unittest.main()

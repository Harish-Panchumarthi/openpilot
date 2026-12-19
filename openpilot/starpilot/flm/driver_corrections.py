"""The driver's own steering corrections in curves, as evidence for Auto Learn.

Galaxy's trip report records, per drive, which way the driver corrected openpilot in a curve: 'tighter' (turned further
into the curve: openpilot steered too little) or 'wider' (turned out of it: too much), with the wheel angle, whose sign
gives the curve's side (positive = left).

This never sets a steering value by itself. Auto Learn still finds, fits and checks every change against the recorded
drives, applies it for one drive and keeps it only when tracking measures better. Corrections only:
  * order its candidates: a change that steers more into the side the driver keeps pulling tighter (or less into the
    side they keep easing wider) is tried first;
  * refuse a candidate that would push the other way on that side;
  * judge a trial chosen for a pattern: if the driver still corrects the same way as often, it is not kept; if they now
    correct the other way on that side, it went too far and is undone.
"""

import json
import math
from pathlib import Path

from openpilot.starpilot.flm.offroad_route import LOCAL_ID

MAX_STATS_BYTES = 4_000_000
RECENT_DRIVES = 8
MIN_SAME_WAY = 3      # corrections the same way on one side...
MIN_DRIVES = 2        # ...over at least two drives...
MIN_SHARE = 0.75      # ...and at least 75% of that side's corrections
REVERSED_MIN = 2      # the other way this often after a change: it went too far
SIDES = ('left', 'right')
OPPOSITE = {'tighter': 'wider', 'wider': 'tighter'}
# Coordinates where a larger value steers more into a curve on that side.
STEER_MORE = ('ff_gain_', 'turn_in_boost_', 'crawl_turn_in_ff_boost_')


def _stats_path():
  from openpilot.starpilot.storage import galaxy_storage_root

  return galaxy_storage_root() / 'drive-stats.json'


def _counter(route_id):
  return int(route_id.split('--')[0], 16)


def _drive_rows(trip):
  """The drive's corrections as (side, direction) pairs, or None if the drive has no direction data."""
  if not isinstance(trip, dict) or type(trip.get('steerCorrections')) is not list:
    return None
  rows = []
  for row in trip['steerCorrections'][:20]:
    if (isinstance(row, dict) and row.get('direction') in OPPOSITE and type(row.get('angle')) in (int, float)
        and math.isfinite(row['angle']) and row['angle'] != 0):
      rows.append(('left' if row['angle'] > 0 else 'right', row['direction']))
  return rows


def read_drives(path=None):
  """{routeId: [(side, direction), ...]} for local drives whose trip report carries directions."""
  try:
    path = Path(path) if path is not None else _stats_path()
    with path.open('rb') as stream:
      raw = stream.read(MAX_STATS_BYTES + 1)
    if len(raw) > MAX_STATS_BYTES:
      return {}
    routes = json.loads(raw).get('routes', {})
  except (OSError, ValueError, TypeError, AttributeError, RecursionError):
    return {}
  if not isinstance(routes, dict):
    return {}
  result = {}
  for route_id, record in routes.items():
    if type(route_id) is not str or not LOCAL_ID.fullmatch(route_id) or not isinstance(record, dict) or record.get('ignored'):
      continue
    rows = _drive_rows(record.get('trip'))
    if rows is not None:
      result[route_id] = rows
  return result


def _before(drives, route_id):
  """Drives recorded up to and including route_id (newest first), at most RECENT_DRIVES."""
  if type(route_id) is not str or not LOCAL_ID.fullmatch(route_id):
    ordered = sorted(drives, key=_counter, reverse=True)
  else:
    latest = _counter(route_id)
    ordered = sorted((r for r in drives if (latest - _counter(r)) % 2**32 < 2**31), key=lambda r: (latest - _counter(r)) % 2**32)
  return ordered[:RECENT_DRIVES]


def patterns(drives, latest_route=None):
  """{side: {'direction', 'count', 'drives', 'per_drive'}} for each side with a clear repeated correction."""
  recent = _before(drives, latest_route)
  result = {}
  for side in SIDES:
    for direction in OPPOSITE:
      same = [sum(1 for s, d in drives[r] if s == side and d == direction) for r in recent]
      other = sum(1 for r in recent for s, d in drives[r] if s == side and d == OPPOSITE[direction])
      count = sum(same)
      if count >= MIN_SAME_WAY and sum(1 for n in same if n) >= MIN_DRIVES and count >= MIN_SHARE * (count + other):
        result[side] = {'direction': direction, 'count': count, 'drives': len(recent), 'per_drive': round(count / len(recent), 3)}
  return result


def effect(previous, values):
  """{side: +1 steers more into that side's curves, -1 less, 0 unchanged or mixed} for a candidate change."""
  result = {}
  for side in SIDES:
    signs = set()
    for prefix in STEER_MORE:
      name = prefix + side
      delta = values.get(name, previous.get(name, 0.0)) - previous.get(name, 0.0)
      if delta:
        signs.add(1 if delta > 0 else -1)
    result[side] = signs.pop() if len(signs) == 1 else 0
  return result


def _wanted(direction):
  return 1 if direction == 'tighter' else -1


def agreement(found, previous, values):
  """+1 when the change answers a pattern (and contradicts none), -1 when it pushes against one, else 0."""
  change = effect(previous, values)
  matched = False
  for side, pattern in found.items():
    if change[side] == -_wanted(pattern['direction']):
      return -1
    matched |= change[side] == _wanted(pattern['direction'])
  return 1 if matched else 0


def order(choices, previous, found):
  """Drop candidates that push against a correction pattern; try the ones that answer it first (stable)."""
  if not found:
    return list(choices)
  scored = [(agreement(found, previous, proposal['values']), index, choice)
            for index, choice in enumerate(choices) for proposal in (choice[2],)]
  return [choice for score, _, choice in sorted((s for s in scored if s[0] >= 0), key=lambda s: (-s[0], s[1]))]


def targeted(found, previous, values):
  """The patterns this change answers, to remember with the trial; None when it answers none."""
  change = effect(previous, values)
  hit = {side: dict(pattern) for side, pattern in found.items() if change[side] == _wanted(pattern['direction'])}
  return hit or None


def judge(outcome, target, drives, route_id):
  """Adjust a next-drive outcome for a trial chosen for correction patterns, from that drive's corrections."""
  if not target or outcome.get('outcome') == 'rolled_back' or outcome.get('counts_as_new_drive') is False:
    return outcome
  rows = drives.get(route_id)
  if rows is None:
    if outcome.get('outcome') == 'accepted_after_drive':
      return dict(outcome, outcome='pending', reason='waiting_for_trip_report_corrections')
    return outcome
  for side, pattern in target.items():
    same = sum(1 for s, d in rows if s == side and d == pattern['direction'])
    reverse = sum(1 for s, d in rows if s == side and d == OPPOSITE[pattern['direction']])
    if reverse >= REVERSED_MIN and reverse > same:
      return dict(outcome, outcome='rolled_back', reason='driver_corrections_reversed_after_change')
    if outcome.get('outcome') == 'accepted_after_drive' and same and same >= pattern['per_drive']:
      return dict(outcome, outcome='pending', reason='driver_still_correcting_same_way')
  return outcome

"""Apply a repeated Auto Learn steering finding while parked, without a Galaxy review.

Only a "Repeated finding" qualifies: separate parts of a completed drive supported the same change
(reason REPEATED). Partial drives, possible changes and conflicting findings still wait for the
driver. At most one change is applied per drive review, its step is capped at MAX_STEP_FRACTION of the
setting's range, and it goes through the same parked acceptance as the Galaxy "Accept finding" button
(flm_acceptance.accept_finding): parked, same vehicle and controller, Auto Learn on, setting not
manually locked, and bounds validated. Only the web sign-in is skipped, because nobody is signing in.

The steering settings document before the change is kept so Undo can restore it exactly, as long as
nothing else changed the tune since. The comma shows a one-time notice at the next engagement.
Nothing here touches panda or opendbc safety limits; steering torque stays bounded by them.
"""

import base64
import hashlib
import json
import math
import re
from pathlib import Path

REPEATED = 'independent_support_for_frozen_training_profile'
MAX_STEP_FRACTION = 0.25
ENABLE_KEY = 'AutoApplySteeringFindings'  # default on (absent); b'0' turns it off
RECORD_DIR = 'flm-auto-apply'
RECORD_FILE = 'last.json'
MAX_RECORD_BYTES = 256 * 1024
MAX_ATTEMPTED = 32
POLL_S = 60.0
VERSION = 1
_HASH = re.compile('[0-9a-f]{64}')


def _finite(value) -> bool:
  return type(value) in (int, float) and math.isfinite(value)


def enabled(params) -> bool:
  from openpilot.starpilot.saved_source import read_saved
  raw, readable = read_saved(params, ENABLE_KEY, 8)
  return readable and raw != b'0'


def candidate(report):
  """The repeated finding with the most supporting windows, as an accept payload; else None."""
  from openpilot.starpilot.flm.offroad_surface import ROUTE_NAMES, route_bounds
  current = (report or {}).get('current') or {}
  if current.get('fresh') is not True:
    return None
  details = current.get('details') or {}
  if details.get('Drive analysis is partial') is True:
    return None
  links = {}
  for row in details.get('Recorded suggestion assessments') or ():
    if type(row) in (list, tuple) and len(row) == 3 and type(row[0]) is str:
      links[row[0]] = row[1]
  fallback = details.get('Offroad assessment hash')
  best = None
  for row in details.get('Recorded coordinate recommendations') or ():
    if type(row) is not list or len(row) != 5:
      continue
    name, baseline, target, windows, reason = row
    if (reason != REPEATED or name not in ROUTE_NAMES or not _finite(baseline) or not _finite(target) or
        type(windows) is not int or windows <= 0 or target == baseline):
      continue
    try:
      low, high = route_bounds(name)
    except ValueError:
      continue
    if not low <= target <= high or abs(target - baseline) > MAX_STEP_FRACTION * (high - low):
      continue
    assessment = links.get(name, fallback)
    if type(assessment) is not str or _HASH.fullmatch(assessment) is None:
      continue
    if best is None or windows > best[0]:
      best = (windows, {'parameter': name, 'target': target, 'assessment': assessment}, baseline)
  return None if best is None else (best[1], best[2])


def record_path(storage) -> Path:
  return Path(storage) / RECORD_DIR / RECORD_FILE


def read_record(storage):
  path = record_path(storage)
  try:
    raw = path.read_bytes()
  except FileNotFoundError:
    return None
  if len(raw) > MAX_RECORD_BYTES:
    raise ValueError('Auto-apply record is too large')
  record = json.loads(raw)
  if type(record) is not dict or record.get('version') != VERSION:
    raise ValueError('Invalid auto-apply record')
  return record


def write_record(storage, record) -> None:
  from openpilot.starpilot.state_migration import _atomic_write, _private_dir
  directory = _private_dir(Path(storage) / RECORD_DIR)
  _atomic_write(directory / RECORD_FILE, json.dumps(record, sort_keys=True).encode())


def _digest(raw) -> str | None:
  return None if raw is None else hashlib.sha256(raw).hexdigest()


def public_status(record):
  """What Galaxy shows: the last automatic change and whether Undo is still possible."""
  if not record or 'parameter' not in record:
    return {'version': VERSION, 'applied': None}
  return {'version': VERSION, 'applied': {
    'parameter': record['parameter'], 'previous': record['previous'], 'value': record['value'],
    'undone': bool(record.get('undone'))}}


class AutoApplier:
  """Polls the Auto Learn report and applies one repeated finding per review while parked."""

  def __init__(self, settings, reports, lock, params, storage):
    self.settings, self.reports, self.lock = settings, reports, lock
    self.params, self.storage = params, Path(storage)

  def tick(self):
    """Applied record, or None when nothing was applied."""
    if not enabled(self.params):
      return None
    report = self.reports.snapshot()
    preference = report.get('preference') or {}
    if preference.get('valid') is not True or preference.get('enabled') is not True or preference.get('parked') is not True:
      return None  # retried on the next poll; nothing is marked as attempted
    picked = candidate(report)
    if picked is None:
      return None
    payload, baseline = picked
    record = read_record(self.storage) or {'version': VERSION}
    attempted = [tuple(item) for item in record.get('attempted', ()) if type(item) is list and len(item) == 2]
    key = (payload['assessment'], payload['parameter'])
    if key in attempted:
      return None
    from openpilot.starpilot.galaxy.flm_acceptance import accept_finding
    from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES
    from openpilot.starpilot.saved_source import read_saved
    record['attempted'] = [list(item) for item in (attempted + [key])[-MAX_ATTEMPTED:]]
    with self.lock:
      before, readable = read_saved(self.params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
      if not readable:
        return None
      try:
        result = accept_finding(self.settings(), self.reports, payload, authorized=lambda: True)
      except ValueError:
        # This finding cannot be accepted as it stands (changed setting, lock, pending review...).
        # A later drive review brings a new assessment; do not retry this one.
        write_record(self.storage, record)
        return None
      after, readable = read_saved(self.params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
    if result.get('status') != 'saved' or not readable or after is None:
      write_record(self.storage, record)
      return None
    record.update({
      'parameter': payload['parameter'], 'previous': baseline, 'value': payload['target'],
      'assessment': payload['assessment'],
      'before': None if before is None else base64.b64encode(before).decode(),
      'after_sha256': _digest(after), 'notice_pending': True, 'undone': False,
    })
    write_record(self.storage, record)
    return record

  def run(self, stop) -> None:
    while not stop.wait(POLL_S):
      try:
        self.tick()
      except Exception:  # a background helper never takes Galaxy down
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception('Auto Learn auto-apply failed; retrying later')


def undo(settings, params, storage, lock):
  """Restore the steering settings saved before the last automatic change."""
  from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY, MAX_DOCUMENT_BYTES
  from openpilot.starpilot.saved_document import commit_exact
  from openpilot.starpilot.saved_source import read_saved
  with lock:
    record = read_record(storage)
    if not record or 'parameter' not in record or record.get('undone'):
      raise ValueError('There is no automatic change to undo.')
    gateway = settings()
    ctx = gateway.context.sample()
    if ctx.cp is None or not ctx.parked:
      raise ValueError('Park with the vehicle connected before undoing a change.')
    current, readable = read_saved(params, DOCUMENT_KEY, MAX_DOCUMENT_BYTES)
    if not readable or _digest(current) != record.get('after_sha256'):
      raise ValueError('Your steering tune changed after this update. Adjust the setting in Your tune instead.')
    before = record.get('before')
    if before is None:
      raise ValueError('The earlier tune is not available. Reset the manual tune in Your tune instead.')
    previous = base64.b64decode(before)

    def permitted():
      fresh = gateway.context.sample()
      return fresh.parked and fresh.cp_raw == ctx.cp_raw
    saved = commit_exact(params, key=DOCUMENT_KEY, max_bytes=MAX_DOCUMENT_BYTES, raw=previous, expected=current,
                         authorized=permitted, temp_prefix='.undo-steering-')
    if not saved.committed or not saved.verified:
      raise ValueError('Could not confirm the change was undone. Refresh the saved settings.')
    record.update({'undone': True, 'notice_pending': False})
    write_record(storage, record)
    return public_status(record)


def take_notice(storage):
  """(parameter, previous, value) once for the comma's next drive, else None."""
  try:
    record = read_record(storage)
    if not record or not record.get('notice_pending') or record.get('undone'):
      return None
    record['notice_pending'] = False
    write_record(storage, record)
    return record['parameter'], record['previous'], record['value']
  except (OSError, ValueError, KeyError, TypeError):
    return None

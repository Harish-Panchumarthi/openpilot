"""Latest tire pressures, wheel-speed tire check and wiper state, saved for the StarPilot app (Galaxy) only.

selfdrived's driver prompts call VehicleStatusRecorder.update while driving; it saves a small JSON snapshot
when a reading changes, or at most every REFRESH_S otherwise. Galaxy reads it with read_status, so the app
shows the last reading even after the car is parked. Nothing here is shown on the driving screen or affects
control.
"""

import json
import math
import time

MESSAGE_MAX_AGE_NS = 2_000_000_000
MIN_WRITE_S = 10.0
REFRESH_S = 60.0
LIVE_S = 30.0
FILENAME = "vehicle-status.json"
VERSION = 1
UNITS = {0: "psi", 1: "kPa", 2: "bar"}
# The car's raw TPMS reading in each unit, to psi (shown in psi, as US gauges and door placards are).
TO_PSI = {0: 1.0, 1: 0.1450377, 2: 1.450377}  # bar arrives in tenths
NO_READING = 255  # the sensor has not reported yet (right after starting, or a sensor that is asleep)
PSI_RANGE = (10.0, 80.0)  # anything else is not a real tire pressure
WHEELS = ("frontLeft", "frontRight", "rearLeft", "rearRight")


def status_path():
  from openpilot.starpilot.storage import galaxy_storage_root
  return galaxy_storage_root() / FILENAME


def to_psi(raw: int, unit: int) -> int | None:
  """Whole psi from one raw TPMS reading, or None when the wheel has no real reading."""
  if raw <= 0 or raw >= NO_READING or unit not in TO_PSI:
    return None
  psi = raw * TO_PSI[unit]
  return round(psi) if PSI_RANGE[0] <= psi <= PSI_RANGE[1] else None


def keep_last(tires: dict | None, previous: dict | None) -> dict | None:
  """Fill wheels that have no reading now with their last reading (TPMS sensors report every minute or so)."""
  if not isinstance(previous, dict) or not isinstance(previous.get('wheels'), list) or len(previous['wheels']) != len(WHEELS):
    return tires
  if tires is None:
    return previous
  wheels = [dict(row, pressure=row['pressure'] if row['pressure'] is not None else old.get('pressure'))
            for row, old in zip(tires['wheels'], previous['wheels'], strict=True)]
  return dict(tires, wheels=wheels)


def snapshot(state) -> dict | None:
  """The app's view of one starpilotCarState, or None when it carries neither tires nor wipers."""
  tires = None
  if bool(state.tiresAvailable) and len(state.tirePressures) == len(WHEELS):
    pressures = [to_psi(int(value), int(state.tirePressureUnit)) for value in state.tirePressures]
    low = [bool(value) for value in state.tiresLow] if len(state.tiresLow) == len(WHEELS) else [False] * len(WHEELS)
    if any(value is not None for value in pressures):
      tires = {'unit': "psi", 'warning': bool(state.tireWarning),
               'wheels': [{'wheel': wheel, 'pressure': value, 'low': flag} for wheel, value, flag in zip(WHEELS, pressures, low, strict=True)]}
  wipers = bool(state.wipersRunning)
  if tires is None and not wipers and not bool(state.tiresAvailable):
    # No tire data; the wiper field alone is meaningful only on cars that publish it (they also publish tires).
    return None
  return {'tires': tires, 'wipersRunning': wipers}


class VehicleStatusRecorder:
  def __init__(self, path=None, *, wall=time.time):  # noqa: TID251 -- the app shows when the reading was taken
    self.path = path
    self.wall = wall
    self.last = None
    self.last_write = -math.inf

  def update(self, sm, now_ns: int, wheel_check: dict | None = None) -> bool:
    """Save the latest reading when due. True when a file was written."""
    try:
      if not (sm.seen['starpilotCarState'] and sm.valid['starpilotCarState']):
        return False
      age = now_ns - int(sm.logMonoTime['starpilotCarState'])
      if not 0 <= age <= MESSAGE_MAX_AGE_NS:
        return False
      current = snapshot(sm['starpilotCarState'])
    except (AttributeError, KeyError, TypeError, ValueError):
      return False
    if current is None:
      return False
    if self.last is None:
      saved = read_status(self.path)  # the last drive's pressures, until this drive's sensors report
      self.last = {'tires': saved.get('tires')} if saved.get('available') else {}
    current['tires'] = keep_last(current['tires'], self.last.get('tires'))
    if wheel_check is not None:
      current['wheelCheck'] = wheel_check
    elif self.last is not None and self.last.get('wheelCheck') is not None:
      current['wheelCheck'] = self.last['wheelCheck']  # keep this drive's result once it was reached
    now = self.wall()
    elapsed = now - self.last_write
    if elapsed < MIN_WRITE_S or (current == self.last and elapsed < REFRESH_S):
      return False
    try:
      from openpilot.starpilot.state_migration import _atomic_write
      path = self.path if self.path is not None else status_path()
      _atomic_write(path, json.dumps({'version': VERSION, 'updatedAt': round(now, 1), **current},
                                     separators=(",", ":"), sort_keys=True).encode())
    except (OSError, ValueError):
      return False
    self.last, self.last_write = current, now
    return True


def read_status(path=None, *, now: float | None = None) -> dict:
  """{'available': False} when nothing was saved yet; otherwise the snapshot plus 'live' (recent reading)."""
  now = time.time() if now is None else now  # noqa: TID251 -- compares with the saved wall time
  try:
    raw = (path if path is not None else status_path()).read_bytes()
    if len(raw) > 4096:
      return {'available': False}
    value = json.loads(raw)
  except (OSError, ValueError):
    return {'available': False}
  if not isinstance(value, dict) or value.get('version') != VERSION or type(value.get('updatedAt')) not in (int, float):
    return {'available': False}
  tires = _clean_tires(value.get('tires'))
  check = value.get('wheelCheck')
  if check is not None and not _valid_wheel_check(check):
    check = None
  age = now - float(value['updatedAt'])
  return {'available': True, 'updatedAt': float(value['updatedAt']), 'live': 0 <= age <= LIVE_S,
          'tires': tires, 'wheelCheck': check, 'wipersRunning': bool(value.get('wipersRunning')) and 0 <= age <= LIVE_S}


def _clean_tires(tires):
  """Saved tires in psi, a wheel without a real reading as None; files saved before 1.1.6 held raw 255."""
  if not isinstance(tires, dict) or not isinstance(tires.get('wheels'), list) or len(tires['wheels']) != len(WHEELS):
    return None
  unit = {name: code for code, name in UNITS.items()}.get(tires.get('unit'), 0)
  wheels = []
  for wheel, row in zip(WHEELS, tires['wheels'], strict=True):
    if not isinstance(row, dict):
      return None
    value = row.get('pressure')
    wheels.append({'wheel': wheel, 'pressure': to_psi(value, unit) if type(value) is int else None, 'low': bool(row.get('low'))})
  if all(row['pressure'] is None for row in wheels):
    return None
  return {'unit': "psi", 'warning': bool(tires.get('warning')), 'wheels': wheels}


def _valid_wheel_check(check) -> bool:
  if not isinstance(check, dict) or not isinstance(check.get('percentFaster'), list) or len(check['percentFaster']) != len(WHEELS):
    return False
  if not all(type(value) in (int, float) and math.isfinite(value) and abs(value) <= 50 for value in check['percentFaster']):
    return False
  return check.get('suspect') is None or check.get('suspect') in WHEELS

"""Latest tire pressures and wiper state, saved for the StarPilot app (Galaxy) only.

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
WHEELS = ("frontLeft", "frontRight", "rearLeft", "rearRight")


def status_path():
  from openpilot.starpilot.storage import galaxy_storage_root
  return galaxy_storage_root() / FILENAME


def snapshot(state) -> dict | None:
  """The app's view of one starpilotCarState, or None when it carries neither tires nor wipers."""
  tires = None
  if bool(state.tiresAvailable) and len(state.tirePressures) == len(WHEELS):
    pressures = [int(value) for value in state.tirePressures]
    low = [bool(value) for value in state.tiresLow] if len(state.tiresLow) == len(WHEELS) else [False] * len(WHEELS)
    if any(pressures):
      tires = {'unit': UNITS.get(int(state.tirePressureUnit), "psi"), 'warning': bool(state.tireWarning),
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

  def update(self, sm, now_ns: int) -> bool:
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
  tires = value.get('tires')
  if tires is not None and (not isinstance(tires, dict) or not isinstance(tires.get('wheels'), list) or
                            len(tires['wheels']) != len(WHEELS)):
    tires = None
  age = now - float(value['updatedAt'])
  return {'available': True, 'updatedAt': float(value['updatedAt']), 'live': 0 <= age <= LIVE_S,
          'tires': tires, 'wipersRunning': bool(value.get('wipersRunning')) and 0 <= age <= LIVE_S}

"""Measured statistics from a bounded, immutable local route recording."""

from __future__ import annotations

from collections.abc import Callable
from contextlib import contextmanager
from datetime import UTC, datetime
import json
import math
import os
from pathlib import Path
import stat
import time

from openpilot.starpilot.flm.local_logs import DIR_FLAGS, FILE_FLAGS, MAX_COMPRESSED_BYTES, LocalLogUnavailable
from openpilot.starpilot.flm.log_decode import LogDecodeCancelled, LogDecodeError, decode_segment
from openpilot.starpilot.galaxy.lateral_stats import ControlSamples, aol_statistics
from openpilot.starpilot.galaxy.drive_history import MAX_ROOT_ENTRIES, MAX_SEGMENT_ENTRIES, MAX_STATS_SEGMENTS_PER_ROUTE, SEGMENT_NAME
from openpilot.starpilot.models.catalog import model_entries
from openpilot.starpilot.models.receipt import logged_model_load
from openpilot.starpilot.models.status import ModelVariant


MAX_ANALYSIS_SECONDS = 30.0
MAX_PAIR_SECONDS = 1.0
MAX_SPEED_MPS = 70.0
# Route bytes are processed one bounded segment at a time, never concatenated.
# Admit long recordings above the old 256 MiB cap without unbounded offroad work.
MAX_ROUTE_COMPRESSED_BYTES = 1024 * 1024 * 1024
ANALYSIS_VERSION = 15
# Moments worth reviewing: where the driver took over, or a warning fired. Bounded and debounced.
MAX_MOMENTS = 40
MOMENT_DEBOUNCE_NS = 10_000_000_000
WARNING_EVENTS = {'fcw': 'collisionWarning', 'stockFcw': 'collisionWarning', 'stockAeb': 'collisionWarning'}
ALERT_MOMENTS = {'No Lane Detected': 'noLane', 'Late Stop Ahead': 'lateStop', 'Car Detected in Blindspot': 'blindspotBlocked',
                 'Lane Ends Ahead': 'laneEnds'}
MAX_MODEL_METADATA_SECONDS = 4.0
# Trip report: lane changes and holds from the on-screen alert text (selfdriveState is in every qlog).
LANE_CHANGE_ALERTS = frozenset(('Changing Lanes', 'Lane Found', 'Lane Clear'))
TRIP_ALERT_COUNTS = {'Car Detected in Blindspot': 'blindspotHolds', 'No Lane Detected': 'noLaneHolds',
                     'Lane Ends Ahead': 'laneEndWarnings', 'Merging Traffic Ahead': 'mergingWarnings'}
GAP_MIN_SPEED = 8.0  # m/s: following gap is averaged while engaged above about 18 mph
GAP_MAX_S = 5.0
# Smoothness, from the car's own IMU (starpilotCarState, every frame in the qlog), lightly smoothed.
IMU_TAU_S = 0.25
HARD_BRAKE = -3.5  # m/s^2 (about 0.36 g)
HARD_ACCEL = 3.0
SHARP_CORNER = 4.0
EVENT_RELEASE = 0.7  # an event ends when the reading falls below 70% of its threshold
SMOOTH_POINTS = {'hardBrakes': 8, 'hardAccels': 5, 'sharpCorners': 5}
SMOOTH_MIN_MOVING_S = 300.0  # no score for drives under 5 minutes of moving
# Steering effort: the driver turning the wheel against openpilot in a curve.
EFFORT_MIN_ANGLE = 10.0  # degrees
EFFORT_SUSTAIN_S = 0.5
MAX_CORRECTIONS = 20
# Lane centering in slow curves: openpilot steering, under about 35 mph, wheel turned at least CENTER_MIN_ANGLE.
CENTER_MIN_SPEED = 3.0  # m/s
CENTER_MAX_SPEED = 15.6  # m/s
CENTER_MIN_ANGLE = 15.0  # degrees
CENTER_MIN_PROB = 0.5
CENTER_LANE_WIDTH = (2.4, 4.8)  # m
CENTER_MAX_SAMPLE_S = 3.0  # qlog model frames are sparse; never credit one longer than this
CENTER_WIDE_M = 0.3  # sitting this far toward the outside of the curve counts as running wide
CENTER_MIN_SECONDS = 10.0


class TripReport:
  """Per-drive counts for the app's trip report. Display only."""

  def __init__(self):
    self.counts = dict.fromkeys(('laneChanges', 'autoLaneChanges', *TRIP_ALERT_COUNTS.values()), 0)
    self.rain_s = 0.0
    self.previous_wipers = None  # (stamp, running)
    self.gap_sum = 0.0
    self.gap_samples = 0
    self.speed = 0.0
    self.enabled = False
    self.last_text = ''
    self.auto_pending = False
    self.imu = None  # (stamp, smoothed long, smoothed lat)
    self.imu_active = dict.fromkeys(SMOOTH_POINTS, False)
    self.imu_counts = dict.fromkeys(SMOOTH_POINTS, 0)
    self.imu_samples = 0
    self.moving_s = 0.0
    self.lat_active = False
    self.effort_since = None
    self.effort_counted = False
    self.steer_efforts = 0
    self.effort_torque = 0.0
    self.steer_directions = {'tighter': 0, 'wider': 0}
    self.corrections: list[dict] = []  # first MAX_CORRECTIONS curve corrections: direction, speed (m/s), wheel angle (deg)
    self.angle = 0.0
    self.center_last = None
    self.center_s = 0.0
    self.center_offset_s = 0.0  # seconds x |offset from lane center| (m)
    self.center_wide_s = 0.0

  def drove(self, delta: float, speed: float) -> None:
    if speed > 1.0:
      self.moving_s += delta

  def accel(self, stamp: int, available: bool, long_accel: float, lat_accel: float) -> str | None:
    """Feed one IMU reading; returns the event that just started ('hardBrakes', ...), if any."""
    if not available or not (math.isfinite(long_accel) and math.isfinite(lat_accel)):
      self.imu = None
      return None
    if self.imu is None or not 0 < (stamp - self.imu[0]) / 1e9 <= MAX_PAIR_SECONDS:
      self.imu = (stamp, long_accel, lat_accel)
      return None
    alpha = min(1.0, (stamp - self.imu[0]) / 1e9 / IMU_TAU_S)
    smooth_long = self.imu[1] + alpha * (long_accel - self.imu[1])
    smooth_lat = self.imu[2] + alpha * (lat_accel - self.imu[2])
    self.imu = (stamp, smooth_long, smooth_lat)
    self.imu_samples += 1
    started = None
    for key, value, threshold in (('hardBrakes', -smooth_long, -HARD_BRAKE), ('hardAccels', smooth_long, HARD_ACCEL),
                                  ('sharpCorners', abs(smooth_lat), SHARP_CORNER)):
      if not self.imu_active[key] and value >= threshold:
        self.imu_active[key] = True
        self.imu_counts[key] += 1
        started = started or key
      elif self.imu_active[key] and value < threshold * EVENT_RELEASE:
        self.imu_active[key] = False
    return started

  def steering(self, stamp: int, pressed: bool, angle: float, blinker: bool, torque: float = 0.0) -> str | None:
    """The moment kind when a steering-effort event starts (driver correcting openpilot in a curve), else None.

    The driver's torque against the wheel angle says which way openpilot was off: turning further into the curve
    ('steerTighter') means openpilot steered too little; turning out of it ('steerWider') means too much.
    """
    if not (self.lat_active and pressed and not blinker and math.isfinite(angle) and abs(angle) >= EFFORT_MIN_ANGLE):
      self.effort_since, self.effort_counted, self.effort_torque = None, False, 0.0
      return None
    self.effort_since = stamp if self.effort_since is None else self.effort_since
    if math.isfinite(torque):
      self.effort_torque += torque
    if self.effort_counted or (stamp - self.effort_since) / 1e9 < EFFORT_SUSTAIN_S:
      return None
    self.effort_counted = True
    self.steer_efforts += 1
    if self.effort_torque == 0.0:
      return 'steerEffort'
    direction = 'tighter' if (self.effort_torque > 0) == (angle > 0) else 'wider'
    self.steer_directions[direction] += 1
    if len(self.corrections) < MAX_CORRECTIONS:
      self.corrections.append({'direction': direction, 'speed': round(min(max(self.speed, 0.0), MAX_SPEED_MPS), 1),
                               'angle': round(max(-720.0, min(720.0, angle)), 1)})
    return 'steerTighter' if direction == 'tighter' else 'steerWider'

  def lane(self, stamp: int, left_y: float, right_y: float, left_prob: float, right_prob: float) -> None:
    """One model frame: the nearest points of the two lane lines next to the car (y to the right, m)."""
    previous, self.center_last = self.center_last, None
    if not (self.lat_active and CENTER_MIN_SPEED <= self.speed <= CENTER_MAX_SPEED and math.isfinite(self.angle)
            and abs(self.angle) >= CENTER_MIN_ANGLE and min(left_prob, right_prob) >= CENTER_MIN_PROB
            and math.isfinite(left_y) and math.isfinite(right_y)
            and CENTER_LANE_WIDTH[0] <= right_y - left_y <= CENTER_LANE_WIDTH[1]):
      return
    self.center_last = stamp
    if previous is None or not 0 < (stamp - previous) / 1e9 <= CENTER_MAX_SAMPLE_S:
      return
    delta = (stamp - previous) / 1e9
    offset = -(left_y + right_y) / 2  # where the car sits from the lane center, positive = right
    self.center_s += delta
    self.center_offset_s += abs(offset) * delta
    # A left curve (positive wheel angle) has its outside on the right.
    if offset * (1 if self.angle > 0 else -1) > 0 and abs(offset) >= CENTER_WIDE_M:
      self.center_wide_s += delta

  def centering(self) -> dict | None:
    if self.center_s < CENTER_MIN_SECONDS:
      return None
    return {'seconds': round(self.center_s, 1), 'averageOffset': round(self.center_offset_s / self.center_s, 2),
            'wideShare': round(min(1.0, self.center_wide_s / self.center_s), 2)}

  def smoothness(self) -> int | None:
    if self.imu_samples < 100 or self.moving_s < SMOOTH_MIN_MOVING_S:
      return None
    points = sum(SMOOTH_POINTS[key] * self.imu_counts[key] for key in SMOOTH_POINTS)
    hours = max(self.moving_s / 3600, 0.5)
    return max(0, min(100, round(100 - points / hours * 0.5)))

  def alert(self, text: str) -> None:
    if text == self.last_text:
      return
    if text.startswith('Auto Lane Change'):
      self.auto_pending = True  # the countdown is showing; the change that follows was automatic
    elif text in LANE_CHANGE_ALERTS:
      if self.last_text not in LANE_CHANGE_ALERTS:
        self.counts['laneChanges'] += 1
        self.counts['autoLaneChanges'] += self.auto_pending
      self.auto_pending = False
    elif text in TRIP_ALERT_COUNTS:
      self.counts[TRIP_ALERT_COUNTS[text]] += 1  # a hold may interrupt a countdown; keep its pending state
    else:
      self.auto_pending = False
    self.last_text = text

  def wipers(self, stamp: int, running: bool) -> None:
    if self.previous_wipers is not None and self.previous_wipers[1]:
      delta = (stamp - self.previous_wipers[0]) / 1e9
      if 0 < delta <= MAX_PAIR_SECONDS:
        self.rain_s += delta
    self.previous_wipers = (stamp, running)

  def lead(self, present: bool, distance: float) -> None:
    if self.enabled and present and self.speed >= GAP_MIN_SPEED and math.isfinite(distance) and distance > 0:
      self.gap_sum += min(distance / self.speed, GAP_MAX_S)
      self.gap_samples += 1

  def result(self) -> dict:
    return {**self.counts, 'rainSeconds': round(self.rain_s, 1),
            'averageGapSeconds': round(self.gap_sum / self.gap_samples, 2) if self.gap_samples >= 20 else None,
            **(self.imu_counts if self.imu_samples else dict.fromkeys(SMOOTH_POINTS)), 'smoothnessScore': self.smoothness(),
            'steerEfforts': self.steer_efforts, 'steerTighter': self.steer_directions['tighter'],
            'steerWider': self.steer_directions['wider'], 'steerCorrections': list(self.corrections),
            'curveCentering': self.centering()}
DISTRACTED_EVENT = 'driverDistracted2'
UNRESPONSIVE_EVENT = 'driverUnresponsive3'
LOGS = {'qlog.zst': 'zst', 'qlog.bz2': 'bz2', 'rlog.zst': 'zst', 'rlog.bz2': 'bz2'}


class _Incomplete(Exception):
  pass


def _revision(info: os.stat_result) -> tuple[int, ...]:
  return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns


@contextmanager
def _closed_source(root: Path, segment_name: str, expected: dict, allowed: Callable[[], bool], *, inspect_only: bool = False,
                   prefer_rlog: bool = False):
  fds: list[int] = []
  try:
    root_fd = os.open(root, DIR_FLAGS)
    fds.append(root_fd)
    segment_fd = os.open(segment_name, DIR_FLAGS, dir_fd=root_fd)
    fds.append(segment_fd)
    root_identity = os.fstat(root_fd).st_dev, os.fstat(root_fd).st_ino
    segment_identity = os.fstat(segment_fd).st_dev, os.fstat(segment_fd).st_ino
    found: list[str] = []
    with os.scandir(segment_fd) as entries:
      for count, entry in enumerate(entries, 1):
        if not allowed():
          raise _Incomplete('Analysis cancelled')
        if count > MAX_SEGMENT_ENTRIES or entry.name.endswith('.lock'):
          raise _Incomplete('Segment is open or unavailable')
        if entry.name in LOGS:
          found.append(entry.name)
    preferred = [name for name in found if name.startswith('rlog.' if prefer_rlog else 'qlog.')]
    if any(name.startswith('qlog.') for name in found) != (expected.get('qlog') is True) or \
       any(name.startswith('rlog.') for name in found) != (expected.get('rlog') is True):
      raise _Incomplete('Route source changed')
    if len(preferred) > 1 or (not preferred and len(found) != 1):
      raise _Incomplete('One closed qlog or full rlog is required')
    filename = preferred[0] if preferred else found[0]
    fd = os.open(filename, FILE_FLAGS, dir_fd=segment_fd)
    fds.append(fd)
    initial = os.fstat(fd)
    if not stat.S_ISREG(initial.st_mode) or not 0 < initial.st_size <= MAX_COMPRESSED_BYTES:
      raise _Incomplete('Route log is empty, oversized or unavailable')
    revision = _revision(initial)
    evidence = (root_identity, segment_identity, filename, revision, tuple(sorted(found)))

    def current() -> bool:
      try:
        root_now = os.stat(root, follow_symlinks=False)
        segment_now = os.stat(segment_name, dir_fd=root_fd, follow_symlinks=False)
        source_now = os.stat(filename, dir_fd=segment_fd, follow_symlinks=False)
        if not stat.S_ISDIR(root_now.st_mode) or not stat.S_ISDIR(segment_now.st_mode) or \
           not stat.S_ISREG(source_now.st_mode) or \
           (root_now.st_dev, root_now.st_ino) != root_identity or \
           (segment_now.st_dev, segment_now.st_ino) != segment_identity or \
           _revision(source_now) != revision or _revision(os.fstat(fd)) != revision:
          return False
        with os.scandir(segment_fd) as entries:
          names = []
          for count, entry in enumerate(entries, 1):
            if count > MAX_SEGMENT_ENTRIES or entry.name.endswith('.lock'):
              return False
            if entry.name in LOGS:
              names.append(entry.name)
          return sorted(names) == sorted(found)
      except OSError:
        return False

    if not current():
      raise _Incomplete('Route source changed')
    if inspect_only:
      yield None, LOGS[filename], current, evidence
      return
    chunks: list[bytes] = []
    remaining = initial.st_size
    while remaining:
      if not allowed():
        raise _Incomplete('Analysis cancelled')
      chunk = os.read(fd, min(1024 * 1024, remaining))
      if not chunk:
        raise _Incomplete('Route source changed')
      chunks.append(chunk)
      remaining -= len(chunk)
    if os.read(fd, 1) or not current():
      raise _Incomplete('Route source changed')
    yield b''.join(chunks), LOGS[filename], current, evidence
  except OSError as error:
    raise _Incomplete('Route source is unavailable') from error
  finally:
    for fd in reversed(fds):
      os.close(fd)


def _route_names(root: Path, route_id: str, allowed: Callable[[], bool]) -> set[str]:
  names: set[str] = set()
  try:
    with os.scandir(root) as entries:
      for count, entry in enumerate(entries, 1):
        if not allowed():
          raise _Incomplete('Analysis cancelled')
        if count > MAX_ROOT_ENTRIES:
          raise _Incomplete('Route inventory is incomplete')
        matched = SEGMENT_NAME.fullmatch(entry.name)
        if matched is not None and matched.group('route').replace('_', '|') == route_id:
          names.add(entry.name)
  except OSError as error:
    raise _Incomplete('Route directory is unavailable') from error
  return names


def recording_inventory(root: Path, route_id: str, allowed: Callable[[], bool]) -> dict[str, tuple]:
  """Snapshot source and lock metadata, including tails omitted by DriveHistory.

  Open directories without following links. An abandoned logger lock remains
  evidence of unavailable recording; this reader never removes or overrides it.
  """
  inventory = {}
  try:
    root_fd = os.open(root, DIR_FLAGS)
    try:
      root_info = os.fstat(root_fd)
      with os.scandir(root_fd) as entries:
        for count, entry in enumerate(entries, 1):
          if not allowed():
            raise _Incomplete('Analysis cancelled')
          if count > MAX_ROOT_ENTRIES:
            raise _Incomplete('Route inventory is incomplete')
          matched = SEGMENT_NAME.fullmatch(entry.name)
          if matched is None or matched.group('route').replace('_', '|') != route_id:
            continue
          segment_fd = os.open(entry.name, DIR_FLAGS, dir_fd=root_fd)
          try:
            segment_info = os.fstat(segment_fd)
            sources = []
            with os.scandir(segment_fd) as files:
              for file_count, source in enumerate(files, 1):
                if not allowed():
                  raise _Incomplete('Analysis cancelled')
                if file_count > MAX_SEGMENT_ENTRIES:
                  raise _Incomplete('Route inventory is incomplete')
                if source.name in LOGS or source.name.endswith('.lock'):
                  info = source.stat(follow_symlinks=False)
                  sources.append((source.name, info.st_mode, _revision(info)))
            current = os.stat(entry.name, dir_fd=root_fd, follow_symlinks=False)
            if not stat.S_ISDIR(current.st_mode) or (current.st_dev, current.st_ino) != (segment_info.st_dev, segment_info.st_ino):
              raise _Incomplete('Route source changed')
            inventory[entry.name] = (int(matched.group('number')), (segment_info.st_dev, segment_info.st_ino), tuple(sorted(sources)))
          finally:
            os.close(segment_fd)
      current = os.stat(root, follow_symlinks=False)
      if not stat.S_ISDIR(current.st_mode) or (current.st_dev, current.st_ino) != (root_info.st_dev, root_info.st_ino):
        raise _Incomplete('Route source changed')
    finally:
      os.close(root_fd)
  except OSError as error:
    raise _Incomplete('Route directory is unavailable') from error
  return inventory


def _unavailable_tail(record: tuple, *, prefer_rlog: bool) -> bool:
  sources = record[2]
  if any(name.endswith('.lock') for name, _, _ in sources):
    return True
  logs = [source for source in sources if source[0] in LOGS]
  preferred = [source for source in logs if source[0].startswith('rlog.' if prefer_rlog else 'qlog.')]
  selected = preferred if preferred else logs
  return len(selected) != 1 or not stat.S_ISREG(selected[0][1]) or not 0 < selected[0][2][2] <= MAX_COMPRESSED_BYTES


def _selected(route: dict, *, require_logs: bool = True) -> tuple[str, list[str]]:
  if not isinstance(route, dict):
    raise _Incomplete('Invalid route selection')
  route_id = route.get('routeId')
  segments = route.get('segments')
  if type(route_id) is not str or type(segments) is not list or not 1 <= len(segments) <= MAX_STATS_SEGMENTS_PER_ROUTE or \
     route.get('segmentCount') != len(segments):
    raise _Incomplete('Invalid route selection')
  names: list[str] = []
  for index, segment in enumerate(segments):
    if not isinstance(segment, dict) or segment.get('number') != index or \
       not isinstance(segment.get('files'), dict) or \
       (require_logs and not (segment['files'].get('qlog') is True or segment['files'].get('rlog') is True)):
      raise _Incomplete('Route has missing segments or logs')
    name = segment.get('segmentName')
    matched = SEGMENT_NAME.fullmatch(name) if type(name) is str and len(name) <= 180 else None
    if matched is None or matched.group('route').replace('_', '|') != route_id or int(matched.group('number')) != index:
      raise _Incomplete('Invalid route selection')
    assert isinstance(name, str)
    names.append(name)
  if len(set(names)) != len(names):
    raise _Incomplete('Duplicate route segment')
  return route_id, names


def _route_wall_time(route_id: str) -> float | None:
  token = route_id.rsplit('|', maxsplit=1)[-1]
  try:
    if len(token) != 20 or token[4] != '-' or token[10:12] != '--':
      return None
    value = datetime.strptime(token, '%Y-%m-%d--%H-%M-%S').replace(tzinfo=UTC).timestamp()
    return value if 946684800 <= value <= datetime.now(UTC).timestamp() + 86400 else None
  except ValueError:
    return None


def _recorded_model(init_data) -> str | None:
  try:
    values = {str(entry.key): bytes(entry.value).decode('utf-8', 'replace').strip()
              for entry in init_data.params.entries if str(entry.key) in ('DrivingModelName', 'DrivingModel', 'Model')}
  except (AttributeError, TypeError, ValueError):
    return None
  for key in ('DrivingModelName', 'DrivingModel', 'Model'):
    value = values.get(key, '')
    if 0 < len(value) <= 100 and value.isprintable():
      return value
  return None


def _model_label(outputs, loads, selected):
  """Join actual output variants to recorded load boundaries; saved intent is not execution."""
  if not outputs:
    return f'Selected: {selected}' if selected else None
  loads = sorted(set(loads), key=lambda item: item[0])
  labels = []
  index = -1
  for stamp, big in sorted(set(outputs)):
    while index + 1 < len(loads) and loads[index + 1][0] <= stamp:
      index += 1
    load = loads[index][1] if index >= 0 else None
    variant = 'Chestnut big' if big else 'Small'
    if load is not None and (load.variant is ModelVariant.CHESTNUT) == big:
      entry = model_entries().get(load.model_id)
      label = f'{entry.name if entry is not None else load.model_id} ({variant})'
    else:
      label = f'{variant} model (identity not recorded)'
    if label not in labels:
      labels.append(label)
  combined = ' → '.join(labels)
  return combined if len(combined) <= 120 else 'Multiple recorded models'


def _rlog_model_loads(root, route, names, allowed):
  """Optional exact identities. A missing/oversized log never prevents drive statistics."""
  deadline = time.monotonic() + MAX_MODEL_METADATA_SECONDS
  def permitted():
    return time.monotonic() < deadline and allowed()
  loads, evidence = [], []
  total = 0
  try:
    for index, name in enumerate(names):
      files = route['segments'][index]['files']
      if not files.get('rlog'):
        return []  # Missing intervals cannot prove which model ran for the whole route.
      with _closed_source(root, name, files, permitted, prefer_rlog=True) as (compressed, codec, current, revision):
        if not current():
          return []
      total += len(compressed)
      if total > MAX_ROUTE_COMPRESSED_BYTES:
        return []
      for event in decode_segment(compressed, codec, cancelled=lambda: not permitted()):
        if event.valid and event.which() == 'logMessage':
          raw = str(event.logMessage)
          if (load := logged_model_load(raw)) is not None and 0 < load.loaded_mono_ns <= event.logMonoTime:
            loads.append((load.loaded_mono_ns, load))
          elif len(raw) <= 8192:
            try:
              record = json.loads(raw)
              if isinstance(record, dict) and record.get('msg') == 'modeld init' and record.get('module') == 'modeld':
                loads.append((int(event.logMonoTime), None))
            except (ValueError, TypeError, RecursionError):
              pass
      evidence.append(revision)
    for index, name in enumerate(names):
      with _closed_source(root, name, route['segments'][index]['files'], permitted,
                          inspect_only=True, prefer_rlog=True) as (_, _, current, revision):
        if not current() or revision != evidence[index]:
          return []
    return loads
  except (_Incomplete, LocalLogUnavailable, LogDecodeError, OSError, ValueError):
    return []


def analyze_route(root: Path, route: dict, *, permitted: Callable[[], bool], prefer_rlog: bool = False,
                  allow_partial: bool = False) -> dict:
  """Return a complete route only when every selected source and sample span is sound."""
  result = {'routeId': route.get('routeId') if isinstance(route, dict) else None,
            'startTime': None, 'endTime': None, 'distanceMeters': None, 'durationSeconds': None,
            'engagedSeconds': None, 'engagedPercent': None, 'aolSeconds': None, 'aolPercent': None, 'model': None,
            'distractedMoments': None, 'unresponsiveMoments': None, 'moments': [], 'trip': None,
            'complete': False, 'partial': False, 'reason': None, 'segmentCount': 0, 'analysisVersion': ANALYSIS_VERSION}
  segment_count = len(route.get('segments', [])) if isinstance(route, dict) else 0
  deadline = time.monotonic() + min(120.0, max(60.0, segment_count * 14.0))
  def allowed() -> bool:
    if time.monotonic() > deadline:
      return False
    try:
      return permitted()
    except Exception:
      return False
  try:
    if not isinstance(root, Path) or not root.is_absolute() or '..' in root.parts:
      raise _Incomplete('Invalid recording root')
    if not allowed():
      raise _Incomplete('Analysis cancelled')
    route_id, names = _selected(route, require_logs=not allow_partial)
    result['segmentCount'] = len(names)
    inventory = None
    omitted_tail = False
    if allow_partial:
      inventory = recording_inventory(root, route_id, allowed)
      ordered = sorted(inventory, key=lambda name: inventory[name][0])
      if ([inventory[name][0] for name in ordered] != list(range(len(ordered))) or ordered[:len(names)] != names or
          any(not _unavailable_tail(inventory[name], prefer_rlog=prefer_rlog) for name in ordered[len(names):])):
        raise _Incomplete('Route segments changed or are incomplete')
      # Only discard an unavailable suffix. A hole followed by usable data is
      # never bridged, even when DriveHistory omitted the locked directory.
      while names and _unavailable_tail(inventory[names[-1]], prefer_rlog=prefer_rlog):
        names.pop()
      omitted_tail = len(names) != len(ordered)
      if not names:
        raise _Incomplete('Route has no observed duration')
    elif _route_names(root, route_id, allowed) != set(names):
      raise _Incomplete('Route segments changed or are incomplete')

    first_car = last_car = first_state = last_state = None
    previous_car = previous_state = None
    control_samples = ControlSamples()
    distance = engaged = 0.0
    car_pairs = state_pairs = 0
    coverage_gap = False
    end_of_route = False
    clocks_offset = gps_offset = None
    gps_conflict = False
    latest_wall_time = datetime.now(UTC).timestamp() + 86400
    model = None
    model_outputs = []
    model_loads = []
    previous_events: set[str] = set()
    distracted = unresponsive = 0
    first_attention = last_attention = None
    attention_gap = False
    compressed_total = 0
    evidence = []
    moments: list[tuple[int, str, str, int]] = []  # (logMonoTime, kind, segment name, segment number)
    last_moment: dict[str, int] = {}
    was_enabled = None
    pedals = (False, False)
    last_alert = ''
    trip = TripReport()

    def moment(stamp: int, kind: str, segment: str, number: int) -> None:
      if len(moments) < MAX_MOMENTS and stamp - last_moment.get(kind, -MOMENT_DEBOUNCE_NS) >= MOMENT_DEBOUNCE_NS:
        moments.append((stamp, kind, segment, number))
        last_moment[kind] = stamp
    for index, name in enumerate(names):
      if not allowed():
        raise _Incomplete('Analysis cancelled')
      with _closed_source(root, name, route['segments'][index]['files'], allowed, prefer_rlog=prefer_rlog) as (compressed, codec, current, source_evidence):
        if not current():
          raise _Incomplete('Route source changed')
      evidence.append(source_evidence)
      compressed_total += len(compressed)
      if compressed_total > MAX_ROUTE_COMPRESSED_BYTES:
        raise _Incomplete('Route source changed or exceeds analysis limit')
      try:
        events = decode_segment(compressed, codec, cancelled=lambda: not allowed(),
                                retain=frozenset(('clocks', 'initData', 'logMessage', 'modelV2', 'drivingModelData',
                                                  'carState', 'selfdriveState', 'carControl', 'onroadEvents', 'sentinel',
                                                  'gpsLocation', 'gpsLocationExternal', 'radarState', 'starpilotCarState')))
      except LogDecodeCancelled:
        raise
      except LogDecodeError:
        if not allow_partial or index == 0 or index != len(names) - 1 or not allowed():
          raise
        # Count only fully decoded sources. Never use the decodable prefix of a
        # damaged frame, and never bridge a missing interior segment.
        omitted_tail = True
        break
      segment_end = False
      for event in events:
        if not allowed():
          raise _Incomplete('Analysis cancelled')
        kind = event.which()
        stamp = int(event.logMonoTime)
        if kind == 'carControl':
          control_samples.append(stamp, bool(event.valid), bool(event.carControl.latActive and not event.carControl.enabled))
          trip.lat_active = bool(event.valid and event.carControl.latActive)
        if stamp <= 0 or not event.valid:
          continue
        if kind == 'clocks':
          wall = event.clocks.wallTimeNanos / 1e9
          if 946684800 <= wall <= latest_wall_time:
            offset = wall - stamp / 1e9
            if clocks_offset is not None and abs(offset - clocks_offset) > 5:
              raise _Incomplete('Conflicting logged wall clocks')
            clocks_offset = offset if clocks_offset is None else clocks_offset
        elif kind in ('gpsLocation', 'gpsLocationExternal'):
          gps = getattr(event, kind)
          wall = gps.unixTimestampMillis / 1e3
          if gps.hasFix and 946684800 <= wall <= latest_wall_time:
            offset = wall - stamp / 1e9
            if gps_offset is None:
              gps_offset = offset
            elif abs(offset - gps_offset) > 5:
              gps_conflict = True
        elif kind == 'initData' and model is None:
          model = _recorded_model(event.initData)
        elif kind == 'logMessage':
          load = logged_model_load(str(event.logMessage))
          if load is not None and 0 < load.loaded_mono_ns <= stamp:
            model_loads.append((load.loaded_mono_ns, load))
          elif len(str(event.logMessage)) <= 8192:
            try:
              marker = json.loads(str(event.logMessage)).get('msg', {})
              if marker == 'modeld init':
                model_loads.append((stamp, None))
              if (isinstance(marker, dict) and marker.get('event') == 'modeld.identity-unavailable' and
                  type(marker.get('sinceMonoNs')) is int and 0 < marker['sinceMonoNs'] <= stamp):
                model_loads.append((marker['sinceMonoNs'], None))
            except (ValueError, TypeError, AttributeError):
              pass
        elif kind in ('modelV2', 'drivingModelData'):
          model_outputs.append((stamp, bool(getattr(event, kind).big)))
          if kind == 'modelV2':
            lines, probs = event.modelV2.laneLines, event.modelV2.laneLineProbs
            if len(lines) >= 3 and len(probs) >= 3 and len(lines[1].y) and len(lines[2].y):
              trip.lane(stamp, float(lines[1].y[0]), float(lines[2].y[0]), float(probs[1]), float(probs[2]))
        elif kind == 'carState':
          speed = float(event.carState.vEgo)
          if not math.isfinite(speed) or not -.5 <= speed <= MAX_SPEED_MPS or (last_car is not None and stamp <= last_car):
            coverage_gap = True
            previous_car = None
            continue
          speed = max(0.0, speed)
          trip.speed = speed
          pedals = (bool(event.carState.brakePressed), bool(event.carState.steeringPressed))
          if previous_car is not None:
            delta = (stamp - previous_car[0]) / 1e9
            if delta > MAX_PAIR_SECONDS:
              coverage_gap = True
            else:
              distance += (previous_car[1] + speed) * .5 * delta
              car_pairs += 1
              trip.drove(delta, speed)
          trip.angle = float(event.carState.steeringAngleDeg)
          correction = trip.steering(stamp, pedals[1], float(event.carState.steeringAngleDeg),
                                     bool(event.carState.leftBlinker or event.carState.rightBlinker),
                                     float(event.carState.steeringTorque))
          if correction:
            moment(stamp, correction, name, index)
          first_car = stamp if first_car is None else first_car
          last_car = stamp
          previous_car = stamp, speed
        elif kind == 'selfdriveState':
          if last_state is not None and stamp <= last_state:
            coverage_gap = True
            previous_state = None
            continue
          if previous_state is not None:
            delta = (stamp - previous_state[0]) / 1e9
            if delta > MAX_PAIR_SECONDS:
              coverage_gap = True
            else:
              engaged += delta if previous_state[1] else 0.0
              state_pairs += 1
          first_state = stamp if first_state is None else first_state
          last_state = stamp
          previous_state = stamp, bool(event.selfdriveState.enabled)
          enabled = bool(event.selfdriveState.enabled)
          trip.enabled = enabled
          trip.alert(str(event.selfdriveState.alertText1))
          if was_enabled and not enabled:
            moment(stamp, 'takeoverBrake' if pedals[0] else 'takeoverSteer' if pedals[1] else 'disengaged', name, index)
          was_enabled = enabled
          alert = str(event.selfdriveState.alertText1)
          if alert in ALERT_MOMENTS and alert != last_alert:
            moment(stamp, ALERT_MOMENTS[alert], name, index)
          last_alert = alert
        elif kind == 'radarState':
          trip.lead(bool(event.radarState.leadOne.present), float(event.radarState.leadOne.dRel))
        elif kind == 'starpilotCarState':
          trip.wipers(stamp, bool(event.starpilotCarState.wipersRunning))
          extras = event.starpilotCarState
          if trip.accel(stamp, bool(extras.carExtrasAvailable), float(extras.longAccel), float(extras.latAccel)) == 'hardBrakes':
            moment(stamp, 'hardBrake', name, index)
        elif kind == 'onroadEvents':
          if last_attention is not None and not 0 < (stamp - last_attention) / 1e9 <= 5:
            attention_gap = True
          first_attention = stamp if first_attention is None else first_attention
          last_attention = stamp
          active = {str(item.name).split('.')[-1] for item in event.onroadEvents}
          for warning in active - previous_events:
            if warning in WARNING_EVENTS:
              moment(stamp, WARNING_EVENTS[warning], name, index)
          distracted += DISTRACTED_EVENT in active and DISTRACTED_EVENT not in previous_events
          unresponsive += UNRESPONSIVE_EVENT in active and UNRESPONSIVE_EVENT not in previous_events
          previous_events = active
        elif kind == 'sentinel':
          sentinel_type = str(event.sentinel.type).split('.')[-1]
          if sentinel_type == 'endOfRoute':
            if index != len(names) - 1:
              raise _Incomplete('Route ended before its last segment')
            segment_end = True
      if index == len(names) - 1:
        end_of_route = segment_end
      del events, compressed
    if ((recording_inventory(root, route_id, allowed) != inventory) if allow_partial else
        (_route_names(root, route_id, allowed) != set(names))):
      raise _Incomplete('Route source changed')
    for index, name in enumerate(names):
      if not allowed():
        raise _Incomplete('Analysis cancelled')
      with _closed_source(root, name, route['segments'][index]['files'], allowed, inspect_only=True, prefer_rlog=prefer_rlog) as (_, _, current, observed):
        if evidence[index] != observed or not current():
          raise _Incomplete('Route source changed')

    if first_car is None or last_car is None or first_state is None or last_state is None:
      raise _Incomplete('Route has no observed duration')
    first = min(first_car, first_state)
    last = max(last_car, last_state)
    if last <= first:
      raise _Incomplete('Route has no observed duration')
    duration = (last - first) / 1e9
    if clocks_offset is None and not gps_conflict:
      clocks_offset = gps_offset
    start_time = first / 1e9 + clocks_offset if clocks_offset is not None else _route_wall_time(route_id)
    if start_time is not None:
      result['startTime'] = start_time
      result['endTime'] = start_time + duration
    result['durationSeconds'] = round(duration, 3)
    result['moments'] = [{'kind': kind, 'segment': segment, 'segmentNumber': number,
                          'driveSeconds': round(max(0, stamp - first) / 1e9, 1)}
                         for stamp, kind, segment, number in moments]
    result['model'] = _model_label(model_outputs, model_loads, model)
    result['trip'] = trip.result()
    if first_attention is not None and last_attention is not None and not attention_gap and \
       first_attention - first <= 5 * 1e9 and last - last_attention <= 5 * 1e9:
      result['distractedMoments'] = distracted
      result['unresponsiveMoments'] = unresponsive
    if car_pairs and not coverage_gap:
      result['distanceMeters'] = round(distance, 2)
    if state_pairs and not coverage_gap:
      result['engagedSeconds'] = round(min(engaged, duration), 3)
      result['engagedPercent'] = round(min(engaged, duration) / duration * 100, 1)
    result.update(aol_statistics(control_samples, first, last, max_pair_seconds=MAX_PAIR_SECONDS))
    if not end_of_route and not allow_partial:
      raise _Incomplete('End of route was not recorded')
    if not car_pairs or not state_pairs or coverage_gap or \
       max(first_car - first, first_state - first, last - last_car, last - last_state) > MAX_PAIR_SECONDS * 1e9:
      raise _Incomplete('Route samples are missing or gapped')
    if start_time is None:
      raise _Incomplete('Route has no logged or named wall time')
    if model_outputs:
      result['model'] = _model_label(model_outputs, model_loads or _rlog_model_loads(root, route, names, allowed), model)
    if not allowed():
      raise _Incomplete('Analysis cancelled')
    if allow_partial and recording_inventory(root, route_id, allowed) != inventory:
      raise _Incomplete('Route source changed')
    result['complete'] = end_of_route and not omitted_tail
    result['partial'] = not result['complete']
    if result['partial']:
      result['reason'] = 'Recorded portion only; final segment unreadable' if omitted_tail else 'End of route was not recorded'
    return result
  except (_Incomplete, LocalLogUnavailable, LogDecodeError, OSError, ValueError) as error:
    result['reason'] = str(error) or 'Route analysis unavailable'
    if (not prefer_rlog and result['reason'] in ('Route samples are missing or gapped', 'Route has no observed duration', 'End of route was not recorded') and
        isinstance(route, dict) and route.get('segments') and
        all(segment.get('files', {}).get('rlog') is True for segment in route['segments']) and permitted()):
      return analyze_route(root, route, permitted=allowed, prefer_rlog=True, allow_partial=allow_partial)
    return result


def analyze_recorded_route(root: Path, route: dict, *, permitted: Callable[[], bool]) -> dict:
  """Dashboard-only observed coverage; never a completed FLM/trial receipt."""
  return analyze_route(root, route, permitted=permitted, allow_partial=True)

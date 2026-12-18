"""Short road-camera clips of a drive's review moments, made by athenad's clip worker once the car is parked.

Requests use athenad's own clip queue and format, so the same worker that makes comma connect clips encodes these
offroad, stops for a drive and resumes after it. Galaxy then plays the finished MP4 on the phone or iPad.
"""
from __future__ import annotations

from contextlib import contextmanager, suppress
from dataclasses import asdict, dataclass
import json
import os
from pathlib import Path
import re
import time

MAX_CLIPS_PER_DRIVE = 12
BEFORE_S, AFTER_S = 10.0, 5.0
BITRATE_MBPS = 2
CAMERA = "fcamera.hevc"
SEGMENT_S = 60  # loggerd SEGMENT_LENGTH
CLIP_PROVIDERS = ("comma", "konik")  # the only providers athenad encodes clips for
RECENT_DRIVE_S = 3 * 24 * 3600  # backfilled history doesn't flood the encoder
SEGMENT_NAME = re.compile(r"(?P<route>[0-9a-f]{8}--[0-9a-f]{10})--(?P<number>\d+)\Z")
CLIP_NAME = re.compile(r"moment-[0-9a-f]{8}--[0-9a-f]{10}-\d{1,5}-[A-Za-z]{1,24}\.mp4\Z")


@dataclass(frozen=True)
class Clip:  # athenad.VideoClips.Clip
  route: str
  camera: str
  source_start_time: float
  source_end_time: float
  bitrate: float
  speedup: int
  filename: str
  requested_at: float


def clip_dir(log_root: str | None = None) -> Path:
  from openpilot.starpilot.connect.provider import active_provider
  if log_root is None:
    from openpilot.common.hardware.hw import Paths
    log_root = Paths.log_root()
  provider = active_provider().name
  return Path(log_root) / ("clips" if provider == "comma" else "clips-" + provider)


@contextmanager
def _locked(queue: Path):
  queue.mkdir(parents=True, exist_ok=True)
  try:
    import fcntl
  except ImportError:  # not a comma
    yield
    return
  fd = os.open(queue, os.O_RDONLY)  # athenad locks the queue directory itself
  try:
    fcntl.flock(fd, fcntl.LOCK_EX)
    yield
  finally:
    os.close(fd)


def clip_name(segment: str, drive_seconds: float, kind: str) -> str | None:
  match = SEGMENT_NAME.fullmatch(segment) if isinstance(segment, str) else None
  if match is None or not isinstance(kind, str) or not re.fullmatch(r"[A-Za-z]{1,24}", kind):
    return None
  name = f"moment-{match['route']}-{int(drive_seconds)}-{kind}.mp4"
  return name if CLIP_NAME.fullmatch(name) else None


def _recorded_span(log_root: Path, route: str, at: float) -> tuple[float, float] | None:
  """The clip window trimmed to road-camera footage on disk; athenad refuses a range with any segment missing."""
  def recorded(segment: int) -> bool:
    return segment >= 0 and (log_root / f"{route}--{segment}" / CAMERA).is_file()
  moment_segment = int(at // SEGMENT_S)
  if not recorded(moment_segment):
    return None
  start, end = max(0.0, at - BEFORE_S), at + AFTER_S
  if not recorded(int(start // SEGMENT_S)):
    start = moment_segment * SEGMENT_S
  if not recorded(int(end // SEGMENT_S)) or end == int(end // SEGMENT_S) * SEGMENT_S:
    end = min(end, (moment_segment + 1) * SEGMENT_S)
  if end - start < 2.0:
    return None
  return round(start, 1), round(end, 1)


def queue_moment_clips(moments, *, end_time: float | None = None, now: float | None = None, directory: Path | None = None) -> list[str]:
  """Queue a clip for each moment of a recent drive. Best effort: returns the clip names now waiting or made."""
  now = time.time() if now is None else now  # noqa: TID251  wall clock: compared with drive end times
  if end_time is not None and now - end_time > RECENT_DRIVE_S:
    return []
  if directory is None:
    from openpilot.starpilot.connect.provider import active_provider
    if active_provider().name not in CLIP_PROVIDERS:
      return []
    directory = clip_dir()
  queue = directory / ".queue"
  queued = []
  for moment in (moments or [])[:MAX_CLIPS_PER_DRIVE]:
    if not isinstance(moment, dict) or not isinstance(moment.get("driveSeconds"), (int, float)):
      continue
    name = clip_name(moment.get("segment"), moment["driveSeconds"], moment.get("kind"))
    if name is None:
      continue
    if (directory / name).is_file() or (queue / name).is_file():
      queued.append(name)
      continue
    match = SEGMENT_NAME.fullmatch(moment["segment"])
    route, number = match["route"], int(match["number"])
    if abs(moment["driveSeconds"] - (number + 0.5) * SEGMENT_S) > SEGMENT_S / 2 + 1:
      continue  # drive time isn't route time (an early segment is gone): don't clip the wrong footage
    span = _recorded_span(directory.parent, route, float(moment["driveSeconds"]))
    if span is None:
      continue
    request = Clip(route, CAMERA, span[0], span[1], BITRATE_MBPS, 1, name, now)
    with suppress(OSError), _locked(queue):
      temporary = queue / f".{name}"
      temporary.write_text(json.dumps(asdict(request)))
      os.replace(temporary, queue / name)
      queued.append(name)
  return queued


def clip_status(name: str, *, directory: Path | None = None) -> str:
  """ready, encoding, queued or missing"""
  if not isinstance(name, str) or not CLIP_NAME.fullmatch(name):
    return "missing"
  directory = clip_dir() if directory is None else directory
  if (directory / name).is_file():
    return "ready"
  if (directory / ".queue" / name).is_file():
    return "encoding" if (directory / f".{name}").exists() else "queued"
  return "missing"


def statuses(moments, *, directory: Path | None = None) -> list[dict]:
  result = []
  for moment in moments or []:
    name = clip_name(moment.get("segment"), moment.get("driveSeconds", -1), moment.get("kind")) if isinstance(moment, dict) else None
    result.append({"clip": name, "clipStatus": clip_status(name, directory=directory) if name else "missing"})
  return result


class _Source:
  def __init__(self, info: os.stat_result, path: Path):
    self._identity, self._path = (info.st_dev, info.st_ino, info.st_size), path

  def current(self) -> bool:
    try:
      info = self._path.stat()
    except OSError:
      return False
    return (info.st_dev, info.st_ino, info.st_size) == self._identity


class ClipLease:
  """A finished clip, shaped like recording_media.MediaLease for recording_http.send_recording."""
  def __init__(self, name: str, *, directory: Path | None = None):
    if not CLIP_NAME.fullmatch(name):
      raise ValueError("Invalid clip name")
    path = (clip_dir() if directory is None else directory) / name
    self.video_fd = os.open(path, os.O_RDONLY | getattr(os, "O_NOFOLLOW", 0) | getattr(os, "O_BINARY", 0))
    info = os.fstat(self.video_fd)
    self.size = info.st_size
    self.source = _Source(info, path)

  def close(self) -> None:
    with suppress(OSError):
      os.close(self.video_fd)

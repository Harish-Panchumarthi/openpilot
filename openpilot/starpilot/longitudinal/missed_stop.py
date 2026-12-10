"""Diagnostics for stops the driver had to make: never affects control.

When the driver brakes while openpilot owns longitudinal near a light or stop sign, this
records why Enhanced Stop was not already stopping (lead masking, detection, commitment,
curve/turn gating, ...). Reports go to cloudlog (kept in the qlog) and to a small local
JSON-lines file so random misses can be traced from real drives.
"""

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path

CONTEXT_MAX_AGE_NS = 3_000_000_000   # the pre-brake scene must be this recent
MIN_SPEED_MPS = 4.0                  # creeping/queue brakes are not missed stops
NEAR_STOP_HORIZON_M = 50.0           # model plans to stop within this distance
REPORT_COOLDOWN_NS = 10_000_000_000
MAX_LOG_BYTES = 256_000              # local file is rotated once past this size


@dataclass(frozen=True)
class StopContext:
  """One pre-brake Enhanced Stop sample."""
  sample_ns: int
  speed_mps: float
  enabled: bool
  perception: bool
  light: bool
  sign: bool
  horizon_m: float | None
  forcing: bool
  from_light: bool
  sign_confirmed: bool
  stop_distance_m: float
  commit_timer_s: float
  overridden: bool
  lead_present: bool
  lead_distance_m: float
  lead_masked: bool
  stop_before_lead: bool
  curve: bool
  blinker: bool
  # The light stop is so close that stopping needs more than LATE_LIGHT_DECEL_MPS2 (late light).
  late_light: bool = False

  @property
  def stop_scene(self) -> bool:
    near = self.horizon_m is not None and math.isfinite(self.horizon_m) and self.horizon_m < NEAR_STOP_HORIZON_M
    return self.forcing or self.light or self.sign or near


def classify(ctx: StopContext, accel_mps2: float) -> tuple[str, dict]:
  """Most specific reason Enhanced Stop was not (sufficiently) stopping."""
  detail: dict = {}
  if ctx.forcing:
    distance = max(ctx.stop_distance_m, 0.1)
    detail['requiredDecel'] = round(ctx.speed_mps ** 2 / (2 * distance), 2)
    detail['measuredAccel'] = round(accel_mps2, 2)
    if ctx.late_light:
      detail['lateLight'] = True
    return 'stopping_too_gently', detail
  if not ctx.enabled:
    return 'enhanced_stop_off', detail
  if not ctx.perception:
    return 'perception_unavailable', detail
  if ctx.lead_masked:
    detail['leadDistance'] = round(ctx.lead_distance_m, 1)
    return 'lead_masked', detail
  if ctx.overridden:
    return 'driver_override_window', detail
  if ctx.curve or ctx.blinker:
    return 'curve_or_turn', detail
  if ctx.light or ctx.sign:
    detail['commitTimer'] = round(ctx.commit_timer_s, 2)
    return 'not_committed_yet', detail
  return 'light_not_detected', detail


class MissedStopMonitor:
  def __init__(self, emit=None, path: Path | None = None):
    self.emit = emit
    self.path = path
    self.context: StopContext | None = None
    self.brake_pressed = False
    self.last_report_ns = 0
    self.reports = 0

  def reset(self):
    self.context = None
    self.brake_pressed = False

  def record(self, ctx: StopContext) -> None:
    self.context = ctx

  def on_sample(self, now_ns: int, *, brake_pressed: bool, speed_mps: float, accel_mps2: float) -> dict | None:
    """Call every planner sample before Enhanced Stop reacts to the brake.

    Contexts are only recorded while openpilot owns longitudinal, so a recent one proves the
    brake took over from openpilot (the brake itself disengages it in the same cycle).
    """
    rising = brake_pressed and not self.brake_pressed
    self.brake_pressed = brake_pressed
    ctx = self.context
    if not rising or ctx is None:
      return None
    if not 0 <= now_ns - ctx.sample_ns <= CONTEXT_MAX_AGE_NS or speed_mps < MIN_SPEED_MPS or not ctx.stop_scene:
      return None
    if self.last_report_ns and now_ns - self.last_report_ns < REPORT_COOLDOWN_NS:
      return None
    reason, detail = classify(ctx, accel_mps2)
    report = {'reason': reason, 'speed': round(speed_mps, 2), 'contextAgeMs': (now_ns - ctx.sample_ns) // 1_000_000,
              **detail, 'context': {k: (round(v, 2) if isinstance(v, float) else v) for k, v in asdict(ctx).items()}}
    self.last_report_ns = now_ns
    self.reports += 1
    self._publish(report)
    return report

  def _publish(self, report: dict) -> None:
    # Logging can never change control.
    try:
      if self.emit is not None:
        self.emit(report)
      else:
        from openpilot.common.swaglog import cloudlog
        cloudlog.event('enhanced_stop_missed', **report)
    except Exception:
      pass
    if self.path is None:
      return
    try:
      self.path.parent.mkdir(parents=True, exist_ok=True)
      if self.path.exists() and self.path.stat().st_size > MAX_LOG_BYTES:
        self.path.replace(self.path.with_suffix('.old'))
      with self.path.open('a', encoding='utf-8') as f:
        f.write(json.dumps(report, separators=(',', ':')) + '\n')
    except Exception:
      pass


def default_log_path() -> Path | None:
  try:
    from openpilot.starpilot.storage import starpilot_storage_root
    return starpilot_storage_root() / 'diagnostics' / 'missed_stops.jsonl'
  except Exception:
    return None

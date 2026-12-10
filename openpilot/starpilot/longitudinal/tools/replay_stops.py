#!/usr/bin/env python3
"""Offline review of Enhanced Stop misses: what was logged, and what the stop owner planned.

Usage (from the repository's openpilot root, with openpilot on PYTHONPATH):

  # Summarise `enhanced_stop_missed` reports from route logs (rlog/qlog, .bz2/.zst ok)
  python -m openpilot.starpilot.longitudinal.tools.replay_stops path/to/qlog.zst [more logs ...]

  # The on-device JSON-lines file works too (diagnostics/missed_stops.jsonl, .old)
  python -m openpilot.starpilot.longitudinal.tools.replay_stops missed_stops.jsonl

  # Also re-run EnhancedStopRuntime over the logged messages and print its plan for the
  # 5 s before each driver brake (needs an rlog: modelV2/carState are too sparse in qlogs)
  python -m openpilot.starpilot.longitudinal.tools.replay_stops rlog.zst --replay [--seconds 5] [--step 0.25]
      [--force-stops on|off|log] [--offset FT] [--follow 1.45]

Report lines show time from the first log message, reason, speed (m/s) and lead distance (m).
The replay uses the route's own carParams and, unless overridden, the Enhanced Stop settings in
initData; its own re-derived misses are listed after the plans. The replay is a developer
diagnostic: it never touches Params, the device or the on-device missed-stop file.

Parsing and summarising are pure functions (no LogReader, cereal or car code needed); the
LogReader and the stop runtime are imported only when the corresponding feature is used.
"""

from __future__ import annotations

import argparse
from collections import Counter
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
import tempfile

EVENT = 'enhanced_stop_missed'
LOG_SERVICES = ('logMessage', 'errorLogMessage')
REPLAY_SERVICES = ('modelV2', 'carState', 'carControl', 'controlsState', 'selfdriveState', 'radarState',
                   'starpilotCarState', 'slcVisionObservation', 'longitudinalPlan', 'liveCalibration')
SETTING_KEYS = ('ForceStops', 'ForceStopDistanceOffset', 'SafeMode', 'ConditionalModeConfig', 'AlwaysHoldEnhancedStops')
STOP_KIND_NAMES = {0: 'none', 1: 'light', 2: 'sign', 3: 'other'}


# ---------------------------------------------------------------- pure parsing / summarising

@dataclass(frozen=True)
class MissedReport:
  t_ns: int | None   # logMonoTime of the log message, None for JSONL lines
  report: dict

  @property
  def reason(self) -> str:
    return str(self.report.get('reason', 'unknown'))

  @property
  def speed_mps(self) -> float | None:
    return _number(self.report.get('speed'))

  @property
  def lead_distance_m(self) -> float | None:
    lead = _number(self.report.get('leadDistance'))
    if lead is not None:
      return lead
    context = self.report.get('context')
    if isinstance(context, dict) and context.get('lead_present'):
      return _number(context.get('lead_distance_m'))
    return None


def _number(value) -> float | None:
  if type(value) in (int, float) and math.isfinite(value):
    return float(value)
  return None


def parse_log_text(text: str | bytes) -> dict | None:
  """Return the missed-stop report carried by one cloudlog JSON line, else None."""
  try:
    record = json.loads(text)
  except (TypeError, ValueError):
    return None
  if not isinstance(record, dict):
    return None
  msg = record.get('msg')
  if isinstance(msg, str):  # tolerate a doubly-encoded payload
    try:
      msg = json.loads(msg)
    except ValueError:
      return None
  if not isinstance(msg, dict) or msg.get('event') != EVENT:
    return None
  return {k: v for k, v in msg.items() if k != 'event'}


def reports_from_messages(messages: Iterable) -> Iterator[MissedReport]:
  """Missed-stop reports from log events (anything with which()/logMonoTime and a text field)."""
  for msg in messages:
    try:
      which = msg.which()
    except Exception:
      continue
    if which not in LOG_SERVICES:
      continue
    report = parse_log_text(getattr(msg, which))
    if report is not None:
      yield MissedReport(int(msg.logMonoTime), report)


def reports_from_jsonl(lines: Iterable[str]) -> list[MissedReport]:
  """Reports from the on-device JSON-lines file; malformed lines are skipped."""
  reports = []
  for line in lines:
    line = line.strip()
    if not line:
      continue
    try:
      report = json.loads(line)
    except ValueError:
      continue
    if isinstance(report, dict) and 'reason' in report:
      reports.append(MissedReport(None, report))
  return reports


def summarize(reports: list[MissedReport]) -> dict:
  speeds = [r.speed_mps for r in reports if r.speed_mps is not None]
  return {
    'count': len(reports),
    'by_reason': dict(Counter(r.reason for r in reports).most_common()),
    'mean_speed_mps': round(sum(speeds) / len(speeds), 2) if speeds else None,
  }


def format_report_line(report: MissedReport, t0_ns: int | None) -> str:
  when = f'{(report.t_ns - t0_ns) / 1e9:9.2f}s' if report.t_ns is not None and t0_ns is not None else '        -'
  speed = f'{report.speed_mps:5.1f}' if report.speed_mps is not None else '    -'
  lead = report.lead_distance_m
  lead_text = f'{lead:6.1f}' if lead is not None else '     -'
  extra = ''
  if 'requiredDecel' in report.report:
    extra = f"  required={report.report['requiredDecel']} measured={report.report.get('measuredAccel')}"
  elif 'commitTimer' in report.report:
    extra = f"  commitTimer={report.report['commitTimer']}"
  return f'{when}  {report.reason:<24} speed={speed} lead={lead_text}{extra}'


def format_summary(reports: list[MissedReport], t0_ns: int | None = None) -> str:
  summary = summarize(reports)
  lines = [f"{summary['count']} missed stop report(s)"]
  if summary['mean_speed_mps'] is not None:
    lines[0] += f", mean speed {summary['mean_speed_mps']} m/s"
  for reason, count in summary['by_reason'].items():
    lines.append(f'  {reason:<24} {count}')
  if reports:
    lines.append('')
    lines.append('      time  reason                   speed(m/s)  lead(m)')
    lines.extend(format_report_line(r, t0_ns) for r in reports)
  return '\n'.join(lines)


def brake_edges(samples: Iterable[tuple[int, bool]]) -> list[int]:
  """Rising edges of (t_ns, brakePressed) samples in time order."""
  edges, pressed = [], False
  for t_ns, brake in samples:
    if brake and not pressed:
      edges.append(t_ns)
    pressed = bool(brake)
  return edges


@dataclass(frozen=True)
class PlanRow:
  t_ns: int
  speed_mps: float
  forcing: bool
  stop_kind: int
  tracked_distance_m: float
  speed_ceiling_mps: float | None
  should_stop: bool
  lead_distance_m: float | None


def plan_row(t_ns: int, speed_mps: float, plan, lead_distance_m: float | None = None) -> PlanRow:
  return PlanRow(t_ns, float(speed_mps), bool(plan.forcing), int(plan.stop_kind), float(plan.tracked_distance_m),
                 plan.speed_ceiling_mps, bool(plan.should_stop), lead_distance_m)


def rows_before(rows: Iterable[PlanRow], edge_ns: int, seconds: float = 5.0, step_s: float = 0.0) -> list[PlanRow]:
  """Rows within `seconds` up to the brake edge, optionally thinned to one per `step_s`."""
  start = edge_ns - int(seconds * 1e9)
  selected, last = [], None
  for row in rows:
    if not start <= row.t_ns <= edge_ns:
      continue
    if step_s > 0 and last is not None and row.t_ns - last < step_s * 1e9:
      continue
    selected.append(row)
    last = row.t_ns
  return selected


def format_plan_rows(rows: list[PlanRow], edge_ns: int) -> str:
  lines = ['     dt  speed  forcing  kind    tracked(m)  ceiling  shouldStop  lead(m)']
  for row in rows:
    ceiling = f'{row.speed_ceiling_mps:7.2f}' if row.speed_ceiling_mps is not None else '      -'
    lead = f'{row.lead_distance_m:7.1f}' if row.lead_distance_m is not None else '      -'
    lines.append(f'{(row.t_ns - edge_ns) / 1e9:7.2f}  {row.speed_mps:5.1f}  {str(row.forcing):<7}  '
                 f'{STOP_KIND_NAMES.get(row.stop_kind, str(row.stop_kind)):<6}  {row.tracked_distance_m:10.1f}  '
                 f'{ceiling}  {str(row.should_stop):<10}  {lead}')
  return '\n'.join(lines)


# ---------------------------------------------------------------- replay harness

class ReplaySubMaster:
  """SubMaster look-alike fed in log order; receive time is the logged logMonoTime."""

  def __init__(self, services: Iterable[str] = REPLAY_SERVICES):
    self.services = tuple(services)
    self.data: dict = {}
    self.logMonoTime = dict.fromkeys(self.services, 0)
    self.recv_time = dict.fromkeys(self.services, 0.)
    self.valid = dict.fromkeys(self.services, False)
    self.alive = dict.fromkeys(self.services, False)
    self.seen = dict.fromkeys(self.services, False)
    self.updated = dict.fromkeys(self.services, False)

  def __getitem__(self, name):
    return self.data[name]

  def update(self, msg) -> str | None:
    which = msg.which()
    if which not in self.logMonoTime:
      return None
    self.data[which] = getattr(msg, which)
    self.logMonoTime[which] = int(msg.logMonoTime)
    self.recv_time[which] = int(msg.logMonoTime) / 1e9
    self.valid[which] = bool(getattr(msg, 'valid', True))
    self.alive[which] = self.seen[which] = self.updated[which] = True
    return which


class ReplayParams:
  """Params look-alike backed by a private temporary directory (never the device's Params)."""

  def __init__(self, values: dict[str, bytes]):
    self._dir = tempfile.TemporaryDirectory(prefix='replay_stops_')
    for key, value in values.items():
      Path(self.get_param_path(key)).write_bytes(value)

  def get_param_path(self, key: str = '') -> str:
    return str(Path(self._dir.name) / key)


def replay_settings(init_entries: dict[str, bytes], force_stops: str = 'log', offset_ft: int | None = None) -> dict[str, bytes]:
  """Enhanced Stop settings for the replay: the route's own, with optional overrides."""
  values = {k: v for k, v in init_entries.items() if k in SETTING_KEYS and v is not None}
  if force_stops in ('on', 'off'):
    values['ForceStops'] = b'1' if force_stops == 'on' else b'0'
  if offset_ft is not None:
    values['ForceStopDistanceOffset'] = str(int(offset_ft)).encode()
  return values


@dataclass
class ReplayResult:
  rows: list[PlanRow]
  edges: list[int]
  reports: list[dict]


def replay(messages: Iterable, *, settings: dict[str, bytes] | None = None, follow_s: float = 1.45,
           traffic_mode: bool | None = False, runtime_factory=None) -> ReplayResult:
  """Re-run EnhancedStopRuntime on every modelV2 message, as plannerd does.

  `messages` must yield log events in time order and include carParams before the first modelV2
  (initData params feed the settings when `settings` is None). `runtime_factory(params)` exists for tests.
  """
  if runtime_factory is None:
    from openpilot.starpilot.longitudinal.enhanced_stop_runtime import EnhancedStopRuntime
    runtime_factory = EnhancedStopRuntime
  from openpilot.starpilot.longitudinal.missed_stop import MissedStopMonitor

  sm = ReplaySubMaster()
  rows: list[PlanRow] = []
  brake_samples: list[tuple[int, bool]] = []
  reports: list[dict] = []
  init_entries: dict[str, bytes] = {}
  cp = None
  runtime = None
  drive_id = 0
  offset = None
  for msg in messages:
    try:
      which = msg.which()
    except Exception:
      continue
    if which == 'initData' and settings is None:
      try:
        init_entries = {str(e.key): bytes(e.value) for e in msg.initData.params.entries}
      except (AttributeError, TypeError):
        init_entries = {}
      continue
    if which == 'carParams':
      cp = msg.carParams
      continue
    if drive_id == 0:
      drive_id = int(msg.logMonoTime) - 1
    if sm.update(msg) is None:
      continue
    if which == 'carState':
      brake_samples.append((int(msg.logMonoTime), bool(msg.carState.brakePressed)))
    if which != 'modelV2' or cp is None:
      continue
    if runtime is None:
      runtime = runtime_factory(ReplayParams(settings if settings is not None else replay_settings(init_entries)))
      # Re-derived misses are collected here, never written to the device's diagnostics file.
      runtime.missed = MissedStopMonitor(emit=reports.append, path=None)
    now_ns = int(msg.logMonoTime)
    if offset is None:
      # One constant boot-minus-monotonic offset per route (the runtime resets on a clock step).
      # The model frame ends before plannerd receives it, so a zero offset fits an unsuspended device.
      offset = max(0, int(msg.modelV2.timestampEof) - now_ns)
    plan = runtime.sample(sm, cp, now_ns=now_ns, now_boot_ns=now_ns + offset, drive_id=drive_id,
                          follow_seconds=follow_s, traffic_mode=traffic_mode)
    lead = None
    if 'radarState' in sm.data and sm['radarState'].leadOne.present:
      lead = float(sm['radarState'].leadOne.dRel)
    speed = float(sm['carState'].vEgo) if 'carState' in sm.data else 0.
    rows.append(plan_row(now_ns, speed, plan, lead))
  return ReplayResult(rows, brake_edges(brake_samples), reports)


# ---------------------------------------------------------------- CLI

def _log_reader(paths: list[str]):
  try:
    from openpilot.tools.lib.logreader import LogReader
  except Exception as error:  # capnp/zstd/tools missing on this machine
    raise SystemExit(f'LogReader unavailable ({error}); only .jsonl inputs can be read here') from error
  return LogReader(paths, sort_by_time=True)


def main(argv: list[str] | None = None) -> int:
  parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
  parser.add_argument('paths', nargs='+', help='rlog/qlog files or route identifiers, or missed_stops.jsonl')
  parser.add_argument('--replay', action='store_true', help='re-run EnhancedStopRuntime and print plans before brakes')
  parser.add_argument('--seconds', type=float, default=5.0, help='window before each driver brake (default 5)')
  parser.add_argument('--step', type=float, default=0.25, help='print one plan row per STEP seconds (0 = all)')
  parser.add_argument('--force-stops', choices=('log', 'on', 'off'), default='log',
                      help='Enhanced Stop switch for the replay: as logged in initData (default), or forced')
  parser.add_argument('--offset', type=int, default=None, help='override ForceStopDistanceOffset (ft) for the replay')
  parser.add_argument('--follow', type=float, default=1.45, help='follow time (s) passed to the stop owner')
  args = parser.parse_args(argv)

  jsonl = [p for p in args.paths if p.endswith(('.jsonl', '.old'))]
  logs = [p for p in args.paths if p not in jsonl]
  for path in jsonl:
    with open(path, encoding='utf-8') as f:
      print(f'== {path}')
      print(format_summary(reports_from_jsonl(f)))
  if not logs:
    return 0

  messages = list(_log_reader(logs))
  t0 = int(messages[0].logMonoTime) if messages else None
  print(f"== {', '.join(logs)} (logged reports)")
  print(format_summary(list(reports_from_messages(messages)), t0))
  if not args.replay:
    return 0

  init_entries: dict[str, bytes] = {}
  for msg in messages:
    if msg.which() == 'initData':
      init_entries = {str(e.key): bytes(e.value) for e in msg.initData.params.entries}
      break
  result = replay(messages, settings=replay_settings(init_entries, args.force_stops, args.offset), follow_s=args.follow)
  print(f'\n== replay: {len(result.rows)} plan samples, {len(result.edges)} driver brake(s)')
  for edge in result.edges:
    window = rows_before(result.rows, edge, args.seconds, args.step)
    when = f'{(edge - t0) / 1e9:.2f}s' if t0 is not None else str(edge)
    print(f'\n-- brake at {when}')
    print(format_plan_rows(window, edge) if window else '   (no modelV2 samples in window)')
  print(f'\n== replay re-derived {len(result.reports)} missed stop report(s)')
  for report in result.reports:
    print(f"  {report.get('reason')}  speed={report.get('speed')}")
  return 0


if __name__ == '__main__':
  sys.exit(main())

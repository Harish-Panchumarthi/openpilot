"""Offline missed-stop replay tool: pure parsing, summaries and the replay harness."""

import json
import os
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

from openpilot.starpilot.longitudinal.enhanced_stop import STOP_KIND_LIGHT, StopPlan
from openpilot.starpilot.longitudinal.tools import replay_stops as rs

T0 = 1_000_000_000_000


def event(which, t_ns, payload, valid=True):
  return NS(which=lambda: which, logMonoTime=t_ns, valid=valid, **{which: payload})


def cloudlog_line(**msg):
  return json.dumps({'msg': msg, 'level': 'INFO', 'ctx': {'dongle_id': 'x'}})


def missed(reason='lead_masked', speed=12.3, **extra):
  return cloudlog_line(event='enhanced_stop_missed', reason=reason, speed=speed, contextAgeMs=40, **extra)


class ParsingTests(unittest.TestCase):
  def test_parse_log_text(self):
    report = rs.parse_log_text(missed(leadDistance=55.))
    self.assertEqual(report['reason'], 'lead_masked')
    self.assertNotIn('event', report)
    self.assertIsNone(rs.parse_log_text(cloudlog_line(event='other_event')))
    self.assertIsNone(rs.parse_log_text(json.dumps({'msg': 'plain text'})))
    self.assertIsNone(rs.parse_log_text('not json'))
    self.assertIsNone(rs.parse_log_text(json.dumps([1, 2])))
    doubly = json.dumps({'msg': json.dumps({'event': 'enhanced_stop_missed', 'reason': 'curve_or_turn'})})
    self.assertEqual(rs.parse_log_text(doubly)['reason'], 'curve_or_turn')

  def test_reports_from_messages_reads_log_and_error_messages_only(self):
    msgs = [
      event('logMessage', T0, missed()),
      event('logMessage', T0 + 1, cloudlog_line(event='unrelated')),
      event('errorLogMessage', T0 + 2, missed('stopping_too_gently', requiredDecel=2.0, measuredAccel=-0.8)),
      event('carState', T0 + 3, NS(brakePressed=True)),
      NS(),  # malformed entry without which()
    ]
    reports = list(rs.reports_from_messages(msgs))
    self.assertEqual([(r.t_ns, r.reason) for r in reports], [(T0, 'lead_masked'), (T0 + 2, 'stopping_too_gently')])

  def test_reports_from_jsonl_skips_malformed_lines(self):
    lines = [json.dumps({'reason': 'light_not_detected', 'speed': 10.}), '', '{bad', json.dumps({'no': 'reason'}), '[]']
    reports = rs.reports_from_jsonl(lines)
    self.assertEqual([r.reason for r in reports], ['light_not_detected'])
    self.assertIsNone(reports[0].t_ns)

  def test_lead_distance_from_detail_or_context(self):
    self.assertEqual(rs.MissedReport(0, {'leadDistance': 55.}).lead_distance_m, 55.)
    ctx = {'lead_present': True, 'lead_distance_m': 30.}
    self.assertEqual(rs.MissedReport(0, {'context': ctx}).lead_distance_m, 30.)
    self.assertIsNone(rs.MissedReport(0, {'context': {**ctx, 'lead_present': False}}).lead_distance_m)
    self.assertIsNone(rs.MissedReport(0, {'speed': float('nan')}).speed_mps)


class SummaryTests(unittest.TestCase):
  def test_summary_counts_by_reason(self):
    reports = [rs.MissedReport(T0 + i, {'reason': r, 'speed': s})
               for i, (r, s) in enumerate([('lead_masked', 10.), ('lead_masked', 14.), ('curve_or_turn', 6.)])]
    summary = rs.summarize(reports)
    self.assertEqual(summary, {'count': 3, 'by_reason': {'lead_masked': 2, 'curve_or_turn': 1}, 'mean_speed_mps': 10.})
    self.assertEqual(rs.summarize([]), {'count': 0, 'by_reason': {}, 'mean_speed_mps': None})

  def test_format_summary_lines(self):
    reports = [rs.MissedReport(T0 + 2_500_000_000, {'reason': 'lead_masked', 'speed': 12., 'leadDistance': 55.}),
               rs.MissedReport(None, {'reason': 'stopping_too_gently', 'speed': 9., 'requiredDecel': 2.,
                                      'measuredAccel': -.8})]
    text = rs.format_summary(reports, T0)
    self.assertIn('2 missed stop report(s)', text)
    self.assertIn('2.50s  lead_masked', text)
    self.assertIn('lead=  55.0', text)
    self.assertIn('required=2.0 measured=-0.8', text)
    self.assertEqual(rs.format_summary([]), '0 missed stop report(s)')

  def test_brake_edges(self):
    samples = [(1, False), (2, True), (3, True), (4, False), (5, True)]
    self.assertEqual(rs.brake_edges(samples), [2, 5])
    self.assertEqual(rs.brake_edges([]), [])

  def test_rows_before_window_and_thinning(self):
    plan = StopPlan(forcing=True, stop_kind=STOP_KIND_LIGHT, tracked_distance_m=20.)
    rows = [rs.plan_row(T0 + i * 50_000_000, 10., plan) for i in range(200)]  # 10 s at 20 Hz
    edge = T0 + 8_000_000_000
    window = rs.rows_before(rows, edge, seconds=5.)
    self.assertEqual(window[0].t_ns, edge - 5_000_000_000)
    self.assertEqual(window[-1].t_ns, edge)
    self.assertEqual(len(window), 101)
    self.assertEqual(len(rs.rows_before(rows, edge, seconds=5., step_s=.25)), 21)
    text = rs.format_plan_rows(window[-1:], edge)
    self.assertIn('light', text)
    self.assertIn('   0.00', text)


class FakeRuntime:
  """Stands in for EnhancedStopRuntime: forces once a light is ahead, records what it saw."""

  def __init__(self, params):
    self.params = params
    self.calls = []

  def sample(self, sm, cp, *, now_ns, now_boot_ns, drive_id, follow_seconds, traffic_mode, takeoff_enabled=False):
    self.calls.append((now_ns, now_boot_ns, drive_id, follow_seconds, traffic_mode))
    car = sm['carState']
    self.missed.on_sample(now_ns, brake_pressed=car.brakePressed, speed_mps=car.vEgo, accel_mps2=car.aEgo)
    return StopPlan(forcing=not car.brakePressed, stop_kind=STOP_KIND_LIGHT, tracked_distance_m=30.)


class ReplayTests(unittest.TestCase):
  def messages(self):
    msgs = [event('initData', T0 - 2, NS(params=NS(entries=[NS(key='ForceStops', value=b'1'), NS(key='Other', value=b'x')]))),
            event('carParams', T0 - 1, NS(carFingerprint='TEST'))]
    radar = NS(leadOne=NS(present=True, dRel=42.))
    for i in range(120):  # 6 s at 20 Hz; brake at 4 s
      t = T0 + i * 50_000_000
      braking = i >= 80
      msgs.append(event('carState', t, NS(brakePressed=braking, vEgo=10., aEgo=-1. if braking else 0.)))
      msgs.append(event('radarState', t + 1, radar))
      msgs.append(event('logMessage', t + 2, 'noise'))
      msgs.append(event('modelV2', t + 3, NS(timestampEof=t)))
    return msgs

  def test_replay_feeds_runtime_and_finds_brakes(self):
    runtimes = []

    def factory(params):
      runtimes.append(FakeRuntime(params))
      return runtimes[-1]

    result = rs.replay(self.messages(), runtime_factory=factory, follow_s=1.2)
    runtime = runtimes[0]
    self.assertEqual(len(runtimes), 1)
    self.assertEqual(Path(runtime.params.get_param_path('ForceStops')).read_bytes(), b'1')
    self.assertFalse(Path(runtime.params.get_param_path('Other')).exists())
    self.assertEqual(len(result.rows), 120)
    self.assertEqual(result.edges, [T0 + 80 * 50_000_000])
    now_ns, now_boot_ns, drive_id, follow, traffic = runtime.calls[0]
    self.assertEqual((now_boot_ns, follow, traffic), (now_ns, 1.2, False))
    self.assertLess(drive_id, T0)
    self.assertEqual(result.rows[0].lead_distance_m, 42.)
    window = rs.rows_before(result.rows, result.edges[0], 5.)
    self.assertTrue(all(row.forcing for row in window[:-1]))
    self.assertEqual(result.reports, [])  # no context was recorded by the fake runtime

  def test_replay_uses_explicit_settings_and_requires_car_params(self):
    seen = []

    def factory(params):
      seen.append(params)
      return FakeRuntime(params)

    msgs = [m for m in self.messages() if m.which() != 'carParams']
    self.assertEqual(rs.replay(msgs, runtime_factory=factory).rows, [])
    self.assertEqual(seen, [])
    rs.replay(self.messages(), settings={'ForceStops': b'0'}, runtime_factory=factory)
    self.assertEqual(Path(seen[0].get_param_path('ForceStops')).read_bytes(), b'0')

  def test_replay_settings_overrides(self):
    entries = {'ForceStops': b'0', 'ForceStopDistanceOffset': b'3', 'Unrelated': b'1'}
    self.assertEqual(rs.replay_settings(entries), {'ForceStops': b'0', 'ForceStopDistanceOffset': b'3'})
    self.assertEqual(rs.replay_settings(entries, 'on', -2), {'ForceStops': b'1', 'ForceStopDistanceOffset': b'-2'})

  def test_sub_master_tracks_logged_receive_times(self):
    sm = rs.ReplaySubMaster()
    self.assertIsNone(sm.update(event('unknownService', T0, NS())))
    self.assertEqual(sm.update(event('carState', T0, NS(vEgo=1.), valid=False)), 'carState')
    self.assertEqual((sm.logMonoTime['carState'], sm.recv_time['carState']), (T0, T0 / 1e9))
    self.assertFalse(sm.valid['carState'])
    self.assertTrue(sm.alive['carState'] and sm.seen['carState'])
    self.assertFalse(sm.seen['modelV2'])

  @unittest.skipUnless(hasattr(os, 'O_NONBLOCK'), 'saved-setting reads need POSIX open flags')
  def test_real_runtime_survives_incomplete_logs(self):
    # The live owner fails closed on missing services; the harness must still produce rows.
    result = rs.replay(self.messages(), settings={'ForceStops': b'1'})
    self.assertEqual(len(result.rows), 120)
    self.assertFalse(any(row.forcing for row in result.rows))

  def test_jsonl_cli(self):
    import io
    import tempfile
    from contextlib import redirect_stdout
    with tempfile.TemporaryDirectory() as d:
      path = Path(d) / 'missed_stops.jsonl'
      path.write_text(json.dumps({'reason': 'lead_masked', 'speed': 11.}) + '\n')
      out = io.StringIO()
      with redirect_stdout(out):
        self.assertEqual(rs.main([str(path)]), 0)
    self.assertIn('lead_masked', out.getvalue())


if __name__ == '__main__':
  unittest.main()

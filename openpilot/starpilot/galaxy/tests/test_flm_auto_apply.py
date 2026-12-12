from pathlib import Path
from types import SimpleNamespace as NS
import base64
import hashlib
import tempfile
import threading
import unittest
from unittest.mock import patch

from openpilot.starpilot.galaxy import flm_auto_apply as auto
from openpilot.starpilot.lateral.torque_settings import DOCUMENT_KEY

A = 'a' * 64
B = 'b' * 64
NAME = 'ff_gain_left'
OTHER = 'ff_gain_right'


def report(rows, *, fresh=True, partial=False, assessments=None, parked=True, enabled=True, valid=True):
  details = {'Recorded coordinate recommendations': rows, 'Offroad assessment hash': A}
  if partial:
    details['Drive analysis is partial'] = True
  if assessments is not None:
    details['Recorded suggestion assessments'] = assessments
  return {'current': {'fresh': fresh, 'details': details},
          'preference': {'valid': valid, 'enabled': enabled, 'parked': parked}}


def row(name=NAME, baseline=0.0, target=0.02, windows=6, reason=auto.REPEATED):
  return [name, baseline, target, windows, reason]


class CandidateTests(unittest.TestCase):
  def test_repeated_finding_is_picked(self):
    payload, baseline = auto.candidate(report([row()]))
    self.assertEqual(payload, {'parameter': NAME, 'target': 0.02, 'assessment': A})
    self.assertEqual(baseline, 0.0)

  def test_most_supported_finding_wins(self):
    payload, _ = auto.candidate(report([row(windows=3), row(OTHER, windows=9)]))
    self.assertEqual(payload['parameter'], OTHER)

  def test_per_finding_assessment_is_used(self):
    payload, _ = auto.candidate(report([row()], assessments=[[NAME, B, 'c' * 64]]))
    self.assertEqual(payload['assessment'], B)

  def test_other_findings_wait_for_the_driver(self):
    for reason in ('training_candidate_not_independently_confirmed', 'partial_drive_provisional_only',
                   'heldout_profile_does_not_support_training_step', 'conflicting_recorded_candidates'):
      with self.subTest(reason=reason):
        self.assertIsNone(auto.candidate(report([row(reason=reason)])))

  def test_unusable_reports(self):
    self.assertIsNone(auto.candidate(report([row()], fresh=False)))
    self.assertIsNone(auto.candidate(report([row()], partial=True)))
    self.assertIsNone(auto.candidate(None))
    self.assertIsNone(auto.candidate(report([row(target=None)])))
    self.assertIsNone(auto.candidate(report([row(name='not_a_setting')])))
    self.assertIsNone(auto.candidate(report([row(target=0.0)])))  # no change
    self.assertIsNone(auto.candidate(report([row(windows=0)])))
    bad = report([row()])
    bad['current']['details']['Offroad assessment hash'] = 'nope'
    self.assertIsNone(auto.candidate(bad))

  def test_large_steps_wait_for_the_driver(self):
    from openpilot.starpilot.flm.offroad_surface import route_bounds
    low, high = route_bounds(NAME)
    step = auto.MAX_STEP_FRACTION * (high - low)
    self.assertIsNotNone(auto.candidate(report([row(baseline=0.0, target=min(high, step * 0.99))])))
    self.assertIsNone(auto.candidate(report([row(baseline=low, target=low + step * 1.01)])))
    self.assertIsNone(auto.candidate(report([row(target=high + 1)])))


class FakeParams:
  def __init__(self, root):
    self.root = Path(root)
    self.root.mkdir(parents=True, exist_ok=True)

  def get_param_path(self, key=''):
    return str(self.root / key) if key else str(self.root)


class Reports:
  def __init__(self, value):
    self.value = value

  def snapshot(self):
    return self.value


class AutoApplierTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    root = Path(temporary.name)
    self.params = FakeParams(root / 'params' / 'd')
    self.storage = root / 'storage'
    self.document = self.params.root / DOCUMENT_KEY
    self.document.write_bytes(b'before')
    self.calls = []
    self.ctx = NS(cp=object(), parked=True, cp_raw=b'car')
    self.gateway = NS(context=NS(sample=lambda: self.ctx))

  def applier(self, value):
    return auto.AutoApplier(lambda: self.gateway, Reports(value), threading.Lock(), self.params, self.storage)

  def accept(self, settings, reports, payload, *, authorized):
    self.calls.append(payload)
    self.assertTrue(authorized())
    self.document.write_bytes(b'after')
    return {'status': 'saved', 'parameter': payload['parameter'], 'value': payload['target']}

  def tick(self, value, accept=None):
    with patch('openpilot.starpilot.galaxy.flm_acceptance.accept_finding', accept or self.accept):
      return self.applier(value).tick()

  def test_applies_once_and_records_undo_state(self):
    record = self.tick(report([row()]))
    self.assertEqual(self.calls, [{'parameter': NAME, 'target': 0.02, 'assessment': A}])
    self.assertEqual(base64.b64decode(record['before']), b'before')
    self.assertEqual(record['after_sha256'], hashlib.sha256(b'after').hexdigest())
    self.assertTrue(record['notice_pending'])
    self.assertIsNone(self.tick(report([row()])))  # same finding is never applied twice
    self.assertEqual(len(self.calls), 1)

  def test_waits_while_driving_or_auto_learn_off(self):
    for changes in ({'parked': False}, {'enabled': False}, {'valid': False}):
      with self.subTest(**changes):
        self.assertIsNone(self.tick(report([row()], **changes)))
    self.assertEqual(self.calls, [])
    self.assertIsNotNone(self.tick(report([row()])))  # nothing was marked while waiting

  def test_switch_off(self):
    (self.params.root / auto.ENABLE_KEY).write_bytes(b'0')
    self.assertIsNone(self.tick(report([row()])))
    self.assertEqual(self.calls, [])

  def test_refused_finding_is_not_retried(self):
    def refuse(*args, **kwargs):
      self.calls.append(args[2])
      raise ValueError('This setting is manually locked.')
    self.assertIsNone(self.tick(report([row()]), refuse))
    self.assertIsNone(self.tick(report([row()]), refuse))
    self.assertEqual(len(self.calls), 1)
    self.assertEqual(self.document.read_bytes(), b'before')

  def test_undo_restores_the_exact_earlier_tune(self):
    self.tick(report([row()]))
    status = auto.undo(lambda: self.gateway, self.params, self.storage, threading.Lock())
    self.assertEqual(self.document.read_bytes(), b'before')
    self.assertTrue(status['applied']['undone'])
    with self.assertRaises(ValueError):
      auto.undo(lambda: self.gateway, self.params, self.storage, threading.Lock())
    self.assertIsNone(self.tick(report([row()])))  # an undone finding is not re-applied

  def test_undo_refuses_after_later_edits_or_while_driving(self):
    self.tick(report([row()]))
    self.ctx = NS(cp=object(), parked=False, cp_raw=b'car')
    with self.assertRaises(ValueError):
      auto.undo(lambda: self.gateway, self.params, self.storage, threading.Lock())
    self.ctx = NS(cp=object(), parked=True, cp_raw=b'car')
    self.document.write_bytes(b'edited by hand')
    with self.assertRaises(ValueError):
      auto.undo(lambda: self.gateway, self.params, self.storage, threading.Lock())
    self.assertEqual(self.document.read_bytes(), b'edited by hand')

  def test_notice_is_shown_once(self):
    self.assertIsNone(auto.take_notice(self.storage))
    self.tick(report([row()]))
    self.assertEqual(auto.take_notice(self.storage), (NAME, 0.0, 0.02))
    self.assertIsNone(auto.take_notice(self.storage))
    self.assertEqual(auto.public_status(auto.read_record(self.storage))['applied']['value'], 0.02)


class DriverNoticeTests(unittest.TestCase):
  def test_notice_after_first_engagement(self):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    with patch.object(driver_prompts, '_alert', lambda *args: args[-1]), \
         patch('openpilot.starpilot.galaxy.flm_auto_apply.take_notice', return_value=(NAME, 0., .02)) as notice, \
         patch('openpilot.starpilot.storage.starpilot_storage_root', return_value=Path('.')):
      self.assertIsNone(prompts._tune_notice(0.05, False))
      self.assertEqual(prompts._tune_notice(0.05, True), driver_prompts.TUNE_UPDATED_EVENT)
      shown = sum(prompts._tune_notice(0.05, True) is not None for _ in range(400))
      self.assertLess(shown, round(driver_prompts.TUNE_NOTICE_S / 0.05) + 1)
      self.assertEqual(notice.call_count, 1)


class WiringTests(unittest.TestCase):
  def test_galaxy_starts_and_serves_auto_apply(self):
    root = Path(__file__).resolve().parents[1]
    server = (root / 'server.py').read_text(encoding='utf-8')
    self.assertIn("'/api/flm/auto-apply'", server)
    self.assertIn("'/api/settings/flm-auto-apply/undo'", server)
    self.assertIn('server.start_auto_apply(auto_apply_stop)', (root / 'managed.py').read_text(encoding='utf-8'))
    page = (root / 'web' / 'js' / 'flm.js').read_text(encoding='utf-8')
    self.assertIn('./api/settings/flm-auto-apply/undo', page)


if __name__ == '__main__':
  unittest.main()

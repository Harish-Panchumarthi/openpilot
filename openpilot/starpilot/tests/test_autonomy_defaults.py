from pathlib import Path
import json
import tempfile
import unittest

from openpilot.starpilot import autonomy_defaults as enrollment
from openpilot.starpilot.lateral.lane_change_preferences import KEY, LaneChangePolicy, decode


class FilesystemParams:
  def __init__(self, namespace):
    self.namespace = namespace

  def get_param_path(self):
    return str(self.namespace)


class AutonomyDefaultsTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    root = Path(temporary.name)
    self.namespace = root / "params" / "d"
    self.namespace.mkdir(parents=True)
    self.params = FilesystemParams(self.namespace)
    self.storage = root / "storage"

  def enroll(self):
    return enrollment.enroll_autonomy_defaults(self.params, self.storage)

  def test_switches_features_on_once(self):
    for key in enrollment.BOOLEAN_KEYS:
      (self.namespace / key).write_bytes(b"0")
    changed = self.enroll()
    self.assertEqual(set(changed), {*enrollment.BOOLEAN_KEYS, KEY})
    for key in enrollment.BOOLEAN_KEYS:
      self.assertEqual((self.namespace / key).read_bytes(), b"1")
    policy = decode((self.namespace / KEY).read_bytes())
    self.assertTrue(policy.auto_lane_change)
    self.assertEqual(policy.one_per_signal, LaneChangePolicy().one_per_signal)

  def test_drivers_later_choices_are_kept(self):
    self.enroll()
    (self.namespace / "CurveSpeedController").write_bytes(b"0")
    self.assertEqual(self.enroll(), ())
    self.assertEqual((self.namespace / "CurveSpeedController").read_bytes(), b"0")

  def test_speed_limit_controller_is_not_switched_on(self):
    self.assertNotIn("SpeedLimitController", enrollment.BOOLEAN_KEYS)
    self.enroll()
    self.assertFalse((self.namespace / "SpeedLimitController").exists())

  def test_existing_lane_change_choices_are_preserved(self):
    from openpilot.starpilot.lateral.lane_change_preferences import to_value
    from dataclasses import replace
    saved = replace(LaneChangePolicy(), auto_delay_s=2.5, close_gap=True)
    (self.namespace / KEY).write_bytes(json.dumps(to_value(saved), separators=(",", ":"), sort_keys=True).encode())
    self.enroll()
    policy = decode((self.namespace / KEY).read_bytes())
    self.assertTrue(policy.auto_lane_change)
    self.assertEqual((policy.auto_delay_s, policy.close_gap), (2.5, True))

  def test_unreadable_lane_change_document_is_left_alone(self):
    (self.namespace / KEY).write_bytes(b"{broken")
    changed = self.enroll()
    self.assertNotIn(KEY, changed)
    self.assertEqual((self.namespace / KEY).read_bytes(), b"{broken")

  def test_speed_limit_sign_hidden_once(self):
    self.assertTrue(enrollment.enroll_hidden_speed_limit_sign(self.params, self.storage))
    self.assertEqual((self.namespace / "ShowSpeedLimits").read_bytes(), b"0")
    (self.namespace / "ShowSpeedLimits").write_bytes(b"1")  # the driver turns it back on
    self.assertFalse(enrollment.enroll_hidden_speed_limit_sign(self.params, self.storage))
    self.assertEqual((self.namespace / "ShowSpeedLimits").read_bytes(), b"1")

  def test_stop_offset_set_once(self):
    self.assertTrue(enrollment.enroll_stop_offset(self.params, self.storage))
    self.assertEqual((self.namespace / "ForceStopDistanceOffset").read_bytes(), b"3")
    (self.namespace / "ForceStopDistanceOffset").write_bytes(b"-5")  # the driver adjusts it later
    self.assertFalse(enrollment.enroll_stop_offset(self.params, self.storage))
    self.assertEqual((self.namespace / "ForceStopDistanceOffset").read_bytes(), b"-5")

  def test_backwards_stop_offset_is_corrected(self):
    (self.namespace / "ForceStopDistanceOffset").write_bytes(b"-3")
    self.assertTrue(enrollment.enroll_stop_offset(self.params, self.storage))
    self.assertEqual((self.namespace / "ForceStopDistanceOffset").read_bytes(), b"3")

  def test_drivers_own_stop_offset_is_kept(self):
    (self.namespace / "ForceStopDistanceOffset").write_bytes(b"5")
    self.assertFalse(enrollment.enroll_stop_offset(self.params, self.storage))
    self.assertEqual((self.namespace / "ForceStopDistanceOffset").read_bytes(), b"5")

  def test_speed_limit_controller_turned_off_once(self):
    (self.namespace / "SpeedLimitController").write_bytes(b"1")
    self.assertTrue(enrollment.enroll_set_speed_priority(self.params, self.storage))
    self.assertEqual((self.namespace / "SpeedLimitController").read_bytes(), b"0")
    (self.namespace / "SpeedLimitController").write_bytes(b"1")  # the driver turns it back on
    self.assertFalse(enrollment.enroll_set_speed_priority(self.params, self.storage))
    self.assertEqual((self.namespace / "SpeedLimitController").read_bytes(), b"1")

  def test_manager_enrolls_before_defaults(self):
    manager = (Path(__file__).resolve().parents[2] / "system" / "manager" / "manager.py").read_text()
    self.assertIn("enroll_autonomy_defaults(params, starpilot_storage_root())", manager)
    self.assertIn("enroll_hidden_speed_limit_sign(params, starpilot_storage_root())", manager)
    self.assertIn("enroll_stop_offset(params, starpilot_storage_root())", manager)
    self.assertIn("enroll_set_speed_priority(params, starpilot_storage_root())", manager)


class CustomFeatureDefaultsTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    root = Path(temporary.name)
    self.namespace = root / "params" / "d"
    self.namespace.mkdir(parents=True)
    self.params = FilesystemParams(self.namespace)
    self.storage = root / "storage"

  def enroll(self):
    return enrollment.enroll_custom_features(self.params, self.storage)

  def test_fresh_install_switches_every_custom_feature_on(self):
    self.assertEqual(self.enroll(), enrollment.CUSTOM_KEYS)
    for key in enrollment.CUSTOM_KEYS:
      self.assertEqual((self.namespace / key).read_bytes(), b"1")

  def test_drivers_later_choice_is_kept(self):
    self.enroll()
    (self.namespace / "VoiceAlerts").write_bytes(b"0")
    self.assertEqual(self.enroll(), ())
    self.assertEqual((self.namespace / "VoiceAlerts").read_bytes(), b"0")

  def test_settings_defaults_match(self):
    from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
    header = (Path(__file__).resolve().parents[2] / "common" / "params_keys.h").read_text()
    for key in enrollment.CUSTOM_KEYS:
      self.assertIs(BOOL_DEFAULTS[key], True)
      self.assertIn(f'{{"{key}", {{PERSISTENT, BOOL, "1"}}}}', header)

  def test_speed_limit_choices_are_not_touched(self):
    self.enroll()
    for key in ("SpeedLimitController", "ShowSpeedLimits", "UnverifiedDashboardSpeedLimit"):
      self.assertNotIn(key, enrollment.CUSTOM_KEYS)
      self.assertFalse((self.namespace / key).exists())



class AdvancedFeatureDefaultsTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    root = Path(temporary.name)
    self.namespace = root / "params" / "d"
    self.namespace.mkdir(parents=True)
    self.params = FilesystemParams(self.namespace)
    self.storage = root / "storage"

  def test_switches_advanced_features_on_once_and_keeps_later_choice(self):
    for key in enrollment.ADVANCED_KEYS:
      (self.namespace / key).write_bytes(b"0")
    self.assertEqual(set(enrollment.enroll_advanced_features(self.params, self.storage)), set(enrollment.ADVANCED_KEYS))
    for key in enrollment.ADVANCED_KEYS:
      self.assertEqual((self.namespace / key).read_bytes(), b"1")
    (self.namespace / "CoastDownhills").write_bytes(b"0")  # the driver turns one off again
    self.assertEqual(enrollment.enroll_advanced_features(self.params, self.storage), ())
    self.assertEqual((self.namespace / "CoastDownhills").read_bytes(), b"0")

  def test_manager_runs_advanced_features_but_never_switches_longitudinal(self):
    # openpilot longitudinal turns the car's own emergency braking off; only the driver may switch it on.
    manager = (Path(__file__).resolve().parents[2] / "system" / "manager" / "manager.py").read_text()
    self.assertIn("enroll_advanced_features(params, starpilot_storage_root())", manager)
    self.assertNotIn("AlphaLongitudinalEnabled", (Path(enrollment.__file__)).read_text())



class KeyedParams:
  """Params paths the conditional-mode writers use: <root>/d/<key>, with the settings lock at <root>/.lock."""
  def __init__(self, namespace):
    self.namespace = namespace

  def get_param_path(self, key=None):
    return str(self.namespace if key is None else self.namespace / key)


class ConditionalExperimentalDefaultTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    root = Path(temporary.name)
    self.namespace = root / "params" / "d"
    self.namespace.mkdir(parents=True)
    self.params = KeyedParams(self.namespace)
    self.storage = root / "storage"

  def mode(self):
    from openpilot.starpilot.conditional_mode.actions import DOCUMENT_KEY
    from openpilot.starpilot.conditional_mode.preferences import decode_preferences
    return decode_preferences((self.namespace / DOCUMENT_KEY).read_bytes()).mode

  def save(self, mode):
    from dataclasses import replace
    from openpilot.starpilot.conditional_mode.actions import DOCUMENT_KEY
    from openpilot.starpilot.conditional_mode.preferences import SavedPreferences, encode_preferences
    (self.namespace / DOCUMENT_KEY).write_bytes(encode_preferences(replace(SavedPreferences(), mode=mode)))

  def test_stock_with_experimental_on_becomes_conditional_once(self):
    from openpilot.starpilot.conditional_mode.policy import ModeChoice
    (self.namespace / "ExperimentalMode").write_bytes(b"1")  # the default: the model chose the speed all drive
    self.assertTrue(enrollment.enroll_conditional_experimental(self.params, self.storage))
    self.assertIs(self.mode(), ModeChoice.CEM)
    self.assertEqual((self.namespace / "ExperimentalMode").read_bytes(), b"0")
    self.save(ModeChoice.STOCK)  # the driver picks stock again in Settings
    self.assertFalse(enrollment.enroll_conditional_experimental(self.params, self.storage))
    self.assertIs(self.mode(), ModeChoice.STOCK)

  def test_a_conditional_choice_is_kept(self):
    from openpilot.starpilot.conditional_mode.policy import ModeChoice
    self.save(ModeChoice.CCM)
    (self.namespace / "ExperimentalMode").write_bytes(b"1")
    self.assertFalse(enrollment.enroll_conditional_experimental(self.params, self.storage))
    self.assertIs(self.mode(), ModeChoice.CCM)
    self.assertEqual((self.namespace / "ExperimentalMode").read_bytes(), b"1")

  def test_an_invalid_saved_choice_is_left_alone_and_retried(self):
    from openpilot.starpilot.conditional_mode.actions import DOCUMENT_KEY
    (self.namespace / DOCUMENT_KEY).write_bytes(b"{broken")
    self.assertFalse(enrollment.enroll_conditional_experimental(self.params, self.storage))
    self.assertEqual((self.namespace / DOCUMENT_KEY).read_bytes(), b"{broken")
    self.assertFalse((self.storage / enrollment.CEM_MARKER_DIR).exists())

  def test_manager_runs_it(self):
    manager = (Path(__file__).resolve().parents[2] / "system" / "manager" / "manager.py").read_text()
    self.assertIn("enroll_conditional_experimental(params, starpilot_storage_root())", manager)

if __name__ == "__main__":
  unittest.main()

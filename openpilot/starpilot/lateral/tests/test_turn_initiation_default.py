from pathlib import Path
import json
import tempfile
import unittest

from openpilot.starpilot.lateral import turn_initiation_default as enrollment


class FilesystemParams:
  def __init__(self, namespace):
    self.namespace = namespace

  def get_param_path(self):
    return str(self.namespace)


class TurnInitiationDefaultTests(unittest.TestCase):
  def setUp(self):
    temporary = tempfile.TemporaryDirectory()
    self.addCleanup(temporary.cleanup)
    root = Path(temporary.name)
    self.namespace = root / "params" / "d"
    self.namespace.mkdir(parents=True)
    self.params = FilesystemParams(self.namespace)
    self.storage = root / "storage"
    self.setting = self.namespace / "AutomaticTurnInitiation"

  def enroll(self):
    return enrollment.enroll_automatic_turns(self.params, self.storage)

  def test_turns_on_once(self):
    for raw in (None, b"0"):
      with self.subTest(raw=raw):
        self.setUp()
        if raw is not None:
          self.setting.write_bytes(raw)
        self.assertTrue(self.enroll())
        self.assertEqual(self.setting.read_bytes(), b"1")
        marker = next((self.storage / enrollment.MARKER_DIR).iterdir())
        self.assertEqual(json.loads(marker.read_bytes())["state"], "complete")

  def test_already_on_records_marker_without_writing(self):
    self.setting.write_bytes(b"1")
    self.assertFalse(self.enroll())
    self.assertTrue(any((self.storage / enrollment.MARKER_DIR).iterdir()))

  def test_drivers_later_choice_is_kept(self):
    self.assertTrue(self.enroll())
    self.setting.write_bytes(b"0")
    self.assertFalse(self.enroll())
    self.assertEqual(self.setting.read_bytes(), b"0")

  def test_storage_inside_params_is_refused(self):
    with self.assertRaises(ValueError):
      enrollment.enroll_automatic_turns(self.params, self.namespace / "inside")
    self.assertFalse(self.setting.exists())

  def test_manager_enrolls_before_defaults(self):
    manager = (Path(__file__).resolve().parents[3] / "system" / "manager" / "manager.py").read_text()
    self.assertIn("enroll_automatic_turns(params, starpilot_storage_root())", manager)
    self.assertLess(manager.index("enroll_automatic_turns("), manager.index("save_bootlog()"))


if __name__ == "__main__":
  unittest.main()

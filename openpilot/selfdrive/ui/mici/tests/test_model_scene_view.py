"""Saved "Model" camera choice: acts as None onroad, plus the scene flag."""
import pytest

from openpilot.starpilot.ui import appearance_preferences
from openpilot.starpilot.ui.appearance_preferences import CAMERA_LABELS, CameraViewChoice, onroad_appearance, read_camera_view
from openpilot.starpilot.ui.camera_selection import selected_camera_stream


class DictParams:
  def __init__(self):
    self.values: dict[str, bytes] = {}

  def put(self, key: str, raw: bytes):
    self.values[key] = raw


@pytest.fixture(autouse=True)
def saved_from_dict(monkeypatch):
  # Saved bytes come from the dict; the file-safety checks of read_saved are covered elsewhere.
  monkeypatch.setattr(appearance_preferences, "read_saved", lambda params, key, limit: (params.values.get(key), True))


def test_model_label_matches_saved_value():
  assert CAMERA_LABELS[CameraViewChoice.MODEL] == "Model"
  assert len(CAMERA_LABELS) == len(CameraViewChoice)


def test_saved_model_reads_back():
  params = DictParams()
  params.put("CameraView", b"5")
  saved = read_camera_view(params)
  assert saved.readable and saved.value == CameraViewChoice.MODEL


def test_model_acts_as_none_onroad_with_scene_flag():
  params = DictParams()
  params.put("CameraView", b"5")
  appearance = onroad_appearance(params)
  assert appearance.camera_view == CameraViewChoice.NONE
  assert appearance.model_scene

  params.put("CameraView", b"4")
  appearance = onroad_appearance(params)
  assert appearance.camera_view == CameraViewChoice.NONE
  assert not appearance.model_scene

  params.put("CameraView", b"2")
  assert not onroad_appearance(params).model_scene


def test_out_of_range_choice_still_rejected():
  params = DictParams()
  params.put("CameraView", b"6")
  saved = read_camera_view(params)
  assert saved.readable and saved.value is None
  assert onroad_appearance(params).camera_view == CameraViewChoice.STANDARD


def test_none_choice_selects_no_stream():
  # Model reaches stream selection as NONE, so no camera is opened.
  assert selected_camera_stream(CameraViewChoice.NONE, reverse_driver=False, current=None, available=(),
                                experimental=False, speed=0.0, narrow="n", wide="w", driver="d") is None

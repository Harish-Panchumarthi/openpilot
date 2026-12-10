"""Saved "Model" camera choice: acts as None onroad, plus the scene flag."""
import pytest

from openpilot.selfdrive.ui.mici.onroad.model_scene_messages import IdleSubMaster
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


class FakeClock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


class FakeSubMaster:
  def __init__(self, services):
    self.services = services


def make_idle_submaster(clock, acquired=None):
  created = []

  def factory(services):
    sm = FakeSubMaster(services)
    created.append(sm)
    return sm

  on_acquire = (lambda: acquired.append(clock())) if acquired is not None else None
  return IdleSubMaster(("starpilotRadarState", "radarTracks"), factory, clock=clock, idle_s=2.0, on_acquire=on_acquire), created


def test_scene_submaster_created_lazily_and_reused():
  clock = FakeClock()
  acquired: list[float] = []
  subs, created = make_idle_submaster(clock, acquired)
  assert not subs.active and created == []
  sm = subs.get()
  assert subs.active and created == [sm] and sm.services == ["starpilotRadarState", "radarTracks"]
  clock.t += 1.0
  assert subs.get() is sm and len(created) == 1
  assert acquired == [100.0]  # acquire hook only on creation


def test_scene_submaster_released_after_idle_and_recreated():
  clock = FakeClock()
  acquired: list[float] = []
  subs, created = make_idle_submaster(clock, acquired)
  first = subs.get()
  clock.t += 2.0
  assert not subs.release_if_idle() and subs.active  # exactly 2 s: still held
  clock.t += 0.01
  assert subs.release_if_idle() and not subs.active
  assert not subs.release_if_idle()  # nothing left to release
  second = subs.get()
  assert second is not first and len(created) == 2 and len(acquired) == 2


def test_scene_submaster_kept_while_drawn_every_frame():
  clock = FakeClock()
  subs, created = make_idle_submaster(clock)
  for _ in range(300):  # 5 s at 60 Hz: render then the frame tick
    subs.get()
    clock.t += 1 / 60
    assert not subs.release_if_idle()
  assert len(created) == 1


def test_scene_submaster_release_without_use_is_noop():
  subs, created = make_idle_submaster(FakeClock())
  assert not subs.release_if_idle() and created == []

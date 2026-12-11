from pathlib import Path
from unittest.mock import patch

import numpy as np

from openpilot.selfdrive.ui import soundd
from openpilot.selfdrive.ui.soundd import CRITICAL_MAX, VOICE_SOUNDS, AudibleAlert, sound_list
from openpilot.starpilot.audio import voice_alerts
from openpilot.starpilot.audio.sound_pack import read_wav

SOUNDS = Path(soundd.__file__).resolve().parents[1] / "assets" / "sounds"


def test_clips_fit_the_native_bank_and_ship_valid():
  assert len(sound_list) <= 16  # NativePlayback slot limit
  assert set(VOICE_SOUNDS) == set(voice_alerts.CLIPS)
  assert set(voice_alerts.EVENT_CLIPS.values()) <= set(voice_alerts.CLIPS)
  for filename in voice_alerts.CLIPS:
    samples = read_wav(SOUNDS / filename)  # 48 kHz mono 16-bit, as soundd requires
    assert 1.0 < len(samples) / 48000 < 6.0
    assert 0.5 < float(np.max(np.abs(samples))) < 1.0
    assert not np.any(samples[-48000:])  # trailing pause: repeats never run together


def test_clip_for_alert_types():
  assert voice_alerts.clip_for("manualStopAhead/warning") == "voice_stop_ahead.wav"
  assert voice_alerts.clip_for("rearBeltUnbuckled/warning") == "voice_rear_belt.wav"
  assert voice_alerts.clip_for("lateStopAhead/warning") == "voice_late_stop.wav"
  for alert_type in ("", None, "promptDriverDistracted/permanent", "ldw/permanent"):
    assert voice_alerts.clip_for(alert_type) is None


def test_enabled_reads_exactly_on():
  assert not voice_alerts.enabled(None)
  with patch.object(voice_alerts, "read_saved", lambda params, key, limit: (b'1', True)):
    assert voice_alerts.enabled(object())
  for saved in ((b'0', True), (None, True), (b'1', False)):
    with patch.object(voice_alerts, "read_saved", lambda params, key, limit, saved=saved: saved):
      assert not voice_alerts.enabled(object())


def daemon(alert, *, enabled=True, sound=None):
  d = soundd.Soundd.__new__(soundd.Soundd)
  d.current_alert = alert
  d.current_sound = alert if sound is None else sound
  d.current_sound_frame = 100
  d.pending_stop = False
  d.voice_enabled = enabled
  d.loaded_sounds = {key: np.zeros(10, np.float32) for key in sound_list}
  return d


def test_voiced_alert_speaks_when_enabled():
  d = daemon(AudibleAlert.promptRepeat)
  d.select_voice("manualStopAhead/warning")
  assert d.current_sound == VOICE_SOUNDS["voice_stop_ahead.wav"] and d.current_sound_frame == 0
  d.select_voice("manualStopAhead/warning")  # same alert: no restart
  assert d.current_sound_frame == 0


def test_chime_when_disabled_or_not_voiced():
  d = daemon(AudibleAlert.promptRepeat, enabled=False)
  d.select_voice("manualStopAhead/warning")
  assert d.current_sound == AudibleAlert.promptRepeat and d.current_sound_frame == 100
  d = daemon(AudibleAlert.promptRepeat, sound=VOICE_SOUNDS["voice_stop_ahead.wav"])
  d.select_voice("passingSuggestion/warning")  # alert changed to one without a clip: back to the chime
  assert d.current_sound == AudibleAlert.promptRepeat and d.current_sound_frame == 0


def test_never_replaces_monitoring_takeover_or_engagement_sounds():
  for alert in (AudibleAlert.promptDistracted, AudibleAlert.warningImmediate, AudibleAlert.engage,
                AudibleAlert.disengage, AudibleAlert.refuse, AudibleAlert.preAlert, AudibleAlert.none):
    d = daemon(alert)
    d.select_voice("manualStopAhead/warning")
    assert d.current_sound == alert


def test_critical_escalation_and_pending_stop_are_kept():
  d = daemon(AudibleAlert.warningSoft, sound=CRITICAL_MAX)
  d.select_voice("lateStopAhead/warning")
  assert d.current_sound == CRITICAL_MAX
  d = daemon(AudibleAlert.promptRepeat)
  d.pending_stop = True
  d.select_voice("manualStopAhead/warning")
  assert d.current_sound == AudibleAlert.promptRepeat


def test_voice_plays_through_the_callback_at_alert_volume():
  d = daemon(AudibleAlert.prompt)
  clip = read_wav(SOUNDS / "voice_traffic_stopped.wav")
  d.loaded_sounds[VOICE_SOUNDS["voice_traffic_stopped.wav"]] = clip
  d.select_voice("trafficStopped/warning")
  d.current_volume, d.saved_volumes, d.comma_speaker_muted = .5, {}, False
  d.pack_loader = type("Loader", (), {"is_builtin": staticmethod(lambda samples: False)})()
  with patch.object(soundd, "effective_volume", lambda key, saved, ambient, immediate_ramp=None: ambient):
    out = d.get_sound_data(len(clip) + 4800)
  np.testing.assert_array_equal(out[:len(clip)], clip * .5)
  assert not np.any(out[len(clip):])  # a single prompt speaks once

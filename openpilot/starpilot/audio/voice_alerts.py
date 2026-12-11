"""Opt-in spoken alerts (VoiceAlerts, default off).

When enabled, soundd plays a short spoken clip in place of the chime for these StarPilot advisory
alerts. Every other alert, including all driver monitoring and take-control alerts, keeps its
normal sound. The clip uses the alert's own sound settings: the same volume, and the same play
count (a repeating alert repeats the phrase, a single prompt speaks it once).

The native mixer has 16 sound slots and soundd uses 10, so at most six clips can be loaded.
Clips live in selfdrive/assets/sounds and can be replaced by a sound pack like any other sound.
Generated with tools/make_voice_clips.py (Piper TTS, en_US-ljspeech-high voice; the LJ Speech
dataset is public domain).
"""

from openpilot.starpilot.saved_source import read_saved

KEY = 'VoiceAlerts'

# Clip file -> spoken text. Order is the native slot order after the built-in sounds.
CLIPS = {
  "voice_stop_ahead.wav": "Stop ahead. Brake to stop.",
  "voice_late_stop.wav": "Late stop ahead. Brake now.",
  "voice_stop_sign.wav": "Stop sign ahead. Brake to stop.",
  "voice_traffic_stopped.wav": "Traffic stopped ahead.",
  "voice_sharp_curve.wav": "Sharp curve ahead. Slow down.",
  "voice_rear_belt.wav": "Rear seat belt unbuckled.",
}

# selfdriveState.alertType event (the part before "/") -> clip.
EVENT_CLIPS = {
  "manualStopAhead": "voice_stop_ahead.wav",
  "brakeToStop": "voice_stop_ahead.wav",
  "lateStopAhead": "voice_late_stop.wav",
  "stopSignAhead": "voice_stop_sign.wav",
  "trafficStopped": "voice_traffic_stopped.wav",
  "sharpCurve": "voice_sharp_curve.wav",
  "rearBeltUnbuckled": "voice_rear_belt.wav",
}


def clip_for(alert_type) -> str | None:
  """The clip for a selfdriveState.alertType such as "manualStopAhead/warning", or None."""
  if not isinstance(alert_type, str) or not alert_type:
    return None
  return EVENT_CLIPS.get(alert_type.split("/", 1)[0])


def enabled(params) -> bool:
  """Off unless the saved choice is exactly On; any read problem keeps it off."""
  try:
    return params is not None and read_saved(params, KEY, 8) == (b'1', True)
  except Exception:
    return False

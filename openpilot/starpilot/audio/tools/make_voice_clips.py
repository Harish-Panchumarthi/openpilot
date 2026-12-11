#!/usr/bin/env python3
"""Generate the spoken alert clips (developer tool, not run on the device).

  pip install piper-tts
  python -m piper.download_voices en_US-ljspeech-high --data-dir <dir>
  python openpilot/starpilot/audio/tools/make_voice_clips.py <dir>/en_US-ljspeech-high.onnx

Writes 48 kHz mono 16-bit WAVs (the format soundd accepts) into selfdrive/assets/sounds.
Each clip is peak-normalised, faded at both ends and followed by a short pause, so a repeating
alert leaves a gap between phrases.
"""

import argparse
import io
import wave
from pathlib import Path

import numpy as np

from openpilot.starpilot.audio.voice_alerts import CLIPS

OUT_RATE = 48000
PEAK = 0.89          # about -1 dBFS
LEAD_IN_S = 0.10
PAUSE_S = 1.40       # silence after the phrase; the gap between repeats
FADE_S = 0.01
LENGTH_SCALE = 1.08  # slightly slower than default: calm and clear over road noise


def _piper():
  try:
    import piper_tts as piper  # piper-tts >= 1.4
  except ImportError:
    import piper
  return piper


def resample(samples: np.ndarray, rate: int) -> np.ndarray:
  if rate == OUT_RATE:
    return samples
  pad = rate // 10  # zero padding keeps the FFT's wrap-around away from the speech
  padded = np.concatenate((np.zeros(pad), samples, np.zeros(pad)))
  n_out = round(len(padded) * OUT_RATE / rate)
  spectrum = np.fft.rfft(padded)
  out = np.zeros(n_out // 2 + 1, dtype=complex)
  keep = min(len(spectrum), len(out))
  out[:keep] = spectrum[:keep]
  result = np.fft.irfft(out, n_out) * (n_out / len(padded))
  trim = round(pad * OUT_RATE / rate)
  return result[trim:len(result) - trim]


def synthesize(voice, text: str) -> tuple[np.ndarray, int]:
  SynthesisConfig = _piper().SynthesisConfig
  buffer = io.BytesIO()
  with wave.open(buffer, "wb") as sink:
    voice.synthesize_wav(text, sink, syn_config=SynthesisConfig(length_scale=LENGTH_SCALE))
  buffer.seek(0)
  with wave.open(buffer, "rb") as source:
    rate = source.getframerate()
    samples = np.frombuffer(source.readframes(source.getnframes()), dtype=np.int16).astype(np.float64) / 32768
  return samples, rate


def finish(samples: np.ndarray) -> bytes:
  loud = np.flatnonzero(np.abs(samples) >= 1e-3)  # trim leading/trailing near-silence only
  speech = samples[loud[0]:loud[-1] + 1].copy() if len(loud) else samples.copy()
  peak = float(np.max(np.abs(speech))) or 1.0
  speech = speech * (PEAK / peak)
  fade = max(1, round(FADE_S * OUT_RATE))
  ramp = np.linspace(0, 1, fade)
  speech[:fade] *= ramp
  speech[-fade:] *= ramp[::-1]
  clip = np.concatenate((np.zeros(round(LEAD_IN_S * OUT_RATE)), speech, np.zeros(round(PAUSE_S * OUT_RATE))))
  return (np.clip(clip, -1, 1) * 32767).astype("<i2").tobytes()


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument("model", help="Piper .onnx voice model")
  parser.add_argument("--out", default=str(Path(__file__).resolve().parents[3] / "selfdrive" / "assets" / "sounds"))
  args = parser.parse_args()
  voice = _piper().PiperVoice.load(args.model)
  out = Path(args.out)
  for filename, text in CLIPS.items():
    samples, rate = synthesize(voice, text)
    data = finish(resample(samples, rate))
    with wave.open(str(out / filename), "wb") as sink:
      sink.setnchannels(1)
      sink.setsampwidth(2)
      sink.setframerate(OUT_RATE)
      sink.writeframes(data)
    print(f"{filename}: {len(data) / 2 / OUT_RATE:.2f} s  \"{text}\"")


if __name__ == "__main__":
  main()

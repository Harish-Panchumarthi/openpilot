"""Turn Automatic Turn Initiation on once per settings namespace, before consumers start.

The turn still needs the driver's turn signal at turning speed and is held while the blind spot on
that side is occupied (navigation/intent.py). A marker under StarPilot storage records that the
default was applied, so a driver who later switches it off keeps it off.
"""

from pathlib import Path

from openpilot.starpilot.lateral.turn_initiation_preferences import KEY
from openpilot.starpilot.state_migration import (
  _atomic_write, _fsync_dir, _outside_params, _params_lock, _private_dir, _read_value, canonical_json, digest,
)

MARKER_DIR = "turn-initiation-default-once"
VERSION = 1


def enroll_automatic_turns(params, storage) -> bool:
  """True when this call switched the setting on; False when already enrolled or already on."""
  namespace, storage = Path(params.get_param_path()).absolute(), Path(storage).absolute()
  _outside_params(namespace, storage)
  with _params_lock(namespace):
    marker_dir = storage / MARKER_DIR
    new_directory = not marker_dir.exists()
    _private_dir(marker_dir)
    if new_directory:
      _fsync_dir(storage)
    marker = marker_dir / f"{digest(str(namespace).encode())}.json"
    if marker.exists():
      return False
    setting = namespace / KEY
    try:
      raw = _read_value(setting)
    except FileNotFoundError:
      raw = None
    changed = raw != b"1"
    if changed:
      _atomic_write(setting, b"1")
      if _read_value(setting) != b"1":
        raise ValueError("Turn initiation enrollment could not verify its setting")
    _atomic_write(marker, canonical_json({"version": VERSION, "namespace": str(namespace), "state": "complete"}))
    return changed

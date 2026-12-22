"""Switch on the port's driver-supervised autonomy features once per settings namespace.

All of these are existing StarPilot settings with their own Settings rows, so the driver can turn
any of them off again; the marker under StarPilot storage keeps that choice from being undone.

- CurveSpeedController: slows for curves ahead using learned cornering comfort (openpilot longitudinal).
- GreenLightAlert / LeadDepartingAlert: chime when the light turns green or the car ahead pulls away.
- LaneChangePreferences.autoLaneChange: after the driver's turn signal, the lane change starts without a
  wheel nudge once the lane is clear. The signal is still required, and an occupied blind spot or a
  missing lane still blocks it (selfdrive/controls/lib/desire_helper.py).

Nothing here engages openpilot, changes driver monitoring, or touches safety code.
"""

from dataclasses import replace
import json
from pathlib import Path

from openpilot.starpilot.state_migration import (
  _atomic_write, _fsync_dir, _outside_params, _params_lock, _private_dir, _read_value, canonical_json, digest,
)

MARKER_DIR = "autonomy-defaults-once"
VERSION = 1
BOOLEAN_KEYS = ("CurveSpeedController", "GreenLightAlert", "LeadDepartingAlert")


def _lane_change_document(raw):
  """Saved lane-change preferences with automatic lane changes on; None leaves an unreadable document alone."""
  from openpilot.starpilot.lateral.lane_change_preferences import LaneChangePolicy, decode, to_value
  policy = LaneChangePolicy() if raw is None else decode(raw)
  if policy is None:
    return None
  return json.dumps(to_value(replace(policy, auto_lane_change=True)), separators=(",", ":"), sort_keys=True,
                    allow_nan=False).encode()


def enroll_autonomy_defaults(params, storage) -> tuple[str, ...]:
  """Keys this call changed; empty when already enrolled."""
  from openpilot.starpilot.lateral.lane_change_preferences import KEY as LANE_CHANGE_KEY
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
      return ()

    def current(key):
      try:
        return _read_value(namespace / key)
      except FileNotFoundError:
        return None

    changed = []
    for key in BOOLEAN_KEYS:
      if current(key) != b"1":
        _atomic_write(namespace / key, b"1")
        changed.append(key)
    raw = current(LANE_CHANGE_KEY)
    desired = _lane_change_document(raw)
    if desired is not None and desired != raw:
      _atomic_write(namespace / LANE_CHANGE_KEY, desired)
      changed.append(LANE_CHANGE_KEY)
    _atomic_write(marker, canonical_json({"version": VERSION, "namespace": str(namespace), "changed": changed}))
    return tuple(changed)


CUSTOM_MARKER_DIR = "custom-features-on-once"
# The port's own features that shipped off by default. Each still checks its car and conditions at runtime
# (eligible classic-CAN cars, factory cruise only), so switching one on never activates it where it doesn't
# apply. All are advisory except EnhancedStopSmoothFinish, which only starts braking a little earlier for a
# gentler last few meters (the stopping point does not change). UnverifiedDashboardSpeedLimit stays opt-in:
# turning it on means accepting a "not verified for this car" warning, which only the driver can do.
CUSTOM_KEYS = ("PassingAssist", "StockStopSignAlerts", "RearSeatBeltAlerts", "VoiceAlerts", "EnhancedStopSmoothFinish")


def enroll_custom_features(params, storage) -> tuple[str, ...]:
  """Switch the port's opt-in features on once per settings namespace. Keys this call changed.

  Settings can turn any of them off again; the marker keeps that choice.
  """
  return tuple(key for key in CUSTOM_KEYS if _enroll_value(params, storage, f"{CUSTOM_MARKER_DIR}/{key}", key, b"1"))


ADVANCED_MARKER_DIR = "advanced-features-on-once"
# Driver-supervised features the owner asked to have on (2026-12-19, Santa Fe 2023). Each keeps its own
# runtime checks: the cruise tuning only acts with openpilot longitudinal, navigation only with a route.
ADVANCED_KEYS = ("NavigationEnabled", "LaneCentering", "LoudBlindspotAlert", "RadarRecoveryAlert",
                 "FasterLeadTakeoff", "LeadApproachBuffer", "CoastDownhills")


def enroll_advanced_features(params, storage) -> tuple[str, ...]:
  """Switch the advanced features on once per settings namespace. Keys this call changed."""
  return tuple(key for key in ADVANCED_KEYS if _enroll_value(params, storage, f"{ADVANCED_MARKER_DIR}/{key}", key, b"1"))


CEM_MARKER_DIR = "conditional-experimental-once"


def enroll_conditional_experimental(params, storage) -> bool:
  """Hold the set speed on an open road: "stock" mode becomes Conditional Experimental once. True when changed.

  With "stock" and the Experimental Mode default (on), the driving model chose the speed all drive and wandered
  well under the set speed with nothing ahead (2026-12-21 logs: set 42 mph, 32-38 mph). Conditional Experimental
  cruises at the set speed and hands speed to the model only for lights, stop signs and slower or stopped cars.
  Experimental Mode is switched off with it, so whenever the conditional decision is unavailable the car cruises.
  A driver who already picked a conditional mode keeps it; Settings can change it back and the marker keeps that.
  An unreadable or invalid saved choice is left alone and tried again at the next startup.
  """
  from openpilot.starpilot.conditional_mode.actions import commit_mode
  from openpilot.starpilot.conditional_mode.policy import ModeChoice
  from openpilot.starpilot.conditional_mode.preferences import (
    PreferenceError, SavedPreferences, decode_preferences, encode_preferences,
  )
  from openpilot.starpilot.conditional_mode.runtime_settings import read_mode_sources
  from openpilot.starpilot.saved_source import read_saved

  namespace, storage = Path(params.get_param_path()).absolute(), Path(storage).absolute()
  _outside_params(namespace, storage)
  marker_dir = storage / CEM_MARKER_DIR
  marker = marker_dir / f"{digest(str(namespace).encode())}.json"
  if marker.exists():
    return False
  # commit_mode takes the settings lock itself, so this runs outside _params_lock.
  (document, readable), (baseline, baseline_readable), (safe, safe_readable) = read_mode_sources(params)
  units, units_readable = read_saved(params, "IsMetric", 8)
  if not (readable and baseline_readable and safe_readable and units_readable):
    return False
  try:
    preferences = SavedPreferences() if document is None else decode_preferences(document)
  except PreferenceError:
    return False
  changed = False
  if preferences.mode is ModeChoice.STOCK:
    raw = encode_preferences(replace(preferences, mode=ModeChoice.CEM))
    result = commit_mode(params, raw, b"0", expected=document, expected_baseline=baseline,
                         expected_units=units, expected_safe=safe, authorized=lambda: True)
    if not result.verified:
      return False
    changed = True
  new_directory = not marker_dir.exists()
  _private_dir(marker_dir)
  if new_directory:
    _fsync_dir(storage)
  _atomic_write(marker, canonical_json({"version": VERSION, "namespace": str(namespace), "changed": changed}))
  return changed


SIGN_MARKER_DIR = "speed-limit-sign-off-once"
SIGN_KEY = "ShowSpeedLimits"


def enroll_hidden_speed_limit_sign(params, storage) -> bool:
  """Hide the speed-limit sign once (the driver's head-up display shows the limit). True when changed.

  The driver can show it again in Settings; the marker keeps that choice. SLC confirmation prompts still appear.
  """
  return _enroll_value(params, storage, SIGN_MARKER_DIR, SIGN_KEY, b"0")


STOP_OFFSET_MARKER_DIR = "stop-offset-forward-3ft-once"
STOP_OFFSET_KEY = "ForceStopDistanceOffset"
STOP_OFFSET_FT = 3
# The default and the earlier port's -3 (which had the sign backwards); any other value is the driver's own.
STOP_OFFSET_REPLACES = (None, b"0", b"-3")


def enroll_stop_offset(params, storage) -> bool:
  """Stop 3 ft closer to the line at stop signs and lights, once. True when changed.

  Enhanced Stop (ForceStops) adds this offset to the model's stop point (positive is farther forward); it does
  not change how hard the car brakes. Settings > Stop Distance Adjustment still edits it, and the marker keeps
  the driver's later choice.
  """
  return _enroll_value(params, storage, STOP_OFFSET_MARKER_DIR, STOP_OFFSET_KEY, str(STOP_OFFSET_FT).encode(),
                       replaces=STOP_OFFSET_REPLACES)


SET_SPEED_MARKER_DIR = "speed-limit-controller-off-once"
SET_SPEED_KEY = "SpeedLimitController"


def enroll_set_speed_priority(params, storage) -> bool:
  """Turn Speed Limit Controller off once so cruise follows the driver's set speed. True when changed.

  The earlier port switched it on; with the speed-limit sign hidden the car then held the detected limit
  below the set speed with nothing on screen to say why. Settings can switch it back on; the marker keeps that.
  """
  return _enroll_value(params, storage, SET_SPEED_MARKER_DIR, SET_SPEED_KEY, b"0")


def _enroll_value(params, storage, marker_name: str, key: str, value: bytes, replaces: tuple | None = None) -> bool:
  namespace, storage = Path(params.get_param_path()).absolute(), Path(storage).absolute()
  _outside_params(namespace, storage)
  with _params_lock(namespace):
    marker_dir = storage / marker_name
    new_directory = not marker_dir.exists()
    _private_dir(marker_dir)
    if new_directory:
      _fsync_dir(storage)
    marker = marker_dir / f"{digest(str(namespace).encode())}.json"
    if marker.exists():
      return False
    try:
      raw = _read_value(namespace / key)
    except FileNotFoundError:
      raw = None
    changed = raw != value and (replaces is None or raw in replaces)
    if changed:
      _atomic_write(namespace / key, value)
    _atomic_write(marker, canonical_json({"version": VERSION, "namespace": str(namespace), "state": "complete"}))
    return changed

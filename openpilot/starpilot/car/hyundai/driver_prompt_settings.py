"""Vehicle preferences for Hyundai driver prompts (passing assist, factory parking sensor alerts)."""

from dataclasses import replace

from openpilot.starpilot.car.hyundai.driver_prompts import (
  BRAKE_TO_STOP_KEY, MANUAL_STOP_KEY, PARKING_KEY, PASSING_KEY, SHARP_CURVE_KEY, STOP_SIGN_KEY, TRAFFIC_STOPPED_KEY,
)
from openpilot.starpilot.audio.voice_alerts import KEY as VOICE_KEY
from openpilot.starpilot.saved_document import commit_exact
from openpilot.starpilot.vehicle_selection import read_selection

KEYS = (PASSING_KEY, PARKING_KEY, BRAKE_TO_STOP_KEY, SHARP_CURVE_KEY, TRAFFIC_STOPPED_KEY, STOP_SIGN_KEY, MANUAL_STOP_KEY, VOICE_KEY)


def eligible(cp):
  from opendbc.car.hyundai.values import HyundaiFlags
  return cp.brand == 'hyundai' and not cp.notCar and not int(cp.flags) & HyundaiFlags.CANFD


def stock_stop_sign_supported(cp) -> bool:
  """The opt-in stop-sign warning is for factory cruise only: never openpilot longitudinal."""
  from openpilot.starpilot.feature_capabilities import display_supported
  try:
    return bool(display_supported(cp) and eligible(cp) and getattr(cp, 'openpilotLongitudinalControl', None) is False)
  except (AttributeError, TypeError, ValueError):
    return False


def parking_supported(cp) -> bool:
  """Factory parking sensor zones are decoded only where the PAS11 layout is verified."""
  from opendbc.car.hyundai.values import CLASSIC_DASHBOARD_CARS
  return str(cp.carFingerprint) in CLASSIC_DASHBOARD_CARS


def capability(owner):
  cp = owner.vehicle_params()
  selection = read_selection(owner.params)
  return (str(cp.carFingerprint), str(cp.brand), selection.raw) if eligible(cp) and selection.readable and selection.valid else None


def apply(owner, request):
  if request.key not in KEYS or not request.confirmation or request.value not in ('Off', 'On') or request.dependencies:
    return False
  if request.key == PARKING_KEY and not parking_supported(owner.vehicle_params()):
    return False

  def authorized():
    return bool(
      owner.authority('preferences')
      and request.capability is not None
      and request.capability == capability(owner)
      and request.vehicle_fingerprint == owner.vehicle_fingerprint()
      and request.expected in (None, b'0', b'1')
    )

  return commit_exact(
    owner.params,
    key=request.key,
    max_bytes=8,
    expected=request.expected,
    raw=b'1' if request.value == 'On' else b'0',
    authorized=authorized,
    temp_prefix='.driver-prompts-',
  ).verified


def rows(owner, configurable):
  identity = capability(owner)
  if identity is None:
    return ()
  allowed = configurable and owner.authority('preferences')
  passing = owner._bool_row(PASSING_KEY, "Passing Assist", allowed,
                            "Suggests passing a slower vehicle when the left lane is clear, and moving back right afterwards. "
                            "Prompts only: you confirm with the turn signal.")
  parking = owner._bool_row(PARKING_KEY, "Parking Sensor Alerts", allowed,
                            "Shows which factory parking sensor zone is close while reversing or creeping.")
  brake = owner._bool_row(BRAKE_TO_STOP_KEY, "Brake to Stop Warning", allowed,
                          "On factory cruise, warns when to brake for a stop the driving model expects (red light or stop sign) with no car stopped ahead. "
                          "Factory cruise cannot be slowed to a stop by StarPilot.")
  manual = owner._bool_row(MANUAL_STOP_KEY, "Red Light Warning (Driving Yourself)", allowed,
                           "When StarPilot is not controlling your speed (openpilot off, lane centering only, or the car's own "
                           "cruise), warns when the driving model expects a stop for a light ahead and the car is not slowing "
                           "enough to stop. Warning only.")
  voice = owner._bool_row(VOICE_KEY, "Voice Alerts", allowed,
                          "Speaks the stop, stop sign, traffic stopped, sharp curve, late stop and rear seat belt "
                          "warnings instead of chiming. Driver monitoring and take-control alerts keep their sounds.")
  curve = owner._bool_row(SHARP_CURVE_KEY, "Sharp Curve Warning", allowed,
                          "On factory cruise, warns to slow down when the road ahead curves more sharply than "
                          "is comfortable at the current speed.")
  traffic = owner._bool_row(TRAFFIC_STOPPED_KEY, "Traffic Stopped Warning", allowed,
                            "On factory cruise, gives an early heads-up when traffic ahead is stopped, "
                            "before the car's own collision warning would.")
  stop_sign = owner._bool_row(STOP_SIGN_KEY, "Stop Sign Warning", allowed,
                              "On factory cruise, warns when to brake for a stop sign the camera has confirmed, with no car " +
                              "stopped ahead. Runs the camera stop-sign model during factory-cruise drives, which uses extra processing.")
  shown = ((passing, parking, brake, manual, stop_sign, curve, traffic, voice) if parking_supported(owner.vehicle_params()) else
           (passing, brake, manual, stop_sign, curve, traffic, voice))
  return tuple(replace(row, available=row.available and owner._readable(row.key), capability=identity)
               for row in shown)

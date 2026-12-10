import sys
from dataclasses import dataclass
from types import SimpleNamespace as NS
from unittest.mock import patch

from opendbc.car.hyundai.values import CAR
from openpilot.starpilot.car.hyundai import dashboard_limit_settings as settings


@dataclass(frozen=True)
class Row:
  key: str
  label: str
  available: bool
  capability: object = None


def cp(car):
  return NS(carFingerprint=car, brand="hyundai", notCar=False, flags=int(car.config.flags))


def test_registered_default_off_with_risk_confirmation():
  from openpilot.starpilot.ui.feature_defaults import BOOL_DEFAULTS
  from openpilot.starpilot.ui.vehicle_bool import VEHICLE_BOOL_KEYS, confirmation_question
  assert settings.KEY in VEHICLE_BOOL_KEYS and BOOL_DEFAULTS[settings.KEY] is False
  # panda_wake_feature needs the panda USB stack; only its label table matters here.
  with patch.dict(sys.modules, {"openpilot.starpilot.ui.panda_wake_feature": NS(LABELS={})}):
    question = confirmation_question(NS(key=settings.KEY, value="On", vehicle_fingerprint="KIA_STINGER_2022"))
    assert "not been verified" in question and "Speed Limit Controller" in question
    assert confirmation_question(NS(key=settings.KEY, value="Off", vehicle_fingerprint="KIA_STINGER_2022"))
  assert settings.LABEL == "Dashboard Speed Limit (unverified for this car)"


def test_requested_only_when_saved_on():
  saved = {}

  def read_saved(params, key, limit):
    if key not in saved:
      return None, True
    if saved[key] is OSError:
      raise OSError(key)
    return saved[key]
  with patch.object(settings, "read_saved", read_saved):
    assert not settings.requested(object()) and not settings.requested(None)
    for value in ((b"0", True), (b"1", False), (b"", False), OSError):
      saved[settings.KEY] = value
      assert not settings.requested(object())
    saved[settings.KEY] = (b"1", True)
    assert settings.requested(object())


def test_row_only_for_eligible_unverified_classic_cars():
  def owner(car):
    return NS(vehicle_params=lambda: cp(car), params=None,
              authority=lambda _: True, _readable=lambda _: True,
              _bool_row=lambda key, label, available, description: Row(key, label, available))
  selection = NS(readable=True, valid=True, raw=b"x")
  with patch.object(settings, "read_selection", lambda _: selection):
    rows = settings.rows(owner(CAR.KIA_STINGER_2022), True)
    assert [row.label for row in rows] == [settings.LABEL] and rows[0].available
    assert not settings.rows(owner(CAR.KIA_STINGER_2022), False)[0].available  # parked only
    for car in (CAR.HYUNDAI_SANTA_FE_2022, CAR.HYUNDAI_IONIQ_5, CAR.HYUNDAI_PALISADE_2023):
      assert settings.rows(owner(car), True) == ()

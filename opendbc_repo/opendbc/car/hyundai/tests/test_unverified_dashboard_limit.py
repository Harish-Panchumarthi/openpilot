from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANParser
from opendbc.car.dashboard_speed_limit import Status, Tracker
from opendbc.car.hyundai import dashboard_limit_opt_in as opt_in
from opendbc.car.hyundai.dashboard_limit_opt_in import (JUMP_HOLD_NS, STABLE_NS, PlausibilityFilter, UnverifiedDashboardLimit,
                                                        available_sources, eligible, install, standard_limit)
from opendbc.car.hyundai.values import CAR, CLASSIC_DASHBOARD_CARS

MPH = 0.44704
SEC = 1_000_000_000


def params(car, **overrides):
  values = dict(carFingerprint=car, brand="hyundai", notCar=False, flags=int(car.config.flags))
  values.update(overrides)
  return NS(**values)


def interface(car):
  """CarInterface stand-in: real CarState, real controls parsers on buses 0 and 2."""
  from opendbc.car.hyundai.carstate import CarState
  cs = CarState.__new__(CarState)
  cs.unverified_dashboard_limit = None
  can_parsers = {"pt": CANParser("hyundai_can_generated", [("CLU11", 50)], 0),
                 "cam": CANParser("hyundai_can_generated", [("LKAS11", 100)], 2)}
  return NS(CP=params(car), CS=cs, can_parsers=can_parsers)


@pytest.mark.parametrize("raw, metric, ok", [
  (10, False, True), (45, False, True), (85, False, True), (5, False, False), (90, False, False), (47, False, False),
  (20, True, True), (100, True, True), (130, True, True), (10, True, False), (140, True, False), (55, True, False),
  (0, False, False), (255, False, False), (45.0, False, False),
])
def test_standard_limit(raw, metric, ok):
  assert standard_limit(raw, metric) is ok


def feed(f, values, start=SEC, dt=100_000_000, metric=False):
  out = []
  for i, raw in enumerate(values):
    out.append(f.update(start + i * dt, raw, metric))
  return out


def test_needs_one_second_of_a_steady_value():
  f = PlausibilityFilter()
  out = feed(f, [45] * 11)
  assert out[:10] == [None] * 10 and out[10] == 45


def test_non_standard_or_missing_value_is_unknown_and_restarts_the_hold():
  f = PlausibilityFilter()
  assert feed(f, [45] * 11)[-1] == 45
  t = SEC + 11 * 100_000_000
  for bad in (47, 0, 255, None, 90):
    assert f.update(t, bad, False) is None
    t += 100_000_000
  assert f.update(t, 45, False) is None  # hold restarts after a bad reading
  assert f.update(t + STABLE_NS, 45, False) == 45


def test_one_step_change_needs_one_second():
  f = PlausibilityFilter()
  feed(f, [45] * 11)
  t = 10 * SEC
  assert f.update(t, 50, False) is None
  assert f.update(t + STABLE_NS - 1, 50, False) is None
  assert f.update(t + STABLE_NS, 50, False) == 50


def test_jump_of_more_than_one_step_must_be_held_longer():
  f = PlausibilityFilter()
  feed(f, [45] * 11)
  t = 10 * SEC
  assert f.update(t, 25, False) is None
  assert f.update(t + STABLE_NS, 25, False) is None
  assert f.update(t + JUMP_HOLD_NS - 1, 25, False) is None
  assert f.update(t + JUMP_HOLD_NS, 25, False) == 25


def test_flickering_jump_never_accepted():
  f = PlausibilityFilter()
  feed(f, [45] * 11)
  t = 10 * SEC
  results = [f.update(t + i * 100_000_000, 85 if i % 2 else 45, False) for i in range(100)]
  assert 85 not in results and results[2:] == [None] * 98


def test_metric_steps_and_unit_change_resets():
  f = PlausibilityFilter()
  assert feed(f, [100] * 11, metric=True)[-1] == 100
  t = 10 * SEC
  assert f.update(t, 110, True) is None and f.update(t + STABLE_NS, 110, True) == 110
  # Cluster unit change: nothing carries over, and mph rules apply.
  assert f.update(t + 2 * SEC, 110, False) is None
  assert f.update(t + 2 * SEC, 65, False) is None and f.update(t + 3 * SEC, 65, False) == 65


def test_eligibility():
  assert eligible(params(CAR.HYUNDAI_SONATA))
  assert eligible(params(CAR.KIA_STINGER_2022))
  for verified in CLASSIC_DASHBOARD_CARS:
    assert not eligible(params(verified))
  assert not eligible(params(CAR.HYUNDAI_IONIQ_5))       # CAN FD
  assert not eligible(params(CAR.HYUNDAI_PALISADE_2023))  # blended classic/CAN FD
  assert not eligible(None)


def test_only_sources_the_dbc_defines(monkeypatch):
  cp = params(CAR.HYUNDAI_SONATA)
  assert available_sources(cp) == opt_in.SOURCES

  class Missing:
    name_to_msg = {}
  monkeypatch.setattr(opt_in, "CANDBC", lambda name: Missing)
  assert available_sources(cp) == () and not eligible(cp)


def test_install_is_opt_in_and_never_touches_controls_parsers():
  ci = interface(CAR.KIA_STINGER_2022)
  before = {key: (parser, frozenset(parser.addresses)) for key, parser in ci.can_parsers.items()}
  assert not install(ci, False) and ci.CS.unverified_dashboard_limit is None
  assert install(ci, True) and ci.CS.unverified_dashboard_limit is not None
  assert not install(ci, True)  # once only
  assert {key: (parser, frozenset(parser.addresses)) for key, parser in ci.can_parsers.items()} == before
  isolated = list(ci.CS.unverified_dashboard_limit.parsers.values())
  assert {parser.bus for parser in isolated} == {0, 2}
  assert not any(parser is controls for parser in isolated for controls in ci.can_parsers.values())
  assert all(state.ignore_alive for parser in isolated for state in parser.message_states.values())


def test_verified_and_ineligible_cars_are_never_installed():
  for car in (*CLASSIC_DASHBOARD_CARS, CAR.HYUNDAI_IONIQ_5, CAR.HYUNDAI_PALISADE_2023):
    ci = interface(car)
    assert not install(ci, True) and ci.CS.unverified_dashboard_limit is None


def frames(t, lkas12=None, navi=None):
  """Real frames through the isolated parsers (timestamps, learned cadence), then the decoded values.

  Values are written after parsing because the native signal decoder may be unavailable in test environments.
  """
  out = []
  if lkas12 is not None:
    out.append((1342, b"\x00" * 6, 2))
  if navi is not None:
    out.append((1348, b"\x00" * 8, 0))
  return t, out, {"LKAS12": lkas12, "Navi_HU": navi}


def feed_source(source, t, lkas12=None, navi=None):
  stamp, packets, values = frames(t, lkas12, navi)
  source.update([(stamp, packets)])
  signals = {"LKAS12": ("cam", "CF_Lkas_TsrSpeed_Display_Clu"), "Navi_HU": ("pt", "SpeedLim_Nav_Clu")}
  for message, value in values.items():
    if value is not None:
      bus, signal = signals[message]
      source.parsers[bus].vl[message][signal] = value


def test_isolated_sources_feed_tracker_through_filter():
  source = UnverifiedDashboardLimit("hyundai_can_generated", available_sources(params(CAR.KIA_STINGER_2022)))
  tracker = Tracker()
  statuses = []
  for i in range(40):  # 10 Hz for 4 s
    feed_source(source, SEC + i * 100_000_000, lkas12=55)
    source.observe(tracker, False)
    statuses.append(tracker.observation.status)
  assert statuses[0] is Status.UNKNOWN
  assert tracker.observation.status is Status.VALID and abs(tracker.observation.speed_mps - 55 * MPH) < 1e-6
  # A non-standard value on an unverified layout is unknown, never passed through.
  feed_source(source, SEC + 40 * 100_000_000, lkas12=57)
  source.observe(tracker, False)
  assert tracker.observation.status is Status.UNKNOWN


def test_navigation_fallback_and_garbage_stay_unknown():
  source = UnverifiedDashboardLimit("hyundai_can_generated", available_sources(params(CAR.KIA_STINGER_2022)))
  tracker = Tracker()
  for i in range(40):  # camera has no sign, navigation is unsteady and non-standard
    feed_source(source, SEC + i * 100_000_000, lkas12=0, navi=3 + i % 7)
    source.observe(tracker, False)
    assert tracker.observation.status is Status.UNKNOWN
  for i in range(40, 80):  # navigation settles on a standard limit
    feed_source(source, SEC + i * 100_000_000, lkas12=0, navi=40)
    source.observe(tracker, False)
  assert tracker.observation.status is Status.VALID and abs(tracker.observation.speed_mps - 40 * MPH) < 1e-6


def test_interface_feeds_isolated_sources_before_carstate(monkeypatch):
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.interfaces import CarInterfaceBase
  seen = []
  source = NS(update=lambda packets: seen.append(("opt_in", packets)))
  cs = NS(daw=NS(enabled=False), stock_lkas_damping=None, pe_ready=None, gv70_camera_lead=None, ev9_camera_lead=None,
          ioniq6_camera_lead=None, torque_ev_camera_lead=None, forte_lkas_sources=None, stock_lfa_status=None,
          unverified_dashboard_limit=source, finalize_blended_cancel=lambda ret: None)
  ci = CarInterface.__new__(CarInterface)
  ci.CS, ci.CC = cs, None
  ci.CP = NS(carFingerprint="HYUNDAI_SONATA")  # not the refresh Elantra, which has its own camera source
  monkeypatch.setattr(CarInterfaceBase, "update", lambda self, packets: seen.append(("controls", packets)) or "ret")
  packets = [(SEC, [(1342, b"\x00" * 6, 2)])]
  assert ci.update(iter(packets)) == "ret"
  assert [name for name, _ in seen] == ["opt_in", "controls"] and seen[0][1] == packets == seen[1][1]
  cs.unverified_dashboard_limit = None
  seen.clear()
  ci.update(packets)
  assert [name for name, _ in seen] == ["controls"]

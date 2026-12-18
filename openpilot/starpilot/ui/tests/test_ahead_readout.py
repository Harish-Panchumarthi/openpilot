from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from openpilot.starpilot.ui.ahead_readout import AheadReadout, ahead_readout, distance_text, stop_readout, time_text, vehicle_readout
from openpilot.starpilot.ui.large_speed_geometry import LIMIT_RECTS


def model(prob=0.7, distance=40., lead_speed=0., lead_accel=0.):
  return SimpleNamespace(leadsV3=[SimpleNamespace(prob=prob, x=[distance], v=[lead_speed], a=[lead_accel])])


def plan(kind=2, distance=55.):
  return SimpleNamespace(stopKind=kind, stopDistanceM=distance)


def test_vehicle_levels_follow_required_braking():
  assert vehicle_readout(model(distance=100., lead_speed=12.), 12.).level == 'info'   # same speed, far
  assert vehicle_readout(model(distance=40., lead_speed=6.), 12.).level == 'caution'
  assert vehicle_readout(model(distance=40., lead_speed=0.), 12.6).level == 'brake'  # the stopped truck at 40 m


def test_low_confidence_is_marked_and_noise_is_dropped():
  assert vehicle_readout(model(prob=0.3, distance=64.), 12.).uncertain
  assert not vehicle_readout(model(prob=0.8), 12.).uncertain
  assert vehicle_readout(model(prob=0.1), 12.) is None
  assert vehicle_readout(model(distance=150.), 12.) is None
  assert vehicle_readout(model(distance=float('nan')), 12.) is None


def test_stop_kinds():
  assert stop_readout(plan(1)).kind == 'light'
  assert stop_readout(plan(2)).kind == 'sign'
  assert stop_readout(plan(0)) is None
  assert stop_readout(plan(2, -1.)) is None


def test_priority_between_vehicle_and_stop():
  far_car = model(distance=90., lead_speed=12.)
  assert ahead_readout(far_car, 12., plan(distance=40.)).kind == 'sign'   # the stop is nearer and nothing needs braking
  assert ahead_readout(model(distance=30., lead_speed=12.), 12., plan(distance=40.)).kind == 'vehicle'
  assert ahead_readout(model(distance=60., lead_speed=0.), 12., plan(distance=40.)).kind == 'vehicle'  # needs braking
  assert ahead_readout(None, 12., None) is None


def test_time_instead_of_feet():
  following = ahead_readout(model(distance=36., lead_speed=20.), 20., None)
  assert time_text(following) == ('1.8', 'sec')  # 36 m at 20 m/s: a 1.8 s gap
  assert time_text(ahead_readout(None, 10., plan(distance=250.))) == ('10+', 'sec')
  assert time_text(ahead_readout(model(distance=5., lead_speed=0.), 0.5, None)) == ('Close', '')
  assert time_text(ahead_readout(model(distance=30., lead_speed=0.), 0., None)) == ('Ahead', '')


def test_distance_text():
  assert distance_text(40., True) == ('40', 'm')
  assert distance_text(64.5, False) == ('210', 'ft')
  assert distance_text(15., False) == ('49', 'ft')


class FakeFonts:
  def __init__(self):
    self.calls = []

  def measure(self, text, role, size, **_):
    return SimpleNamespace(width=len(text) * size * 0.58, height=size)

  def draw(self, text, role, size, x, y, color=None, **_):
    self.calls.append((text, size, x, y))


def test_card_fills_the_hidden_sign_slot_and_stays_inside_it():
  from openpilot.starpilot.ui.onroad_compact_widgets import CompactHudRenderer
  from openpilot.starpilot.ui.tests.test_unified_speed_native import state
  fonts = FakeFonts()
  hud = CompactHudRenderer(fonts, Path('/unused'))
  current = replace(state(), engaged=True, observed_ns=10, metric=False,
                    appearance=replace(state().appearance, show_speed_limit_sign=False),
                    ahead=AheadReadout('vehicle', 64.5, 'caution', uncertain=True, seconds=2.2))
  with patch('openpilot.starpilot.ui.onroad_state.speed_limit_bounds', return_value=None):
    hud.render_ahead(current)
  x, y, width, height = LIMIT_RECTS['compact']
  texts = {text for text, *_ in fonts.calls}
  assert texts == {'CAR?', '2.2', 'sec'}  # time, not feet
  for text, size, tx, ty in fonts.calls:
    assert x <= tx and tx + len(text) * size * 0.58 <= x + width, text
    assert y <= ty and ty + size <= y + height, text
  # The reading stays for a moment after the detection drops, then clears.
  fonts.calls.clear()
  with patch('openpilot.starpilot.ui.onroad_state.speed_limit_bounds', return_value=None):
    hud.render_ahead(replace(current, ahead=None, observed_ns=500_000_000))
    assert fonts.calls
    fonts.calls.clear()
    hud.render_ahead(replace(current, ahead=None, observed_ns=2_000_000_000))
    assert not fonts.calls


def test_card_yields_to_a_visible_speed_limit_sign():
  from openpilot.starpilot.ui.onroad_compact_widgets import CompactHudRenderer
  from openpilot.starpilot.ui.tests.test_unified_speed_native import state
  fonts = FakeFonts()
  hud = CompactHudRenderer(fonts, Path('/unused'))
  current = replace(state(), engaged=True, observed_ns=10, ahead=AheadReadout('sign', 40., 'info'))
  with patch('openpilot.starpilot.ui.onroad_state.speed_limit_bounds', return_value=(0, 0, 10, 10)):
    hud.render_ahead(current)
  assert not fonts.calls

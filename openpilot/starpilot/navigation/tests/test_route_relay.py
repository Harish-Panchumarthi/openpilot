import threading
import time
from pathlib import Path

import pytest
import requests

from openpilot.starpilot.navigation import route_relay as relay
from openpilot.starpilot.navigation.owner import MapServiceUnreachable, ValidationError, response_json

POSITION = (-81.40, 28.50)
DESTINATION = {'longitude': -81.38, 'latitude': 28.52}


def directions():
  step = {'distance': 2000., 'duration': 180., 'maneuver': {'type': 'depart', 'modifier': 'straight', 'instruction': 'Head north'}}
  arrive = {'distance': 0., 'duration': 0., 'maneuver': {'type': 'arrive', 'modifier': 'right', 'instruction': 'Arrive'}}
  return {'code': 'Ok', 'routes': [{'distance': 2000., 'duration': 180.,
          'geometry': {'coordinates': [list(POSITION), [-81.39, 28.51], [DESTINATION['longitude'], DESTINATION['latitude']]]},
          'legs': [{'steps': [step, arrive]}]}]}


class Offline:
  def __init__(self):
    self.calls = 0

  def fetch(self, *args):
    self.calls += 1
    raise MapServiceUnreachable('offline')


class Online:
  def fetch(self, *args):
    return 'direct'


def test_unreachable_is_its_own_error():
  class Session:
    def get(self, *args, **kwargs):
      raise requests.ConnectionError('no route to host')
  with pytest.raises(MapServiceUnreachable):
    response_json(Session(), 'https://api.mapbox.com/x', {})
  assert issubclass(MapServiceUnreachable, ValidationError)  # existing callers still catch it


def test_online_comma_never_relays(tmp_path):
  assert relay.RelayingEngine(Online(), tmp_path).fetch('token', POSITION, DESTINATION) == 'direct'
  assert relay.pending_request(tmp_path) is None


def test_phone_answers_the_request(tmp_path):
  engine = relay.RelayingEngine(Offline(), tmp_path, sleep=lambda s: time.sleep(0.01), wait_s=5.)
  result = {}
  worker = threading.Thread(target=lambda: result.update(route=engine.fetch('token', POSITION, DESTINATION, 90., ('toll',))))
  worker.start()
  deadline = time.monotonic() + 3
  pending = None
  while pending is None and time.monotonic() < deadline:
    pending = relay.pending_request(tmp_path)
    time.sleep(0.01)
  assert pending is not None
  assert pending['url'].startswith('https://api.mapbox.com/directions/v5/mapbox/driving-traffic/')
  assert 'access_token' not in pending['params']  # Galaxy adds the token for the signed-in page
  assert pending['params']['alternatives'] == 'false' and pending['params']['exclude'] == 'toll'
  relay.submit_response(tmp_path, pending['id'], directions())
  worker.join(5)
  assert result['route'].total_distance == 2000.
  assert relay.pending_request(tmp_path) is None
  assert not (Path(tmp_path) / relay.RELAY_DIR / relay.RESPONSE_FILE).exists()


def test_no_phone_gives_up_after_the_wait(tmp_path):
  clock = iter(range(1000))
  engine = relay.RelayingEngine(Offline(), tmp_path, clock=lambda: next(clock), sleep=lambda s: None, wait_s=5.)
  with pytest.raises(MapServiceUnreachable):
    engine.fetch('token', POSITION, DESTINATION)
  assert relay.pending_request(tmp_path) is None


def test_bad_or_late_answers_are_refused(tmp_path):
  with pytest.raises(ValidationError):
    relay.submit_response(tmp_path, 'f' * 32, directions())  # nothing waiting
  relay._write(relay.relay_dir(tmp_path) / relay.REQUEST_FILE, {'version': 1, 'id': 'a' * 32,
               'url': relay.DIRECTIONS_URL + 'x', 'params': {}, 'expires': time.monotonic() + 30})
  with pytest.raises(ValidationError):
    relay.submit_response(tmp_path, 'b' * 32, directions())  # a different request
  for bad in ({'code': 'NoRoute', 'routes': []}, {'code': 'Ok', 'routes': [{'geometry': {}}]}, [], 'x'):
    with pytest.raises(ValidationError):
      relay.submit_response(tmp_path, 'a' * 32, bad)
  relay._write(relay.relay_dir(tmp_path) / relay.REQUEST_FILE, {'version': 1, 'id': 'a' * 32,
               'url': relay.DIRECTIONS_URL + 'x', 'params': {}, 'expires': time.monotonic() - 1})
  assert relay.pending_request(tmp_path) is None  # expired


def test_request_must_point_at_mapbox_directions(tmp_path):
  relay._write(relay.relay_dir(tmp_path) / relay.REQUEST_FILE, {'version': 1, 'id': 'a' * 32,
               'url': 'https://example.com/steal', 'params': {}, 'expires': time.monotonic() + 30})
  assert relay.pending_request(tmp_path) is None


def test_galaxy_serves_the_relay():
  root = Path(__file__).resolve().parents[2] / 'galaxy'
  server = (root / 'server.py').read_text(encoding='utf-8')
  assert "path == '/api/navigation/relay'" in server
  assert "'code': 'mapUnreachable'" in server
  assert "connect-src 'self' https://api.mapbox.com; " in (root / 'http_server.py').read_text(encoding='utf-8')
  assert 'startRouteRelay()' in (root / 'web' / 'js' / 'app.js').read_text(encoding='utf-8')
  runtime = (root.parent / 'navigation' / 'runtime.py').read_text(encoding='utf-8')
  assert 'RelayingEngine(MapboxRouteEngine(' in runtime

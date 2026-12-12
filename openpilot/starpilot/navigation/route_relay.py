"""Directions through the phone when the comma has no internet.

When the comma cannot reach Mapbox at all (MapServiceUnreachable), the navigation runtime writes a
request here instead of giving up. The Galaxy page open on the phone (local Wi-Fi, the comma's hotspot
or the Bluetooth app) sees it, fetches the same Mapbox directions URL over the phone's own internet,
and posts the response back. The comma parses it with the same parser and limits it uses for its own
requests (route_engine.parse_directions), so a relayed route is no more trusted than a direct one.

Requests and responses are single files under the navigation storage root, written atomically. A
request lives for RELAY_WAIT_S; the runtime's normal retry starts another one after that.
"""

import json
import os
from pathlib import Path
import re
import tempfile
import time
import uuid

from openpilot.starpilot.navigation.owner import MapServiceUnreachable, ValidationError
from openpilot.starpilot.navigation.route_engine import DIRECTIONS_URL, directions_request, parse_directions

RELAY_DIR = 'route-relay'
REQUEST_FILE = 'request.json'
RESPONSE_FILE = 'response.json'
RELAY_WAIT_S = 30.0
POLL_S = 0.5
MAX_REQUEST_BYTES = 8 * 1024
MAX_RELAYED_BYTES = 4 * 1024 * 1024
VERSION = 1
_ID = re.compile('[0-9a-f]{32}')


def relay_dir(root) -> Path:
  return Path(root) / RELAY_DIR


def _write(path: Path, value: dict) -> None:
  path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
  fd, temporary = tempfile.mkstemp(prefix='.relay-', dir=path.parent)
  try:
    with os.fdopen(fd, 'wb') as output:
      output.write(json.dumps(value, separators=(',', ':')).encode())
      output.flush()
      os.fsync(output.fileno())
    os.replace(temporary, path)
  finally:
    Path(temporary).unlink(missing_ok=True)


def _read(path: Path, limit: int):
  try:
    with open(path, 'rb') as source:
      raw = source.read(limit + 1)
  except FileNotFoundError:
    return None
  if len(raw) > limit:
    raise ValidationError('Relayed navigation data is too large')
  value = json.loads(raw)
  if not isinstance(value, dict) or value.get('version') != VERSION:
    raise ValidationError('Relayed navigation data is invalid')
  return value


def pending_request(root, now_s: float | None = None):
  """The live request as {'id', 'url', 'params'} (no token), else None."""
  try:
    request = _read(relay_dir(root) / REQUEST_FILE, MAX_REQUEST_BYTES)
  except (ValueError, OSError):
    return None
  now_s = time.monotonic() if now_s is None else now_s
  if (request is None or type(request.get('id')) is not str or _ID.fullmatch(request['id']) is None or
      type(request.get('expires')) not in (int, float) or now_s > request['expires'] or
      type(request.get('url')) is not str or not request['url'].startswith(DIRECTIONS_URL) or
      not isinstance(request.get('params'), dict)):
    return None
  return {'id': request['id'], 'url': request['url'], 'params': request['params']}


def submit_response(root, request_id, data) -> None:
  """Phone side: hand the raw Mapbox response for the live request to the comma."""
  pending = pending_request(root)
  if pending is None or request_id != pending['id']:
    raise ValidationError('This route request is no longer waiting. The comma will ask again.')
  if not isinstance(data, dict):
    raise ValidationError('The phone returned an invalid route')
  parse_directions(data)  # refuse anything the runtime would refuse, before it is stored
  encoded = json.dumps({'version': VERSION, 'id': request_id, 'data': data}, separators=(',', ':')).encode()
  if len(encoded) > MAX_RELAYED_BYTES:
    raise ValidationError('The route is too large to relay')
  _write(relay_dir(root) / RESPONSE_FILE, {'version': VERSION, 'id': request_id, 'data': data})


class RelayingEngine:
  """Mapbox directions directly, or through the phone when the comma is offline."""

  def __init__(self, engine, root, *, clock=time.monotonic, sleep=time.sleep, wait_s: float = RELAY_WAIT_S):
    self.engine, self.root = engine, Path(root)
    self.clock, self.sleep, self.wait_s = clock, sleep, wait_s

  def fetch(self, token, position, destination, bearing=None, exclusions=()):
    try:
      return self.engine.fetch(token, position, destination, bearing, exclusions)
    except MapServiceUnreachable:
      return self.relay(position, destination, bearing, exclusions)

  def relay(self, position, destination, bearing=None, exclusions=()):
    directory = relay_dir(self.root)
    request_id = uuid.uuid4().hex
    url, params = directions_request(position, destination, bearing, tuple(exclusions), alternatives=False)
    (directory / RESPONSE_FILE).unlink(missing_ok=True)
    deadline = self.clock() + self.wait_s
    _write(directory / REQUEST_FILE, {'version': VERSION, 'id': request_id, 'url': url, 'params': params,
                                      'expires': deadline})
    try:
      while self.clock() < deadline:
        self.sleep(POLL_S)
        try:
          response = _read(directory / RESPONSE_FILE, MAX_RELAYED_BYTES)
        except (ValueError, OSError):
          response = None
        if response is not None and response.get('id') == request_id:
          return parse_directions(response.get('data'))
      raise MapServiceUnreachable('No internet on the comma, and no phone answered the route request')
    finally:
      for name in (REQUEST_FILE, RESPONSE_FILE):
        try:
          current = _read(directory / name, MAX_RELAYED_BYTES)
          if current is not None and current.get('id') == request_id:
            (directory / name).unlink(missing_ok=True)
        except (ValueError, OSError):
          (directory / name).unlink(missing_ok=True)

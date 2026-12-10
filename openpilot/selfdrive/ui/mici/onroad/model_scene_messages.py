"""Private SubMaster for the bird's-eye Model view, released while the view is not drawn.

The scene needs services the shared UI SubMaster does not carry. Holding their sockets
open while another camera view (or no onroad view) is shown wastes a little CPU and
memory, so the SubMaster is dropped once the scene has not been drawn for idle_s and
recreated the next time it is.
"""
import time
from collections.abc import Callable, Sequence

IDLE_RELEASE_S = 2.0


class IdleSubMaster:
  def __init__(self, services: Sequence[str], factory: Callable, clock: Callable[[], float] = time.monotonic,
               idle_s: float = IDLE_RELEASE_S, on_acquire: Callable[[], None] | None = None):
    self._services = list(services)
    self._factory = factory
    self._clock = clock
    self._idle_s = idle_s
    self._on_acquire = on_acquire
    self._sm = None
    self._last_used: float | None = None

  @property
  def active(self) -> bool:
    return self._sm is not None

  def get(self):
    """The SubMaster (created on demand); marks the scene as in use now."""
    if self._sm is None:
      self._sm = self._factory(list(self._services))
      if self._on_acquire is not None:
        self._on_acquire()
    self._last_used = self._clock()
    return self._sm

  def release_if_idle(self) -> bool:
    """Drop the SubMaster (its sockets close with it) after idle_s without get(). True if released."""
    if self._sm is None or self._last_used is None:
      return False
    if self._clock() - self._last_used <= self._idle_s:
      return False
    self._sm = None
    self._last_used = None
    return True

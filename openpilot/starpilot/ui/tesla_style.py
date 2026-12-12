"""Tesla-style colours for the default comma 4 driving view: path, lane lines, road edges and lead marker.

Engaged: the path and the two lines of your lane are blue; other lines and road edges are
neutral white. Overriding or disengaged: everything neutral grey. Saved custom road colours
(solid or rainbow path, lane/edge/lead colours) still take precedence over these.

Colours are (r, g, b, a) tuples so this module stays free of the graphics library.
"""
import numpy as np

BLUE = (59, 130, 246)          # #3b82f6: path, your lane's lines and the lead marker; reads in daylight
BLUE_CORE = BLUE               # centre of the path ribbon
BLUE_GLOW = (37, 99, 235)      # #2563eb: the soft glow around the path, a shade deeper than BLUE
NEUTRAL = (225, 228, 233)      # lane lines and road edges that are not your lane
STANDBY = (190, 194, 200)      # disengaged / overriding
WARNING = (255, 115, 0)        # high steering torque, blended in by the renderer

PATH_STOPS = (0.0, 0.5, 1.0)   # bottom of the screen to the far end of the path
PATH_GLOW_ALPHA = (130, 70, 0)
PATH_CORE_ALPHA = (235, 160, 0)  # strong enough for a small screen in sunlight
STANDBY_PATH_ALPHA = (70, 35, 0)
LANE_MAX_ALPHA = 0.95          # a fully confident line is nearly opaque, for daylight
LANE_GLOW_ALPHA = 0.22         # of the line's own alpha
PATH_CORE_SHARE = 0.45         # core ribbon width as a share of the path width
LANE_GLOW_SCALE = 4.0          # glow width as a multiple of the line width


def _rgba(rgb, alpha: float) -> tuple[int, int, int, int]:
  return (rgb[0], rgb[1], rgb[2], int(round(min(max(alpha, 0.0), 255.0))))


def path_colors(engaged: bool) -> tuple[list, list]:
  """(glow colours, core colours) for the path gradient, listed bottom first at PATH_STOPS."""
  if engaged:
    return ([_rgba(BLUE_GLOW, a) for a in PATH_GLOW_ALPHA], [_rgba(BLUE_CORE, a) for a in PATH_CORE_ALPHA])
  return ([_rgba(STANDBY, a) for a in STANDBY_PATH_ALPHA], [_rgba(STANDBY, a * 0.6) for a in STANDBY_PATH_ALPHA])


def lane_alpha(probability: float) -> float:
  """0..255 alpha for a line the model sees with this confidence."""
  p = 0.0 if not np.isfinite(probability) else min(max(probability, 0.0), 1.0)
  return 255.0 * LANE_MAX_ALPHA * p


def lane_rgba(probability: float, own_lane: bool, engaged: bool) -> tuple[int, int, int, int]:
  """Colour of a lane line or road edge. own_lane: one of the two lines bounding your lane."""
  alpha = lane_alpha(probability)
  if not engaged:
    return _rgba(STANDBY, alpha * 0.8)
  return _rgba(BLUE if own_lane else NEUTRAL, alpha)


def glow_rgba(line: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
  return (line[0], line[1], line[2], int(line[3] * LANE_GLOW_ALPHA))


def scale_ribbon(points: np.ndarray, scale: float) -> np.ndarray | None:
  """Widen (scale > 1) or narrow (scale < 1) a ribbon around its centre line.

  Ribbons are the left edge followed by the right edge reversed, as the renderer builds them.
  Returns None when the input is not such a ribbon.
  """
  if points is None or len(points) < 4 or len(points) % 2 or not np.isfinite(points).all():
    return None
  left, right = np.split(np.asarray(points, dtype=np.float32), 2)
  right = right[::-1]
  mid = (left + right) / 2.0
  half = (left - right) / 2.0 * scale
  return np.vstack((mid + half, (mid - half)[::-1])).astype(np.float32)

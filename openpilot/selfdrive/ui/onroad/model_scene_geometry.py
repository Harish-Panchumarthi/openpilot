"""Pure geometry for the bird's-eye "Model" onroad view.

World frame matches the driving model's calibrated frame:
  x = metres forward of the car, y = metres to the RIGHT.
Radar (radarState / liveTracks) reports yRel positive to the LEFT, so callers
negate it before projecting.

A virtual chase camera sits CAM_BACK metres behind and CAM_HEIGHT metres above
the car looking forward, so near objects are large and far ones converge on a
horizon, like the model's own view of the road from above and behind.
"""
import bisect
import math
from dataclasses import dataclass

CAM_BACK = 25.0
CAM_HEIGHT = 12.0
MAX_SCENE_DISTANCE = 120.0
HORIZON_FRACTION = 0.14   # horizon line, as a fraction of the rect height
EGO_FRACTION = 0.70       # where x=0 (the car's front bumper) lands; the whole car stays on screen
LATERAL_GAIN = 1.6        # widen the road a little on short, wide screens
COMPACT_SCENE_HEIGHT = 240.0  # the comma 4 screen the fixed pixel sizes (text, strokes, dots) were tuned on


def pixel_scale(height: float) -> float:
  """Multiplier for the scene's fixed pixel sizes, so taller screens (comma 3/3X) keep the comma 4 proportions.

  Never below 1, so the comma 4 draws exactly as tuned.
  """
  if not math.isfinite(height):
    return 1.0
  return max(1.0, height / COMPACT_SCENE_HEIGHT)


@dataclass(frozen=True)
class SceneProjection:
  left: float
  top: float
  width: float
  height: float

  @property
  def center_x(self) -> float:
    return self.left + self.width / 2.0

  @property
  def horizon_y(self) -> float:
    return self.top + self.height * HORIZON_FRACTION

  @property
  def focal(self) -> float:
    # Chosen so that x = 0 projects onto EGO_FRACTION of the height.
    ego_y = self.top + self.height * EGO_FRACTION
    return (ego_y - self.horizon_y) * CAM_BACK / CAM_HEIGHT

  def depth(self, x: float) -> float:
    return max(x, -CAM_BACK + 0.5) + CAM_BACK

  def project(self, x: float, y: float) -> tuple[float, float]:
    """World (x forward, y right) in metres -> screen pixels."""
    d = self.depth(x)
    f = self.focal
    return (self.center_x + f * LATERAL_GAIN * y / d, self.horizon_y + f * CAM_HEIGHT / d)

  def project3(self, x: float, y: float, z: float) -> tuple[float, float]:
    """World point z metres above the ground -> screen pixels."""
    d = self.depth(x)
    f = self.focal
    return (self.center_x + f * LATERAL_GAIN * y / d, self.horizon_y + f * (CAM_HEIGHT - z) / d)

  def scale_at(self, x: float) -> float:
    """Pixels per lateral metre at distance x."""
    return self.focal * LATERAL_GAIN / self.depth(x)

  def project_ribbon(self, xs, ys, half_width: float, max_x: float = MAX_SCENE_DISTANCE,
                     min_x: float = 0.0) -> list[tuple[float, float]]:
    """Ribbon polygon [L0..Lk-1, Rk-1..R0] around a centre line, clipped to min_x <= x <= max_x."""
    left: list[tuple[float, float]] = []
    right: list[tuple[float, float]] = []
    for x, y in zip(xs, ys, strict=False):
      if x < min_x:
        continue
      if x > max_x:
        break
      left.append(self.project(x, y - half_width))
      right.append(self.project(x, y + half_width))
    if len(left) < 2:
      return []
    return left + right[::-1]


def interp_lateral(xs, ys, x: float) -> float:
  """Lateral offset of a model line at distance x (linear, clamped at the ends)."""
  n = min(len(xs), len(ys))
  if n == 0:
    return 0.0
  if x <= xs[0]:
    return float(ys[0])
  i = bisect.bisect_left(xs, x, 0, n)  # xs is monotonic: first index with x <= xs[i]
  if i >= n:
    return float(ys[n - 1])
  x0, x1 = xs[i - 1], xs[i]
  t = 0.0 if x1 == x0 else (x - x0) / (x1 - x0)
  return float(ys[i - 1] + t * (ys[i] - ys[i - 1]))


def lane_line_alpha(prob: float) -> int:
  return int(255 * min(max(prob, 0.0), 1.0))


def road_edge_alpha(std: float) -> int:
  # Matches the camera overlay: confident edges (low std) draw solid.
  return int(255 * min(max(1.0 - std, 0.0), 1.0))


def vehicle_box(proj: SceneProjection, d_rel: float, y_right: float,
                length: float = 4.6, width: float = 1.9) -> tuple[float, float, float, float] | None:
  """Screen rect (x, y, w, h) of a car whose rear bumper is d_rel ahead, or None if off scene."""
  if d_rel < -CAM_BACK + 1.0 or d_rel > MAX_SCENE_DISTANCE:
    return None
  rear_x, rear_y = proj.project(d_rel, y_right)
  _, front_y = proj.project(d_rel + length, y_right)
  w = max(width * proj.scale_at(d_rel), 4.0)
  h = max(rear_y - front_y, 3.0)
  return (rear_x - w / 2.0, front_y, w, h)


def stop_distance(forcing_stop: bool, forcing_stop_length: float, red_light: bool,
                  stop_sign: bool, approach_stop_length: float, model_stop_x: float | None) -> float | None:
  """Distance (m) to draw the stop bar at, or None when nothing says the car must stop."""
  if forcing_stop and forcing_stop_length > 0.0:
    return float(forcing_stop_length)
  if approach_stop_length > 0.0:
    return float(approach_stop_length)
  if (red_light or stop_sign) and model_stop_x is not None and model_stop_x > 0.0:
    return float(model_stop_x)
  return None


def model_stop_point(xs, vs, stop_speed: float = 0.3) -> float | None:
  """First planned position where the model's velocity drops to ~0 (it plans to stop there)."""
  for x, v in zip(xs, vs, strict=False):
    if v < stop_speed and x > 1.0:
      return float(x)
  return None


def lead_color_level(d_rel: float, v_ego: float, v_rel: float) -> int:
  """0 = relaxed, 1 = closing, 2 = close/urgent (time-to-contact or headway based)."""
  headway = d_rel / max(v_ego, 1.0)
  ttc = d_rel / -v_rel if v_rel < -0.5 else math.inf
  if headway < 0.8 or ttc < 3.0:
    return 2
  if headway < 1.4 or ttc < 6.0:
    return 1
  return 0


# ---- Tesla-style styling helpers ----------------------------------------------

RGB = tuple[int, int, int]
Point = tuple[float, float]
Quad = tuple[Point, Point, Point, Point]

TESLA_BLUE: RGB = (62, 130, 247)
TESLA_BLUE_CORE: RGB = (150, 192, 255)
PATH_GREY: RGB = (150, 155, 162)
PATH_GREY_CORE: RGB = (205, 209, 214)
WHITE: RGB = (255, 255, 255)


def mix_rgb(a: RGB, b: RGB, t: float) -> RGB:
  """Linear blend from a (t=0) to b (t=1), clamped."""
  t = min(max(t, 0.0), 1.0)
  return (int(round(a[0] + (b[0] - a[0]) * t)), int(round(a[1] + (b[1] - a[1]) * t)), int(round(a[2] + (b[2] - a[2]) * t)))


def shade_rgb(c: RGB, factor: float) -> RGB:
  """Darken (factor < 1) by scaling, or lighten (factor > 1) by blending toward white."""
  if factor <= 1.0:
    f = max(factor, 0.0)
    return (int(c[0] * f), int(c[1] * f), int(c[2] * f))
  return mix_rgb(c, WHITE, factor - 1.0)


def path_palette(status: RGB, disengaged: RGB, engaged: RGB) -> tuple[RGB, RGB]:
  """(glow, core) colours of the planned-path ribbon.

  Disengaged: grey. Engaged: Tesla blue. Any other state (experimental, override,
  always-on lateral, traffic mode, ...) keeps the blue glow but tints the core with
  the status hue so the mode stays readable at a glance.
  """
  if tuple(status) == tuple(disengaged):
    return PATH_GREY, PATH_GREY_CORE
  if tuple(status) == tuple(engaged):
    return TESLA_BLUE, TESLA_BLUE_CORE
  return TESLA_BLUE, mix_rgb(tuple(status), WHITE, 0.25)


def raylib_triangle(a: Point, b: Point, c: Point) -> tuple[Point, Point, Point]:
  """Order a screen-space triangle for rl.draw_triangle (counter-clockwise as seen on a y-down screen)."""
  cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
  return (a, b, c) if cross <= 0.0 else (a, c, b)


def quad_triangles(q: Quad) -> tuple[tuple[Point, Point, Point], tuple[Point, Point, Point]]:
  """Split a convex quad (corners in order around the edge) into two raylib-ordered triangles."""
  return raylib_triangle(q[0], q[1], q[2]), raylib_triangle(q[0], q[2], q[3])


def convex_hull(points) -> list[Point]:
  """Andrew's monotone chain; returns the hull in order (used for the lead highlight outline)."""
  pts = sorted(set(points))
  if len(pts) <= 2:
    return pts

  def cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

  lower: list[Point] = []
  for p in pts:
    while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
      lower.pop()
    lower.append(p)
  upper: list[Point] = []
  for p in reversed(pts):
    while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
      upper.pop()
    upper.append(p)
  return lower[:-1] + upper[:-1]


def octagon_points(cx: float, cy: float, r: float) -> list[Point]:
  """Stop-sign octagon (flat top), corners in order."""
  return [(cx + r * math.cos(math.radians(22.5 + 45.0 * i)), cy + r * math.sin(math.radians(22.5 + 45.0 * i))) for i in range(8)]


# Car model proportions, metres above the ground.
CAR_BODY_BOTTOM = 0.30
CAR_BELT_FRACTION = 0.62  # beltline (top of the lower body) as a fraction of the roof height


@dataclass
class CarModel:
  """Screen-space faces of a simple two-box car seen by the chase camera.

  Quads list their corners in order around the edge. Draw in field order
  (shadow first, tail lights last): that is back-to-front for this camera.
  """
  shadow: Quad
  wheel_left: Quad
  wheel_right: Quad
  side: Quad | None
  deck: Quad
  cabin_side: Quad | None
  rear_glass: Quad
  roof: Quad
  rear: Quad
  tail_left: Quad
  tail_right: Quad
  silhouette: list[Point]
  top_y: float
  center_x: float


def _face_point(bl: Point, br: Point, tl: Point, u: float, v: float) -> Point:
  # Points of one face share a depth, so the projection is affine across it and this is exact.
  return (bl[0] + u * (br[0] - bl[0]) + v * (tl[0] - bl[0]), bl[1] + u * (br[1] - bl[1]) + v * (tl[1] - bl[1]))


def _face_quad(bl: Point, br: Point, tl: Point, u0: float, u1: float, v0: float, v1: float) -> Quad:
  return (_face_point(bl, br, tl, u0, v0), _face_point(bl, br, tl, u0, v1),
          _face_point(bl, br, tl, u1, v1), _face_point(bl, br, tl, u1, v0))


def car_model(proj: SceneProjection, d_rel: float, y_right: float, length: float = 4.6,
              width: float = 1.9, height: float = 1.5) -> CarModel | None:
  """3D-looking car whose rear bumper is d_rel ahead and centre y_right to the right, or None if off scene."""
  if d_rel < -CAM_BACK + 1.0 or d_rel > MAX_SCENE_DISTANCE:
    return None
  p = proj.project3
  hw = width / 2.0
  x0, x1 = d_rel, d_rel + length
  yl, yr = y_right - hw, y_right + hw
  zb, zm, zt = CAR_BODY_BOTTOM, height * CAR_BELT_FRACTION, height

  # Lower body.
  rbl, rbr, rtl, rtr = p(x0, yl, zb), p(x0, yr, zb), p(x0, yl, zm), p(x0, yr, zm)
  ftl, ftr = p(x1, yl, zm), p(x1, yr, zm)
  rear = (rbl, rtl, rtr, rbr)
  deck = (rtl, ftl, ftr, rtr)
  side = None
  if yl > 0.05:      # car is to the right: its left flank faces the camera
    side = (rbl, rtl, ftl, p(x1, yl, zb))
  elif yr < -0.05:   # car is to the left: its right flank faces the camera
    side = (rbr, rtr, ftr, p(x1, yr, zb))

  # Cabin: sloped rear window, roof, and the visible side window band.
  inset = width * 0.09
  cyl, cyr = yl + inset, yr - inset
  roof_inset = 0.10
  xb, xt, xft, xfb = x0 + 0.20 * length, x0 + 0.34 * length, x0 + 0.68 * length, x0 + 0.80 * length
  gbl, gbr = p(xb, cyl, zm), p(xb, cyr, zm)
  gtl, gtr = p(xt, cyl + roof_inset, zt), p(xt, cyr - roof_inset, zt)
  rfl, rfr = p(xft, cyl + roof_inset, zt), p(xft, cyr - roof_inset, zt)
  rear_glass = (gbl, gtl, gtr, gbr)
  roof = (gtl, rfl, rfr, gtr)
  cabin_side = None
  if yl > 0.05:
    cabin_side = (gbl, gtl, rfl, p(xfb, cyl, zm))
  elif yr < -0.05:
    cabin_side = (gbr, gtr, rfr, p(xfb, cyr, zm))

  # Soft ground shadow, a touch larger than the car and offset to one side.
  s_off = 0.15
  shadow = (p(x0 - 0.35, yl - 0.25 + s_off, 0.0), p(x1 + 0.25, yl - 0.25 + s_off, 0.0),
            p(x1 + 0.25, yr + 0.25 + s_off, 0.0), p(x0 - 0.35, yr + 0.25 + s_off, 0.0))

  # Details on the rear face (same depth, so interpolate in screen space).
  v_ground = -zb / max(zm - zb, 1e-3)
  tail_left = _face_quad(rbl, rbr, rtl, 0.02, 0.24, 0.60, 0.90)
  tail_right = _face_quad(rbl, rbr, rtl, 0.76, 0.98, 0.60, 0.90)
  wheel_left = _face_quad(rbl, rbr, rtl, 0.04, 0.22, v_ground, 0.05)
  wheel_right = _face_quad(rbl, rbr, rtl, 0.78, 0.96, v_ground, 0.05)

  outline_pts = [rbl, rbr, rtl, rtr, ftl, ftr, gtl, gtr, rfl, rfr]
  if side is not None:
    outline_pts.append(side[3])
  silhouette = convex_hull(outline_pts)
  top_y = min(pt[1] for pt in silhouette)
  return CarModel(shadow, wheel_left, wheel_right, side, deck, cabin_side, rear_glass, roof, rear,
                  tail_left, tail_right, silhouette, top_y, (rtl[0] + rtr[0]) / 2.0)


def is_braking(a_rel: float, a_lead: float, threshold: float = -1.0) -> bool:
  """Brake lights on when the vehicle (or its gap to us) is decelerating hard. NaN never brakes."""
  return a_rel < threshold or a_lead < threshold


def smoothing_alpha(dt: float, tau: float) -> float:
  """First-order low-pass gain for one step of dt seconds (same form as FirstOrderFilter)."""
  if dt <= 0.0:
    return 0.0
  return dt / (max(tau, 0.0) + dt)


def smooth_series(prev, new, alpha: float) -> list[float]:
  """Blend a model line toward its new value; restarts when the length changes."""
  if prev is None or len(prev) != len(new) or alpha >= 1.0:
    return list(new)
  return [p + alpha * (n - p) for p, n in zip(prev, new, strict=True)]


class TrackSmoother:
  """Exponential smoothing of (d, y) per key so vehicles glide between radar updates.

  Snaps instead of sliding when a key reappears after max_age or jumps implausibly far
  (a new object took over the id), and forgets keys not seen for max_age.
  """

  def __init__(self, tau: float = 0.15, max_age: float = 0.5, snap_d: float = 8.0, snap_y: float = 2.5):
    self.tau = tau
    self.max_age = max_age
    self.snap_d = snap_d
    self.snap_y = snap_y
    self._state: dict = {}

  def update(self, key, d: float, y: float, now: float) -> tuple[float, float]:
    s = self._state.get(key)
    if s is None or now - s[2] > self.max_age or abs(d - s[0]) > self.snap_d or abs(y - s[1]) > self.snap_y:
      nd, ny = d, y
    else:
      a = smoothing_alpha(now - s[2], self.tau)
      nd, ny = s[0] + a * (d - s[0]), s[1] + a * (y - s[1])
    self._state[key] = (nd, ny, now)
    return nd, ny

  def prune(self, now: float) -> None:
    stale = [k for k, s in self._state.items() if now - s[2] > self.max_age]
    for k in stale:
      del self._state[k]

  def __len__(self) -> int:
    return len(self._state)


def nearest_tracks(tracks, exclude_ids, max_count: int = 12, max_distance: float = 90.0,
                   max_lateral: float = 12.0) -> list[tuple]:
  """Nearest radar tracks as (id, dRel, yRel), skipping excluded ids (the leads) and far clutter."""
  kept = [t for t in tracks
          if t[0] not in exclude_ids and 0.0 < t[1] < max_distance and abs(t[2]) <= max_lateral]
  kept.sort(key=lambda t: t[1])
  return kept[:max_count]


def dash_intervals(phase: float, start: float, end: float, on: float = 3.0, off: float = 9.0) -> list[tuple[float, float]]:
  """Painted-dash spans (x0, x1) within [start, end]. Increasing phase (distance driven) slides them toward the car."""
  period = on + off
  if period <= 0.0 or end <= start:
    return []
  offset = -(phase % period)
  k = math.floor((start - offset) / period) - 1
  spans: list[tuple[float, float]] = []
  while True:
    a = offset + k * period
    if a >= end:
      break
    b = a + on
    if b > start:
      spans.append((max(a, start), min(b, end)))
    k += 1
  return spans


def lead_label(d_rel: float, v_rel: float, is_metric: bool) -> str:
  """'42 m  -8' (km/h) or '138 ft  -5' (mph); relative speed only when it matters."""
  if is_metric:
    label = f"{d_rel:.0f} m"
    speed = v_rel * 3.6
  else:
    label = f"{d_rel * 3.28084:.0f} ft"
    speed = v_rel * 2.23694
  if abs(v_rel) > 0.5:
    label += f"  {speed:+.0f}"
  return label


def stop_banner_text(red_light: bool, stop_sign: bool) -> str:
  if red_light:
    return "Stopping for red light"
  if stop_sign:
    return "Stopping for stop sign"
  return "Stopping"


# ---- Enhanced Stop cue ----------------------------------------------------------

# Mirrors STOP_KIND_* in starpilot/longitudinal/enhanced_stop.py (published as
# starpilotLongitudinalPlan.stopKind); kept here so the UI does not import the planner.
STOP_KIND_NONE, STOP_KIND_LIGHT, STOP_KIND_SIGN, STOP_KIND_OTHER = range(4)
ROADSIDE_OFFSET_M = 4.2      # sign beside the path when no right road edge is known
ROADSIDE_EDGE_GAP_M = 1.2    # sign this far outside the right road edge
ROADSIDE_MIN_OFFSET_M = 2.6  # never inside our own lane
SIGN_MIN_X = 3.0             # keep the icon in front of the ego car


@dataclass(frozen=True)
class StopCue:
  kind: int                # STOP_KIND_LIGHT / SIGN / OTHER
  distance: float | None   # where to draw the stop bar (m ahead), None when unknown or off the scene
  banner: str

  @property
  def red_light(self) -> bool:
    return self.kind == STOP_KIND_LIGHT

  @property
  def stop_sign(self) -> bool:
    return self.kind == STOP_KIND_SIGN


def stop_cue(stop_kind: int, stop_distance_m: float, forcing: bool, model_stop_x: float | None,
             max_distance: float = MAX_SCENE_DISTANCE) -> StopCue | None:
  """What the scene should show for Enhanced Stop, from starpilotLongitudinalPlan display fields.

  stop_kind != NONE shows a cue (a light approach included, before any forcing). A planner
  that predates stopKind still forces stops, so forcing alone shows a generic "Stopping"
  cue; an unknown non-zero kind is generic too. The bar sits at stopDistanceM when the
  planner gives one, else at the model's planned stop point.
  """
  try:
    kind = int(stop_kind)
  except (TypeError, ValueError):
    kind = STOP_KIND_NONE
  if kind not in (STOP_KIND_LIGHT, STOP_KIND_SIGN, STOP_KIND_OTHER):
    kind = STOP_KIND_OTHER if kind != STOP_KIND_NONE or forcing else STOP_KIND_NONE
  if kind == STOP_KIND_NONE:
    return None

  try:
    planned = float(stop_distance_m)
  except (TypeError, ValueError):
    planned = 0.0
  if math.isfinite(planned) and planned > 0.0:
    distance: float | None = planned
  elif model_stop_x is not None and math.isfinite(model_stop_x) and model_stop_x > 0.0:
    distance = float(model_stop_x)
  else:
    distance = None
  if distance is not None and distance > max_distance:
    distance = None
  return StopCue(kind, distance, stop_banner_text(kind == STOP_KIND_LIGHT, kind == STOP_KIND_SIGN))


def roadside_lateral(path_y: float, right_edge_y: float | None) -> float:
  """Lateral position (m, right positive) for a roadside sign: just outside the right road edge."""
  if right_edge_y is not None and math.isfinite(right_edge_y):
    y = right_edge_y + ROADSIDE_EDGE_GAP_M
  else:
    y = path_y + ROADSIDE_OFFSET_M
  return max(y, path_y + ROADSIDE_MIN_OFFSET_M)


def roadside_post(proj: SceneProjection, d: float, y: float, height: float,
                  min_px_per_m: float = 6.0) -> tuple[Point, Point, float]:
  """(pole base, pole top, pixels per metre) for a post standing d ahead at lateral y.

  The scale is floored so a distant sign stays readable instead of shrinking to a dot.
  """
  x = max(d, SIGN_MIN_X)
  return proj.project3(x, y, 0.0), proj.project3(x, y, height), max(proj.scale_at(x), min_px_per_m)

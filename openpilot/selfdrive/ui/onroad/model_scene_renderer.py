"""Bird's-eye "Model" onroad view, styled after Tesla's driving visualization.

Replaces the camera picture with a 3D chase-camera scene drawn only from what the
driving model and radar output: a soft grey world, the road surface with white lane
lines (dashed, faded by confidence) and subtle edges, the planned path as a glowing
blue ribbon, shaded car models for the ego car, the lead (highlighted), the second
lead, qualified adjacent-lane cars and nearby radar tracks, an Enhanced Stop cue (stop
bar, roadside traffic light or stop sign, and banner), blind spots, blinkers, lane-change intent
and, when parked or creeping, the factory parking sensors.

Read-only: it only consumes published messages and never feeds back into control.
"""
import time

import numpy as np
from openpilot.starpilot.ui.raylib import rl
from openpilot.cereal import log, messaging

from openpilot.selfdrive.ui.onroad.model_scene_geometry import (
  MAX_SCENE_DISTANCE,
  STOP_KIND_LIGHT,
  STOP_KIND_SIGN,
  TESLA_BLUE,
  CarModel,
  SceneProjection,
  TrackSmoother,
  car_model,
  dash_intervals,
  interp_lateral,
  is_braking,
  lane_line_alpha,
  lead_color_level,
  lead_label,
  mix_rgb,
  model_stop_point,
  nearest_tracks,
  octagon_points,
  path_palette,
  pixel_scale,
  quad_triangles,
  raylib_triangle,
  road_edge_alpha,
  roadside_lateral,
  roadside_post,
  shade_rgb,
  smooth_series,
  stop_cue,
)
from openpilot.selfdrive.ui.onroad.model_scene_messages import IdleSubMaster
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.shader_polygon import Gradient, draw_polygon
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

# ---- palette ---------------------------------------------------------------
# Medium/light grey world. Kept a little darker than Tesla's daytime look so the white
# HUD text (speed, alerts) drawn on top stays legible; a scrim darkens the top further.
SKY_TOP = rl.Color(96, 101, 109, 255)
SKY_BOTTOM = rl.Color(156, 161, 168, 255)
GROUND_FAR = rl.Color(142, 147, 154, 255)
GROUND_NEAR = rl.Color(118, 123, 130, 255)
ROAD_FILL = rl.Color(86, 91, 99, 235)
TOP_SCRIM = rl.Color(0, 0, 0, 70)
TOP_SCRIM_CLEAR = rl.Color(0, 0, 0, 0)
LANE_RGB = (248, 249, 251)
EDGE_RGB = (222, 226, 232)
BLINKER_COLOR = rl.Color(255, 176, 0, 255)
BLINKER_GLOW = rl.Color(255, 176, 0, 70)
BLINDSPOT_FILL = rl.Color(232, 52, 44, 105)
BLINDSPOT_EDGE = rl.Color(255, 70, 60, 220)
STOP_COLOR = rl.Color(226, 36, 48, 255)
STOP_BAR = rl.Color(226, 36, 48, 230)
SIGN_WHITE = rl.Color(246, 246, 246, 255)
SIGN_POLE = rl.Color(70, 74, 80, 255)
LIGHT_HOUSING = rl.Color(28, 30, 34, 255)
LAMP_RED = rl.Color(255, 52, 44, 255)
LAMP_RED_GLOW = rl.Color(255, 52, 44, 80)
LAMP_OFF = rl.Color(64, 66, 70, 255)
LABEL_BG = rl.Color(24, 27, 32, 190)
BANNER_BG = rl.Color(24, 27, 32, 215)
GLASS = rl.Color(36, 42, 52, 255)
GLASS_SHEEN = rl.Color(70, 82, 100, 255)
SHADOW = rl.Color(20, 22, 26, 70)
TIRE = rl.Color(22, 24, 28, 255)
TAIL_DIM = rl.Color(150, 26, 30, 255)
TAIL_BRAKE = rl.Color(255, 40, 40, 255)
TAIL_GLOW = rl.Color(255, 40, 40, 90)

EGO_RGB = (236, 238, 241)
OTHER_RGB = (176, 181, 188)
TRACK_RGB = (160, 165, 172)
LEAD_HIGHLIGHT = (TESLA_BLUE, (255, 190, 40), (255, 66, 56))  # by lead_color_level
PARKING_COLORS = (rl.Color(0, 0, 0, 0), rl.Color(80, 220, 120, 210), rl.Color(255, 205, 40, 225), rl.Color(255, 60, 60, 240))

PATH_GLOW_HALF_WIDTH = 1.15
PATH_CORE_HALF_WIDTH = 0.30
LANE_HALF_WIDTH = 0.08
EDGE_HALF_WIDTH = 0.06
DASH_ON, DASH_OFF = 3.0, 9.0
PARKING_MAX_SPEED = 3.0
TRACK_MAX_DISTANCE = 90.0
TRACK_MAX_COUNT = 12
EGO_LENGTH, EGO_WIDTH = 4.8, 2.0
MODEL_SMOOTHING = 0.5        # per model update (20 Hz) blend toward the new lines
NO_REL_ACCEL = float("nan")  # radarState no longer carries aRel; brake lights follow aLeadK alone
LEAD_TAU, TRACK_TAU = 0.12, 0.2
FOG_START, FOG_RANGE, FOG_MAX = 35.0, 85.0, 0.55
FOG_STEPS = 6

# Status hues for the path ribbon (same values as the onroad border colours).
DISENGAGED_RGB = (18, 40, 57)
ENGAGED_RGB = (22, 127, 64)
OVERRIDE_RGB = (137, 146, 141)
EXPERIMENTAL_RGB = (218, 111, 37)
# Services the shared UI SubMaster does not carry; polled only while this view is drawn.
SCENE_SERVICES = ("starpilotRadarState", "radarTracks")
SIGN_POLE_HEIGHT = 2.6       # m, stop sign centre
LIGHT_POLE_HEIGHT = 3.2      # m, traffic light housing bottom


def status_rgb(status, experimental: bool):
  if status == UIStatus.OVERRIDE:
    return OVERRIDE_RGB
  if status == UIStatus.ENGAGED:
    return EXPERIMENTAL_RGB if experimental else ENGAGED_RGB
  return DISENGAGED_RGB


def force_stop_active(plan) -> bool:
  return bool(plan.forceStopBraking or plan.forceStopHolding)


def _with_alpha(color: rl.Color, alpha: int) -> rl.Color:
  return rl.Color(color.r, color.g, color.b, max(0, min(255, int(alpha))))


def _rgba(rgb, alpha: int = 255) -> rl.Color:
  return rl.Color(rgb[0], rgb[1], rgb[2], max(0, min(255, int(alpha))))


class _CarPalette:
  __slots__ = ("body", "deck", "side", "roof", "rear")

  def __init__(self, rgb):
    self.deck = _rgba(rgb)
    self.body = _rgba(shade_rgb(rgb, 0.86))
    self.side = _rgba(shade_rgb(rgb, 0.70))
    self.rear = _rgba(shade_rgb(rgb, 0.62))
    self.roof = _rgba(shade_rgb(rgb, 1.25))


def _v(p) -> rl.Vector2:
  return rl.Vector2(p[0], p[1])


def _fill_quad(q, color: rl.Color):
  (a, b, c), (d, e, f) = quad_triangles(q)
  rl.draw_triangle(_v(a), _v(b), _v(c), color)
  rl.draw_triangle(_v(d), _v(e), _v(f), color)


class ModelSceneRenderer(Widget):
  def __init__(self):
    super().__init__()
    self._font = gui_app.font(FontWeight.BOLD)
    self._font_normal = gui_app.font(FontWeight.NORMAL)
    self._proj = SceneProjection(0, 0, 1, 1)
    self._px = 1.0  # fixed pixel sizes (text, strokes, dots) are tuned for the comma 4; scaled up on taller screens

    self._path_x: list[float] = []
    self._path_y: list[float] = []
    self._path_v: list[float] = []
    self._lanes: list[tuple[list[float], list[float]]] = []
    self._lane_probs: list[float] = []
    self._edges: list[tuple[list[float], list[float]]] = []
    self._edge_stds: list[float] = []

    self._lead_smoother = TrackSmoother(tau=LEAD_TAU)
    self._track_smoother = TrackSmoother(tau=TRACK_TAU)
    self._palettes: dict = {}
    self._last_t: float | None = None
    self._odometer = 0.0
    # Released by a per-frame tick once the scene has not been drawn for a while.
    self._scene_subs = IdleSubMaster(SCENE_SERVICES, messaging.SubMaster, clock=time.monotonic,
                                     on_acquire=lambda: gui_app.add_nav_stack_tick(self._release_idle_messages))

  def _scene_messages(self):
    sm = self._scene_subs.get()
    sm.update(0)
    return sm

  def _release_idle_messages(self):
    # Runs every frame (also while another view is shown); stays registered, as removing a
    # tick from inside the tick loop would skip the next one.
    self._scene_subs.release_if_idle()

  @staticmethod
  def _fresh(sm, service: str) -> bool:
    return sm.recv_frame[service] >= ui_state.started_frame and sm.valid.get(service, False)

  # ---- data ---------------------------------------------------------------

  def _update_model(self, model):
    # Light smoothing of the lateral offsets keeps the lines from shimmering between frames.
    xs = list(model.position.x)
    restart = len(xs) != len(self._path_x)
    alpha = 1.0 if restart else MODEL_SMOOTHING
    self._path_x = xs
    self._path_y = smooth_series(None if restart else self._path_y, list(model.position.y), alpha)
    self._path_v = list(model.velocity.x)

    lanes = []
    for i, line in enumerate(list(model.laneLines)[:4]):
      prev = self._lanes[i][1] if i < len(self._lanes) and not restart else None
      lanes.append((list(line.x), smooth_series(prev, list(line.y), alpha)))
    self._lanes = lanes
    self._lane_probs = list(model.laneLineProbs)[:4]

    edges = []
    for i, edge in enumerate(list(model.roadEdges)[:2]):
      prev = self._edges[i][1] if i < len(self._edges) and not restart else None
      edges.append((list(edge.x), smooth_series(prev, list(edge.y), alpha)))
    self._edges = edges
    self._edge_stds = list(model.roadEdgeStds)[:2]

  def _lateral_on_path(self, x: float) -> float:
    return interp_lateral(self._path_x, self._path_y, x)

  def _palette(self, rgb, fog: float = 0.0) -> _CarPalette:
    # Quantised fog keeps the cache small: distant cars fade toward the horizon haze.
    step = int(min(max(fog, 0.0), FOG_MAX) * FOG_STEPS / FOG_MAX + 0.5) if fog > 0.0 else 0
    key = (rgb, step)
    pal = self._palettes.get(key)
    if pal is None:
      fogged = mix_rgb(rgb, (GROUND_FAR.r, GROUND_FAR.g, GROUND_FAR.b), step * FOG_MAX / FOG_STEPS)
      pal = _CarPalette(fogged)
      self._palettes[key] = pal
    return pal

  @staticmethod
  def _fog(d: float) -> float:
    return min(max((d - FOG_START) / FOG_RANGE, 0.0), FOG_MAX)

  # ---- render -------------------------------------------------------------

  def _render(self, rect: rl.Rectangle):
    sm = ui_state.sm
    scene_sm = self._scene_messages()
    now = rl.get_time()
    dt = 0.0 if self._last_t is None else min(max(now - self._last_t, 0.0), 0.25)
    self._last_t = now

    self._proj = SceneProjection(rect.x, rect.y, rect.width, rect.height)
    self._px = pixel_scale(rect.height)
    self._draw_background(rect)

    model_ready = sm.recv_frame["modelV2"] >= ui_state.started_frame and len(sm["modelV2"].position.x) > 0
    if model_ready and (sm.updated["modelV2"] or not self._path_x):
      self._update_model(sm["modelV2"])

    car_state = sm["carState"] if sm.valid.get("carState", False) else None
    v_ego = max(car_state.vEgo, 0.0) if car_state is not None else 0.0
    self._odometer = (self._odometer + v_ego * dt) % ((DASH_ON + DASH_OFF) * 100.0)
    radar_state = sm["radarState"] if sm.valid.get("radarState", False) else None
    lead_one = radar_state.leadOne if radar_state is not None and radar_state.leadOne.present else None
    lead_one_pos = self._lead_smoother.update(("lead", 0), lead_one.dRel, -lead_one.yRel, now) if lead_one is not None else None

    stop = None
    if model_ready:
      self._draw_road_surface(rect)
      self._draw_lines(rect)
      if car_state is not None:
        self._draw_blindspots(rect, car_state)
      self._draw_path(rect, lead_one_pos)
      stop = self._draw_stop_cue(rect, sm)
      self._draw_lane_change_intent(sm)
    self._draw_top_scrim(rect)

    self._draw_vehicles(scene_sm, radar_state, lead_one_pos, v_ego, now)
    self._draw_ego(car_state)
    self._draw_parking_sensors(sm, v_ego)
    if stop is not None:
      self._draw_stop_banner(rect, stop)

    self._lead_smoother.prune(now)
    self._track_smoother.prune(now)

  def _draw_background(self, rect: rl.Rectangle):
    horizon = int(self._proj.horizon_y)
    x, w = int(rect.x), int(rect.width)
    bottom = int(rect.y + rect.height)
    rl.draw_rectangle_gradient_v(x, int(rect.y), w, max(horizon - int(rect.y), 1), SKY_TOP, SKY_BOTTOM)
    rl.draw_rectangle_gradient_v(x, horizon, w, max(bottom - horizon, 1), GROUND_FAR, GROUND_NEAR)

  @staticmethod
  def _draw_top_scrim(rect: rl.Rectangle):
    # Darken the top of the scene so the white HUD speed/alerts drawn over it stay readable.
    rl.draw_rectangle_gradient_v(int(rect.x), int(rect.y), int(rect.width), int(rect.height * 0.42), TOP_SCRIM, TOP_SCRIM_CLEAR)

  def _ribbon(self, xs, ys, half_width, max_x=MAX_SCENE_DISTANCE, min_x=0.0):
    pts = self._proj.project_ribbon(xs, ys, half_width, max_x, min_x)
    return np.array(pts, dtype=np.float32) if pts else None

  def _draw_road_surface(self, rect: rl.Rectangle):
    if len(self._edges) < 2:
      return
    (lx, ly), (rx, ry) = self._edges
    left, right = [], []
    for x, y in zip(lx, ly, strict=False):
      if 0.0 <= x <= MAX_SCENE_DISTANCE:
        left.append(self._proj.project(x, y))
    for x, y in zip(rx, ry, strict=False):
      if 0.0 <= x <= MAX_SCENE_DISTANCE:
        right.append(self._proj.project(x, y))
    n = min(len(left), len(right))
    if n >= 2:
      draw_polygon(rect, np.array(left[:n] + right[:n][::-1], dtype=np.float32), color=ROAD_FILL)

  def _draw_lines(self, rect: rl.Rectangle):
    # Road edges: thin, soft and solid.
    for i, (xs, ys) in enumerate(self._edges):
      std = self._edge_stds[i] if i < len(self._edge_stds) else 1.0
      alpha = road_edge_alpha(std) * 0.6
      if alpha < 8 or (poly := self._ribbon(xs, ys, EDGE_HALF_WIDTH)) is None:
        continue
      draw_polygon(rect, poly, color=_rgba(EDGE_RGB, alpha))

    # Lane lines: crisp white dashes that scroll with the distance driven.
    proj = self._proj
    for i, (xs, ys) in enumerate(self._lanes):
      prob = self._lane_probs[i] if i < len(self._lane_probs) else 0.0
      alpha = lane_line_alpha(prob)
      if alpha < 8 or len(xs) < 2:
        continue
      color = _rgba(LANE_RGB, alpha)
      end = min(xs[-1], MAX_SCENE_DISTANCE)
      for x0, x1 in dash_intervals(self._odometer, max(xs[0], 0.0), end, DASH_ON, DASH_OFF):
        y0, y1 = interp_lateral(xs, ys, x0), interp_lateral(xs, ys, x1)
        _fill_quad((proj.project(x0, y0 - LANE_HALF_WIDTH), proj.project(x1, y1 - LANE_HALF_WIDTH),
                    proj.project(x1, y1 + LANE_HALF_WIDTH), proj.project(x0, y0 + LANE_HALF_WIDTH)), color)

  def _draw_path(self, rect: rl.Rectangle, lead_pos):
    max_x = MAX_SCENE_DISTANCE
    if lead_pos is not None:
      max_x = max(lead_pos[0] - 1.0, 2.0)
    experimental = bool(ui_state.sm["selfdriveState"].experimentalMode)
    glow_rgb, core_rgb = path_palette(status_rgb(ui_state.status, experimental), DISENGAGED_RGB, ENGAGED_RGB)
    horizon_frac = (self._proj.horizon_y - rect.y) / max(rect.height, 1.0)
    # Colours list far (top) first: the gradient runs from `end` (horizon) to `start` (bottom).
    glow = self._ribbon(self._path_x, self._path_y, PATH_GLOW_HALF_WIDTH, max_x)
    if glow is not None:
      draw_polygon(rect, glow, gradient=Gradient(start=(0.0, 1.0), end=(0.0, horizon_frac),
                                                 colors=[_rgba(glow_rgb, 10), _rgba(glow_rgb, 95)], stops=[0.0, 1.0]))
    core = self._ribbon(self._path_x, self._path_y, PATH_CORE_HALF_WIDTH, max_x)
    if core is not None:
      draw_polygon(rect, core, gradient=Gradient(start=(0.0, 1.0), end=(0.0, horizon_frac),
                                                 colors=[_rgba(core_rgb, 40), _rgba(core_rgb, 215)], stops=[0.0, 1.0]))

  def _draw_stop_cue(self, rect: rl.Rectangle, sm) -> str | None:
    """Enhanced Stop cue: stop bar, a roadside traffic light / stop sign, and the banner text.

    Shown whenever the plan publishes a stop kind (a light approach included) or forces a
    stop. The bar sits at the planner's stop distance, falling back to the model's planned
    stop point. Returns the banner text, or None when there is nothing to show.
    """
    if not self._fresh(sm, "starpilotLongitudinalPlan"):
      return None
    plan = sm["starpilotLongitudinalPlan"]
    cue = stop_cue(plan.stopKind, plan.stopDistanceM, force_stop_active(plan), model_stop_point(self._path_x, self._path_v))
    if cue is None:
      return None
    if cue.distance is not None:
      d = cue.distance
      y = self._lateral_on_path(d)
      poly = self._ribbon([d, d + 0.5], [y, y], 1.9, d + 1.0)
      if poly is not None:
        draw_polygon(rect, poly, color=STOP_BAR)
      if cue.kind in (STOP_KIND_LIGHT, STOP_KIND_SIGN):
        edge_y = None
        if len(self._edges) >= 2:
          edge_x, edge_ys = self._edges[1]
          edge_y = interp_lateral(edge_x, edge_ys, d) if edge_x else None
        side_y = roadside_lateral(y, edge_y)
        if cue.kind == STOP_KIND_LIGHT:
          self._draw_traffic_light(d, side_y)
        else:
          self._draw_stop_sign(d, side_y)
    return cue.banner

  def _draw_pole(self, base, top, px_per_m: float):
    rl.draw_line_ex(_v(base), _v(top), max(0.10 * px_per_m, 1.5), SIGN_POLE)

  def _draw_traffic_light(self, d: float, y: float):
    base, top, s = roadside_post(self._proj, d, y, LIGHT_POLE_HEIGHT)
    self._draw_pole(base, top, s)
    w, h = 0.45 * s, 1.2 * s
    housing = rl.Rectangle(top[0] - w / 2, top[1] - h, w, h)
    rl.draw_rectangle_rounded(housing, 0.35, 6, LIGHT_HOUSING)
    r = max(0.16 * s, 1.5)
    for i, color in enumerate((LAMP_RED, LAMP_OFF, LAMP_OFF)):
      cy = housing.y + h * (i + 0.5) / 3.0
      if i == 0:
        rl.draw_circle(int(top[0]), int(cy), r * 2.0, LAMP_RED_GLOW)
      rl.draw_circle(int(top[0]), int(cy), r, color)

  def _draw_stop_sign(self, d: float, y: float):
    base, top, s = roadside_post(self._proj, d, y, SIGN_POLE_HEIGHT)
    self._draw_pole(base, top, s)
    radius = max(0.45 * s, 4.0)
    for r, color in ((radius, SIGN_WHITE), (radius * 0.84, STOP_COLOR)):
      pts = octagon_points(top[0], top[1], r)
      for i in range(len(pts)):
        a, b, c = raylib_triangle(top, pts[i], pts[(i + 1) % len(pts)])
        rl.draw_triangle(_v(a), _v(b), _v(c), color)
    size = int(radius * 0.62)
    if size >= 8:
      tw = measure_text_cached(self._font, "STOP", size)
      rl.draw_text_ex(self._font, "STOP", rl.Vector2(top[0] - tw.x / 2, top[1] - tw.y / 2), size, 0, SIGN_WHITE)

  def _draw_stop_banner(self, rect: rl.Rectangle, text: str):
    # Compact pill at the top centre: clear of the HUD speed (top-left) and the alerts.
    px = self._px
    size = round(15 * px)
    tw = measure_text_cached(self._font, text, size)
    dot = 5 * px
    pad = 7 * px
    gap = 6 * px
    w = tw.x + 2 * pad + 2 * dot + gap
    box = rl.Rectangle(rect.x + rect.width / 2 - w / 2, rect.y + 6 * px, w, tw.y + 8 * px)
    rl.draw_rectangle_rounded(box, 0.5, 8, BANNER_BG)
    rl.draw_circle(int(box.x + pad + dot), int(box.y + box.height / 2), dot, STOP_COLOR)
    rl.draw_text_ex(self._font, text, rl.Vector2(box.x + pad + 2 * dot + gap, box.y + 4 * px), size, 0, rl.WHITE)

  def _draw_lane_change_intent(self, sm):
    meta = sm["modelV2"].meta
    state = meta.laneChangeState
    if state not in (LaneChangeState.preLaneChange, LaneChangeState.laneChangeStarting):
      return
    direction = meta.laneChangeDirection
    if direction == LaneChangeDirection.left:
      sign = -1.0
    elif direction == LaneChangeDirection.right:
      sign = 1.0
    else:
      return
    color = BLINKER_COLOR if state == LaneChangeState.preLaneChange else _rgba(TESLA_BLUE)
    base_x = 18.0
    y0 = self._lateral_on_path(base_x)
    tail = rl.Vector2(*self._proj.project(base_x, y0 + sign * 0.8))
    head = rl.Vector2(*self._proj.project(base_x + 8.0, y0 + sign * 3.4))
    thick = 5.0 * self._px
    rl.draw_line_ex(tail, head, thick, color)
    wing_a = rl.Vector2(*self._proj.project(base_x + 4.5, y0 + sign * 3.6))
    wing_b = rl.Vector2(*self._proj.project(base_x + 7.0, y0 + sign * 1.6))
    rl.draw_line_ex(head, wing_a, thick, color)
    rl.draw_line_ex(head, wing_b, thick, color)

  def _draw_blindspots(self, rect: rl.Rectangle, car_state):
    # Red lane-wide highlight beside the car, like Tesla's blind-spot warning.
    xs = [-9.0, -5.0, -1.0, 3.0]
    for active, sign in ((car_state.leftBlindspot, -1.0), (car_state.rightBlindspot, 1.0)):
      if not active:
        continue
      poly = self._ribbon(xs, [sign * 3.6] * 4, 1.55, 3.0, min_x=-9.0)
      if poly is not None:
        draw_polygon(rect, poly, color=BLINDSPOT_FILL)
      inner = self._ribbon(xs, [sign * 2.0] * 4, 0.06, 3.0, min_x=-9.0)
      if inner is not None:
        draw_polygon(rect, inner, color=BLINDSPOT_EDGE)

  # ---- vehicles ---------------------------------------------------------------

  def _draw_car(self, car: CarModel, pal: _CarPalette, braking: bool = False, highlight=None):
    if highlight is not None:
      # Tesla-style highlighted lead: a coloured glow on the ground and an outline.
      glow = car.shadow
      cx = sum(p[0] for p in glow) / 4.0
      cy = sum(p[1] for p in glow) / 4.0
      grown = tuple((cx + (p[0] - cx) * 1.25, cy + (p[1] - cy) * 1.4) for p in glow)
      _fill_quad(grown, _rgba(highlight, 90))
    else:
      _fill_quad(car.shadow, SHADOW)
    _fill_quad(car.wheel_left, TIRE)
    _fill_quad(car.wheel_right, TIRE)
    if car.side is not None:
      _fill_quad(car.side, pal.side)
    _fill_quad(car.deck, pal.deck)
    if car.cabin_side is not None:
      _fill_quad(car.cabin_side, GLASS)
    _fill_quad(car.rear_glass, GLASS)
    _fill_quad(car.roof, pal.roof)
    _fill_quad(car.rear, pal.rear)
    if braking:
      for tail in (car.tail_left, car.tail_right):
        cx = sum(p[0] for p in tail) / 4.0
        cy = sum(p[1] for p in tail) / 4.0
        w = abs(tail[2][0] - tail[0][0])
        rl.draw_circle(int(cx), int(cy), max(w * 0.9, 2.0 * self._px), TAIL_GLOW)
    _fill_quad(car.tail_left, TAIL_BRAKE if braking else TAIL_DIM)
    _fill_quad(car.tail_right, TAIL_BRAKE if braking else TAIL_DIM)
    if highlight is not None:
      color = _rgba(highlight, 235)
      sil = car.silhouette
      for i in range(len(sil)):
        rl.draw_line_ex(_v(sil[i]), _v(sil[(i + 1) % len(sil)]), 2.0 * self._px, color)

  def _draw_vehicles(self, sm, radar_state, lead_one_pos, v_ego: float, now: float):
    """Collect every other vehicle, then draw far-to-near so nearer cars overlap farther ones."""
    items = []  # (d, y, rgb, braking, kind, extra)
    exclude: set[int] = set()

    if radar_state is not None:
      for i, lead in enumerate((radar_state.leadOne, radar_state.leadTwo)):
        if not lead.present:
          continue
        exclude.add(int(lead.radarTrackId))
        if i == 0:
          d, y = lead_one_pos
          level = lead_color_level(lead.dRel, v_ego, lead.vRel)
          items.append((d, y, OTHER_RGB, is_braking(NO_REL_ACCEL, lead.aLeadK), "lead", (level, lead)))
        else:
          d, y = self._lead_smoother.update(("lead", 1), lead.dRel, -lead.yRel, now)
          items.append((d, y, OTHER_RGB, is_braking(NO_REL_ACCEL, lead.aLeadK), "car", None))

    if self._fresh(sm, "starpilotRadarState"):
      adjacent = sm["starpilotRadarState"].qualifiedAdjacent
      for key, cand in (("left", adjacent.left), ("right", adjacent.right)):
        if cand.present:
          exclude.add(int(cand.trackId))
          # lateralM is radar yRel (left positive); the scene's y is right positive.
          d, y = self._lead_smoother.update(("adj", key), cand.distanceM, -cand.lateralM, now)
          items.append((d, y, OTHER_RGB, False, "car", None))

    if self._fresh(sm, "radarTracks"):
      raw = ((int(p.trackId), float(p.dRel), float(p.yRel)) for p in sm["radarTracks"].points)
      for tid, d_rel, y_rel in nearest_tracks(raw, exclude, TRACK_MAX_COUNT, TRACK_MAX_DISTANCE):
        d, y = self._track_smoother.update(tid, d_rel, -y_rel, now)
        items.append((d, y, TRACK_RGB, False, "track", None))

    items.sort(key=lambda it: -it[0])
    labels = []
    for d, y, rgb, braking, kind, extra in items:
      if kind == "track":
        car = car_model(self._proj, d, y, length=4.3, width=1.8, height=1.45)
      else:
        car = car_model(self._proj, d, y)
      if car is None:
        continue
      highlight = LEAD_HIGHLIGHT[extra[0]] if kind == "lead" else None
      base = mix_rgb(rgb, highlight, 0.30) if highlight is not None else rgb
      self._draw_car(car, self._palette(base, self._fog(d)), braking, highlight)
      if kind == "lead":
        labels.append((car, extra[1], highlight))

    # Labels last so no car covers them.
    for car, lead, color in labels:
      self._draw_label(car, lead_label(lead.dRel, lead.vRel, ui_state.is_metric), color, round(14 * self._px))

  def _draw_label(self, car: CarModel, text: str, accent, size: int):
    px = self._px
    tw = measure_text_cached(self._font, text, size)
    pad = 4 * px
    box = rl.Rectangle(car.center_x - tw.x / 2 - pad, car.top_y - tw.y - 8 * px, tw.x + 2 * pad, tw.y + 2 * px)
    rl.draw_rectangle_rounded(box, 0.5, 6, LABEL_BG)
    rl.draw_rectangle_rounded_lines_ex(box, 0.5, 6, 1.5 * px, _rgba(accent, 230))
    rl.draw_text_ex(self._font, text, rl.Vector2(box.x + pad, box.y + px), size, 0, rl.WHITE)

  def _draw_ego(self, car_state):
    car = car_model(self._proj, -EGO_LENGTH, 0.0, length=EGO_LENGTH, width=EGO_WIDTH, height=1.65)
    if car is None:
      return
    braking = car_state is not None and (bool(car_state.brakePressed) or car_state.aEgo < -1.0)
    self._draw_car(car, self._palette(EGO_RGB), braking)
    if car_state is None:
      return
    if (int(rl.get_time() * 2.5) % 2) != 0:
      return
    for active, tail in ((car_state.leftBlinker, car.tail_left), (car_state.rightBlinker, car.tail_right)):
      if not active:
        continue
      cx = sum(p[0] for p in tail) / 4.0
      cy = sum(p[1] for p in tail) / 4.0
      w = abs(tail[2][0] - tail[0][0])
      rl.draw_circle(int(cx), int(cy), max(w * 1.4, 6.0 * self._px), BLINKER_GLOW)
      _fill_quad(tail, BLINKER_COLOR)
      # Mirror repeater near the front of the roof on the same side.
      side_pt = car.roof[1] if tail is car.tail_left else car.roof[2]
      rl.draw_circle(int(side_pt[0]), int(side_pt[1]), 3 * self._px, BLINKER_COLOR)

  def _draw_parking_sensors(self, sm, v_ego: float):
    if v_ego > PARKING_MAX_SPEED or not sm.valid.get("starpilotCarState", False):
      return
    cs = sm["starpilotCarState"]
    if not getattr(cs, "parkingSensorsAvailable", False):
      return
    levels = list(cs.parkingSensorLevels)
    if len(levels) < 6:
      return
    # Zones: FL, FC, FR, RL, RC, RR — bands just ahead of / behind the bumpers, on the ground.
    proj = self._proj
    lateral = (-0.75, 0.0, 0.75)
    for row, (x0, x1) in ((0, (0.3, 0.9)), (1, (-EGO_LENGTH - 0.9, -EGO_LENGTH - 0.3))):
      for col in range(3):
        level = levels[row * 3 + col]
        if level <= 0:
          continue
        color = PARKING_COLORS[min(level, 3)]  # higher PAS stage = closer
        y = lateral[col]
        _fill_quad((proj.project(x0, y - 0.32), proj.project(x1, y - 0.32),
                    proj.project(x1, y + 0.32), proj.project(x0, y + 0.32)), color)

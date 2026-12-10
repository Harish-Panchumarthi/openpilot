import math

from openpilot.selfdrive.ui.onroad.model_scene_geometry import (
  COMPACT_SCENE_HEIGHT,
  EGO_FRACTION,
  MAX_SCENE_DISTANCE,
  PATH_GREY,
  ROADSIDE_MIN_OFFSET_M,
  SIGN_MIN_X,
  STOP_KIND_LIGHT,
  STOP_KIND_NONE,
  STOP_KIND_OTHER,
  STOP_KIND_SIGN,
  TESLA_BLUE,
  SceneProjection,
  TrackSmoother,
  car_model,
  convex_hull,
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
  smoothing_alpha,
  stop_banner_text,
  stop_cue,
  stop_distance,
  vehicle_box,
)

PROJ = SceneProjection(0.0, 0.0, 400.0, 240.0)


class TestProjection:
  def test_ego_front_lands_at_ego_fraction(self):
    x, y = PROJ.project(0.0, 0.0)
    assert abs(x - 200.0) < 1e-6
    assert abs(y - 240.0 * EGO_FRACTION) < 1e-6

  def test_far_points_converge_on_horizon(self):
    _, near = PROJ.project(5.0, 0.0)
    _, far = PROJ.project(100.0, 0.0)
    assert PROJ.horizon_y < far < near

  def test_right_is_right(self):
    left_x, _ = PROJ.project(20.0, -1.8)
    right_x, _ = PROJ.project(20.0, 1.8)
    assert left_x < PROJ.center_x < right_x

  def test_lanes_narrow_with_distance(self):
    assert PROJ.scale_at(80.0) < PROJ.scale_at(10.0)

  def test_ribbon_shape(self):
    pts = PROJ.project_ribbon([-2.0, 0.0, 10.0, 20.0, 200.0], [0.0] * 5, 0.9)
    assert len(pts) == 6  # x<0 and x>max dropped: 3 left + 3 right
    assert pts[0][0] < pts[-1][0]  # first left point is left of the matching right point
    assert PROJ.project_ribbon([0.0], [0.0], 0.9) == []

  def test_whole_ego_car_on_screen(self):
    box = vehicle_box(PROJ, -4.6, 0.0)
    assert box is not None
    _, top, _, h = box
    assert top >= 0 and top + h <= 240.0


class TestHelpers:
  def test_interp_lateral(self):
    assert interp_lateral([0, 10, 20], [0, 1, 3], 15) == 2.0
    assert interp_lateral([0, 10], [0, 1], -5) == 0.0
    assert interp_lateral([0, 10], [0, 1], 50) == 1.0
    assert interp_lateral([], [], 5) == 0.0

  def test_alphas(self):
    assert lane_line_alpha(1.0) == 255 and lane_line_alpha(-1) == 0
    assert road_edge_alpha(0.0) == 255 and road_edge_alpha(2.0) == 0

  def test_vehicle_box_out_of_range(self):
    assert vehicle_box(PROJ, 500.0, 0.0) is None

  def test_stop_distance_priority(self):
    assert stop_distance(True, 30.0, True, False, 40.0, 20.0) == 30.0
    assert stop_distance(False, 0.0, False, False, 40.0, 20.0) == 40.0
    assert stop_distance(False, 0.0, True, False, 0.0, 22.0) == 22.0
    assert stop_distance(False, 0.0, False, False, 0.0, 22.0) is None  # model slowing alone isn't a stop cue
    assert stop_distance(False, 0.0, True, False, 0.0, None) is None

  def test_model_stop_point(self):
    assert model_stop_point([0, 5, 10, 15], [10, 5, 0.1, 0.0]) == 10.0
    assert model_stop_point([0, 5], [10, 9]) is None

  def test_lead_color_level(self):
    assert lead_color_level(60.0, 20.0, 0.0) == 0
    assert lead_color_level(25.0, 20.0, 0.0) == 1
    assert lead_color_level(12.0, 20.0, 0.0) == 2
    assert lead_color_level(40.0, 20.0, -15.0) == 2


def _cross(a, b, c):
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


class TestStyling:
  def test_mix_and_shade(self):
    assert mix_rgb((0, 0, 0), (200, 100, 50), 0.5) == (100, 50, 25)
    assert mix_rgb((0, 0, 0), (200, 100, 50), 2.0) == (200, 100, 50)
    assert shade_rgb((200, 100, 50), 0.5) == (100, 50, 25)
    assert shade_rgb((0, 0, 0), 1.5) == (128, 128, 128)

  def test_path_palette(self):
    disengaged, engaged, experimental = (18, 40, 57), (22, 127, 64), (218, 111, 37)
    assert path_palette(disengaged, disengaged, engaged)[0] == PATH_GREY
    assert path_palette(engaged, disengaged, engaged)[0] == TESLA_BLUE
    glow, core = path_palette(experimental, disengaged, engaged)
    assert glow == TESLA_BLUE
    assert core[0] > core[2]  # orange-tinted core keeps the mode visible

  def test_lead_label(self):
    assert lead_label(42.0, 0.0, True) == "42 m"
    assert lead_label(42.0, -2.0, True) == "42 m  -7"
    assert lead_label(30.48, 1.0, False) == "100 ft  +2"

  def test_stop_banner_text(self):
    assert stop_banner_text(True, True) == "Stopping for red light"
    assert stop_banner_text(False, True) == "Stopping for stop sign"
    assert stop_banner_text(False, False) == "Stopping"

  def test_is_braking(self):
    assert is_braking(-2.0, 0.0) and is_braking(0.0, -1.5)
    assert not is_braking(-0.5, -0.2)
    assert not is_braking(float("nan"), float("nan"))


class TestShapes:
  def test_raylib_triangle_order(self):
    # Orders that draw in the codebase (scribble star, heart icon) have a negative y-down cross product.
    a, b, c = raylib_triangle((13, 1), (-13, 1), (0, 13))
    assert _cross(a, b, c) <= 0
    a, b, c = raylib_triangle((-13, 1), (13, 1), (0, 13))
    assert _cross(a, b, c) <= 0

  def test_quad_triangles(self):
    q = ((0, 10), (0, 0), (10, 0), (10, 10))
    t1, t2 = quad_triangles(q)
    assert _cross(*t1) <= 0 and _cross(*t2) <= 0
    assert set(t1) | set(t2) == set(q)

  def test_convex_hull(self):
    hull = convex_hull([(0, 0), (2, 0), (2, 2), (0, 2), (1, 1)])
    assert len(hull) == 4 and (1, 1) not in hull

  def test_octagon(self):
    pts = octagon_points(10.0, 20.0, 5.0)
    assert len(pts) == 8
    assert all(abs(math.hypot(x - 10.0, y - 20.0) - 5.0) < 1e-9 for x, y in pts)
    assert abs(pts[0][1] - pts[7][1]) > 1.0 and abs(pts[5][1] - pts[6][1]) < 1e-9  # flat top edge


class TestCarModel:
  def test_off_scene(self):
    assert car_model(PROJ, 500.0, 0.0) is None
    assert car_model(PROJ, -40.0, 0.0) is None

  def test_ego_fully_on_screen(self):
    car = car_model(PROJ, -4.8, 0.0, length=4.8, width=2.0, height=1.65)
    assert car is not None
    pts = [p for q in (car.shadow, car.rear, car.deck, car.roof, car.wheel_left, car.wheel_right) for p in q]
    assert all(0.0 <= x <= 400.0 and 0.0 <= y <= 240.0 for x, y in pts)

  def test_faces_stack_up(self):
    car = car_model(PROJ, 20.0, 0.0)
    rear_top = min(p[1] for p in car.rear)
    roof_top = min(p[1] for p in car.roof)
    shadow_bottom = max(p[1] for p in car.shadow)
    assert roof_top < rear_top < shadow_bottom  # roof above the rear face, shadow on the ground below
    assert car.side is None and car.cabin_side is None  # dead ahead: no flank visible
    assert car.top_y <= roof_top
    assert abs(car.center_x - PROJ.center_x) < 1e-6
    # Tail lights sit on the rear face, left one on the left.
    assert max(p[0] for p in car.tail_left) < min(p[0] for p in car.tail_right)

  def test_visible_flank(self):
    right_car = car_model(PROJ, 20.0, 3.6)
    left_car = car_model(PROJ, 20.0, -3.6)
    assert right_car.side is not None and left_car.side is not None
    # Car to the right shows its left flank: that flank is left of its rear face's right edge.
    assert min(p[0] for p in right_car.side) < max(p[0] for p in right_car.rear)

  def test_nearer_cars_are_bigger(self):
    near, far = car_model(PROJ, 10.0, 0.0), car_model(PROJ, 60.0, 0.0)
    width = lambda c: max(p[0] for p in c.rear) - min(p[0] for p in c.rear)  # noqa: E731
    assert width(near) > width(far)


class TestSmoothing:
  def test_smoothing_alpha(self):
    assert smoothing_alpha(0.0, 0.2) == 0.0
    assert smoothing_alpha(0.1, 0.0) == 1.0
    assert abs(smoothing_alpha(0.05, 0.15) - 0.25) < 1e-9

  def test_smooth_series(self):
    assert smooth_series(None, [1.0, 2.0], 0.5) == [1.0, 2.0]
    assert smooth_series([0.0, 0.0], [1.0, 2.0], 0.5) == [0.5, 1.0]
    assert smooth_series([0.0], [1.0, 2.0], 0.5) == [1.0, 2.0]  # length change restarts

  def test_track_smoother_glides_and_snaps(self):
    s = TrackSmoother(tau=0.15, max_age=0.5, snap_d=8.0, snap_y=2.5)
    assert s.update(1, 30.0, 0.0, 0.0) == (30.0, 0.0)
    d, y = s.update(1, 32.0, 1.0, 0.05)
    assert 30.0 < d < 32.0 and 0.0 < y < 1.0
    assert s.update(1, 60.0, 0.0, 0.1) == (60.0, 0.0)  # implausible jump: snap
    assert s.update(1, 61.0, 0.0, 1.0) == (61.0, 0.0)  # stale: snap
    s.update(2, 10.0, 0.0, 1.0)
    s.prune(1.4)
    assert len(s) == 2
    s.prune(1.6)
    assert len(s) == 0

  def test_nearest_tracks(self):
    tracks = [(i, float(10 * i), 0.0) for i in range(1, 20)] + [(99, 5.0, 30.0), (98, -2.0, 0.0)]
    picked = nearest_tracks(tracks, {1}, max_count=3, max_distance=90.0)
    assert [t[0] for t in picked] == [2, 3, 4]
    assert all(t[0] not in (98, 99) for t in nearest_tracks(tracks, set(), 50))

  def test_dash_intervals(self):
    spans = dash_intervals(0.0, 0.0, 30.0, 3.0, 9.0)
    assert spans == [(0.0, 3.0), (12.0, 15.0), (24.0, 27.0)]
    moved = dash_intervals(1.0, 0.0, 30.0, 3.0, 9.0)
    assert moved[0] == (0.0, 2.0) and moved[1] == (11.0, 14.0)  # driving forward slides dashes toward the car
    assert all(0.0 <= a < b <= 30.0 for a, b in dash_intervals(7.3, 2.0, 30.0))
    assert dash_intervals(0.0, 10.0, 5.0) == []


class TestStopCue:
  def test_kind_constants_match_planner(self):
    from openpilot.starpilot.longitudinal import enhanced_stop
    assert (STOP_KIND_NONE, STOP_KIND_LIGHT, STOP_KIND_SIGN, STOP_KIND_OTHER) == (
      enhanced_stop.STOP_KIND_NONE, enhanced_stop.STOP_KIND_LIGHT, enhanced_stop.STOP_KIND_SIGN, enhanced_stop.STOP_KIND_OTHER)

  def test_nothing_to_show(self):
    assert stop_cue(STOP_KIND_NONE, 0.0, False, None) is None
    assert stop_cue(STOP_KIND_NONE, 35.0, False, 20.0) is None  # model slowing / stale distance alone isn't a cue

  def test_light_approach_before_forcing(self):
    cue = stop_cue(STOP_KIND_LIGHT, 48.0, False, 30.0)
    assert cue.kind == STOP_KIND_LIGHT and cue.distance == 48.0
    assert cue.red_light and not cue.stop_sign
    assert cue.banner == "Stopping for red light"

  def test_sign_while_forcing_uses_tracked_line(self):
    cue = stop_cue(STOP_KIND_SIGN, 12.5, True, 20.0)
    assert cue.kind == STOP_KIND_SIGN and cue.distance == 12.5 and cue.stop_sign
    assert cue.banner == "Stopping for stop sign"

  def test_other_falls_back_to_model_stop_point(self):
    cue = stop_cue(STOP_KIND_OTHER, 0.0, True, 22.0)
    assert cue.kind == STOP_KIND_OTHER and cue.distance == 22.0 and cue.banner == "Stopping"
    assert stop_cue(STOP_KIND_OTHER, float("nan"), True, 22.0).distance == 22.0
    assert stop_cue(STOP_KIND_OTHER, -3.0, True, None).distance is None

  def test_legacy_planner_forcing_without_kind(self):
    # A plan from before stopKind existed reads 0, but forcing still shows the generic cue.
    cue = stop_cue(STOP_KIND_NONE, 0.0, True, 18.0)
    assert cue.kind == STOP_KIND_OTHER and cue.distance == 18.0 and cue.banner == "Stopping"

  def test_unknown_kind_is_generic(self):
    cue = stop_cue(9, 30.0, False, None)
    assert cue.kind == STOP_KIND_OTHER and cue.banner == "Stopping"

  def test_distance_off_scene_hides_bar_not_banner(self):
    cue = stop_cue(STOP_KIND_LIGHT, MAX_SCENE_DISTANCE + 10.0, False, None)
    assert cue.distance is None and cue.banner == "Stopping for red light"

  def test_roadside_lateral(self):
    assert roadside_lateral(0.0, 1.8) == 3.0             # just outside the right road edge
    assert roadside_lateral(0.5, None) == 0.5 + 4.2      # no edge: fixed offset from the path
    assert roadside_lateral(0.0, 0.2) == ROADSIDE_MIN_OFFSET_M  # never inside our lane
    assert roadside_lateral(1.0, float("nan")) == 1.0 + 4.2

  def test_roadside_post(self):
    base, top, s = roadside_post(PROJ, 30.0, 4.0, 3.0)
    assert base[0] == top[0] > PROJ.center_x  # vertical post on the right
    assert top[1] < base[1]
    assert s == PROJ.scale_at(30.0)
    near_base, _, _ = roadside_post(PROJ, 0.5, 4.0, 3.0)
    assert near_base == PROJ.project3(SIGN_MIN_X, 4.0, 0.0)  # clamped in front of the car
    _, _, far_s = roadside_post(PROJ, 110.0, 4.0, 3.0, min_px_per_m=50.0)
    assert far_s == 50.0  # floored so distant signs stay readable


def test_pixel_scale_keeps_compact_sizes_and_grows_with_taller_screens():
  # comma 4 (and anything shorter) draws exactly as tuned.
  assert pixel_scale(COMPACT_SCENE_HEIGHT) == 1.0
  assert pixel_scale(200.0) == 1.0
  assert pixel_scale(0.0) == 1.0
  assert pixel_scale(-5.0) == 1.0
  # comma 3/3X: the 1080 px screen keeps the compact proportions.
  assert pixel_scale(1080.0) == 4.5
  assert round(14 * pixel_scale(1080.0)) == 63
  assert pixel_scale(2 * COMPACT_SCENE_HEIGHT) == 2.0
  for bad in (math.nan, math.inf, -math.inf):
    assert pixel_scale(bad) == 1.0

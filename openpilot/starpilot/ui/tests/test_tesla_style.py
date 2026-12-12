"""Tesla-style colours and ribbon shapes for the default comma 4 driving view."""
import numpy as np
import pytest

from openpilot.starpilot.ui import tesla_style as ts

RIBBON = np.array([[0, 240], [40, 100], [60, 100], [100, 240]], dtype=np.float32)  # left edge, then right edge reversed


def test_engaged_path_is_blue_and_fades_to_nothing_at_the_far_end():
  glow, core = ts.path_colors(engaged=True)
  assert [c[:3] for c in glow] == [ts.BLUE_GLOW] * 3 and [c[:3] for c in core] == [ts.BLUE_CORE] * 3
  assert glow[0][3] > glow[1][3] > glow[2][3] == 0
  assert core[0][3] > glow[0][3], 'the core is brighter than the glow'
  assert len(glow) == len(core) == len(ts.PATH_STOPS)


def test_overriding_path_is_neutral_grey():
  glow, core = ts.path_colors(engaged=False)
  assert {c[:3] for c in glow + core} == {ts.STANDBY}
  assert glow[0][3] < ts.path_colors(engaged=True)[0][0][3]


@pytest.mark.parametrize('own_lane,expected', [(True, ts.BLUE), (False, ts.NEUTRAL)])
def test_engaged_lane_lines_blue_only_for_your_lane(own_lane, expected):
  assert ts.lane_rgba(1.0, own_lane, engaged=True)[:3] == expected


def test_disengaged_lane_lines_are_grey_not_black():
  assert ts.lane_rgba(1.0, True, engaged=False)[:3] == ts.STANDBY
  assert ts.lane_rgba(1.0, False, engaged=False)[:3] == ts.STANDBY


@pytest.mark.parametrize('probability,alpha', [(-1.0, 0), (0.0, 0), (0.5, round(255 * ts.LANE_MAX_ALPHA * .5)),
                                               (1.0, round(255 * ts.LANE_MAX_ALPHA)), (3.0, round(255 * ts.LANE_MAX_ALPHA)),
                                               (float('nan'), 0)])
def test_lane_alpha_follows_confidence_and_is_never_opaque(probability, alpha):
  assert ts.lane_rgba(probability, True, engaged=True)[3] == alpha
  assert alpha < 255


def test_glow_is_a_faint_copy_of_the_line():
  line = ts.lane_rgba(1.0, True, engaged=True)
  glow = ts.glow_rgba(line)
  assert glow[:3] == line[:3] and 0 < glow[3] < line[3]


@pytest.mark.parametrize('scale', [0.45, 1.0, 4.0])
def test_scale_ribbon_keeps_the_centre_line_and_scales_the_width(scale):
  out = ts.scale_ribbon(RIBBON, scale)
  assert out is not None and out.shape == RIBBON.shape and out.dtype == np.float32
  left, right = np.split(out, 2)
  right = right[::-1]
  np.testing.assert_allclose((left + right) / 2, [[50, 240], [50, 100]])
  np.testing.assert_allclose(right[:, 0] - left[:, 0], [100 * scale, 20 * scale])
  np.testing.assert_allclose(out[:, 1], RIBBON[:, 1])


@pytest.mark.parametrize('points', [None, np.empty((0, 2), dtype=np.float32), RIBBON[:3], RIBBON[:2],
                                    np.array([[0, 0], [1, np.nan], [2, 0], [3, 0]], dtype=np.float32)])
def test_scale_ribbon_rejects_anything_that_is_not_a_ribbon(points):
  assert ts.scale_ribbon(points, 2.0) is None


def test_daylight_blue_is_3b82f6():
  assert ts.BLUE == (0x3b, 0x82, 0xf6)
  assert ts.BLUE_CORE == ts.BLUE

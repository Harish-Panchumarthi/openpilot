from types import SimpleNamespace
import unittest

import numpy as np

from openpilot.starpilot.lateral.keep_right import (
  MAX_CORRECTION, KeepRightController, KeepRightInput, target_error,
)

XS = list(np.linspace(0.0, 50.0, 33))


def line(y):
  return SimpleNamespace(x=XS, y=[y] * len(XS))


def bent(y_near, y_far):
  return SimpleNamespace(x=XS, y=list(np.interp(XS, [0.0, 50.0], [y_near, y_far])))


def model(*, left_edge=-4.0, right_edge=4.0, path_y=0.0, path=None, lane_prob=0.05, left_std=0.2, right_std=0.2, path_std=0.2):
  position = path if path is not None else line(path_y)
  position.yStd = [path_std] * len(XS)
  return SimpleNamespace(
    laneLineProbs=[0.0, lane_prob, lane_prob, 0.0],
    laneLines=[line(-5.0), line(-1.8), line(1.8), line(5.0)],
    roadEdges=[line(left_edge), line(right_edge)],
    roadEdgeStds=[left_std, right_std],
    position=position,
  )


def run(controller, m, seconds=5.0, **kw):
  args = {'model': m, 'model_valid': True, 'base_curvature': 0.0, 'speed_mps': 10.0, 'lateral_active': True, 'elapsed_seconds': 0.01}
  args.update(kw)
  out = 0.0
  for _ in range(int(seconds / 0.01)):
    out = controller.update(KeepRightInput(**args))
  return out


class KeepRightTests(unittest.TestCase):
  def test_unmarked_road_biases_right(self):
    # 8 m road, car in the middle: 4 m to the edge, target 1.6 m, shift capped at 1.0.
    self.assertAlmostEqual(target_error(model(), 10.0), 1.0)
    c = KeepRightController()
    out = run(c, model())
    self.assertGreater(out, 0.0)  # positive curvature steers right
    self.assertLessEqual(out, MAX_CORRECTION)
    self.assertEqual(c.reason, 'active')

  def test_fuzzy_left_edge_still_works(self):
    # Seen in a real drive: confident curb on the right, uncertain far side.
    self.assertAlmostEqual(target_error(model(left_edge=-3.9, right_edge=2.0, left_std=0.6, right_std=0.3), 10.0), 0.4)

  def test_uncertain_right_edge_ignored(self):
    self.assertIsNone(target_error(model(right_std=0.7), 10.0))
    self.assertIsNone(target_error(model(path_std=0.9), 10.0))

  def test_narrow_road_stays_put(self):
    self.assertIsNone(target_error(model(left_edge=-2.2, right_edge=2.2), 10.0))

  def test_marked_lane_is_left_to_lane_centering(self):
    self.assertIsNone(target_error(model(lane_prob=0.9), 10.0))

  def test_already_right_needs_nothing(self):
    self.assertAlmostEqual(target_error(model(left_edge=-2.5, right_edge=2.5, path_y=0.6), 10.0), 0.3)
    self.assertEqual(target_error(model(left_edge=-2.5, right_edge=2.5, path_y=0.9), 10.0), 0.0)

  def test_model_bending_away_is_left_alone(self):
    # Path curving away from the edge ahead (going around something): no target.
    self.assertIsNone(target_error(model(path=bent(0.0, -4.0)), 10.0))

  def test_model_moving_away_from_edge_fades_out(self):
    c = KeepRightController()
    run(c, model())
    self.assertGreater(c.correction, 0.0)
    run(c, model(path_y=-1.0), seconds=2.0)  # model swings left around a parked car
    self.assertEqual(c.reason, 'model_avoiding')
    self.assertLess(c.correction, 1e-5)

  def test_driver_and_signal_stop_it(self):
    c = KeepRightController()
    run(c, model())
    self.assertEqual(run(c, model(), seconds=0.01, driver_override=True), 0.0)
    run(c, model())
    run(c, model(), seconds=2.0, turn_signal_active=True)
    self.assertLess(c.correction, 1e-5)

  def test_disengaged_does_nothing(self):
    c = KeepRightController()
    self.assertEqual(run(c, model(), lateral_active=False, base_curvature=0.001), 0.001)
    self.assertEqual(c.correction, 0.0)

  def test_fast_or_turning_pauses(self):
    c = KeepRightController()
    run(c, model(), speed_mps=25.0)
    self.assertEqual(c.correction, 0.0)
    run(c, model(), base_curvature=0.02)
    self.assertEqual(c.reason, 'paused')
    self.assertEqual(c.correction, 0.0)


if __name__ == '__main__':
  unittest.main()

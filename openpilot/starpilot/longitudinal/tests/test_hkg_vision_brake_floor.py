from pathlib import Path
from types import SimpleNamespace
import unittest

from openpilot.starpilot.longitudinal import hkg_vision_brake_floor as floor
from openpilot.starpilot.longitudinal.hkg_vision_brake_floor import (
  CONFIDENT_MAX, UNCERTAIN_MAX, FloorState, VisionBrakeFloor, floor_for, owner_for, required_decel, step,
)


def run(state, frames, *, ego=12.6, dt=0.05):
  out = None
  for prob, distance, lead_speed, lead_accel in frames:
    out = step(state, new_frame=True, prob=prob, distance=distance, lead_speed=lead_speed, lead_accel=lead_accel,
               ego_speed=ego, dt=dt)
  return out


class Fake(SimpleNamespace):
  def __getitem__(self, key):
    return self.values[key]


def submaster(now, *, prob=0.7, distance=40., lead_speed=1.0, ego=12.4, gas=False, model_ns=None):
  sources = floor.SOURCES
  lead = SimpleNamespace(prob=prob, x=[distance], v=[lead_speed], a=[0.])
  stamp = now - 10_000_000
  return Fake(valid=dict.fromkeys(sources, True), alive=dict.fromkeys(sources, True),
              logMonoTime={**dict.fromkeys(sources, stamp), 'modelV2': model_ns or stamp},
              values={'modelV2': SimpleNamespace(leadsV3=[lead, lead]),
                      'carState': SimpleNamespace(vEgo=ego, canValid=True, canTimeout=False, gasPressed=gas, brakePressed=False),
                      'carControl': SimpleNamespace(longActive=True),
                      'selfdriveState': SimpleNamespace(enabled=True)})


class VisionBrakeFloorTests(unittest.TestCase):
  def test_required_decel(self):
    # 12.6 m/s closing on a stopped truck 46 m ahead: stop 6 m short needs v^2 / (2 * 40).
    self.assertAlmostEqual(required_decel(12.6, 46., 0., 0.), 12.6 ** 2 / 80.)
    # A braking lead needs more than its current speed alone suggests.
    self.assertGreater(required_decel(12.6, 65., 6., -3.), required_decel(12.6, 65., 6., 0.))
    self.assertEqual(required_decel(10., 30., 12., 0.), 0.)  # pulling away

  def test_floor_scales_with_confidence(self):
    self.assertIsNone(floor_for(0.9, 0.3))
    self.assertAlmostEqual(floor_for(0.3, 1.0), -0.6)
    self.assertEqual(floor_for(0.3, 5.0), -UNCERTAIN_MAX)
    self.assertEqual(floor_for(0.8, 9.0), -CONFIDENT_MAX)

  def test_needs_consecutive_sightings(self):
    state = FloorState()
    self.assertIsNone(run(state, [(0.3, 45., 0., 0.)] * 2))
    self.assertLess(run(state, [(0.3, 45., 0., 0.)] * 10), 0.)
    # A single low-probability frame drops the streak and the floor releases.
    run(state, [(0.1, 45., 0., 0.)])
    self.assertIsNone(state.target)

  def test_rate_limited(self):
    state = FloorState()
    out = run(state, [(0.9, 30., 0., 0.)] * 4)
    self.assertGreaterEqual(out, -2 * floor.DEEPEN_JERK * 0.05 - 1e-9)
    out = run(state, [(0.9, 30., 0., 0.)] * 40)
    self.assertAlmostEqual(out, -min(12.6 ** 2 / 48., CONFIDENT_MAX))

  def test_recorded_stopped_truck(self):
    # Model frames from the takeover: the truck firms up from 64 m at low confidence.
    frames = [(0.29, 64.5, 7.3, -.28), (0.20, 64.1, 6.1, -.36), (0.26, 66.0, 6.9, -.24), (0.41, 63.6, 6.4, -.22),
              (0.40, 63.9, 6.7, -.18), (0.30, 63.8, 5.9, -.20), (0.39, 62.8, 4.9, -.15), (0.48, 62.5, 5.0, -.18),
              (0.59, 58.9, 4.1, -.17), (0.60, 53.3, 3.3, -.18), (0.61, 52.2, 2.9, -.14), (0.70, 47.8, 3.0, -.09),
              (0.66, 47.3, 3.6, -.04), (0.78, 43.0, 3.3, -.32), (0.76, 41.0, 2.6, -.17), (0.76, 39.8, 2.1, -.22)]
    out = run(FloorState(), frames)
    self.assertLess(out, -0.6)  # the planner was at -0.65 here; the floor asks for more

  def test_far_noise_and_slow_speed_ignored(self):
    self.assertIsNone(run(FloorState(), [(0.3, 75., 10., 0.)] * 10))   # following at similar speed
    self.assertIsNone(run(FloorState(), [(0.9, 10., 0., 0.)] * 10, ego=2.0))  # low-speed buffer owns this

  def test_sample_only_lowers_target_and_respects_driver(self):
    owner = VisionBrakeFloor()
    now = 2_000_000_000
    target = 0.0
    for _ in range(30):
      now += 50_000_000
      target = owner.sample(submaster(now, model_ns=now - 10_000_000), now_ns=now, drive_id=1, target=0.0,
                            accel_min=-3.5, active=True)
    self.assertLess(target, -0.5)
    self.assertEqual(owner.sample(submaster(now, model_ns=now - 10_000_000), now_ns=now, drive_id=1, target=-3.0,
                                  accel_min=-3.5, active=True), -3.0)
    now += 50_000_000
    self.assertEqual(owner.sample(submaster(now, gas=True), now_ns=now, drive_id=1, target=0.4, accel_min=-3.5, active=True), 0.4)

  def test_owner_requires_vision_only_hkg_longitudinal(self):
    base = {'brand': 'hyundai', 'carFingerprint': 'HYUNDAI_SANTA_FE_2022', 'openpilotLongitudinalControl': True,
            'radarUnavailable': True, 'passive': False, 'dashcamOnly': False, 'notCar': False}
    self.assertIsNotNone(owner_for(SimpleNamespace(**base)))
    self.assertIsNone(owner_for(SimpleNamespace(**{**base, 'radarUnavailable': False})))
    self.assertIsNone(owner_for(SimpleNamespace(**{**base, 'openpilotLongitudinalControl': False})))
    self.assertIsNone(owner_for(SimpleNamespace(**{**base, 'brand': 'toyota'})))

  def test_planner_wiring(self):
    planner = (Path(__file__).resolve().parents[3] / 'selfdrive' / 'controls' / 'lib' / 'longitudinal_planner.py').read_text()
    self.assertIn('vision_brake_floor.sample(', planner)


if __name__ == '__main__':
  unittest.main()

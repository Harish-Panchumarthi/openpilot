import unittest

from openpilot.starpilot.car.hyundai.road_safety import (
  TIRE_REPEAT_S, CollisionWatch, TireAlert, collision_risk, low_tires, tire_message,
)

DT = 0.05


def watch(steps, **changes):
  kwargs = dict(watching=True, v_ego=25.0, a_ego=0.0, lead_present=True, lead_radar=False, lead_distance=20.0,
                lead_rel_speed=-12.0, lead_prob=0.95)
  kwargs.update(changes)
  w = CollisionWatch()
  return w, [w.update(DT, **kwargs) for _ in range(steps)]


def tires(*psi, warning=False, low=()):
  names = ("frontLeft", "frontRight", "rearLeft", "rearRight")
  return {'warning': warning, 'wheels': [{'wheel': n, 'pressure': p, 'low': n in low} for n, p in zip(names, psi, strict=True)]}


class CollisionRiskTests(unittest.TestCase):
  def test_closing_fast_not_braking(self):
    self.assertTrue(collision_risk(25.0, 0.0, 20.0, -12.0))

  def test_braking_hard_enough_is_quiet(self):
    needed = 12.0 ** 2 / (2 * 18.0)  # 4 m/s^2
    self.assertFalse(collision_risk(25.0, -needed, 20.0, -12.0))

  def test_ordinary_following_is_quiet(self):
    self.assertFalse(collision_risk(25.0, 0.0, 40.0, -1.0))   # barely closing
    self.assertFalse(collision_risk(25.0, 0.0, 60.0, -10.0))  # 6 s away
    self.assertFalse(collision_risk(3.0, 0.0, 5.0, -3.0))     # parking-lot speed
    self.assertFalse(collision_risk(25.0, 0.0, 20.0, float('nan')))


class CollisionWatchTests(unittest.TestCase):
  def test_camera_lead_needs_confidence_and_time(self):
    _, shown = watch(int(0.4 / DT) + 1)
    self.assertFalse(shown[0])
    self.assertTrue(shown[-1])
    _, shown = watch(40, lead_prob=0.6)
    self.assertFalse(any(shown))

  def test_radar_lead_is_quicker(self):
    _, shown = watch(int(0.2 / DT) + 1, lead_radar=True, lead_prob=0.0)
    self.assertTrue(shown[-1])

  def test_only_while_not_engaged(self):
    _, shown = watch(40, watching=False)
    self.assertFalse(any(shown))

  def test_clears_after_risk_ends(self):
    w, _ = watch(20)
    self.assertTrue(w.active)
    for _ in range(int(0.5 / DT) + 1):
      w.update(DT, watching=True, v_ego=25.0, a_ego=0.0, lead_present=False, lead_radar=False, lead_distance=0.0,
               lead_rel_speed=0.0)
    self.assertFalse(w.active)

  def test_one_ghost_frame_is_ignored(self):
    w = CollisionWatch()
    risky = dict(watching=True, v_ego=25.0, a_ego=0.0, lead_present=True, lead_radar=True, lead_distance=20.0, lead_rel_speed=-12.0)
    w.update(DT, **risky)
    self.assertFalse(w.update(DT, **dict(risky, lead_present=False)))
    self.assertFalse(w.update(DT, **risky))


class TireTests(unittest.TestCase):
  def test_low_tire_found(self):
    self.assertEqual(low_tires(tires(35, 35, 27, 35)['wheels']), [('rearLeft', 27)])
    self.assertEqual(low_tires(tires(36, 36, 30, 36)['wheels']), [('rearLeft', 30)])  # 6 psi under the others
    self.assertEqual(low_tires(tires(35, 34, 33, 35)['wheels']), [])
    self.assertEqual(low_tires(tires(None, None, None, None)['wheels']), [])

  def test_car_flags_count(self):
    self.assertEqual(low_tires(tires(None, 35, 35, 35, low=('frontLeft',))['wheels']), [('frontLeft', None)])
    self.assertEqual(low_tires(tires(35, 35, 35, 35)['wheels'], car_warning=True), [(None, None)])

  def test_message(self):
    self.assertEqual(tire_message([('rearLeft', 27)]), "Rear Left 27 psi - Check Tires")
    self.assertEqual(tire_message([('rearLeft', 27), ('frontLeft', 25)]), "Front Left 25 psi (+1 more) - Check Tires")
    self.assertEqual(tire_message([('frontLeft', None)]), "Front Left Low - Check Tires")
    self.assertEqual(tire_message([(None, None)]), "Car Reports Low Pressure - Check Tires")

  def test_chimes_once_then_only_when_worse_or_new_or_later(self):
    alert = TireAlert()
    self.assertEqual(alert.update(1.0, tires(35, 35, 27, 35)), "Rear Left 27 psi - Check Tires")
    self.assertIsNone(alert.update(1.0, tires(35, 35, 27, 35)))
    self.assertIsNone(alert.update(1.0, tires(35, 35, 26, 35)))
    self.assertIsNotNone(alert.update(1.0, tires(35, 35, 24, 35)))  # 3 psi worse
    self.assertIsNotNone(alert.update(1.0, tires(26, 35, 24, 35)))  # another tire
    self.assertIsNone(alert.update(1.0, tires(26, 35, 24, 35)))
    self.assertIsNotNone(alert.update(TIRE_REPEAT_S, tires(26, 35, 24, 35)))  # half an hour later
    self.assertIsNone(alert.update(1.0, tires(35, 35, 35, 35)))  # fixed: resets
    self.assertIsNotNone(alert.update(1.0, tires(35, 35, 27, 35)))
    self.assertIsNone(alert.update(1.0, None))


if __name__ == '__main__':
  unittest.main()

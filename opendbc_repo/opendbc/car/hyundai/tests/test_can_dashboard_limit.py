from opendbc.car.dashboard_speed_limit import Status, hyundai_can_best_sign

MPH = 0.44704
NOW = 1_000_000_000
FRESH = NOW + 500_000_000
STALE = NOW - 1


def test_prefers_camera_sign_recognition():
  status, speed, expiry = hyundai_can_best_sign([(45, FRESH), (50, FRESH)], NOW, False)
  assert status is Status.VALID and abs(speed - 45 * MPH) < 1e-6 and expiry == FRESH


def test_falls_back_to_navigation():
  for camera in ((0, FRESH), (255, FRESH), (45, STALE)):
    status, speed, _ = hyundai_can_best_sign([camera, (65, FRESH)], NOW, False)
    assert status is Status.VALID and abs(speed - 65 * MPH) < 1e-6


def test_metric_cluster_units():
  status, speed, _ = hyundai_can_best_sign([(100, FRESH)], NOW, True)
  assert status is Status.VALID and abs(speed - 100 / 3.6) < 1e-6


def test_no_usable_source_is_unknown_not_absent():
  assert hyundai_can_best_sign([], NOW, False) == (Status.UNKNOWN, 0.0, 0)
  assert hyundai_can_best_sign([(0, FRESH), (0, FRESH)], NOW, False) == (Status.UNKNOWN, 0.0, 0)


def test_pas11_levels_order_and_clamp():
  from opendbc.car.hyundai.carstate import decode_pas11_levels
  pas11 = {"CF_Gway_PASDisplayFLH": 1, "CF_Gway_PASDisplayFCTR": 2, "CF_Gway_PASDisplayFRH": 3,
           "CF_Gway_PASDisplayRLH": 4, "CF_Gway_PASDisplayRCTR": 9, "CF_Gway_PASDisplayRRH": -1}
  assert decode_pas11_levels(pas11) == (1, 2, 3, 4, 7, 0)
  assert decode_pas11_levels({}) == (0,) * 6

from opendbc.car.dashboard_speed_limit import Status, hyundai_can_sign

MPH = 0.44704
NOW = 1_000_000_000
FRESH = NOW + 500_000_000
STALE = NOW - 1


def test_prefers_camera_sign_recognition():
  status, speed, expiry = hyundai_can_sign([(45, FRESH), (50, FRESH)], NOW, False)
  assert status is Status.VALID and abs(speed - 45 * MPH) < 1e-6 and expiry == FRESH


def test_falls_back_to_navigation():
  for camera in ((0, FRESH), (255, FRESH), (45, STALE)):
    status, speed, _ = hyundai_can_sign([camera, (65, FRESH)], NOW, False)
    assert status is Status.VALID and abs(speed - 65 * MPH) < 1e-6


def test_metric_cluster_units():
  status, speed, _ = hyundai_can_sign([(100, FRESH)], NOW, True)
  assert status is Status.VALID and abs(speed - 100 / 3.6) < 1e-6


def test_no_usable_source_is_unknown_not_absent():
  assert hyundai_can_sign([], NOW, False) == (Status.UNKNOWN, 0.0, 0)
  assert hyundai_can_sign([(0, FRESH), (0, FRESH)], NOW, False) == (Status.UNKNOWN, 0.0, 0)

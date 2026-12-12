from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from openpilot.starpilot.navigation.route_prompts import (
  GUIDE_MIN_LOOKAHEAD_M, GUIDE_MIN_M, GUIDE_SECOND_PROMPT_M, GUIDE_SHOW_S, HIGHWAY_SPEED, TURN_SPEED_MAX,
  TURNING_ANGLE_DEG, LaneGuidance, blindspot_prompt, distance_text, guidance_side, guidance_title,
  guidance_window, turn_side,
)

DT = 0.05
CITY = 15.0
NAN = float('nan')


class GuidanceSideTests(unittest.TestCase):
  def test_right_maneuvers_prompt_right(self):
    for kind in ('turn', 'end of road', 'off ramp', 'off_ramp', 'on ramp', 'fork', 'exit', 'ramp'):
      for modifier in ('right', 'slight right', 'sharp right'):
        with self.subTest(kind=kind, modifier=modifier):
          self.assertEqual(guidance_side(kind, modifier, CITY), 1)

  def test_left_only_for_ramps_and_forks_at_highway_speed(self):
    self.assertEqual(guidance_side('off ramp', 'left', HIGHWAY_SPEED), -1)
    self.assertEqual(guidance_side('fork', 'slight left', HIGHWAY_SPEED + 5), -1)
    self.assertEqual(guidance_side('off ramp', 'left', HIGHWAY_SPEED - 1), 0)
    # A surface-road left turn: the lane to the left may be oncoming traffic.
    self.assertEqual(guidance_side('turn', 'left', HIGHWAY_SPEED + 5), 0)

  def test_passive_maneuvers(self):
    for kind, modifier in (('continue', 'straight'), ('turn', 'straight'), ('roundabout', 'right'),
                           ('arrive', 'right'), ('', 'right'), (None, None), ('turn', 'uturn')):
      with self.subTest(kind=kind, modifier=modifier):
        self.assertEqual(guidance_side(kind, modifier, CITY), 0)


class GuidanceWindowTests(unittest.TestCase):
  def test_window_scales_with_speed(self):
    self.assertTrue(guidance_window(GUIDE_MIN_LOOKAHEAD_M, 5.))
    self.assertFalse(guidance_window(GUIDE_MIN_LOOKAHEAD_M + 1, 5.))
    self.assertTrue(guidance_window(800., 30.))  # 30 s at 30 m/s
    self.assertFalse(guidance_window(GUIDE_MIN_M - 1, 30.))

  def test_invalid_inputs(self):
    for distance, speed in ((NAN, 10.), (100., NAN), (float('inf'), 10.)):
      self.assertFalse(guidance_window(distance, speed))


class TextTests(unittest.TestCase):
  def test_imperial(self):
    self.assertEqual(distance_text(150., False), "500 ft")
    self.assertEqual(distance_text(800., False), "0.5 mi")
    self.assertEqual(distance_text(10., False), "50 ft")

  def test_metric(self):
    self.assertEqual(distance_text(230., True), "250 m")
    self.assertEqual(distance_text(1500., True), "1.5 km")

  def test_titles(self):
    self.assertEqual(guidance_title('off ramp', 1, 800., False), "Exit Right in 0.5 mi")
    self.assertEqual(guidance_title('fork', -1, 1500., True), "Fork Left in 1.5 km")
    self.assertEqual(guidance_title('turn', 1, 150., False), "Turn Right in 500 ft")


def guide(guidance, distance, *, side_open=True, signaling=0, changing=False, enabled=True, key=('a',),
          kind='turn', modifier='right', v=CITY):
  return guidance.update(DT, enabled=enabled, key=key, maneuver_type=kind, maneuver_modifier=modifier,
                         distance_m=distance, v_ego=v, lane_open={1: side_open, -1: side_open},
                         signaling_side=signaling, lane_change_active=changing)


class LaneGuidanceTests(unittest.TestCase):
  def run_for(self, guidance, seconds, distance, **kwargs):
    return [guide(guidance, distance, **kwargs) for _ in range(round(seconds / DT))]

  def test_two_short_prompts_per_maneuver(self):
    g = LaneGuidance()
    first = self.run_for(g, GUIDE_SHOW_S + 2, 280.)
    self.assertEqual(first.count(1), round(GUIDE_SHOW_S / DT))
    self.assertEqual(first[-1], 0)
    second = self.run_for(g, GUIDE_SHOW_S + 2, GUIDE_SECOND_PROMPT_M)
    self.assertEqual(second.count(1), round(GUIDE_SHOW_S / DT))
    self.assertEqual(self.run_for(g, 2, 100.), [0] * 40)  # no third prompt

  def test_new_maneuver_prompts_again(self):
    g = LaneGuidance()
    self.run_for(g, GUIDE_SHOW_S + 1, 280.)
    self.assertEqual(guide(g, 280., key=('b',)), 1)

  def test_quiet_when_no_lane_signalling_or_changing(self):
    for kwargs in ({'side_open': False}, {'signaling': 1}, {'changing': True}, {'enabled': False}):
      with self.subTest(**kwargs):
        self.assertEqual(guide(LaneGuidance(), 280., **kwargs), 0)

  def test_signalling_the_other_way_still_prompts(self):
    self.assertEqual(guide(LaneGuidance(), 280., signaling=-1), 1)

  def test_outside_window(self):
    self.assertEqual(guide(LaneGuidance(), 2000.), 0)
    self.assertEqual(guide(LaneGuidance(), GUIDE_MIN_M - 1), 0)


def blindspot(**changes):
  kwargs = {'lateral_active': True, 'automatic_turns': True, 'v_ego': 5., 'left_blinker': False,
            'right_blinker': True, 'left_blindspot': False, 'right_blindspot': True, 'steering_angle_deg': 0.}
  kwargs.update(changes)
  return blindspot_prompt(**kwargs)


class BlindspotPromptTests(unittest.TestCase):
  def test_turn_held_before_turning(self):
    self.assertEqual(blindspot(), 'held')
    self.assertEqual(blindspot(left_blinker=True, right_blinker=False, left_blindspot=True,
                               right_blindspot=False), 'held')

  def test_held_needs_automatic_turns(self):
    self.assertIsNone(blindspot(automatic_turns=False))

  def test_during_turn_warns_regardless_of_automatic_turns(self):
    # openpilot convention: positive steering angle is left.
    self.assertEqual(blindspot(steering_angle_deg=-TURNING_ANGLE_DEG, automatic_turns=False), 'during')
    self.assertEqual(blindspot(left_blinker=True, right_blinker=False, left_blindspot=True, right_blindspot=False,
                               steering_angle_deg=TURNING_ANGLE_DEG + 30), 'during')
    # Wheel turned the other way is not turning into the blind spot.
    self.assertEqual(blindspot(steering_angle_deg=TURNING_ANGLE_DEG + 30), 'held')

  def test_quiet_cases(self):
    for changes in ({'right_blindspot': False}, {'left_blindspot': True, 'right_blindspot': False},
                    {'right_blinker': False}, {'left_blinker': True}, {'lateral_active': False},
                    {'v_ego': TURN_SPEED_MAX}, {'v_ego': 0.}, {'v_ego': NAN}):
      with self.subTest(**changes):
        self.assertIsNone(blindspot(**changes))

  def test_bad_angle_is_not_turning(self):
    self.assertEqual(blindspot(steering_angle_deg=NAN), 'held')

  def test_turn_side(self):
    self.assertEqual(turn_side(True, False), -1)
    self.assertEqual(turn_side(False, True), 1)
    self.assertEqual(turn_side(True, True), 0)
    self.assertEqual(turn_side(False, False), 0)


class FakeSM(NS):
  def __getitem__(self, key):
    return self.messages[key]


NOW = 50_000_000_000


class DriverPromptWiringTests(unittest.TestCase):
  def prompts(self, *, automatic_turns=True):
    from openpilot.starpilot.car.hyundai import driver_prompts
    prompts = driver_prompts.DriverPrompts(params=None)
    prompts.next_refresh_ns = 2 ** 62
    prompts.parking_enabled = prompts.brake_to_stop_enabled = prompts.manual_stop_enabled = False
    prompts.automatic_turns = automatic_turns
    return driver_prompts, prompts

  def sm(self, *, distance=280., modifier='right', lat_active=True, nav_valid=True):
    instruction = NS(maneuverType='turn', maneuverModifier=modifier, distanceMeters=distance, text='Turn right')
    nav = NS(navigation=NS(version=2, enabled=True, status='guiding', instruction=instruction, sessionId='s',
                           startedMonoTime=1))
    from openpilot.cereal import log
    model = NS(meta=NS(laneChangeState=log.LaneChangeState.off))
    return FakeSM(messages={'starpilotNavigation': nav, 'modelV2': model, 'carControl': NS(latActive=lat_active)},
                  valid={'starpilotNavigation': nav_valid, 'modelV2': True, 'radarState': False, 'carControl': True},
                  seen={'starpilotCarState': False}, logMonoTime={'starpilotNavigation': NOW - 1, 'starpilotCarState': 0})

  def cs(self, **changes):
    values = {'vEgo': CITY, 'leftBlinker': False, 'rightBlinker': False, 'leftBlindspot': False,
              'rightBlindspot': False, 'steeringAngleDeg': 0., 'canValid': True, 'canTimeout': False,
              'gearShifter': None, 'cruiseState': NS(enabled=True)}
    values.update(changes)
    return NS(**values)

  def run_update(self, prompts, driver_prompts, sm, CS, lane_open=True):
    with patch.object(driver_prompts, "_alert", lambda *args: (args[0], args[1], args[-1])), \
         patch.object(driver_prompts, "adjacent_lane_available", lambda *args: lane_open), \
         patch("openpilot.selfdrive.selfdrived.events.Alert", lambda *args: NS(text1=args[0])):
      return prompts.update(sm, CS, engaged=True, now_ns=NOW)

  def test_route_lane_guidance(self):
    driver_prompts, prompts = self.prompts()
    alerts = self.run_update(prompts, driver_prompts, self.sm(), self.cs())
    self.assertEqual(alerts, [("Turn Right in 0.2 mi", "Move Right - Signal Right to Change Lanes",
                               driver_prompts.ROUTE_LANE_EVENT)])
    self.assertIn(driver_prompts.ROUTE_LANE_EVENT, driver_prompts.HELD_EVENT_TYPES)

  def test_route_lane_guidance_off(self):
    driver_prompts, prompts = self.prompts()
    prompts.route_lane_enabled = False
    self.assertEqual(self.run_update(prompts, driver_prompts, self.sm(), self.cs()), [])

  def test_no_guidance_without_lane_or_stale_route(self):
    driver_prompts, prompts = self.prompts()
    self.assertEqual(self.run_update(prompts, driver_prompts, self.sm(), self.cs(), lane_open=False), [])
    self.assertEqual(self.run_update(prompts, driver_prompts, self.sm(nav_valid=False), self.cs()), [])

  def test_turn_held(self):
    driver_prompts, prompts = self.prompts()
    alerts = self.run_update(prompts, driver_prompts, self.sm(distance=2000.),
                             self.cs(vEgo=4., rightBlinker=True, rightBlindspot=True))
    self.assertEqual(alerts, [("Turn Held", "Blind Spot Occupied - Check Right", driver_prompts.TURN_HELD_EVENT)])

  def test_blind_spot_during_turn(self):
    driver_prompts, prompts = self.prompts(automatic_turns=False)
    alerts = self.run_update(prompts, driver_prompts, self.sm(distance=2000.),
                             self.cs(vEgo=4., leftBlinker=True, leftBlindspot=True, steeringAngleDeg=120.))
    self.assertEqual([alert.text1 for alert in alerts], ["Blind Spot - Check Mirror"])

  def test_no_blind_spot_prompt_without_lateral_control(self):
    driver_prompts, prompts = self.prompts()
    alerts = self.run_update(prompts, driver_prompts, self.sm(distance=2000., lat_active=False),
                             self.cs(vEgo=4., rightBlinker=True, rightBlindspot=True))
    self.assertEqual(alerts, [])

  def test_broken_turn_inputs_are_ignored(self):
    driver_prompts, prompts = self.prompts()
    sm = self.sm()
    del sm.valid['carControl']
    self.assertEqual(self.run_update(prompts, driver_prompts, sm, self.cs()), [])


if __name__ == '__main__':
  unittest.main()

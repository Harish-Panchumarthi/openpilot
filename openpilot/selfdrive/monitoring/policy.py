from collections import defaultdict  # Provides a dict that returns a default value for missing distraction keys.
from math import atan2, radians  # atan2 converts model offsets to angles; radians converts degrees to radians.
import numpy as np  # Supplies array operations, interpolation, and angle/array helpers.

from openpilot.cereal import log  # Imports cereal log types used for alert and policy enums.
from opendbc.car.structs import car  # Imports car state enums such as gear shifter positions.
import openpilot.cereal.messaging as messaging  # Creates and publishes cereal driver-monitoring messages.
from openpilot.common.realtime import DT_DMON  # Provides the driver-monitoring update period in seconds.
from openpilot.common.filter_simple import FirstOrderFilter  # Supplies the low-pass distraction filter.
from openpilot.common.params import Params  # Reads and writes persistent driver-monitoring settings.
from openpilot.common.stat_live import RunningStatFilter  # Tracks mean and variance while data arrives over time.
from openpilot.common.transformations.camera import DEVICE_CAMERAS  # Provides camera calibration dimensions for face geometry.

AlertLevel = log.DriverMonitoringState.AlertLevel  # Short alias for none/one/two/three alert levels.
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy  # Short alias for vision/wheeltouch monitoring policies.

def to_percent(v):
  return int(min(max(v * 100., 0.), 100.))  # Converts a ratio to a clamped integer percentage.

# ******************************************************************************************
#  NOTE: To fork maintainers.
#  Disabling or nerfing safety features will get you and your users banned from our servers.
#  We recommend that you do not change these numbers from the defaults.
# ******************************************************************************************

class DRIVER_MONITOR_SETTINGS:
  def __init__(self):
    # Tuning examples (increase -> slower/less sensitive; decrease -> faster/more sensitive unless noted).
    # - _ALERT_MIN_SPEED: raise 2.8 -> low-speed exemption starts later; lower -> normal alerts at lower speeds.
    # - Policy alert timeouts: raising *_TIMEOUT makes awareness reach that level later (a 5 s -> 6 s level-one change delays yellow); lowering makes it happen sooner.
    # - _NO_RESPONSE_TIMEOUT: raise -> terminal red must continue longer before no-response is counted; lower -> counted sooner.
    # - _MAX_ALERT_3/_MAX_NO_RESPONSE: raise -> more red/no-response events are required to lock out; lower -> lockout happens sooner.
    # - _LOCKOUT_TIMES: raise a duration -> the corresponding timed lockout lasts longer; lower -> it clears sooner.
    # - _EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT: raise -> more sleep level-one entries are allowed; lower -> restart lockout is reached sooner.
    # - _SLEEP_ALERT_1_CNT_COOLDOWN: raise -> sleep entries are counted less often; lower -> repeated entries count more quickly.
    # - _TIMEOUT_RECOVERY_FACTOR_MAX/MIN: raise -> awareness recovers faster; lower -> recovery is slower. MIN affects low awareness, MAX near green.
    # - _FACE_THRESHOLD: raise -> a face needs more confidence and is detected less often; lower -> weaker detections become eligible.
    # - _EYE_THRESHOLD: raise -> eye blink evidence is ignored more often; lower -> blink evidence is accepted more often.
    # - _SG_THRESHOLD: raise -> more sunglasses estimates allow blink checks; lower -> sunglasses suppress blink checks sooner.
    # - _BLINK_THRESHOLD: raise -> eye closing must be more pronounced to trigger; lower -> normal or partial blinking triggers sooner.
    # - _PHONE_THRESH: raise -> a more certain phone model result is required; lower -> an uncertain phone estimate triggers sooner.
    # - _SLEEP_THRESH: raise -> a stronger sleep estimate is required; lower -> mild sleep estimates trigger sooner.
    # - _SLEEP_AWARENESS_DECAY_FACTOR: raise -> sleep reaches the warnings sooner; 1 -> sleep counts like any other distraction. Never below 1.
    # - _POSE_PITCH_THRESHOLD/_STRICT/_SLACK: raise -> the head can look down farther before pose distraction; lower -> looking down triggers sooner. Slack is used at low brake risk.
    # - _POSE_YAW_THRESHOLD/_STRICT/_SLACK: raise -> more sideways head turn is allowed; lower -> a smaller turn triggers pose distraction. Slack is used at low brake risk.
    # - _POSE_YAW_MIN_STEER_DEG: raise -> more steering angle is ignored before yaw compensation starts; lower -> compensation starts at a smaller steering angle.
    # - _POSE_YAW_STEER_FACTOR: raise -> steering removes more measured yaw error; lower -> less road-turn compensation is applied.
    # - _POSE_YAW_STEER_MAX_OFFSET: raise -> allows a larger steering-induced yaw correction; lower -> limits correction sooner.
    # - Pitch/yaw natural offsets and learned min/max bounds: raise upper offsets or bounds -> the corresponding face direction is considered more natural; lowering bounds shifts sensitivity opposite the chosen direction.
    # - _PITCH_NATURAL_VAR/_YAW_NATURAL_VAR: raise -> calibration trusts the initial natural offset less and adapts to samples more quickly; lower -> initial offset is treated as more stable.
    # - _DCAM_UNCERTAIN_ALERT_THRESHOLD: raise -> larger model uncertainty is needed to report an uncertain camera; lower -> ordinary uncertainty is reported sooner.
    # - _DCAM_UNCERTAIN_ALERT_COUNT: raise -> sustained uncertainty must last longer to reach the offroad alert percentage; lower -> it advances sooner.
    # - _DCAM_UNCERTAIN_RESET_COUNT: raise -> more normal frames are needed to clear uncertainty; lower -> uncertainty clears sooner.
    # - _HI_STD_THRESHOLD: raise -> more uncertain pose values are still accepted as low-std; lower -> uncertain pose values switch to fallback sooner.
    # - _HI_STD_FALLBACK_TIME: raise -> high-uncertainty fallback takes longer; lower -> wheel-touch fallback activates sooner.
    # - _DISTRACTED_FILTER_TS: raise -> distraction changes are smoothed over more time; lower -> changes affect alerts faster.
    # - _POSE_CALIB_MIN_SPEED: raise -> pose calibration starts only at a higher road speed; lower -> calibration begins sooner at lower speeds.
    # - _POSE_OFFSET_MIN_COUNT: raise -> pose learning takes longer before calibrated thresholds apply; lower -> calibrated thresholds apply sooner.
    # - _POSE_OFFSET_MAX_COUNT: raise -> new pose samples remain influential for longer; lower -> learned statistics stabilize with less history.
    # - _WHEELPOS_CALIB_MIN_SPEED: raise -> left/right calibration waits for higher speed; lower -> calibration can begin sooner.
    # - _WHEELPOS_THRESHOLD: raise -> a stronger right-side probability is required to select RHD; lower -> weaker right-side evidence selects RHD sooner.
    # - _WHEELPOS_FILTER_MIN_COUNT: raise -> side calibration takes more samples; lower -> side calibration finishes sooner.
    # - _WHEELPOS_DATA_AVG: raise -> initial side estimate is biased toward RHD; lower -> it is biased toward LHD until calibration updates it.
    # - _WHEELPOS_DATA_VAR: raise -> the initial estimate adapts faster; lower -> calibration data has less influence until more samples arrive.
    # - _WHEELPOS_MAX_COUNT: raise -> track wheel-side history for more samples; lower -> fewer samples affect it (negative keeps it unlimited).
    # - _ALWAYS_ON_SLEEP_MAX_WARNINGS: raise -> permits more sleep warnings in this filter lifecycle; lower -> warnings stop sooner.
    # - _ALWAYS_ON_SLEEP_MIN_TIME: raise -> sleep evidence must remain continuous longer; lower -> warnings can appear sooner.
    # - _ALWAYS_ON_SLEEP_ALERT_COOLDOWN: raise -> warnings are separated by more time; lower -> warnings may repeat sooner.
    # - _ALWAYS_ON_SLEEP_POSE_WINDOW: raise -> movement is compared across a longer period; lower -> only recent movement is considered.
    # - _ALWAYS_ON_SLEEP_PHONE_THRESH: raise -> higher phone confidence is allowed before sleep evidence is invalidated; lower -> even mild phone use invalidates sleep evidence.
    # - _ALWAYS_ON_SLEEP_POSE_RANGE: raise -> more pose movement is allowed before invalidating sleep evidence; lower -> small movements invalidate it sooner.

    # https://eur-lex.europa.eu/legal-content/EN/TXT/PDF/?uri=OJ:L_202501899
    # Normal monitoring begins above 2.8 m/s (10 km/h); below this, low-speed exemptions apply.
    self._ALERT_MIN_SPEED = 2.8

    # Passive wheel-touch policy: level 1 at 5 s, level 2 at 15 s, and terminal alert at 25 s.
    self._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT = 5.
    self._WHEELTOUCH_POLICY_ALERT_2_TIMEOUT = 15.
    self._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT = 25.
    # Vision policy: level 1 at 5 s, level 2 at 8 s, and terminal alert at 13 s.
    self._VISION_POLICY_ALERT_1_TIMEOUT = 5.
    self._VISION_POLICY_ALERT_2_TIMEOUT = 8.
    self._VISION_POLICY_ALERT_3_TIMEOUT = 13.

    # Terminal alert is considered no-response after it is sustained for 5 seconds.
    self._NO_RESPONSE_TIMEOUT = 5.

    # Lockout activates after 2 terminal alerts or 1 no-response event.
    self._MAX_ALERT_3 = 100
    self._MAX_NO_RESPONSE = 2
    # Lockout durations are 1, 5, 15, and 30 minutes, converted to update frames.
    self._LOCKOUT_TIMES = [int(60 * n_min / DT_DMON) for n_min in [1, 5, 15, 30]]
    # Fifteen sleep level-one warnings trigger a lockout until restart.
    self._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT = 15
    # Count a sleep level-one warning no more than once every 20 seconds.
    self._SLEEP_ALERT_1_CNT_COOLDOWN = 20.

    # Maximum recovery speed is used near green awareness.
    self._TIMEOUT_RECOVERY_FACTOR_MAX = 5.
    # Minimum recovery speed is used while awareness is lower.
    self._TIMEOUT_RECOVERY_FACTOR_MIN = 1.25

    # A face is detected only above 70% model confidence.
    self._FACE_THRESHOLD = 0.7
    # An eye is visible only above 65% eye confidence.
    self._EYE_THRESHOLD = 105
    # Sunglasses with confidence at or above 90% suppress eye blink classification.
    self._SG_THRESHOLD = 0.9
    # Eye distraction triggers when the average blink probability exceeds 86.5%.
    self._BLINK_THRESHOLD = 0.865
    # Phone distraction triggers above 50% phone probability.
    self._PHONE_THRESH = 105
    # Sleep distraction triggers above 75% sleep probability.
    self._SLEEP_THRESH = 0.75
    # Certain sleep drains awareness twice as fast, so the unresponsive warnings come in half the time.
    self._SLEEP_AWARENESS_DECAY_FACTOR = 2.
    # Calibrated pitch distraction threshold is 0.3133 radians (about 18 degrees).
    self._POSE_PITCH_THRESHOLD = 0.3133
    # A slightly permissive pitch threshold is used when disengagement risk is low.
    self._POSE_PITCH_THRESHOLD_SLACK = 0.3237
    # Strict pitch threshold aliases the default calibrated threshold.
    self._POSE_PITCH_THRESHOLD_STRICT = self._POSE_PITCH_THRESHOLD
    # Calibrated yaw distraction threshold is 0.4020 radians (about 23 degrees).
    self._POSE_YAW_THRESHOLD = 0.4020
    # Slack yaw threshold is 0.5042 radians (about 29 degrees) at low disengagement risk.
    self._POSE_YAW_THRESHOLD_SLACK = 0.5042
    # Strict yaw threshold aliases the default calibrated threshold.
    self._POSE_YAW_THRESHOLD_STRICT = self._POSE_YAW_THRESHOLD
    # Steering angles below 30 degrees do not get removed from yaw error.
    self._POSE_YAW_MIN_STEER_DEG = 30
    # Convert excess steering angle into yaw correction using this factor.
    self._POSE_YAW_STEER_FACTOR = 0.15
    # Limit steering-induced yaw correction to 0.3927 radians (22.5 degrees).
    self._POSE_YAW_STEER_MAX_OFFSET = 0.3927
    # Start pose calibration with this pitch offset before learning the driver.
    self._PITCH_NATURAL_OFFSET = 0.011
    # Before pitch calibration, trigger pitch distraction above 0.449 radians.
    self._PITCH_NATURAL_THRESHOLD = 0.449
    # Start pose calibration with this yaw offset before learning the driver.
    self._YAW_NATURAL_OFFSET = 0.075
    # Start pitch variance filtering with this prior variance.
    self._PITCH_NATURAL_VAR = 3*0.01
    # Start yaw variance filtering with this prior variance.
    self._YAW_NATURAL_VAR = 3*0.05
    # Clamp the learned pitch offset so it cannot exceed this upper bound.
    self._PITCH_MAX_OFFSET = 0.124
    # Clamp the learned pitch offset so it cannot fall below this lower bound.
    self._PITCH_MIN_OFFSET = -0.0881
    # Clamp the learned yaw offset so it cannot exceed this upper bound.
    self._YAW_MAX_OFFSET = 0.289
    # Clamp the learned yaw offset so it cannot fall below this lower bound.
    self._YAW_MIN_OFFSET = -0.0246

    # Start uncertain-camera reporting when orientation uncertainty exceeds 0.1.
    self._DCAM_UNCERTAIN_ALERT_THRESHOLD = 0.1
    # Convert 60 seconds of uncertain reporting into update frames.
    self._DCAM_UNCERTAIN_ALERT_COUNT = int(60  / DT_DMON)
    # Convert 2 seconds of normal data into update frames.
    self._DCAM_UNCERTAIN_RESET_COUNT = int(2  / DT_DMON)
    # Pose with uncertainty below 0.3 rad is considered low-standard-deviation and reliable.
    self._HI_STD_THRESHOLD = 0.3
    # Fall back to wheel-touch policy after 10 seconds of high uncertainty.
    self._HI_STD_FALLBACK_TIME = int(10  / DT_DMON)
    # Smooth distraction with a 0.25-second time constant, about a 0.6 Hz cutoff.
    self._DISTRACTED_FILTER_TS = 0.25

    # Gather pose calibration samples only at or above 13 m/s (about 30 mph).
    self._POSE_CALIB_MIN_SPEED = 13
    # Finish pose calibration after 60 cumulative seconds of valid samples.
    self._POSE_OFFSET_MIN_COUNT = int(60 / DT_DMON)
    # Stop giving new pose samples extra weight after 360 seconds (6 minutes).
    self._POSE_OFFSET_MAX_COUNT = int(360 / DT_DMON)
    # Gather wheel-position calibration samples only at or above 11 m/s.
    self._WHEELPOS_CALIB_MIN_SPEED = 11
    # A calibrated right/left probability above 0.5 means right-hand wheel position.
    self._WHEELPOS_THRESHOLD = 0.5
    # Finish wheel-position calibration after 15 seconds of valid samples.
    self._WHEELPOS_FILTER_MIN_COUNT = int(15 / DT_DMON)
    # Initial wheel-position mean prior.
    self._WHEELPOS_DATA_AVG = 0.03
    # Initial wheel-position variance prior.
    self._WHEELPOS_DATA_VAR = 3*5.5e-5
    # Negative means wheel-position statistics have no fixed maximum sample count.
    self._WHEELPOS_MAX_COUNT = -1

    # Emit at most 3 always-on sleep warnings per filter lifecycle.
    self._ALWAYS_ON_SLEEP_MAX_WARNINGS = 3
    # Require 10 seconds of continuous valid always-on sleep evidence.
    self._ALWAYS_ON_SLEEP_MIN_TIME = 10.
    # Wait 60 seconds between always-on sleep warnings.
    self._ALWAYS_ON_SLEEP_ALERT_COOLDOWN = 60.
    # Use 5 seconds of pose samples for movement detection.
    self._ALWAYS_ON_SLEEP_POSE_WINDOW = 5.
    # Phone probability above 10% invalidates always-on sleep evidence.
    self._ALWAYS_ON_SLEEP_PHONE_THRESH = 0.1
    # Pose movement above 15 degrees invalidates always-on sleep evidence.
    self._ALWAYS_ON_SLEEP_POSE_RANGE = radians(15.)

class DriverPose:
  def __init__(self, settings):
    pitch_filter_raw_priors = (settings._PITCH_NATURAL_OFFSET, settings._PITCH_NATURAL_VAR, 2)  # Initial mean, variance, and weight for pitch.
    yaw_filter_raw_priors = (settings._YAW_NATURAL_OFFSET, settings._YAW_NATURAL_VAR, 2)  # Initial mean, variance, and weight for yaw.
    self.yaw = 0.  # Most recently computed horizontal face angle.
    self.pitch = 0.  # Most recently computed vertical face angle.
    self.pitch_offsetter = RunningStatFilter(raw_priors=pitch_filter_raw_priors, max_trackable=settings._POSE_OFFSET_MAX_COUNT)  # Learns natural pitch offset.
    self.yaw_offsetter = RunningStatFilter(raw_priors=yaw_filter_raw_priors, max_trackable=settings._POSE_OFFSET_MAX_COUNT)  # Learns natural yaw offset.
    self.calibrated = False  # True after enough pitch and yaw calibration samples are collected.
    self.low_std = True  # True until model uncertainty indicates unreliable pose samples.
    self.cfactor_pitch = 1.  # Dynamic multiplier for the calibrated pitch threshold.
    self.cfactor_yaw = 1.  # Dynamic multiplier for the calibrated yaw threshold.
    self.steer_yaw_offset = 0.  # Steering-angle-derived correction applied to yaw distraction.

class DriverBlink:
  def __init__(self):
    self.left = 0.  # Left-eye blink confidence.
    self.right = 0.  # Right-eye blink confidence.

class AlwaysOnSleepFilter:
  def __init__(self, settings):
    self.settings = settings  # Stores monitoring thresholds used by the filter.
    self.window_size = int(settings._ALWAYS_ON_SLEEP_POSE_WINDOW / DT_DMON) + 1  # Number of pose samples in the movement window.
    self.pose_samples = np.empty((self.window_size, 3))  # Preallocated array for pitch, yaw, and roll samples.
    self.warning_cooldown = 0  # Remaining frames before another warning may be emitted.
    self.warning_count = 0  # Number of warnings emitted by this filter instance.
    self.reset()  # Initializes the rolling valid frame count and warning state.

  def reset(self):
    self.frames = 0  # Resets the count of continuous valid always-on samples.
    self.warning = False  # Clears the current warning output.

  def update(self, driver_data):
    self.pose_samples[self.frames % self.window_size] = driver_data.faceOrientation  # Adds this frame's pose to the ring buffer.
    self.frames += 1  # Advances the count of seen pose samples.
    if driver_data.sleepProb <= self.settings._SLEEP_THRESH or driver_data.phoneProb > self.settings._ALWAYS_ON_SLEEP_PHONE_THRESH or \
       np.ptp(self.pose_samples[:min(self.frames, self.window_size)], axis=0).max() > self.settings._ALWAYS_ON_SLEEP_POSE_RANGE:
      self.frames = 0  # Invalidates the sleep window for non-sleep, phone-use, or excessive pose movement.

  def update_warning(self, enabled):
    self.warning_cooldown = max(0, self.warning_cooldown - 1)  # Decrements and clamps the warning cooldown.
    self.warning = enabled and self.warning_count < self.settings._ALWAYS_ON_SLEEP_MAX_WARNINGS and self.warning_cooldown == 0 and \
                   self.frames >= int(self.settings._ALWAYS_ON_SLEEP_MIN_TIME / DT_DMON) + 1  # Warning is true only under all enabled conditions.
    if self.warning:
      self.warning_count += 1  # Records that another always-on warning was emitted.
      self.warning_cooldown = int(self.settings._ALWAYS_ON_SLEEP_ALERT_COOLDOWN / DT_DMON)  # Starts a cooldown between warnings.

# Model output coordinates refer to the center of an undistorted and leveled cabin image.
ref_undistorted_cam = DEVICE_CAMERAS[("tici", "ar0231")].cabin  # Selects the reference cabin camera calibration.
cabin_undistorted_FL = 598.0  # Reference cabin camera focal length used for face-angle conversion.
cabin_undistorted_W, cabin_undistorted_H = (ref_undistorted_cam.width, ref_undistorted_cam.height)  # Reference image dimensions.

def face_orientation_from_model(orient_model, pos_model, rpy_calib):
  pitch_model = orient_model[0]  # Extracts modeled pitch, typically the first orientation component.
  yaw_model = orient_model[1]  # Extracts modeled yaw, typically the second orientation component.

  face_pixel_position = ((pos_model[0]+0.5)*cabin_undistorted_W, (pos_model[1]+0.5)*cabin_undistorted_H)  # Converts normalized face position to pixels.
  yaw_focal_angle = atan2(face_pixel_position[0] - cabin_undistorted_W//2, cabin_undistorted_FL)  # Converts horizontal offset into yaw angle.
  pitch_focal_angle = atan2(face_pixel_position[1] - cabin_undistorted_H//2, cabin_undistorted_FL)  # Converts vertical offset into pitch angle.

  pitch = pitch_model + pitch_focal_angle  # Adds camera pitch offset to the model's pitch estimate.
  yaw = -yaw_model + yaw_focal_angle  # Applies sign correction and camera yaw offset to the model estimate.

  pitch -= rpy_calib[1]  # Removes calibrated camera pitch rotation.
  yaw -= rpy_calib[2]  # Removes calibrated camera yaw rotation.
  return pitch, yaw  # Returns the final level pitch and yaw angles.


class DriverMonitoring:
  def __init__(self, rhd_saved=False, settings=None, always_on=False, allow_manumatic=False):
    # Initialize policy settings.
    self.settings = settings if settings is not None else DRIVER_MONITOR_SETTINGS()  # Uses custom settings or the default safety thresholds.
    self.always_on_sleep_filter = AlwaysOnSleepFilter(self.settings)  # Creates the always-on sleep warning tracker.

    # init driver status
    wheelpos_filter_raw_priors = (self.settings._WHEELPOS_DATA_AVG, self.settings._WHEELPOS_DATA_VAR, 2)  # Initial mean, variance, and weight for wheel side.
    self.wheelpos_offsetter = RunningStatFilter(raw_priors=wheelpos_filter_raw_priors, max_trackable=self.settings._WHEELPOS_MAX_COUNT)  # Learns whether the driver sits on the right or left.
    self.pose = DriverPose(settings=self.settings)  # Stores driver face pose and learned offsets.
    self.blink = DriverBlink()  # Stores left/right eye blink probabilities.
    self.phone_prob = 0.  # Initial probability that the model sees a phone.
    self.sleep_prob = 0.  # Initial probability that the model sees a sleeping driver.

    self.alert_level = AlertLevel.none  # Starts with no active warning level.
    self.always_on = always_on  # Enables always-on mode behavior when requested.
    self.allow_manumatic = allow_manumatic  # Allows the manumatic gear state for valid engagement.
    self.distracted_types = defaultdict(bool)  # Maps distraction categories to boolean values.
    self.driver_distracted = False  # Overall current distraction decision.
    self.driver_distraction_filter = FirstOrderFilter(0., self.settings._DISTRACTED_FILTER_TS, DT_DMON)  # Smooths overall distraction state.
    self.wheel_on_right = False  # Initially assumes the wheel is on the left side.
    self.wheel_on_right_last = None  # Remembers the previous stable right/left wheel state.
    self.wheel_on_right_default = rhd_saved  # Uses persisted seating position until calibration is complete.
    self.face_detected = False  # True only when model face confidence exceeds the threshold.
    self.sleep_alert_1_cnt = 0  # Counts level-one sleep warnings.
    self.sleep_alert_1_cnt_cooldown = 0  # Frames remaining before another sleep warning can count.
    self.alert_3_cnt = 0  # Counts entries into terminal alert level.
    self.cnt_since_alert_3 = 0  # Counts frames spent continuously at terminal alert.
    self.no_response_timeout = int(self.settings._NO_RESPONSE_TIMEOUT / DT_DMON)  # Terminal-alert frames before no-response count.
    self.no_response_cnt = 0  # Counts sustained no-response terminal alerts.
    self.lockout_active = Params().get_bool("DriverTooDistracted")  # Restores active lockout state from persistent parameters.
    self.lockout_count = Params().get("DriverLockoutCount") or 0  # Restores the cumulative lockout count.
    self.lockout_duration = self.settings._LOCKOUT_TIMES[min(max(self.lockout_count - 1, 0), len(self.settings._LOCKOUT_TIMES) - 1)]  # Selects lockout duration for the restored count.
    self.lockout_time_elapsed = 0  # Frames elapsed in the current lockout.
    self.step_change = 0.  # Awareness change applied per update frame.
    self.active_policy = MonitoringPolicy.vision  # Starts with face-based vision monitoring.
    self.driver_interacting = False  # Whether steering or accelerator input indicates interaction.
    self.op_engaged_prev = False  # Previous openpilot engagement state used for reset detection.
    self.is_model_uncertain = False  # True after prolonged high pose uncertainty.
    self.hi_stds = 0  # Count of high-uncertainty frames.
    self.model_std_max = 0.  # Largest current face orientation uncertainty.
    self.threshold_alert_1 = 0.  # Awareness value at which level-one alert begins.
    self.threshold_alert_2 = 0.  # Awareness value at which level-two alert begins.
    self.dcam_uncertain_cnt = 0  # Count of uncertain camera-model intervals.
    self.dcam_reset_cnt = 0  # Count of normal intervals used to reset uncertainty.

    self._reset_awareness()  # Starts awareness fully restored.
    self._set_policy(MonitoringPolicy.vision)  # Initializes policy thresholds and awareness behavior.

  def _reset_awareness(self):
    # Restore monitoring to green; full awareness means no active alert.
    self.awareness = 1.
    # Preserve full awareness as the fallback value for the vision policy.
    self.last_vision_awareness = 1.
    # Preserve full awareness as the fallback value for the wheel-touch policy.
    self.last_wheeltouch_awareness = 1.

  def _set_policy(self, target_policy):
    # Once orange alert or red terminal state is reached, do not exploit a policy switch.
    if self.active_policy == MonitoringPolicy.vision and self.awareness <= self.threshold_alert_2:
      if target_policy == MonitoringPolicy.vision:
        # A vision-policy terminal countdown decreases awareness by 1/13 per frame.
        self.step_change = DT_DMON / self.settings._VISION_POLICY_ALERT_3_TIMEOUT
      else:
        # Switching to passive policy is blocked here, so awareness does not change.
        self.step_change = 0.
      return  # no exploit after orange alert
    elif self.awareness <= 0.:
      # A red state stays red until awareness is reset by disengagement/reset logic.
      return

    if target_policy == MonitoringPolicy.vision:
      # Switching from passive to vision restores the saved vision awareness to avoid a false alert.
      if self.active_policy != MonitoringPolicy.vision:
        self.last_wheeltouch_awareness = self.awareness
        self.awareness = self.last_vision_awareness

      # For 13-second terminal timeout: level one starts at 0.6154 and level two at 0.3846.
      self.threshold_alert_1 = 1. - self.settings._VISION_POLICY_ALERT_1_TIMEOUT / self.settings._VISION_POLICY_ALERT_3_TIMEOUT
      self.threshold_alert_2 = 1. - self.settings._VISION_POLICY_ALERT_2_TIMEOUT / self.settings._VISION_POLICY_ALERT_3_TIMEOUT
      # Example: at 50 Hz (DT_DMON = 0.02), awareness decreases by 0.001538 per frame.
      self.step_change = DT_DMON / self.settings._VISION_POLICY_ALERT_3_TIMEOUT
      self.active_policy = MonitoringPolicy.vision
    else:
      if self.active_policy == MonitoringPolicy.vision:
        self.last_vision_awareness = self.awareness
        self.awareness = self.last_wheeltouch_awareness

      # For 25-second terminal timeout: level one starts at 0.8 and level two at 0.4.
      self.threshold_alert_1 = 1. - self.settings._WHEELTOUCH_POLICY_ALERT_1_TIMEOUT / self.settings._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT
      self.threshold_alert_2 = 1. - self.settings._WHEELTOUCH_POLICY_ALERT_2_TIMEOUT / self.settings._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT
      # Example: at 50 Hz, awareness decreases by 0.0008 per frame.
      self.step_change = DT_DMON / self.settings._WHEELTOUCH_POLICY_ALERT_3_TIMEOUT
      self.active_policy = MonitoringPolicy.wheeltouch

  def _set_pose_strictness(self, brake_disengage_prob, car_speed):
    # Save the probability that braking may disengage openpilot.
    bp = brake_disengage_prob
    # Speed-dependent scale makes threshold handling more conservative near the calibration range.
    k1 = max(-0.00156*((car_speed-16)**2)+0.6, 0.2)
    # Clamp normalized disengagement probability to the 0 to 0.5 interpolation range.
    bp_normal = max(min(bp / k1, 0.5),0)
    # Interpolate pitch threshold: 0.3237 rad when attentive risk is low, 0.3133 rad when strict.
    self.pose.cfactor_pitch = np.interp(bp_normal, [0, 0.5],
                                           [self.settings._POSE_PITCH_THRESHOLD_SLACK,
                                            self.settings._POSE_PITCH_THRESHOLD_STRICT]) / self.settings._POSE_PITCH_THRESHOLD
    # Interpolate yaw threshold: 0.5042 rad when risk is low, 0.4020 rad when strict.
    self.pose.cfactor_yaw = np.interp(bp_normal, [0, 0.5],
                                           [self.settings._POSE_YAW_THRESHOLD_SLACK,
                                            self.settings._POSE_YAW_THRESHOLD_STRICT]) / self.settings._POSE_YAW_THRESHOLD

  def _get_distracted_types(self):
    # Rebuild the distraction category flags on every monitoring update.
    self.distracted_types = defaultdict(bool)

    if not self.pose.calibrated:
      # Before calibration, compare pose against fixed natural offsets.
      pitch_error = self.pose.pitch - self.settings._PITCH_NATURAL_OFFSET
      yaw_error = self.pose.yaw - self.settings._YAW_NATURAL_OFFSET
    else:
      # After calibration, compare pose against a clamped learned natural offset.
      pitch_error = self.pose.pitch - min(max(self.pose.pitch_offsetter.filtered_stat.mean(),
                                                       self.settings._PITCH_MIN_OFFSET), self.settings._PITCH_MAX_OFFSET)
      yaw_error = self.pose.yaw - min(max(self.pose.yaw_offsetter.filtered_stat.mean(),
                                                    self.settings._YAW_MIN_OFFSET), self.settings._YAW_MAX_OFFSET)
    # Positive pitch means facing upward and is intentionally not limited.
    pitch_error = 0 if pitch_error > 0 else abs(pitch_error) # no positive pitch limit

    if yaw_error * self.pose.steer_yaw_offset > 0: # unidirectional
      # Steering turns the driver's face opposite the road curve; remove that steering-induced component.
      yaw_error = max(abs(yaw_error) - min(abs(self.pose.steer_yaw_offset), self.settings._POSE_YAW_STEER_MAX_OFFSET), 0.)
    else:
      yaw_error = abs(yaw_error)

    # Example: calibrated yaw is distracted when yaw_error exceeds about 0.4020 rad (23 degrees).
    pitch_threshold = self.settings._POSE_PITCH_THRESHOLD * self.pose.cfactor_pitch if self.pose.calibrated else self.settings._PITCH_NATURAL_THRESHOLD
    yaw_threshold = self.settings._POSE_YAW_THRESHOLD * self.pose.cfactor_yaw

    # Pose triggers if pitch or yaw exceeds its threshold.
    self.distracted_types['pose'] = bool((pitch_error > pitch_threshold) or (yaw_error > yaw_threshold))
    # Eye triggers when the average left/right blink probability is above 0.865.
    self.distracted_types['eye'] = bool((self.blink.left + self.blink.right)*0.5 > self.settings._BLINK_THRESHOLD)
    # Phone triggers above 50% phone probability.
    self.distracted_types['phone'] = bool(self.phone_prob > self.settings._PHONE_THRESH)
    # Sleep triggers above 75% sleep probability.
    self.distracted_types['sleep'] = bool(self.sleep_prob > self.settings._SLEEP_THRESH)

  def _update_states(self, driver_state, cal_rpy, car_speed, op_engaged, lowspeed, demo_mode=False, steering_angle_deg=0.):
    # Reset always-on sleep counting whenever openpilot engagement changes.
    if op_engaged != self.op_engaged_prev:
      self.always_on_sleep_filter.reset()
    self.op_engaged_prev = op_engaged

    # Read the model probability that the driver sits on the right side.
    rhd_pred = driver_state.wheelOnRightProb
    # Calibrate side position only above 11 m/s when at least one face is detected.
    if car_speed > self.settings._WHEELPOS_CALIB_MIN_SPEED and (driver_state.leftDriverData.faceProb > self.settings._FACE_THRESHOLD or
                                          driver_state.rightDriverData.faceProb > self.settings._FACE_THRESHOLD):
      self.wheelpos_offsetter.push_and_update(rhd_pred)

    # Fifteen seconds of wheel-position samples complete right/left calibration.
    wheelpos_calibrated = self.wheelpos_offsetter.filtered_stat.n >= self.settings._WHEELPOS_FILTER_MIN_COUNT
    if wheelpos_calibrated or demo_mode:
      # Right side is selected when calibrated probability exceeds 0.5.
      self.wheel_on_right = self.wheelpos_offsetter.filtered_stat.M > self.settings._WHEELPOS_THRESHOLD
    else:
      # Use the persisted saved side until calibration finishes.
      self.wheel_on_right = self.wheel_on_right_default
    # Preserve the selected side during engagement to avoid policy switching.
    if op_engaged and self.wheel_on_right_last is not None and self.wheel_on_right_last != self.wheel_on_right and not demo_mode:
      self.wheel_on_right = self.wheel_on_right_last
    # Select driver model data from the inferred wheel side.
    driver_data = driver_state.rightDriverData if self.wheel_on_right else driver_state.leftDriverData
    # If model arrays are incomplete, invalidate the update and reset always-on sleep state.
    if not all(len(x) > 0 for x in (driver_data.faceOrientation, driver_data.facePosition,
                                    driver_data.faceOrientationStd, driver_data.facePositionStd)):
      self.always_on_sleep_filter.reset()
      return

    # Face detected only if confidence exceeds 70%.
    self.face_detected = driver_data.faceProb > self.settings._FACE_THRESHOLD
    # Convert normalized model position and orientation into vehicle-level pitch/yaw.
    self.pose.pitch, self.pose.yaw = face_orientation_from_model(driver_data.faceOrientation, driver_data.facePosition, cal_rpy)
    # Remove steering angles below 30 degrees and scale the remaining angle into yaw correction.
    steer_d = max(abs(steering_angle_deg) - self.settings._POSE_YAW_MIN_STEER_DEG, 0.)
    self.pose.steer_yaw_offset = radians(steer_d) * -np.sign(steering_angle_deg) * self.settings._POSE_YAW_STEER_FACTOR
    # Mirror pitch/yaw correction for right-hand-drive vehicles.
    if self.wheel_on_right:
      self.pose.yaw *= -1
      self.pose.steer_yaw_offset *= -1
    self.wheel_on_right_last = self.wheel_on_right
    # Maximum orientation uncertainty determines whether the vision pose is reliable.
    self.model_std_max = max(driver_data.faceOrientationStd[0], driver_data.faceOrientationStd[1])
    self.pose.low_std = self.model_std_max < self.settings._HI_STD_THRESHOLD
    # Eye blink requires a visible eye with no sunglasses; both sides are scored separately.
    self.blink.left = driver_data.leftBlinkProb * (driver_data.leftEyeProb > self.settings._EYE_THRESHOLD) \
                      * (driver_data.sunglassesProb < self.settings._SG_THRESHOLD)
    self.blink.right = driver_data.rightBlinkProb * (driver_data.rightEyeProb > self.settings._EYE_THRESHOLD) \
                      * (driver_data.sunglassesProb < self.settings._SG_THRESHOLD)
    # Store phone and sleep probabilities for distraction classification.
    self.phone_prob = driver_data.phoneProb
    self.sleep_prob = driver_data.sleepProb

    # Classify pose, eye, phone, and sleep distractions for this frame.
    self._get_distracted_types()
    # Overall distraction requires a category, a detected face, and low pose uncertainty.
    self.driver_distracted = any(self.distracted_types.values()) and driver_data.faceProb > self.settings._FACE_THRESHOLD and self.pose.low_std
    # Smooth boolean distraction with a first-order filter; example threshold is about 0.63 for certain distraction.
    self.driver_distraction_filter.update(self.driver_distracted)

    # Update pose calibration only while the face is valid, speed exceeds 13 m/s, pose is reliable,
    # and the openpilot-disengaged or attentive condition is met.
    if self.face_detected and car_speed > self.settings._POSE_CALIB_MIN_SPEED and self.pose.low_std and (not op_engaged or not self.driver_distracted):
      self.pose.pitch_offsetter.push_and_update(self.pose.pitch)
      self.pose.yaw_offsetter.push_and_update(self.pose.yaw)

    # Pose is calibrated after 60 seconds of valid cumulative samples in both offset filters.
    self.pose.calibrated = self.pose.pitch_offsetter.filtered_stat.n >= self.settings._POSE_OFFSET_MIN_COUNT and \
                           self.pose.yaw_offsetter.filtered_stat.n >= self.settings._POSE_OFFSET_MIN_COUNT

    # Track how long the face model remains uncertain, unless low-speed or normal-reset conditions apply.
    if self.face_detected and not self.driver_distracted:
      dcam_uncertain = self.model_std_max > self.settings._DCAM_UNCERTAIN_ALERT_THRESHOLD
      if dcam_uncertain and not lowspeed:
        self.dcam_uncertain_cnt += 1
        self.dcam_reset_cnt = 0
      else:
        self.dcam_reset_cnt += 1
        # Two seconds of normal data clears the uncertain-camera counter.
        if self.dcam_reset_cnt > self.settings._DCAM_UNCERTAIN_RESET_COUNT:
          self.dcam_uncertain_cnt = 0

    # Example: after 10 seconds of high uncertainty (about 500 frames), switch to wheel-touch policy.
    self.is_model_uncertain = self.hi_stds >= self.settings._HI_STD_FALLBACK_TIME
    self._set_policy(MonitoringPolicy.vision if self.face_detected and not self.is_model_uncertain else MonitoringPolicy.wheeltouch)
    if self.face_detected:
      if self.pose.low_std:
        # Reliable face model clears the high-uncertainty fallback counter.
        self.hi_stds = 0
        if not lowspeed:
          # Outside low speed, update always-on sleep evidence.
          self.always_on_sleep_filter.update(driver_data)
        else:
          # Low speed resets always-on sleep evidence to avoid false sleep warnings.
          self.always_on_sleep_filter.reset()
      else:
        if not self.driver_distracted:
          # Count high uncertainty only when the driver is not already clearly distracted.
          self.hi_stds += 1
        self.always_on_sleep_filter.reset()
    else:
      # Missing face resets always-on sleep evidence.
      self.always_on_sleep_filter.reset()

  def _update_events(self, driver_engaged, op_engaged, lowspeed, wrong_gear):
    # Update always-on warning and decrement warning cooldown before assessing alerts.
    self.always_on_sleep_filter.update_warning(self.active_policy == MonitoringPolicy.vision)
    self.sleep_alert_1_cnt_cooldown = max(self.sleep_alert_1_cnt_cooldown - 1, 0)
    # Keep the previous level so the code can detect a transition into level one.
    alert_level_prev = self.alert_level
    self.alert_level = AlertLevel.none
    self.driver_interacting = driver_engaged

    # Two terminal-alert entries or one no-response entry activate lockout.
    if self.alert_3_cnt >= self.settings._MAX_ALERT_3 or self.no_response_cnt >= self.settings._MAX_NO_RESPONSE:
      if not self.lockout_active:
        self.lockout_count += 1
        self.lockout_duration = self.settings._LOCKOUT_TIMES[min(self.lockout_count - 1, len(self.settings._LOCKOUT_TIMES) - 1)]
        Params().put("DriverLockoutCount", self.lockout_count)
      self.lockout_active = True

    # Advance lockout timer in frames, then clear counters after the configured duration.
    if self.lockout_active and self.sleep_alert_1_cnt < self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT:
      self.lockout_time_elapsed += 1
      if self.lockout_time_elapsed > self.lockout_duration:
        self.lockout_active = False
        self.alert_3_cnt = 0
        self.cnt_since_alert_3 = 0
        self.no_response_cnt = 0
        self.lockout_time_elapsed = 0

    # Always-on mode only suppresses disengagement reset if the gear is valid.
    always_on_valid = self.always_on and not wrong_gear
    # Reset when disengaged; always-on mode resets only on red unless the normal policy is interacting.
    if (self.driver_interacting and self.awareness > 0 and self.active_policy == MonitoringPolicy.wheeltouch) or \
       (not always_on_valid and not op_engaged) or \
       (always_on_valid and not op_engaged and self.awareness <= 0):
      self._reset_awareness()
      return

    # Certain distraction requires filtered probability above 0.63 plus clear category and face.
    certainly_distracted = self.driver_distraction_filter.x > 0.63 and self.driver_distracted and self.face_detected
    # Missing or uncertain face is treated as potentially distracted.
    maybe_distracted = self.is_model_uncertain or not self.face_detected

    # Certain sleep drains awareness faster (never slower) than other distraction.
    sleeping = certainly_distracted and self.distracted_types['sleep']
    distraction_step = self.step_change * (max(1., self.settings._SLEEP_AWARENESS_DECAY_FACTOR) if sleeping else 1.)

    # Snapshot awareness before this frame, and predict whether one step will reach level one/red.
    awareness_prev = self.awareness
    _reaching_alert_1 = self.awareness - distraction_step <= self.threshold_alert_1
    _reaching_alert_3 = self.awareness - distraction_step <= 0
    # Low speed exempts the first reaching-level-one countdown.
    lowspeed_exemption = lowspeed and _reaching_alert_1
    # Always-on disengaged mode exempts terminal depletion when reaching red.
    always_on_exemption = always_on_valid and not op_engaged and _reaching_alert_3

    # Restore awareness when the filtered distraction drops below 0.37 and face/pose are valid,
    # or when a low-speed exemption applies.
    if self.awareness > 0 and \
       ((self.driver_distraction_filter.x < 0.37 and self.face_detected and self.pose.low_std) or lowspeed_exemption):
      if self.driver_interacting:
        self._reset_awareness()
        return
      # Faster recovery is used near green; awareness is clamped at 1.0.
      self.awareness = min(self.awareness + ((self.settings._TIMEOUT_RECOVERY_FACTOR_MAX-self.settings._TIMEOUT_RECOVERY_FACTOR_MIN)*
                                             (1.-self.awareness)+self.settings._TIMEOUT_RECOVERY_FACTOR_MIN)*self.step_change, 1.)
      if self.awareness == 1.:
        # Keep passive-policy fallback awareness from falling while vision is recovering.
        self.last_wheeltouch_awareness = min(self.last_wheeltouch_awareness + self.step_change, 1.)
      # Once awareness clears orange, suppress the alert banner for this frame.
      if self.awareness > self.threshold_alert_2:
        return

    if certainly_distracted or maybe_distracted:
      # Count distraction unless low-speed red is exempt or always-on disengaged red is exempt.
      if not (lowspeed_exemption or always_on_exemption):
        self.awareness = max(self.awareness - distraction_step, -0.1)

    # At awareness zero or below, the terminal alert requires disengagement.
    if self.awareness <= 0.:
      self.alert_level = AlertLevel.three
      if awareness_prev > 0.:
        # First terminal entry increments terminal-alert count.
        self.alert_3_cnt += 1
        self.cnt_since_alert_3 = 0
      else:
        # Subsequent terminal frames count sustained no-response time.
        self.cnt_since_alert_3 += 1
      # Example: after five seconds continuously red, increment no-response count once.
      if self.cnt_since_alert_3 == self.no_response_timeout:
        self.no_response_cnt += 1
    else:
      # Awareness at or below level-two threshold triggers orange; at or below level-one triggers yellow.
      if self.awareness <= self.threshold_alert_2:
        self.alert_level = AlertLevel.two
      elif self.awareness <= self.threshold_alert_1:
        self.alert_level = AlertLevel.one
        # A sleep-first-entry level-one warning can count toward restart lockout every 20 seconds.
        if alert_level_prev == AlertLevel.none and self.active_policy == MonitoringPolicy.vision and \
           certainly_distracted and self.distracted_types['sleep'] and self.sleep_alert_1_cnt_cooldown == 0:
          self.sleep_alert_1_cnt = min(self.sleep_alert_1_cnt + 1, self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT)
          self.sleep_alert_1_cnt_cooldown = int(self.settings._SLEEP_ALERT_1_CNT_COOLDOWN / DT_DMON)
          # Fifteen counted sleep warnings activate restart lockout.
          self.lockout_active |= self.sleep_alert_1_cnt >= self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT

  def get_state_packet(self, valid=True):
    # Build a valid or invalid driverMonitoringState packet for output to cereal.
    dat = messaging.new_message('driverMonitoringState', valid=valid)
    dm = dat.driverMonitoringState

    # Export lockout state, count, and remaining duration.
    dm.lockout = self.lockout_active
    dm.lockoutCount = self.lockout_count
    dm.lockoutUntilRestart = self.sleep_alert_1_cnt >= self.settings._EXCESSIVE_SLEEP_ALERT_LOCKOUT_COUNT
    if self.lockout_active and not dm.lockoutUntilRestart:
      # Report at least one minute while a timed lockout is active.
      dm.lockoutMinutesRemaining = max(1, round((self.lockout_duration - self.lockout_time_elapsed) * DT_DMON / 60.))
    # Export terminal, sleep, and no-response counters.
    dm.alert3Count = self.alert_3_cnt
    dm.sleepAlert1Count = self.sleep_alert_1_cnt
    dm.noResponseCount = self.no_response_cnt
    dm.noResponseForceDecel = self.alert_level == AlertLevel.three and self.cnt_since_alert_3 >= self.no_response_timeout
    dm.alwaysOn = self.always_on
    dm.alwaysOnLockout = self.always_on and self.awareness <= self.threshold_alert_2
    dm.alertLevel = self.alert_level
    dm.activePolicy = self.active_policy
    dm.isRHD = self.wheel_on_right
    # Example: if 7.5 of 15 wheel-side samples are present, right/left calibration is 50%.
    dm.rhdCalibration.calibratedPercent = to_percent(self.wheelpos_offsetter.filtered_stat.n / self.settings._WHEELPOS_FILTER_MIN_COUNT)
    dm.rhdCalibration.offset = self.wheelpos_offsetter.filtered_stat.M

    # Export vision-awareness percentage; a saved value is used while passive policy is active.
    dm.visionPolicyState.awarenessPercent = to_percent(self.last_vision_awareness if self.active_policy != MonitoringPolicy.vision else self.awareness)
    # Export the vision per-frame awareness step, or zero if passive policy is active.
    dm.visionPolicyState.awarenessStep = self.step_change if self.active_policy == MonitoringPolicy.vision else 0.
    # Export the four distraction categories and overall face reliability.
    dm.visionPolicyState.isDistracted = self.driver_distracted
    dm.visionPolicyState.distractedTypes.pose = self.distracted_types['pose']
    dm.visionPolicyState.distractedTypes.eye = self.distracted_types['eye']
    dm.visionPolicyState.distractedTypes.phone = self.distracted_types['phone']
    dm.visionPolicyState.distractedTypes.sleep = self.distracted_types['sleep']
    dm.visionPolicyState.faceDetected = self.face_detected
    dm.visionPolicyState.pose.pitch = self.pose.pitch
    dm.visionPolicyState.pose.yaw = self.pose.yaw
    dm.visionPolicyState.pose.calibrated = self.pose.calibrated
    dm.visionPolicyState.pose.pitchCalib.calibratedPercent = to_percent(self.pose.pitch_offsetter.filtered_stat.n / self.settings._POSE_OFFSET_MIN_COUNT)
    dm.visionPolicyState.pose.pitchCalib.offset = self.pose.pitch_offsetter.filtered_stat.M
    dm.visionPolicyState.pose.yawCalib.calibratedPercent = to_percent(self.pose.yaw_offsetter.filtered_stat.n / self.settings._POSE_OFFSET_MIN_COUNT)
    dm.visionPolicyState.pose.yawCalib.offset = self.pose.yaw_offsetter.filtered_stat.M
    dm.visionPolicyState.pose.uncertainty = self.model_std_max
    dm.visionPolicyState.wheeltouchFallbackPercent = to_percent(self.hi_stds / self.settings._HI_STD_FALLBACK_TIME)
    dm.visionPolicyState.uncertainOffroadAlertPercent = to_percent(self.dcam_uncertain_cnt / self.settings._DCAM_UNCERTAIN_ALERT_COUNT)
    dm.visionPolicyState.alwaysOnSleep.warning = self.always_on_sleep_filter.warning
    dm.visionPolicyState.alwaysOnSleep.validCount = self.always_on_sleep_filter.frames
    dm.visionPolicyState.alwaysOnSleep.cooldownCount = self.always_on_sleep_filter.warning_cooldown

    dm.wheeltouchPolicyState.awarenessPercent = to_percent(self.last_wheeltouch_awareness if self.active_policy == MonitoringPolicy.vision else self.awareness)
    dm.wheeltouchPolicyState.awarenessStep = 0. if self.active_policy == MonitoringPolicy.vision else self.step_change
    dm.wheeltouchPolicyState.driverInteracting = self.driver_interacting
    return dat

  def run_step(self, sm, demo=False, aol_lateral_engaged=False):
    # Demo mode supplies fixed high-speed, engaged-looking inputs instead of live subscriptions.
    if demo:
      car_speed = 30
      enabled = True
      wrong_gear = False
      lowspeed = False
      driver_engaged = False
      brake_disengage_prob = 1.0
      steering_angle_deg = 0.0
      rpyCalib = [0., 0., 0.]
    else:
      # Live mode reads vehicle speed from the car state.
      car_speed = sm['carState'].vEgo
      # Openpilot is enabled by normal selfdrive engagement or always-on lateral engagement.
      enabled = sm['selfdriveState'].enabled or aol_lateral_engaged
      # Build allowed gear states according to whether manumatic is permitted.
      allowed_gears = (
        (car.CarState.GearShifter.drive, car.CarState.GearShifter.low, car.CarState.GearShifter.manumatic)
        if self.allow_manumatic else
        (car.CarState.GearShifter.drive, car.CarState.GearShifter.low)
      )
      # Example: reverse or park is wrong gear and resets can differ in always-on mode.
      wrong_gear = sm['carState'].gearShifter not in allowed_gears
      # Low speed applies when vehicle speed is below 2.8 m/s.
      lowspeed = car_speed < self.settings._ALERT_MIN_SPEED
      # Driver interaction means steering or accelerator pedal input.
      driver_engaged = sm['carState'].steeringPressed or sm['carState'].gasPressed
      # Brake disengagement probability forecasts whether the next 2 seconds may end engagement.
      brake_disengage_prob = sm['modelV2'].meta.disengagePredictions.brakeDisengageProbs[0] # brake disengage prob in next 2s
      # Steering angle is used to remove road-curve-induced yaw from pose distraction.
      steering_angle_deg = sm['carState'].steeringAngleDeg
      # Camera extrinsics calibration supplies pitch/yaw correction for face angles.
      rpyCalib = sm['extrinsicsCalibration'].rpyCalib

    # Configure dynamic pose thresholds from brake risk and current speed.
    self._set_pose_strictness(
      brake_disengage_prob=brake_disengage_prob,
      car_speed=car_speed,
    )

    # Parse data from dmonitoringmodeld
    self._update_states(
      driver_state=sm['driverStateV2'],
      cal_rpy=rpyCalib,
      car_speed=car_speed,
      op_engaged=enabled,
      lowspeed=lowspeed,
      demo_mode=demo,
      steering_angle_deg=steering_angle_deg,
    )

    # Update distraction events
    self._update_events(
      driver_engaged=driver_engaged,
      op_engaged=enabled,
      lowspeed=lowspeed,
      wrong_gear=wrong_gear,
    )

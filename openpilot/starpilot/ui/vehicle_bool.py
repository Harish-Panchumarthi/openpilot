"""Confirmation text for parked vehicle preferences."""

from openpilot.starpilot.car.volkswagen.preferences import MUTE_CLUSTER_TAKEOVER

VEHICLE_BOOL_KEYS = frozenset((MUTE_CLUSTER_TAKEOVER, "KonaRadarTesting", "AlphaLongitudinalEnabled", "SubaruAvhStartup", "SubaruStopStartOff", "SubaruSNG",
                              "SubaruRedneckCruise", "RedneckCruise", "SLCCruiseAdjustments", "ToyotaEnhancedBsm", "ToyotaDashDistanceSync",
                              "GMPedalLongitudinal", "DisableOpenpilotLongitudinal", "LongPitch", "VoltSNG", "SNGHack", "GMAutoHold", "VoltOnePedalMode",
                              "TeslaCoopSteering", "TeslaAOLDisengageOnBrake", "TeslaSpeedSync", "TeslaParkOffroad", "PassingAssist", "ParkingSensorAlerts",
                              "BrakeToStopAlerts",
                              "SharpCurveAlerts", "TrafficStoppedAlerts", "StockStopSignAlerts", "ManualStopAlerts",
                              "RearSeatBeltAlerts", "VoiceAlerts", "UnverifiedDashboardSpeedLimit",
                              "RemoteStartBootsComma", "HKGRemoteStartBootsComma", "IgnoreIgnitionLine", "TeslaWakeOnCAN"))


def confirmation_question(request):
  if request.value not in ("On", "Off"):
    raise ValueError("Unsupported vehicle preference value")
  verb = "Enable" if request.value == "On" else "Disable"
  from openpilot.starpilot.ui.panda_wake_feature import LABELS
  if request.key in LABELS:
    return f"{verb} {LABELS[request.key][0].lower()}? This changes Panda firmware after the next device restart."
  if request.key == "KonaRadarTesting":
    if request.vehicle_fingerprint == "KIA_EV6_2025":
      return f"{verb} the parked Alpha Long startup test? Keep the car in Park and out of READY until the test finishes."
    return f"{verb} Radar Testing after restart? StarPilot steering and speed control will be off for the entire drive."
  if request.key == "AlphaLongitudinalEnabled":
    return (f"{verb} Alpha Longitudinal after the next startup? StarPilot will request speed control instead of factory ACC. " +
            "Automatic Emergency Braking may be disabled; exact startup checks still apply.")
  if request.key == MUTE_CLUSTER_TAKEOVER:
    return ("Mute the cluster takeover chime and message after the next startup?" if request.value == "On" else
            "Restore the cluster takeover chime and message after the next startup?")
  if request.key == "GMPedalLongitudinal":
    return (f"{verb} Pedal Speed Control after the next startup? " +
            "A compatible connected interceptor must be detected before StarPilot can control it.")
  if request.key == "DisableOpenpilotLongitudinal":
    verb = "Turn off" if request.value == "On" else "Turn on"
    return f"{verb} StarPilot speed control after the next startup? Steering stays unchanged."
  if request.key == "SubaruAvhStartup":
    return f"{verb} AVH ON at the next startup? A bounded request runs once in Park with the engine running."
  if request.key == "SubaruStopStartOff":
    return f"{verb} Stop/Start OFF at the next startup? A bounded request runs once while stationary in Park or Neutral."
  if request.key == "SubaruSNG":
    return f"{verb} Subaru stop-and-go assistance after the next startup? Factory ACC retains speed control."
  if request.key == "SLCCruiseAdjustments":
    return f"{verb} SLC Cruise Adjustments after the next startup? Factory ACC keeps control of the pedals."
  if request.key == "RedneckCruise":
    return f"{verb} Redneck Cruise after the next startup? Factory cruise keeps control of the pedals."
  if request.key == "SubaruRedneckCruise":
    return f"{verb} software cruise after the next startup? Stock ACC keeps pedal control."
  if request.key == "ToyotaDashDistanceSync":
    return f"{verb} matching StarPilot personality to the Toyota dash distance after the next startup?"
  if request.key == "ToyotaEnhancedBsm":
    return f"{verb} Enhanced Blind Spot Monitoring after the next startup?"
  if request.key == "SNGHack":
    return f"{verb} Toyota stop-and-go assistance after the next startup?"
  if request.key == "VoltSNG":
    return f"{verb} Volt stop-and-go assistance after the next startup?"
  if request.key == "GMAutoHold":
    from opendbc.car.gm.values import CAR
    release = "gas" if request.vehicle_fingerprint == CAR.BUICK_LACROSSE else "gas or regen paddle"
    return f"{verb} Automatic Brake Hold after the next startup? Press the {release} to release a hold."
  if request.key == "VoltOnePedalMode":
    return f"{verb} Volt one-pedal driving after the next startup? Lifting off the accelerator can apply the brakes with cruise disengaged and cruise main on."
  if request.key == "LongPitch":
    return f"{verb} compensation for road grade? This refreshes during the drive."
  if request.key == "TeslaCoopSteering":
    return f"{verb} Tesla cooperative steering after the next startup? Light steering input adjusts the assisted steering angle within its limits."
  if request.key == "TeslaAOLDisengageOnBrake":
    return f"{verb} disarming Always On Lateral with the brake after the next startup? This applies with either Tesla harness."
  if request.key == "TeslaParkOffroad":
    return f"{verb} Go Offroad in Park?"
  if request.key == "TeslaSpeedSync":
    return (f"{verb} Comma can set speed on Tesla dashboard? While it is on, StarPilot keeps its own set speed and scrolls the " +
            "Tesla's set speed to match it.")
  if request.key == "PassingAssist":
    return f"{verb} Passing Assist? It only suggests passes and returns; you confirm each one with the turn signal."
  if request.key == "BrakeToStopAlerts":
    return f"{verb} the Brake to Stop warning for red lights and stop signs while using factory cruise?"
  if request.key == "SharpCurveAlerts":
    return f"{verb} the Sharp Curve warning while using factory cruise? It only tells you to slow down."
  if request.key == "TrafficStoppedAlerts":
    return f"{verb} the Traffic Stopped Ahead warning while using factory cruise? The car's own collision warning is unchanged."
  if request.key == "StockStopSignAlerts":
    return (f"{verb} the Stop Sign warning while using factory cruise? " +
            "It runs the camera stop-sign model during factory-cruise drives, which uses extra processing. It only tells you to brake.")
  if request.key == "VoiceAlerts":
    return f"{verb} spoken warnings? Driver monitoring and take-control alerts keep their normal sounds."
  if request.key == "RearSeatBeltAlerts":
    from openpilot.starpilot.car.hyundai.rear_belt import CONFIRMATION as REAR_BELT_CONFIRMATION
    return REAR_BELT_CONFIRMATION if request.value == "On" else "Stop the rear seat belt alert after the next startup?"
  if request.key == "ManualStopAlerts":
    return f"{verb} the Red Light warning while you control speed yourself? It only tells you to brake."
  if request.key == "ParkingSensorAlerts":
    return f"{verb} on-screen alerts from the factory parking sensors?"
  if request.key == "UnverifiedDashboardSpeedLimit":
    from openpilot.starpilot.car.hyundai.dashboard_limit_settings import CONFIRMATION
    return CONFIRMATION if request.value == "On" else "Stop using the dashboard speed limit after the next startup?"
  raise ValueError("Unsupported vehicle preference")

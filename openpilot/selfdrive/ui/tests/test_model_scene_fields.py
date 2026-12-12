"""Every message field the bird's-eye Model view reads exists in this branch's schema.

The view was ported from a branch with an older radarState: it read leadOne.status,
LeadData.aRel and RadarPoint.measured, which are gone or retired here, and the ui process
crashed on the first onroad frame. Keep this list in step with model_scene_renderer.py.
"""
import pytest

capnp = pytest.importorskip("capnp")
from openpilot.cereal import log

FIELDS = {
  "selfdriveState": ["experimentalMode"],
  "starpilotLongitudinalPlan": ["forceStopBraking", "forceStopHolding", "stopKind", "stopDistanceM"],
  "modelV2": ["laneLines", "roadEdges", "laneLineProbs", "roadEdgeStds", "position.x", "position.y", "velocity.x",
              "meta.laneChangeState", "meta.laneChangeDirection"],
  "carState": ["vEgo", "aEgo", "brakePressed", "leftBlindspot", "rightBlindspot", "leftBlinker", "rightBlinker"],
  "radarState": [f"{lead}.{f}" for lead in ("leadOne", "leadTwo")
                 for f in ("present", "radarTrackId", "dRel", "yRel", "vRel", "aLeadK")],
  "starpilotRadarState": [f"qualifiedAdjacent.{side}.{f}" for side in ("left", "right")
                          for f in ("present", "trackId", "distanceM", "lateralM")],
  "starpilotCarState": ["parkingSensorsAvailable", "parkingSensorLevels"],
}
POINT_FIELDS = ["trackId", "dRel", "yRel"]


@pytest.mark.parametrize("service,path", [(s, p) for s, paths in FIELDS.items() for p in paths])
def test_field_exists(service, path):
  obj = log.Event.new_message().init(service)
  for part in path.split("."):
    assert part in obj.schema.fields, f"{service}.{path}: no field {part!r}"
    obj = getattr(obj, part)


@pytest.mark.parametrize("field", POINT_FIELDS)
def test_radar_track_point_field_exists(field):
  points = log.Event.new_message().init("radarTracks").init("points", 1)
  assert field in points[0].schema.fields

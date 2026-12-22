import assert from "node:assert/strict"
import { weekReport } from "../web/js/home.js"

assert.deepEqual(weekReport(null), [])
assert.deepEqual(weekReport({ drives: 0 }), [])
const lines = weekReport({ drives: 5, laneChanges: 12, autoLaneChanges: 3, hardBrakes: 2, hardAccels: 0, smoothnessScore: 88,
  rainSeconds: 600, steerEfforts: 4, takeovers: 3, collisionWarnings: 1,
  steerCorrections: [{ direction: "tighter", speed: 15, angle: 30 }, { direction: "tighter", speed: 16, angle: 20 }],
  curveCentering: { seconds: 120, averageOffset: 0.15, wideShare: 0.05 } })
assert.deepEqual(lines, [
  "12 lane changes (3 automatic)",
  "Average smoothness 88/100 (2 hard brakes)",
  "3 takeovers · 1 collision warning",
  "10 min in rain",
  "4 steering corrections in curves",
  "Left curves: 2 tighter around 36 mph: openpilot turned too little",
  "Slow curves: well centered, 6 in from lane center on average, ran wide 5% of the time",
])
assert.deepEqual(weekReport({ drives: 1, laneChanges: 0, smoothnessScore: null, hardBrakes: 0, hardAccels: 0, steerEfforts: 0,
  takeovers: 0, collisionWarnings: 0, rainSeconds: 0, steerCorrections: [], curveCentering: null }), [])
console.log("week report ok")

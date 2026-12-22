import assert from "node:assert/strict"
import { curveCentering, curveSides, tripReport } from "../web/js/home.js"

const base = { laneChanges: 0, autoLaneChanges: 0, blindspotHolds: 0, noLaneHolds: 0, laneEndWarnings: 0, mergingWarnings: 0,
  rainSeconds: 0, averageGapSeconds: null }

// Older reports (no direction) keep the plain count.
assert.ok(tripReport({ ...base, steerEfforts: 2 }).includes("2 steering corrections in curves"))

const trip = { ...base, steerEfforts: 3, steerTighter: 2, steerWider: 1, steerCorrections: [
  { direction: "tighter", speed: 20, angle: 25 }, { direction: "tighter", speed: 22, angle: -30 },
  { direction: "wider", speed: 10, angle: 40 }] }
const lines = tripReport(trip)
assert.ok(lines.includes("3 steering corrections in curves (2 tighter, 1 wider)"))
assert.ok(lines.includes("Left curves: 1 tighter, 1 wider around 45 mph"))  // mixed: no hint
assert.ok(lines.includes("Right curves: 1 tighter"))  // one correction: no speed, no hint
assert.ok(tripReport(trip, true).includes("Left curves: 1 tighter, 1 wider around 72 km/h"))

// A clear pattern on one side names what openpilot did there.
const left = curveSides([{ direction: "tighter", speed: 20, angle: 25 }, { direction: "tighter", speed: 20, angle: 30 },
  { direction: "wider", speed: 20, angle: -30 }, { direction: "wider", speed: 22, angle: -12 }])
assert.deepEqual(left, ["Left curves: 2 tighter around 45 mph: openpilot turned too little",
  "Right curves: 2 wider around 49 mph: openpilot turned too much"])
assert.deepEqual(curveSides(null), [])
assert.deepEqual(curveSides([{ direction: "tighter", speed: 20, angle: 0 }, { direction: "sideways", speed: 1, angle: 3 }]), [])

// Lane centering in slow curves.
assert.equal(curveCentering(null), null)
assert.equal(curveCentering({ seconds: 40, averageOffset: 0.12, wideShare: 0 }),
  "Slow curves: well centered, 5 in from lane center on average")
assert.equal(curveCentering({ seconds: 40, averageOffset: 0.45, wideShare: 0.35 }, true),
  "Slow curves: drifting, 0.45 m from lane center on average, ran wide 35% of the time")
assert.ok(tripReport({ ...base, curveCentering: { seconds: 20, averageOffset: 0.1, wideShare: 0.1 } })
  .includes("Slow curves: well centered, 4 in from lane center on average, ran wide 10% of the time"))
console.log("trip corrections ok")

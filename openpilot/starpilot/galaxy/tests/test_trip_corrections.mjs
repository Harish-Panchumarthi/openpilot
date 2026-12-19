import assert from "node:assert/strict"
import { tripReport } from "../web/js/home.js"

const base = { laneChanges: 0, autoLaneChanges: 0, blindspotHolds: 0, noLaneHolds: 0, laneEndWarnings: 0, mergingWarnings: 0,
  rainSeconds: 0, averageGapSeconds: null }

// Older reports (no direction) keep the plain count.
assert.ok(tripReport({ ...base, steerEfforts: 2 }).includes("2 steering corrections in curves"))

const trip = { ...base, steerEfforts: 3, steerTighter: 2, steerWider: 1, steerCorrections: [
  { direction: "tighter", speed: 20, angle: 25 }, { direction: "tighter", speed: 22, angle: -30 },
  { direction: "wider", speed: 10, angle: 40 }] }
const lines = tripReport(trip)
assert.ok(lines.includes("3 steering corrections in curves (2 tighter, 1 wider)"))
assert.ok(lines.includes("Steered tighter mostly around 49 mph"))
assert.ok(!lines.some(line => line.startsWith("Steered wider")))  // one correction is not a pattern
assert.ok(tripReport(trip, true).includes("Steered tighter mostly around 79 km/h"))
console.log("trip corrections ok")

import assert from "node:assert/strict"
import { vehicleSummary } from "../web/js/vehicle-status.js"

const feed = (wheels, extra = {}) => ({ status: "ready", data: { available: true, live: true, updatedAt: 1000, wipersRunning: false,
  tires: { unit: "psi", warning: false, wheels: ["frontLeft", "frontRight", "rearLeft", "rearRight"].map((wheel, i) =>
    ({ wheel, pressure: wheels[i], low: false })) }, ...extra } })

let view = vehicleSummary(feed([39, 40, 39, 40]), 1000)
assert.deepEqual(view.tires.map(t => t.value), ["39 psi", "40 psi", "39 psi", "40 psi"])
assert.equal(view.warning, null)

// 255 is the car's "no reading yet": shown as a dash, never as a pressure or a 216 psi difference.
view = vehicleSummary(feed([255, 40, null, 39]), 1000)
assert.deepEqual(view.tires.map(t => t.value), ["—", "40 psi", "—", "39 psi"])
assert.equal(view.warning, null)

view = vehicleSummary(feed([255, 255, 255, 255]), 1000)
assert.equal(view.tires, null)

view = vehicleSummary(feed([35, 40, 40, 40]), 1000)
assert.equal(view.warning, "Tires differ by 5 psi")
console.log("Vehicle status: tire pressures in psi, no-reading 255 hidden passed")

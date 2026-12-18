import { SnapshotFeed } from "./snapshot-feed.js"

// Tire pressures and wipers the comma saved while driving (starpilot/vehicle_status.py).
// Shown only in this app, never on the driving screen.
export const validVehicleStatus = (value) => value && typeof value.available === "boolean" &&
  (!value.available || (Number.isFinite(value.updatedAt) && typeof value.live === "boolean"))

export class VehicleStatusFeed extends SnapshotFeed {
  static interval = 10000
  static endpoint = "./api/vehicle/status"
  static valid = validVehicleStatus
  static subject = "vehicle status"
  static unavailable = "Vehicle status is unavailable."
  static invalid = "Vehicle status is unavailable."
}

const WHEEL_LABELS = { frontLeft: "Front left", frontRight: "Front right", rearLeft: "Rear left", rearRight: "Rear right" }

function ago(seconds) {
  if (!(seconds >= 0)) return "just now"
  if (seconds < 60) return "just now"
  if (seconds < 3600) return `${Math.round(seconds / 60)} min ago`
  if (seconds < 86400) return `${Math.round(seconds / 3600)} h ago`
  return `${Math.round(seconds / 86400)} d ago`
}

export function vehicleSummary(feed, now = Date.now() / 1000) {
  const data = feed.status === "ready" ? feed.data : null
  if (!data || !data.available) return null
  const tires = data.tires && Array.isArray(data.tires.wheels) ? data.tires : null
  const wheels = tires ? tires.wheels.filter(item => item && WHEEL_LABELS[item.wheel] && Number.isFinite(item.pressure)) : []
  const pressures = wheels.map(item => item.pressure)
  const spread = pressures.length ? Math.max(...pressures) - Math.min(...pressures) : 0
  return {
    live: data.live,
    updated: data.live ? "Live" : `Last reading ${ago(now - data.updatedAt)}`,
    rain: data.live ? (data.wipersRunning ? "Wipers on: extra following gap and slower curves" : "Wipers off") : null,
    tires: wheels.length === 4 ? wheels.map(item => ({ label: WHEEL_LABELS[item.wheel], value: `${item.pressure} ${tires.unit || "psi"}`,
      low: Boolean(item.low) })) : null,
    warning: tires ? (tires.warning ? "The car reports low tire pressure" : spread >= 4 ? `Tires differ by ${spread} ${tires.unit || "psi"}` : null) : null,
    wheelCheck: wheelCheck(data.wheelCheck),
  }
}

// Wheel-speed tire check: a tire losing air turns slightly faster than the others.
export function wheelCheck(check) {
  if (!check || !Array.isArray(check.percentFaster) || check.percentFaster.length !== 4) return null
  if (check.suspect && WHEEL_LABELS[check.suspect]) {
    const index = Object.keys(WHEEL_LABELS).indexOf(check.suspect)
    const percent = check.percentFaster[index]
    return { ok: false, text: `Wheel check: ${WHEEL_LABELS[check.suspect].toLowerCase()} tire turns ${Number(percent).toFixed(1)}% faster than the others. Check its pressure.` }
  }
  return { ok: true, text: "Wheel check: all four tires turn evenly" }
}

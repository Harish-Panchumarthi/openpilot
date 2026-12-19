// Directions over the phone's internet when the comma has none (navigation/route_relay.py).
// While Galaxy is open on any page (local Wi-Fi, the comma's hotspot or the Bluetooth app), the page
// asks the comma whether a route is waiting, fetches it from Mapbox on the phone, and hands it back.
// The comma validates the route with the same parser it uses for its own requests.

const POLL_MS = 4000
const IDLE_MS = 30000
const MAPBOX = "https://api.mapbox.com/"

export const validRelay = (value) => !!value && value.version === 1 &&
  (value.token === null || typeof value.token === "string" && value.token.length > 0 && value.token.length <= 512) &&
  (value.pending === null || !!value.pending && /^[0-9a-f]{32}$/.test(value.pending.id) &&
    typeof value.pending.url === "string" && value.pending.url.startsWith(MAPBOX + "directions/v5/") &&
    !!value.pending.params && typeof value.pending.params === "object")

async function readRelay(fetcher) {
  const response = await fetcher("./api/navigation/relay", { credentials: "same-origin", cache: "no-store" })
  if (!response.ok) { const error = new Error("relay unavailable"); error.status = response.status; throw error }
  const value = await response.json()
  if (!validRelay(value)) throw new Error("relay unreadable")
  return value
}

export async function relayOnce(fetcher = fetch.bind(globalThis), external = fetch.bind(globalThis)) {
  const relay = await readRelay(fetcher)
  if (!relay.pending) return false
  const { id, url, params } = relay.pending
  const query = new URLSearchParams(Object.entries(params).map(([key, value]) => [key, String(value)]))
  const directions = await external(`${url}?${query}`, { cache: "no-store" })
  if (!directions.ok) return false
  const body = await directions.json()
  const posted = await fetcher("./api/navigation/relay", { method: "POST", credentials: "same-origin", cache: "no-store",
    headers: { "Content-Type": "application/json" }, body: JSON.stringify({ id, response: body }) })
  return posted.ok
}

export function startRouteRelay({ fetcher = fetch.bind(globalThis), external = fetch.bind(globalThis),
  later = (fn, ms) => setTimeout(fn, ms), visible = () => !document.hidden } = {}) {
  let stopped = false
  const tick = async () => {
    if (stopped) return
    let wait = POLL_MS
    if (visible()) {
      try { await relayOnce(fetcher, external) } catch (error) { if (error.status === 401 || error.status === 404) wait = IDLE_MS }
    }
    if (!stopped) later(tick, wait)
  }
  later(tick, POLL_MS)
  return () => { stopped = true }
}

// Destination search on the phone when the comma cannot reach the map service.
export async function phoneSearch(query, fetcher = fetch.bind(globalThis), external = fetch.bind(globalThis)) {
  const relay = await readRelay(fetcher)
  if (!relay.token) throw new Error("Add a Mapbox key in navigation settings to search from the phone.")
  const params = new URLSearchParams({ q: query, limit: "8", access_token: relay.token })
  const response = await external(`${MAPBOX}search/geocode/v6/forward?${params}`, { cache: "no-store" })
  if (!response.ok) throw new Error("The phone could not reach the map service either.")
  const data = await response.json()
  const features = Array.isArray(data?.features) ? data.features.slice(0, 8) : []
  return features.map((feature, index) => {
    const p = feature?.properties || {}, c = p.coordinates || {}
    const name = String(p.name || p.full_address || "").slice(0, 256)
    const address = typeof p.full_address === "string" && p.full_address !== name ? p.full_address.slice(0, 512) : undefined
    return { id: String(p.mapbox_id || feature?.id || `phone-${index}`).slice(0, 256), name, latitude: Number(c.latitude),
      longitude: Number(c.longitude), ...(address ? { address } : {}) }
  }).filter((place) => place.name && Number.isFinite(place.latitude) && Math.abs(place.latitude) <= 90 &&
    Number.isFinite(place.longitude) && Math.abs(place.longitude) <= 180)
}

// Map tiles on the phone when the comma cannot serve them: it has no internet during a drive, and the Bluetooth
// bridge refuses tile requests. Same Mapbox styles and tile size as navigation/owner.py map_tile.
const TILE_STYLES = { light: "mapbox/light-v11", dark: "mapbox/dark-v11" }
const TILE_KEY = /^([0-9]{1,2})\/([0-9]{1,6})\/([0-9]{1,6})$/
const TOKEN_TTL_MS = 60000  // one relay read per minute, not one Bluetooth round-trip per tile
let tileToken = null

export function forgetPhoneTileToken() { tileToken = null }

export async function phoneTile(key, theme, { signal, now = Date.now(), fetcher = (...args) => globalThis.fetch(...args),
  external = (...args) => globalThis.fetch(...args) } = {}) {
  const match = TILE_KEY.exec(key), style = TILE_STYLES[theme]
  if (!match || !style) return null
  const [z, x, y] = match.slice(1).map(Number)
  if (z > 18 || x >= 2 ** z || y >= 2 ** z) return null
  try {
    if (!tileToken || now - tileToken.at > TOKEN_TTL_MS) {
      const relay = await readRelay(fetcher)
      tileToken = relay.token ? { token: relay.token, at: now } : null
    }
    if (!tileToken || signal?.aborted) return null
    const params = new URLSearchParams({ access_token: tileToken.token })
    const response = await external(`${MAPBOX}styles/v1/${style}/tiles/512/${z}/${x}/${y}.png?${params}`, { signal })
    if (response.status === 401 || response.status === 403) tileToken = null  // the key was replaced or revoked
    if (!response.ok || !String(response.headers?.get?.("content-type") || "").startsWith("image/")) return null
    return await response.blob()
  } catch {
    return null
  }
}

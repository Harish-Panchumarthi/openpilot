import assert from "node:assert/strict"
import { relayOnce, phoneSearch, validRelay } from "../web/js/route-relay.js"

const json = (value, status = 200) => ({ ok: status >= 200 && status < 300, status, json: async () => value })
const ID = "a".repeat(32)
const pending = { id: ID, url: "https://api.mapbox.com/directions/v5/mapbox/driving-traffic/1,2;3,4",
  params: { steps: "true", access_token: "pk.test" } }

// A waiting request: the phone fetches it from Mapbox and posts the raw answer back.
{
  const calls = []
  const fetcher = async (url, options = {}) => {
    calls.push([url, options.method || "GET", options.body])
    return url === "./api/navigation/relay" && !options.method ? json({ version: 1, token: "pk.test", pending }) : json({ status: "accepted" })
  }
  const external = async (url) => { calls.push([url, "EXTERNAL"]); return json({ code: "Ok", routes: [] }) }
  assert.equal(await relayOnce(fetcher, external), true)
  assert.match(calls[1][0], /^https:\/\/api\.mapbox\.com\/directions\/v5\/.*\?steps=true&access_token=pk\.test$/)
  assert.deepEqual(JSON.parse(calls[2][2]), { id: ID, response: { code: "Ok", routes: [] } })
}

// Nothing waiting, or a request that does not point at Mapbox directions: no outside request at all.
{
  let external = 0
  const ext = async () => { external++; return json({}) }
  assert.equal(await relayOnce(async () => json({ version: 1, token: "pk", pending: null }), ext), false)
  await assert.rejects(relayOnce(async () => json({ version: 1, token: "pk", pending: { ...pending, url: "https://evil.example/" } }), ext))
  assert.equal(external, 0)
  assert.equal(validRelay({ version: 1, token: null, pending: null }), true)
}

// Phone-side search returns places the comma can select directly.
{
  const fetcher = async () => json({ version: 1, token: "pk.test", pending: null })
  const external = async (url) => {
    assert.match(url, /search\/geocode\/v6\/forward\?q=Publix&limit=8&access_token=pk\.test$/)
    return json({ features: [
      { properties: { mapbox_id: "m1", name: "Publix", full_address: "1 Main St, Orlando", coordinates: { latitude: 28.5, longitude: -81.4 } } },
      { properties: { name: "Broken", coordinates: { latitude: 200, longitude: 0 } } }] })
  }
  assert.deepEqual(await phoneSearch("Publix", fetcher, external),
    [{ id: "m1", name: "Publix", latitude: 28.5, longitude: -81.4, address: "1 Main St, Orlando" }])
  await assert.rejects(phoneSearch("x", async () => json({ version: 1, token: null, pending: null }), external), /Mapbox key/)
}

console.log("Route relay: phone directions and search fallback passed")

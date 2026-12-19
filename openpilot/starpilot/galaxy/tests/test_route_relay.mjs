import assert from "node:assert/strict"
import { relayOnce, phoneSearch, validRelay, phoneTile, forgetPhoneTileToken } from "../web/js/route-relay.js"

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

// Map tiles on the phone: same Mapbox style and size as the comma, the key read once a minute, not per tile.
{
  forgetPhoneTileToken()
  let reads = 0
  const urls = []
  const fetcher = async () => { reads++; return json({ version: 1, token: "pk.test", pending: null }) }
  const png = (status = 200, type = "image/png") => ({ ok: status === 200, status, headers: { get: () => type }, blob: async () => "PNG" })
  const external = async (url) => { urls.push(url); return png() }
  assert.equal(await phoneTile("14/4500/6800", "dark", { fetcher, external, now: 1000 }), "PNG")
  assert.equal(urls[0], "https://api.mapbox.com/styles/v1/mapbox/dark-v11/tiles/512/14/4500/6800.png?access_token=pk.test")
  assert.equal(await phoneTile("14/4500/6801", "light", { fetcher, external, now: 2000 }), "PNG")
  assert.match(urls[1], /mapbox\/light-v11\/tiles\/512\/14\/4500\/6801\.png/)
  assert.equal(reads, 1)
  await phoneTile("14/4500/6802", "dark", { fetcher, external, now: 70000 })
  assert.equal(reads, 2)

  // Bad keys, themes and coordinates never reach Mapbox.
  for (const [key, theme] of [["14/4500", "dark"], ["1/2/0", "dark"], ["19/0/0", "dark"], ["0/0/0", "satellite"], ["../x/0/0", "dark"]]) {
    assert.equal(await phoneTile(key, theme, { fetcher, external, now: 70000 }), null)
  }
  assert.equal(urls.length, 3)

  // A rejected key is read again next time; a non-image answer is not a tile.
  assert.equal(await phoneTile("0/0/0", "dark", { fetcher, external: async () => png(401), now: 70000 }), null)
  await phoneTile("0/0/0", "dark", { fetcher, external, now: 70001 })
  assert.equal(reads, 3)
  assert.equal(await phoneTile("0/0/0", "dark", { fetcher, external: async () => png(200, "application/json"), now: 70002 }), null)

  // No saved key, or the comma unreachable: no tile, no outside request, no error.
  forgetPhoneTileToken()
  let outside = 0
  const counted = async () => { outside++; return png() }
  assert.equal(await phoneTile("0/0/0", "dark", { fetcher: async () => json({ version: 1, token: null, pending: null }), external: counted }), null)
  assert.equal(await phoneTile("0/0/0", "dark", { fetcher: async () => { throw new Error("offline") }, external: counted }), null)
  assert.equal(outside, 0)
}

console.log("Route relay: phone directions and search fallback passed")

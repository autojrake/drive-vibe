// Turns an openstreetmap.org Export (.osm) into web/sample.json, the map the game opens with.
// Keeps only what the game draws (roads, buildings, water, parks) and the points they use.
// Usage: node tools/osm2sample.mjs map.osm "Label" [startLat,startLon,headingDeg]
//   headingDeg is a compass heading: 0 north, 90 east.
// Needs: npm i linkedom
import fs from "node:fs";
import { DOMParser } from "linkedom";

const [file, label = "Home map", startArg] = process.argv.slice(2);
const xml = new DOMParser().parseFromString(fs.readFileSync(file, "utf8"), "text/xml");
const KEEP_TAGS = new Set(["highway", "building", "building:part", "building:levels", "height", "lanes", "width",
  "oneway", "junction", "area", "bridge", "layer", "tunnel", "natural", "waterway", "leisure", "landuse", "type"]);
const wanted = (t) => (t.highway) || (t.building && t.building !== "no") || (t["building:part"] && t["building:part"] !== "no") ||
  ["water"].includes(t.natural) || ["wood", "grassland", "scrub"].includes(t.natural) || t.waterway === "riverbank" ||
  ["park", "garden", "pitch", "golf_course"].includes(t.leisure) ||
  ["grass", "forest", "meadow", "recreation_ground", "village_green", "reservoir", "basin"].includes(t.landuse);
const tagsOf = (el) => { const t = {}; for (const c of el.children) if (c.tagName === "tag" && KEEP_TAGS.has(c.getAttribute("k"))) t[c.getAttribute("k")] = c.getAttribute("v"); return t; };

const nodes = new Map(), ways = new Map(), rels = [];
for (const el of xml.documentElement.children) {
  const id = +el.getAttribute("id");
  if (el.tagName === "node") nodes.set(id, [+(+el.getAttribute("lat")).toFixed(7), +(+el.getAttribute("lon")).toFixed(7)]);
  else if (el.tagName === "way") { const nds = []; for (const c of el.children) if (c.tagName === "nd") nds.push(+c.getAttribute("ref")); ways.set(id, { nds, tags: tagsOf(el) }); }
  else if (el.tagName === "relation") { const m = []; for (const c of el.children) if (c.tagName === "member" && c.getAttribute("type") === "way") m.push({ type: "way", ref: +c.getAttribute("ref"), role: c.getAttribute("role") || "" }); rels.push({ id, members: m, tags: tagsOf(el) }); }
}
const keepWays = new Set(), keepRels = rels.filter((r) => wanted(r.tags));
for (const [id, w] of ways) if (wanted(w.tags)) keepWays.add(id);
for (const r of keepRels) for (const m of r.members) if (ways.has(m.ref)) keepWays.add(m.ref);
const keepNodes = new Set();
for (const id of keepWays) for (const n of ways.get(id).nds) keepNodes.add(n);

const elements = [];
for (const id of keepNodes) { const p = nodes.get(id); if (p) elements.push({ type: "node", id, lat: p[0], lon: p[1] }); }
for (const id of keepWays) { const w = ways.get(id); const e = { type: "way", id, nodes: w.nds }; if (Object.keys(w.tags).length) e.tags = w.tags; elements.push(e); }
for (const r of keepRels) elements.push({ type: "relation", id: r.id, members: r.members, tags: r.tags });

const b = xml.querySelector("bounds");
const lat = +((+b.getAttribute("minlat") + +b.getAttribute("maxlat")) / 2).toFixed(7);
const lon = +((+b.getAttribute("minlon") + +b.getAttribute("maxlon")) / 2).toFixed(7);
const out = { label, lat, lon };
if (startArg) { const [sl, so, h] = startArg.split(",").map(Number); out.start = { lat: sl, lon: so, heading: h }; }
out.elements = elements; // must stay last: the page reads the header before it
fs.writeFileSync(new URL("../web/sample.json", import.meta.url), JSON.stringify(out));
console.log(`wrote web/sample.json: ${keepNodes.size} points, ${keepWays.size} ways, ${keepRels.length} relations`);

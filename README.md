# Drive Vibe

Drive the real streets of any place. Roads, lane lines, parks, water and simple block
buildings are generated from OpenStreetMap data. Built with Bevy 0.16 (MIT/Apache-2.0, no
revenue share) compiled to WebAssembly, rendering through WebGL2.

## Play
- Desktop: W/A/S/D or arrows, Space handbrake, C camera (chase / hood / overhead), R reset.
- Phone: on-screen steer buttons (left), GAS/BRAKE (right), VIEW and RESET.
- Tap MPH under the speed to switch to km/h.

## Getting a place
1. **Search** (place name, or `lat, lon`): the map loads in square pieces (400, 560 or 800 m, picked
   in the menu). The piece around the chosen spot loads first, before any other.
   After that, every piece that comes within 400 m of the car (the size of a small piece, measured
   to the piece's nearest edge) is queued, and when a download slot opens the queued piece whose
   centre is the smallest angle from the way the car points goes next. Pieces that drop out of
   range before their turn are skipped. Pieces more than two away are unloaded. The edge of what's loaded acts as a wall
   until the next piece arrives. Map data comes from public Overpass servers, each of which can be
   switched on or off under **Servers** in the menu (saved in the browser; at least one stays on):
   overpass.private.coffee, VK Maps (maps.vk.com/osm/tools/overpass/api/interpreter) and
   dresel.systems (ovp.dresel.systems/api-na/interpreter). Each gives one visitor only a couple of
   query slots, so the game sends at most one request at a time to each server that's on, and
   rests a server for 5 to 60 seconds after it answers "busy" (429/504) or runs out of time. Search uses Nominatim for search and the Overpass servers above for
   map data. Works wherever the page is hosted on a normal website or a local server.
   The Claude artifact preview blocks outside network requests, so search fails there.
2. **Load map file**: on openstreetmap.org, move to an area, choose Export, then Export again to
   download `map.osm`, and load it. Overpass JSON files work too. Works everywhere.
3. **Home map**: `web/sample.json`, loaded at start (currently around Stones Crossing Rd,
   car starting at 39.57716, -86.19738 facing east). Rebuild it from any openstreetmap.org
   export with `node tools/osm2sample.mjs map.osm "Label" lat,lon,heading` (needs `npm i linkedom`).
   Without that file the game falls back to a made-up grid town.
   The home map also has real ground heights (`web/terrain.json`, USGS 3DEP 1/3 arc-second, about
   10 m spacing, public domain): roads follow the hills, buildings sit on the ground, and the car
   tilts and slows or speeds up on slopes. `tools/dem_fetch.py` reads just the needed window of the
   USGS tile over HTTP (needs `pip install rasterio`), `tools/dem_pack.py` packs it as 16-bit
   centimetres, and `sample.json`'s `terrain` entry says where the grid sits.
   Searched places and loaded map files get ground heights at load time from the AWS Terrain Tiles
   open dataset (Terrarium PNGs, worldwide, no key): about 5-10 m detail in the US, about 30 m in
   most other places. If the tiles can't be reached (for example inside the Claude preview), the
   area loads flat.
   Where roads cross without meeting, their `layer` tags set which goes over which (an untagged
   bridge counts as layer 1, an untagged tunnel as -1). Each higher layer is kept at least 5.8 m
   above the next lower layer crossing there: 4.9 m (16 ft) of clearance, the usual US minimum for
   highway overpasses, which clears a 4.1 m (13 ft 6 in) semi truck, plus a 0.9 m deck. A road on
   the ground underneath dips; a bridge above is raised by half of what's missing.
   Bridge ways joined end to end are treated as one bridge, so the deck is one smooth line.
   Then, across the whole road network, roads meet their neighbours at the same height and no
   grade is steeper than 10%: a sharp rise gets an even ramp, and a dip is bridged. Nothing is
   lowered by this, so roads under bridges keep their room. A car that ends up inside a raised
   road (less than half a layer's gap below its top) is put on top of it, and the ground is kept
   below every bridge deck (from level at the ends to 1.2 m under it 12 m in). The sun casts
   shadows within about 70 m of the camera. Roads are drawn level across their width, high enough
   to clear the ground anywhere across them, with a wall down to the ground where they stand
   above it; the car rides on the drawn road surface. A bridge end with no road meeting it (cut
   off at the edge of the loaded map data) takes the other end's height, or, with neither end
   known, sits one layer up from the lowest ground under it.
   A bridge deck runs straight from one end of the bridge to the other (level or an even ramp),
   whatever the ground underneath does; it only rises in a smooth hump where it needs room over a
   road below. Elevation data often shows an overpass as a hill, so the ground is cut down
   along roads that cross under a bridge, so they pass beneath it. Other roads over the cut
   (bridge approaches, ramps) keep the original height, so they meet the bridge ends. Height grids reach 256 m past each piece and map data is fetched 80 m
   past it, so neighbouring pieces build the same decks and cuts. The car rides on the deck or the
   road below, whichever is nearer its own height, has rails on raised roads, and its height and
   tilt are smoothed so bumps in the elevation data don't shake it.
   Each map piece draws only the roads, center lines and buildings inside its own square, on its
   own ground, so a road that runs on into the next piece is drawn there instead.

Map data © OpenStreetMap contributors, ODbL. Elevation: USGS 3DEP for the home map, AWS Terrain Tiles (Mapzen/Tilezen sources) elsewhere. Credits are shown in the game.

A round mini map in the top right shows the roads within about 220 m, with N, E, S and W on its
rim. It turns with the car (heading up); tap it to switch to north up. The choice is saved in the
browser.

A test renderer (`drive_vibe::headless::shot`, native builds only) renders the game to a PNG
without a window, using any GPU or a software renderer such as Mesa's lavapipe.

## Build
```
rustup target add wasm32-unknown-unknown
cargo install wasm-bindgen-cli --version 0.2.130
./build.sh            # writes dist/ (wasm-opt from binaryen is optional but cuts size ~65%)
npx http-server dist  # then open http://localhost:8080
```

## Releasing
The version shows as a small "vN" label in the game's menu and on its loading screen.
`./release.sh "What changed"` bumps `VERSION`, stamps the new number into the page, copies the
build into `docs/` (what GitHub Pages serves), commits and pushes. Run `./build.sh` first when the
Rust code changed.

## Layout
- `src/osm.rs`: parses Overpass-style JSON, projects lat/lon to meters, roads/buildings/areas.
- `src/bridge.rs`: bridge decks and the ground cuts under them.
- `src/mesh.rs`: road strips with mitred joins and junction caps, dashed/solid center lines,
  extruded buildings (height from `height` / `building:levels`, else a guess by type), earcut roofs.
- `src/lib.rs`: Bevy app, JS bridge (`load_map`, `set_touch`, `reset_car`, `toggle_camera`,
  `check_map`), arcade car physics, building bumps, grass slowdown, chase camera.
- `web/index.html`: UI, search, .osm XML import, touch controls, sample town, loader.

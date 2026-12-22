//! Drive Vibe: drive the real streets of any place, built from OpenStreetMap data.
//!
//! The web page (web/index.html) finds a place and fetches its map data in square cells, then
//! hands each cell to the game. Bevy builds the roads, buildings and ground, and runs the car.
//! The page calls `begin_world` once per place, then `add_cell` for the centre cell and its
//! neighbours as they arrive, and `remove_cell` for cells left far behind.

mod bridge;
mod mesh;
mod osm;
mod terrain;

use bevy::core_pipeline::tonemapping::Tonemapping;
use bevy::pbr::{DistanceFog, FogFalloff};
use bevy::prelude::*;
use std::collections::HashMap;
use std::sync::Mutex;
use wasm_bindgen::prelude::*;

// ---------- Bridge to the web page ----------

enum Request {
    Begin { lat: f64, lon: f64, size: f32 },
    Start { lat: f64, lon: f64, heading: f32 },
    Add { cx: i32, cy: i32, json: String, terrain: Option<terrain::TerrainData> },
    Remove { cx: i32, cy: i32 },
}

static REQUESTS: Mutex<Vec<Request>> = Mutex::new(Vec::new());
static TOUCH: Mutex<TouchInput> = Mutex::new(TouchInput { throttle: 0.0, steer: 0.0, active: false });
static COMMANDS: Mutex<Vec<UiCommand>> = Mutex::new(Vec::new());
static PENDING_TERRAIN: Mutex<Option<terrain::TerrainData>> = Mutex::new(None);

fn push(r: Request) {
    REQUESTS.lock().unwrap().push(r);
}

/// Starts a new world centred on lat/lon, made of square cells `cell_size` meters across.
/// Cell (0, 0) is centred on lat/lon. Clears everything loaded before.
#[wasm_bindgen]
pub fn begin_world(lat: f64, lon: f64, cell_size: f32) {
    push(Request::Begin { lat, lon, size: cell_size.max(50.0) });
}

/// Where the car starts, with a compass heading (0 = north, 90 = east). Otherwise the car starts
/// on a road near the middle of the first cell.
#[wasm_bindgen]
pub fn set_start(lat: f64, lon: f64, heading_deg: f32) {
    push(Request::Start { lat, lon, heading: heading_deg });
}

/// Ground heights in meters for the next cell: `w` x `h` grid, row 0 north, column 0 west.
/// The bounds are the corner grid points. The grid may reach past the cell's edges.
#[wasm_bindgen]
pub fn set_terrain(heights: Vec<f32>, w: u32, h: u32, south: f64, west: f64, north: f64, east: f64) {
    *PENDING_TERRAIN.lock().unwrap() =
        Some(terrain::TerrainData { heights, w: w as usize, h: h as usize, south, west, north, east });
}

/// The next cell is flat.
#[wasm_bindgen]
pub fn clear_terrain() {
    *PENDING_TERRAIN.lock().unwrap() = None;
}

/// Adds one cell of Overpass-style JSON (`{"elements":[...]}`), using the terrain set just before.
#[wasm_bindgen]
pub fn add_cell(cx: i32, cy: i32, json: String) {
    let terrain = PENDING_TERRAIN.lock().unwrap().take();
    push(Request::Add { cx, cy, json, terrain });
}

#[wasm_bindgen]
pub fn remove_cell(cx: i32, cy: i32) {
    push(Request::Remove { cx, cy });
}

/// Loads one whole map as a single cell (map files and the home map).
#[wasm_bindgen]
pub fn load_map(json: String, lat: f64, lon: f64) {
    begin_world(lat, lon, 1.0e6);
    add_cell(0, 0, json);
}

/// Like `load_map`, with the car starting at a given spot and compass heading.
#[wasm_bindgen]
pub fn load_map_at(json: String, lat: f64, lon: f64, start_lat: f64, start_lon: f64, heading_deg: f32) {
    begin_world(lat, lon, 1.0e6);
    set_start(start_lat, start_lon, heading_deg);
    add_cell(0, 0, json);
}

#[derive(Clone, Copy)]
struct TouchInput {
    throttle: f32,
    steer: f32,
    active: bool,
}

#[derive(Clone, Copy)]
enum UiCommand {
    Reset,
    Camera,
}

/// On-screen controls: throttle and steer in -1..1. `active` false hands control back to the keyboard.
#[wasm_bindgen]
pub fn set_touch(throttle: f32, steer: f32, active: bool) {
    *TOUCH.lock().unwrap() = TouchInput { throttle, steer, active };
}

#[wasm_bindgen]
pub fn reset_car() {
    COMMANDS.lock().unwrap().push(UiCommand::Reset);
}

#[wasm_bindgen]
pub fn toggle_camera() {
    COMMANDS.lock().unwrap().push(UiCommand::Camera);
}

#[cfg(target_arch = "wasm32")]
#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace = window, js_name = driveHud)]
    fn drive_hud(speed_kmh: f32, on_road: bool);
    /// Called once per `add_cell`, in order.
    #[wasm_bindgen(js_namespace = window, js_name = driveMapReady)]
    fn drive_map_ready(ok: bool, message: &str);
    /// Called when the car moves into another cell.
    #[wasm_bindgen(js_namespace = window, js_name = driveCell)]
    fn drive_cell(cx: i32, cy: i32);
    /// Called a few times a second with the car's spot (meters, x east, z south of the
    /// world's centre) and heading (radians; the car faces (-sin h, -cos h)).
    #[wasm_bindgen(js_namespace = window, js_name = drivePose)]
    fn drive_pose(x: f32, z: f32, heading: f32);
    /// Every frame: the car's spot and heading, for the mini map.
    #[wasm_bindgen(js_namespace = window, js_name = driveView)]
    fn drive_view(x: f32, z: f32, heading: f32);
    /// A cell's road lines for the mini map: groups of five numbers (x0, z0, x1, z1, size), where
    /// size is the road's rank (0 path .. 7 motorway). Empty when the cell is removed.
    #[wasm_bindgen(js_namespace = window, js_name = driveRoads)]
    fn drive_roads(cx: i32, cy: i32, lines: Vec<f32>);
    /// A new place: forget all road lines.
    #[wasm_bindgen(js_namespace = window, js_name = driveRoadsReset)]
    fn drive_roads_reset();
}

#[cfg(not(target_arch = "wasm32"))]
fn drive_hud(_: f32, _: bool) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_map_ready(_: bool, _: &str) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_cell(_: i32, _: i32) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_pose(_: f32, _: f32, _: f32) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_view(_: f32, _: f32, _: f32) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_roads(_: i32, _: i32, _: Vec<f32>) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_roads_reset() {}

// ---------- Game ----------

#[wasm_bindgen]
pub fn run_game() {
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Drive Vibe".into(),
            canvas: Some("#game".into()),
            fit_canvas_to_parent: true,
            prevent_default_event_handling: false,
            ..default()
        }),
        ..default()
    }));
    add_game(&mut app);
    app.run();
}

/// The game's resources and systems, shared by the browser build and the test renderer.
fn add_game(app: &mut App) {
    app.insert_resource(ClearColor(Color::srgb(0.62, 0.76, 0.90)))
        .insert_resource(AmbientLight { color: Color::WHITE, brightness: 260.0, ..default() })
        .insert_resource(bevy::pbr::DirectionalLightShadowMap { size: 2048 })
        .init_resource::<World2d>()
        .init_resource::<CamMode>()
        .add_systems(Startup, setup)
        .add_systems(Update, (handle_requests, ui_commands, drive_car, follow_camera, report_cell).chain());
}

/// Renders the game without a window to a PNG, for checking how it looks on a machine with no
/// browser graphics (uses whatever GPU or software renderer is installed). Not in the web build.
#[cfg(not(target_arch = "wasm32"))]
pub mod headless {
    use super::*;
    use bevy::render::camera::RenderTarget;
    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat, TextureUsages};
    use bevy::render::view::screenshot::{save_to_disk, Screenshot};

    #[derive(Resource)]
    struct Target(Handle<Image>);

    /// `start`: car start (lat, lon, compass heading). `cam`: 0 chase, 1 bonnet, 2 high.
    /// `drive`: seconds of full throttle before the picture.
    pub fn shot(
        json: String,
        lat: f64,
        lon: f64,
        start: Option<(f64, f64, f32)>,
        heights: Option<(Vec<f32>, usize, usize, f64, f64, f64, f64)>,
        cam: u8,
        frames: u32,
        out: String,
    ) {
        begin_world(lat, lon, 1.0e6);
        if let Some((a, b, h)) = start {
            set_start(a, b, h);
        }
        if let Some((heights, w, h, south, west, north, east)) = heights {
            *PENDING_TERRAIN.lock().unwrap() = Some(terrain::TerrainData { heights, w, h, south, west, north, east });
        }
        add_cell(0, 0, json);
        let mut app = App::new();
        app.add_plugins(
            DefaultPlugins
                .build()
                .disable::<bevy::winit::WinitPlugin>()
                .set(WindowPlugin { primary_window: None, exit_condition: bevy::window::ExitCondition::DontExit, close_when_requested: false, ..default() }),
        );
        add_game(&mut app);
        app.insert_resource(CamMode(cam));
        let size = Extent3d { width: 1280, height: 720, depth_or_array_layers: 1 };
        let mut image = Image::new_fill(size, TextureDimension::D2, &[0, 0, 0, 255], TextureFormat::Rgba8UnormSrgb, bevy::asset::RenderAssetUsages::default());
        image.texture_descriptor.usage = TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_SRC | TextureUsages::COPY_DST | TextureUsages::RENDER_ATTACHMENT;
        let handle = app.world_mut().resource_mut::<Assets<Image>>().add(image);
        app.insert_resource(Target(handle.clone()));
        app.add_systems(PostStartup, |t: Res<Target>, mut cams: Query<&mut Camera, With<ChaseCam>>| {
            for mut c in &mut cams {
                c.target = RenderTarget::Image(t.0.clone().into());
            }
        });
        while app.plugins_state() == bevy::app::PluginsState::Adding {
            bevy::tasks::tick_global_task_pools_on_main_thread();
        }
        app.finish();
        app.cleanup();
        for _ in 0..frames {
            app.update();
            std::thread::sleep(std::time::Duration::from_millis(16));
        }
        app.world_mut().spawn(Screenshot::image(handle)).observe(save_to_disk(out));
        for _ in 0..20 {
            app.update();
            std::thread::sleep(std::time::Duration::from_millis(30));
        }
    }
}

#[derive(Component)]
struct Car {
    heading: f32,
    speed: f32,
    steer: f32,
    on_road: bool,
    /// Smoothed tilt, so small bumps in the elevation data don't shake the car.
    pitch: f32,
    roll: f32,
}

#[derive(Component)]
struct Wheel {
    front: bool,
}

#[derive(Component)]
struct ChaseCam;

#[derive(Component)]
struct GroundPlane;

#[derive(Resource, Default)]
struct CamMode(u8);

/// Building footprints, road segments and ground of one cell, bucketed on a grid for lookups.
#[derive(Default)]
struct CellData {
    entities: Vec<Entity>,
    buildings: Vec<Vec<Vec2>>,
    building_grid: HashMap<(i32, i32), Vec<u32>>,
    roads: Vec<(Vec2, Vec2, f32)>,
    road_grid: HashMap<(i32, i32), Vec<u32>>,
    /// Road surface pieces (every road, with terrain): ends, surface heights at the ends, half
    /// width, which road they belong to, and whether it's a bridge.
    decks: Vec<(Vec2, Vec2, f32, f32, f32, u32, bool)>,
    deck_grid: HashMap<(i32, i32), Vec<u32>>,
    terrain: Option<terrain::Terrain>,
}

#[derive(Resource)]
struct World2d {
    origin: (f64, f64),
    size: f32,
    cells: HashMap<(i32, i32), CellData>,
    start_req: Option<(f64, f64, f32)>,
    spawn: Option<(Vec2, f32)>,
    car_placed: bool,
    last_cell: Option<(i32, i32)>,
}

impl Default for World2d {
    fn default() -> Self {
        Self {
            origin: (0.0, 0.0),
            size: 1.0e6,
            cells: HashMap::new(),
            start_req: None,
            spawn: None,
            car_placed: false,
            last_cell: None,
        }
    }
}

const BUCKET: f32 = 24.0;

fn bucket(p: Vec2) -> (i32, i32) {
    ((p.x / BUCKET).floor() as i32, (p.y / BUCKET).floor() as i32)
}

impl World2d {
    fn loaded(&self) -> bool {
        !self.cells.is_empty()
    }
    fn proj(&self) -> osm::Projector {
        osm::Projector::new(self.origin.0, self.origin.1)
    }
    fn cell_of(&self, p: Vec2) -> (i32, i32) {
        ((p.x / self.size).round() as i32, (p.y / self.size).round() as i32)
    }
    fn cell_at(&self, p: Vec2) -> Option<&CellData> {
        self.cells.get(&self.cell_of(p))
    }
    fn ground(&self, p: Vec2) -> f32 {
        self.cell_at(p).and_then(|c| c.terrain.as_ref()).map_or(0.0, |t| t.height(p))
    }
    /// Height the car rests on at p, given its current height y: the ground, or a raised road
    /// (bridge deck, ramp) when the car is on it or inside it. A raised road counts when it's
    /// nearer the car than the ground and less than half a layer's gap above it, so a car that
    /// ends up inside a bridge is put on top, while roads under a bridge stay under it.
    fn surface(&self, p: Vec2, y: f32) -> f32 {
        let g = self.ground(p);
        let Some(c) = self.cell_at(p) else { return g };
        let Some(list) = c.deck_grid.get(&bucket(p)) else { return g };
        // One height per road, from its piece nearest p (neighbouring pieces overlap at joints and
        // would give slightly different heights, which made the car jitter on slopes).
        let mut per_road: Vec<(u32, f32, f32)> = Vec::new();
        for &i in list {
            let (a, b, ha, hb, half, road, _) = c.decks[i as usize];
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            let off = (a + ab * t).distance(p);
            // A little wider than the road, so a wheel over the edge still rides on it.
            if off > half + 1.0 {
                continue;
            }
            let h = ha + (hb - ha) * t;
            match per_road.iter_mut().find(|e| e.0 == road) {
                Some(e) if off < e.1 => *e = (road, off, h),
                Some(_) => {}
                None => per_road.push((road, off, h)),
            }
        }
        // On a road: the highest road surface that isn't more than half a layer's gap above the
        // car (so a car inside a bridge or a raised road is put on top, while a car on the road
        // under a bridge stays under it). Off the roads: the ground.
        per_road
            .iter()
            .map(|e| e.2)
            .filter(|&d| d - y < bridge::LAYER_GAP * 0.5)
            .fold(None, |m: Option<f32>, d| Some(m.map_or(d, |m| m.max(d))))
            .unwrap_or(g)
    }
    /// Whether p is inside a raised road's wall (not a bridge, which can be driven under) that
    /// stands too high above the car to drive onto.
    fn in_wall(&self, p: Vec2, y: f32) -> bool {
        let Some(c) = self.cell_at(p) else { return false };
        let Some(list) = c.deck_grid.get(&bucket(p)) else { return false };
        list.iter().any(|&i| {
            let (a, b, ha, hb, half, _, is_bridge) = c.decks[i as usize];
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            !is_bridge && (a + ab * t).distance(p) <= half && ha + (hb - ha) * t - y >= bridge::LAYER_GAP * 0.5
        })
    }
    /// Direction of the raised road (bridge or road above a cut) the car is on, if any.
    fn deck_dir(&self, p: Vec2, y: f32) -> Option<Vec2> {
        let c = self.cell_at(p)?;
        let list = c.deck_grid.get(&bucket(p))?;
        let mut best: Option<(f32, Vec2)> = None;
        for &i in list {
            let (a, b, ha, hb, half, _, _) = c.decks[i as usize];
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            let off = (a + ab * t).distance(p);
            let dy = (ha + (hb - ha) * t - y).abs();
            if off <= half + 3.0 && dy < 1.0 && best.is_none_or(|(o, _)| off < o) {
                best = Some((off, ab.normalize_or_zero()));
            }
        }
        best.map(|(_, d)| d)
    }
    fn inside_building(&self, p: Vec2) -> bool {
        let Some(c) = self.cell_at(p) else { return false };
        let Some(list) = c.building_grid.get(&bucket(p)) else { return false };
        list.iter().any(|&i| osm::point_in_ring(p, &c.buildings[i as usize]))
    }
    fn on_road(&self, p: Vec2) -> bool {
        let Some(c) = self.cell_at(p) else { return false };
        let Some(list) = c.road_grid.get(&bucket(p)) else { return false };
        list.iter().any(|&i| {
            let (a, b, half) = c.roads[i as usize];
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            (a + ab * t).distance(p) <= half + 0.6
        })
    }
}

fn handle_requests(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    mut world2d: ResMut<World2d>,
    mut car: Query<(&mut Car, &mut Transform), Without<GroundPlane>>,
    mut plane: Query<&mut Transform, With<GroundPlane>>,
) {
    // Builds at most one cell per frame so driving stays smooth while neighbours arrive.
    let mut built = false;
    loop {
        let req = {
            let mut q = REQUESTS.lock().unwrap();
            if q.is_empty() || (built && matches!(q[0], Request::Add { .. })) {
                break;
            }
            q.remove(0)
        };
        match req {
            Request::Begin { lat, lon, size } => {
                for (_, c) in world2d.cells.drain() {
                    for e in c.entities {
                        commands.entity(e).despawn();
                    }
                }
                *world2d = World2d { origin: (lat, lon), size, ..default() };
                drive_roads_reset();
            }
            Request::Start { lat, lon, heading } => world2d.start_req = Some((lat, lon, heading)),
            Request::Remove { cx, cy } => {
                if let Some(c) = world2d.cells.remove(&(cx, cy)) {
                    for e in c.entities {
                        commands.entity(e).despawn();
                    }
                }
                drive_roads(cx, cy, Vec::new());
            }
            Request::Add { cx, cy, json, terrain } => {
                built = true;
                let (lat0, lon0) = world2d.origin;
                let map = match osm::parse(&json, lat0, lon0) {
                    Ok(m) => m,
                    Err(e) => {
                        drive_map_ready(false, &e);
                        continue;
                    }
                };
                let proj = world2d.proj();
                let mut terrain = terrain.and_then(|d| terrain::Terrain::new(d, &proj));
                // Bridge decks keep the original ground's height; then the ground is cut down
                // along roads that pass under bridges.
                let (decks, _) = bridge::shape(&map, &mut terrain);
                let size = world2d.size;
                let centre = Vec2::new(cx as f32 * size, cy as f32 * size);
                let (core_lo, core_hi) = (centre - Vec2::splat(size * 0.5), centre + Vec2::splat(size * 0.5));

                let mut cell = CellData { terrain: None, ..default() };
                let built_meshes = mesh::build(&map, terrain.as_ref(), &decks, core_lo, core_hi);
                let mut add = |buf: mesh::MeshBuf, mat: StandardMaterial, list: &mut Vec<Entity>| {
                    if buf.is_empty() {
                        return;
                    }
                    list.push(commands.spawn((Mesh3d(meshes.add(buf.into_mesh())), MeshMaterial3d(mats.add(mat)))).id());
                };
                let flat = |rough: f32| StandardMaterial {
                    base_color: Color::WHITE,
                    perceptual_roughness: rough,
                    cull_mode: None,
                    ..default()
                };
                if let Some(t) = &terrain {
                    add(t.mesh(&map, core_lo, core_hi), StandardMaterial { cull_mode: None, ..flat(1.0) }, &mut cell.entities);
                }
                add(built_meshes.areas, flat(1.0), &mut cell.entities);
                add(built_meshes.roads, flat(0.95), &mut cell.entities);
                add(built_meshes.marks, flat(0.8), &mut cell.entities);
                add(built_meshes.buildings, StandardMaterial { double_sided: true, ..flat(0.9) }, &mut cell.entities);

                for b in &map.buildings {
                    let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
                    for p in &b.ring {
                        lo = lo.min(*p);
                        hi = hi.max(*p);
                    }
                    let (c0, c1) = (bucket(lo), bucket(hi));
                    if (c1.0 - c0.0 + 1) * (c1.1 - c0.1 + 1) > 400 {
                        continue; // huge footprint: skip for collisions
                    }
                    let i = cell.buildings.len() as u32;
                    for bx in c0.0..=c1.0 {
                        for bz in c0.1..=c1.1 {
                            cell.building_grid.entry((bx, bz)).or_default().push(i);
                        }
                    }
                    cell.buildings.push(b.ring.clone());
                }
                let mut best: Option<(f32, Vec2, f32)> = None;
                for r in &map.roads {
                    let half = r.width * 0.5;
                    for s in r.pts.windows(2) {
                        let (a, b) = (s[0], s[1]);
                        let i = cell.roads.len() as u32;
                        cell.roads.push((a, b, half));
                        let (lo, hi) = (a.min(b) - Vec2::splat(half + 1.0), a.max(b) + Vec2::splat(half + 1.0));
                        let (c0, c1) = (bucket(lo), bucket(hi));
                        for bx in c0.0..=c1.0 {
                            for bz in c0.1..=c1.1 {
                                cell.road_grid.entry((bx, bz)).or_default().push(i);
                            }
                        }
                        if r.class.drivable() && r.class != osm::RoadClass::Service {
                            let mid = (a + b) * 0.5;
                            let len = a.distance(b);
                            // Prefer a straight-ish stretch near the middle of the cell.
                            let score = mid.distance(centre) - len.min(40.0) * 0.5;
                            if len > 8.0 && best.is_none_or(|(s, _, _)| score < s) {
                                let d = b - a;
                                best = Some((score, mid, f32::atan2(-d.x, -d.y)));
                            }
                        }
                    }
                }
                for (ri, d) in decks.iter().zip(&map.roads).enumerate().filter_map(|(ri, (d, r))| d.as_ref().map(|d| (ri, (d, r)))) {
                    let (deck, road) = d;
                    let half = road.width * 0.5;
                    // The car rides on the drawn surface, which sits a little above the road's height.
                    let lift = mesh::road_lift(road.class, true) + if deck.bridge { 0.05 } else { 0.0 };
                    for k in 0..deck.pts.len().saturating_sub(1) {
                        let (a, b) = (deck.pts[k], deck.pts[k + 1]);
                        let i = cell.decks.len() as u32;
                        cell.decks.push((a, b, deck.h[k] + lift, deck.h[k + 1] + lift, half, ri as u32, deck.bridge));
                        let (c0, c1) = (bucket(a.min(b) - Vec2::splat(half + 1.0)), bucket(a.max(b) + Vec2::splat(half + 1.0)));
                        for bx in c0.0..=c1.0 {
                            for bz in c0.1..=c1.1 {
                                cell.deck_grid.entry((bx, bz)).or_default().push(i);
                            }
                        }
                    }
                }
                let mut lines = Vec::new();
                for r in &map.roads {
                    for w in r.pts.windows(2) {
                        lines.extend_from_slice(&[w[0].x, w[0].y, w[1].x, w[1].y, r.class.rank() as f32]);
                    }
                }
                drive_roads(cx, cy, lines);
                cell.terrain = terrain;
                let msg = format!("{} roads, {} buildings", map.roads.len(), map.buildings.len());
                world2d.cells.insert((cx, cy), cell);

                // The ground plane sits below the lowest loaded ground.
                let low = world2d.cells.values().filter_map(|c| c.terrain.as_ref()).map(|t| t.min()).fold(f32::MAX, f32::min);
                if let Ok(mut pt) = plane.single_mut() {
                    pt.translation.y = if low < f32::MAX { low - 2.0 } else { 0.0 };
                }

                if !world2d.car_placed {
                    if let Some((slat, slon, deg)) = world2d.start_req {
                        world2d.spawn = Some((proj.project(slat, slon), -deg.to_radians()));
                    } else if let Some((_, p, h)) = best {
                        world2d.spawn = Some((p, h));
                    } else {
                        world2d.spawn = Some((centre, 0.0));
                    }
                    if let Ok((mut c, mut t)) = car.single_mut() {
                        place_car(&world2d, &mut c, &mut t);
                    }
                    world2d.car_placed = true;
                    world2d.last_cell = None;
                }
                drive_map_ready(true, &msg);
            }
        }
    }
}

fn setup(mut commands: Commands, mut meshes: ResMut<Assets<Mesh>>, mut mats: ResMut<Assets<StandardMaterial>>) {
    commands.spawn((
        Camera3d::default(),
        Tonemapping::Reinhard,
        Projection::Perspective(PerspectiveProjection { fov: 62f32.to_radians(), far: 3000.0, ..default() }),
        Transform::from_xyz(0.0, 8.0, 14.0).looking_at(Vec3::ZERO, Vec3::Y),
        DistanceFog {
            color: Color::srgb(0.66, 0.78, 0.90),
            falloff: FogFalloff::Linear { start: 250.0, end: 900.0 },
            ..default()
        },
        ChaseCam,
    ));
    // Sun, with shadows over the nearest stretch around the camera (one cascade: all WebGL2 allows).
    commands.spawn((
        DirectionalLight { illuminance: 5_000.0, shadows_enabled: true, shadow_normal_bias: 1.2, shadow_depth_bias: 0.05, ..default() },
        Transform::default().looking_at(Vec3::new(-0.55, -0.7, -0.45), Vec3::Y),
        bevy::pbr::CascadeShadowConfigBuilder {
            num_cascades: 1,
            minimum_distance: 0.1,
            maximum_distance: 70.0,
            first_cascade_far_bound: 70.0,
            overlap_proportion: 0.2,
        }
        .build(),
    ));

    // Ground.
    commands.spawn((
        GroundPlane,
        Mesh3d(meshes.add(Plane3d::default().mesh().size(6000.0, 6000.0))),
        MeshMaterial3d(mats.add(StandardMaterial {
            base_color: Color::srgb(0.47, 0.55, 0.40),
            perceptual_roughness: 1.0,
            ..default()
        })),
    ));

    // Car: a blocky little hatchback. Model faces -Z.
    let body_mat = mats.add(StandardMaterial { base_color: Color::srgb(0.86, 0.16, 0.12), perceptual_roughness: 0.4, ..default() });
    let glass = mats.add(StandardMaterial { base_color: Color::srgb(0.12, 0.16, 0.22), perceptual_roughness: 0.15, ..default() });
    let tire = mats.add(StandardMaterial { base_color: Color::srgb(0.06, 0.06, 0.06), perceptual_roughness: 0.9, ..default() });
    let light = mats.add(StandardMaterial { base_color: Color::srgb(1.0, 0.95, 0.7), emissive: LinearRgba::rgb(2.0, 1.8, 1.2), ..default() });
    let tail = mats.add(StandardMaterial { base_color: Color::srgb(0.6, 0.02, 0.02), emissive: LinearRgba::rgb(1.2, 0.0, 0.0), ..default() });

    commands
        .spawn((
            Car { heading: 0.0, speed: 0.0, steer: 0.0, on_road: true, pitch: 0.0, roll: 0.0 },
            Transform::default(),
            Visibility::default(),
        ))
        .with_children(|c| {
            c.spawn((Mesh3d(meshes.add(Cuboid::new(1.8, 0.62, 4.1))), MeshMaterial3d(body_mat.clone()), Transform::from_xyz(0.0, 0.62, 0.0)));
            c.spawn((Mesh3d(meshes.add(Cuboid::new(1.6, 0.55, 2.1))), MeshMaterial3d(body_mat.clone()), Transform::from_xyz(0.0, 1.18, 0.35)));
            c.spawn((Mesh3d(meshes.add(Cuboid::new(1.64, 0.42, 2.0))), MeshMaterial3d(glass.clone()), Transform::from_xyz(0.0, 1.2, 0.33)));
            for x in [-0.6f32, 0.6] {
                c.spawn((Mesh3d(meshes.add(Cuboid::new(0.36, 0.16, 0.06))), MeshMaterial3d(light.clone()), Transform::from_xyz(x, 0.7, -2.06)));
                c.spawn((Mesh3d(meshes.add(Cuboid::new(0.36, 0.14, 0.06))), MeshMaterial3d(tail.clone()), Transform::from_xyz(x, 0.74, 2.06)));
            }
            let wheel_mesh = meshes.add(Cylinder::new(0.36, 0.28));
            for (x, z, front) in [(-0.92f32, -1.3f32, true), (0.92, -1.3, true), (-0.92, 1.3, false), (0.92, 1.3, false)] {
                c.spawn((
                    Mesh3d(wheel_mesh.clone()),
                    MeshMaterial3d(tire.clone()),
                    Transform::from_xyz(x, 0.36, z).with_rotation(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2)),
                    Wheel { front },
                ));
            }
        });
}

fn place_car(w: &World2d, car: &mut Car, t: &mut Transform) {
    let (p, heading) = w.spawn.unwrap_or((Vec2::ZERO, 0.0));
    car.heading = heading;
    car.speed = 0.0;
    car.steer = 0.0;
    car.pitch = 0.0;
    car.roll = 0.0;
    let g = w.ground(p);
    t.translation = Vec3::new(p.x, w.surface(p, g), p.y);
    t.rotation = Quat::from_rotation_y(car.heading);
}

fn report_cell(
    time: Res<Time>,
    mut since: Local<f32>,
    mut world2d: ResMut<World2d>,
    car: Query<(&Car, &Transform)>,
) {
    let Ok((car, t)) = car.single() else { return };
    if !world2d.car_placed {
        return;
    }
    drive_view(t.translation.x, t.translation.z, car.heading);
    *since += time.delta_secs();
    if *since >= 0.2 {
        *since = 0.0;
        drive_pose(t.translation.x, t.translation.z, car.heading);
    }
    let c = world2d.cell_of(Vec2::new(t.translation.x, t.translation.z));
    if world2d.last_cell != Some(c) {
        world2d.last_cell = Some(c);
        drive_cell(c.0, c.1);
    }
}

fn ui_commands(
    world2d: Res<World2d>,
    mut cam: ResMut<CamMode>,
    mut car: Query<(&mut Car, &mut Transform)>,
    keys: Res<ButtonInput<KeyCode>>,
) {
    let mut cmds: Vec<UiCommand> = std::mem::take(&mut *COMMANDS.lock().unwrap());
    if keys.just_pressed(KeyCode::KeyR) {
        cmds.push(UiCommand::Reset);
    }
    if keys.just_pressed(KeyCode::KeyC) {
        cmds.push(UiCommand::Camera);
    }
    for c in cmds {
        match c {
            UiCommand::Reset => {
                if let Ok((mut car, mut t)) = car.single_mut() {
                    place_car(&world2d, &mut car, &mut t);
                }
            }
            UiCommand::Camera => cam.0 = (cam.0 + 1) % 3,
        }
    }
}

/// Parses and meshes map data without the engine running; used to check data files.
/// Uses the terrain set just before, if any. Returns a short summary, or the error.
#[wasm_bindgen]
pub fn check_map(json: String, lat: f64, lon: f64) -> String {
    match osm::parse(&json, lat, lon) {
        Ok(map) => {
            let mut terrain = PENDING_TERRAIN.lock().unwrap().take()
                .and_then(|d| terrain::Terrain::new(d, &osm::Projector::new(lat, lon)));
            let (decks, under) = bridge::shape(&map, &mut terrain);
            let big = Vec2::splat(1.0e7);
            let m = mesh::build(&map, terrain.as_ref(), &decks, -big, big);
            let ground_tris = terrain.as_ref().map_or(0, |t| t.mesh(&map, -big, big).idx.len() / 3);
            format!(
                "ground_tris={ground_tris} roads={} bridges={} under={under} max_grade={:.3} raised_m={:.0} buildings={} areas={} road_tris={} building_tris={} mark_tris={}",
                map.roads.len(),
                decks.iter().filter(|d| d.as_ref().is_some_and(|d| d.bridge)).count(),
                decks.iter().flatten().flat_map(|d| d.s.windows(2).zip(d.h.windows(2)).map(|(s, h)| (h[1] - h[0]).abs() / (s[1] - s[0]).max(0.5))).fold(0.0f32, f32::max),
                decks.iter().flatten().filter(|d| !d.bridge).map(|d| d.s.windows(2).zip(d.raised.windows(2)).filter(|(_, r)| r[0] && r[1]).map(|(s, _)| s[1] - s[0]).sum::<f32>()).sum::<f32>(),
                map.buildings.len(),
                map.areas.len(),
                m.roads.idx.len() / 3,
                m.buildings.idx.len() / 3,
                m.marks.idx.len() / 3
            )
        }
        Err(e) => format!("error: {e}"),
    }
}

/// For tests: at `n` points from (x0, z0) to (x1, z1) in meters from lat/lon, the ground height
/// after bridge cuts, then (n more values) the highest road drawn above the ground there, or the
/// ground, then (n more) the lowest such raised road, or NaN. Uses the terrain set just before.
#[wasm_bindgen]
pub fn probe_ground(json: String, lat: f64, lon: f64, x0: f32, z0: f32, x1: f32, z1: f32, n: u32) -> Vec<f32> {
    let Ok(map) = osm::parse(&json, lat, lon) else { return Vec::new() };
    let mut terrain = PENDING_TERRAIN.lock().unwrap().take()
        .and_then(|d| terrain::Terrain::new(d, &osm::Projector::new(lat, lon)));
    let (decks, _) = bridge::shape(&map, &mut terrain);
    let Some(t) = terrain else { return Vec::new() };
    let (a, b) = (Vec2::new(x0, z0), Vec2::new(x1, z1));
    let pts: Vec<Vec2> = (0..n).map(|k| a.lerp(b, k as f32 / (n.max(2) - 1) as f32)).collect();
    let mut out: Vec<f32> = pts.iter().map(|p| t.height(*p)).collect();
    let roads_at = |p: Vec2| {
        let mut ys = Vec::new();
        // One height per road, from its piece nearest p.
        for (d, r) in decks.iter().zip(&map.roads) {
            let Some(d) = d else { continue };
            let mut best: Option<(f32, f32)> = None;
            for i in 0..d.pts.len().saturating_sub(1) {
                let (u, v) = (d.pts[i], d.pts[i + 1]);
                let uv = v - u;
                let f = ((p - u).dot(uv) / uv.length_squared().max(1e-6)).clamp(0.0, 1.0);
                let off = (u + uv * f).distance(p);
                if off <= r.width * 0.5 && (d.raised[i] || d.raised[i + 1]) && best.is_none_or(|(o, _)| off < o) {
                    best = Some((off, d.h[i] + (d.h[i + 1] - d.h[i]) * f));
                }
            }
            ys.extend(best.map(|b| b.1));
        }
        ys
    };
    out.extend(pts.iter().map(|&p| roads_at(p).into_iter().fold(t.height(p), f32::max)));
    out.extend(pts.iter().map(|&p| roads_at(p).into_iter().fold(f32::NAN, f32::min)));
    out
}

fn drive_car(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    world2d: Res<World2d>,
    mut car_q: Query<(&mut Car, &mut Transform), Without<Wheel>>,
    mut wheels: Query<(&Wheel, &mut Transform), Without<Car>>,
) {
    let Ok((mut car, mut t)) = car_q.single_mut() else { return };
    let dt = time.delta_secs().min(0.05);

    // Input: keyboard, or the on-screen controls while they're in use.
    let k = |codes: &[KeyCode]| codes.iter().any(|c| keys.pressed(*c));
    let mut throttle: f32 = 0.0;
    let mut steer: f32 = 0.0;
    if k(&[KeyCode::ArrowUp, KeyCode::KeyW]) {
        throttle += 1.0;
    }
    if k(&[KeyCode::ArrowDown, KeyCode::KeyS]) {
        throttle -= 1.0;
    }
    if k(&[KeyCode::ArrowLeft, KeyCode::KeyA]) {
        steer -= 1.0;
    }
    if k(&[KeyCode::ArrowRight, KeyCode::KeyD]) {
        steer += 1.0;
    }
    let handbrake = k(&[KeyCode::Space]);
    let touch = *TOUCH.lock().unwrap();
    if touch.active {
        throttle = touch.throttle;
        steer = touch.steer;
    }

    let pos = Vec2::new(t.translation.x, t.translation.z);
    car.on_road = !world2d.loaded() || world2d.on_road(pos);
    let top = if car.on_road { 38.0 } else { 14.0 };

    // Longitudinal.
    let mut v = car.speed;
    if throttle > 0.0 {
        if v < -0.3 {
            v += 18.0 * throttle * dt;
        } else {
            let fade = (1.0 - (v / top).max(0.0)).max(0.0);
            v += 8.5 * throttle * (0.35 + 0.65 * fade) * dt;
        }
    } else if throttle < 0.0 {
        if v > 0.3 {
            v += 18.0 * throttle * dt;
        } else {
            v = (v + 5.0 * throttle * dt).max(-9.0);
        }
    }
    // Hills: gravity along the slope.
    let fwd0 = Vec2::new(-car.heading.sin(), -car.heading.cos());
    let y0 = t.translation.y;
    let pitch = f32::atan2(world2d.surface(pos + fwd0 * 1.5, y0) - world2d.surface(pos - fwd0 * 1.5, y0), 3.0);
    v -= 9.81 * pitch.sin() * dt;
    // Drag, plus extra on grass.
    v -= v * (0.12 + if car.on_road { 0.0 } else { 0.9 }) * dt;
    if throttle == 0.0 && pitch.abs() < 0.12 {
        let roll = 2.0 * dt;
        v = if v.abs() < roll { 0.0 } else { v - roll * v.signum() };
    }
    if handbrake {
        let b = 22.0 * dt;
        v = if v.abs() < b { 0.0 } else { v - b * v.signum() };
    }
    if v > top {
        v -= (v - top) * 2.0 * dt;
    }

    // Steering: less lock at speed, smoothed.
    let max_lock = (0.6 - v.abs() * 0.011).clamp(0.16, 0.6);
    let target = steer * max_lock;
    car.steer += (target - car.steer) * (1.0 - (-10.0 * dt).exp());
    let wheelbase = 2.6;
    let yaw_rate = v / wheelbase * car.steer.tan() * if handbrake { 1.6 } else { 1.0 };
    car.heading -= yaw_rate * dt;

    let fwd = Vec2::new(-car.heading.sin(), -car.heading.cos());
    let next = pos + fwd * v * dt;

    // Bump off buildings: check the centre and the end of the car that leads.
    // The edge of the loaded cells is a wall until the next cell arrives.
    let lead_sign = if v >= 0.0 { 1.0 } else { -1.0 };
    let lead_of = move |q: Vec2| q + fwd * 2.0 * lead_sign;
    let blocked = |q: Vec2| {
        world2d.loaded() && {
            let lead = lead_of(q);
            world2d.inside_building(q)
                || world2d.inside_building(lead)
                || world2d.cell_at(lead).is_none()
                || world2d.in_wall(lead, t.translation.y)
        }
    };
    // Rails: on a bridge, or a road kept above a cut, the car can't drive off the side.
    let raised = world2d.loaded() && y0 - world2d.ground(pos) > 1.0;
    let drop = |q: Vec2| raised && (y0 - world2d.surface(q, y0) > 1.5 || y0 - world2d.surface(lead_of(q), y0) > 1.5);
    let mut moved = next;
    if !blocked(next) && drop(next) {
        // Slide along the rail, turning to follow the road.
        if let Some(dir) = world2d.deck_dir(pos, y0) {
            let dir = if dir.dot(fwd) < 0.0 { -dir } else { dir };
            let slide = pos + dir * (next - pos).dot(dir);
            moved = if drop(slide) { pos } else { slide };
            let want = f32::atan2(-dir.x, -dir.y) + if v < 0.0 { std::f32::consts::PI } else { 0.0 };
            let diff = (want - car.heading + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI;
            car.heading += diff * (8.0 * dt).min(1.0);
            v -= v * 1.5 * dt;
        } else {
            moved = pos;
            v = -v * 0.25;
        }
    }
    if blocked(moved) {
        v = -v * 0.25;
    } else {
        t.translation.x = moved.x;
        t.translation.z = moved.y;
    }
    car.speed = v;

    // Sit on the ground, tilted to the slope.
    let p = Vec2::new(t.translation.x, t.translation.z);
    let right = Vec2::new(car.heading.cos(), -car.heading.sin());
    let gy = world2d.surface(p, y0);
    // Wider samples than the wheels, then smoothed, so the car rides over bumps in the data.
    let pitch = f32::atan2(world2d.surface(p + fwd * 2.5, gy) - world2d.surface(p - fwd * 2.5, gy), 5.0);
    let roll = f32::atan2(world2d.surface(p + right * 1.2, gy) - world2d.surface(p - right * 1.2, gy), 2.4);
    let k = (10.0 * dt).min(1.0);
    car.pitch += (pitch.clamp(-0.6, 0.6) - car.pitch) * k;
    car.roll += (roll.clamp(-0.4, 0.4) - car.roll) * k;
    // Never sink below the surface: step straight up onto it (a bridge end, a ramp). Ease down,
    // unless it's a big drop.
    t.translation.y = if gy >= y0 || y0 - gy > 3.0 { gy } else { y0 + (gy - y0) * (25.0 * dt).min(1.0) };
    t.rotation = Quat::from_rotation_y(car.heading) * Quat::from_rotation_x(car.pitch) * Quat::from_rotation_z(car.roll);

    for (w, mut wt) in &mut wheels {
        let yaw = if w.front { -car.steer } else { 0.0 };
        wt.rotation = Quat::from_rotation_y(yaw) * Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    }
    drive_hud(v.abs() * 3.6, car.on_road);
}

fn follow_camera(
    time: Res<Time>,
    mode: Res<CamMode>,
    world2d: Res<World2d>,
    car_q: Query<(&Car, &Transform), Without<ChaseCam>>,
    mut cam_q: Query<&mut Transform, With<ChaseCam>>,
) {
    let (Ok((car, ct)), Ok(mut cam)) = (car_q.single(), cam_q.single_mut()) else { return };
    let dt = time.delta_secs().min(0.05);
    let fwd = Vec3::new(-car.heading.sin(), 0.0, -car.heading.cos());
    let (back, up, ahead) = match mode.0 {
        0 => (9.5 + car.speed.max(0.0) * 0.08, 3.8, 6.0),
        1 => (-0.4, 1.7, 30.0),
        _ => (40.0, 60.0, 10.0),
    };
    let target = ct.translation - fwd * back + Vec3::Y * up;
    let k = if mode.0 == 1 { 1.0 } else { 1.0 - (-6.0 * dt).exp() };
    cam.translation = cam.translation.lerp(target, k);
    // Don't dip below a hill behind the car.
    let floor = world2d.ground(Vec2::new(cam.translation.x, cam.translation.z)) + 1.2;
    cam.translation.y = cam.translation.y.max(floor);
    let look = ct.translation + fwd * ahead + Vec3::Y * 1.0;
    cam.look_at(look, Vec3::Y);
}

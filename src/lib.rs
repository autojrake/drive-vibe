//! Drive Vibe: drive the real streets of any place, built from OpenStreetMap data.
//!
//! The web page (web/index.html) finds a place and fetches its map data, then hands it to
//! `load_map`. Bevy builds the roads and buildings and runs the car.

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

struct MapRequest {
    json: String,
    lat: f64,
    lon: f64,
    /// Optional start point (lat, lon) and compass heading in degrees (0 = north, 90 = east).
    start: Option<(f64, f64, f32)>,
}

static PENDING_MAP: Mutex<Option<MapRequest>> = Mutex::new(None);
static TOUCH: Mutex<TouchInput> = Mutex::new(TouchInput { throttle: 0.0, steer: 0.0, active: false });
static COMMANDS: Mutex<Vec<UiCommand>> = Mutex::new(Vec::new());
static PENDING_TERRAIN: Mutex<Option<terrain::TerrainData>> = Mutex::new(None);

/// Ground heights in meters for the next map: `w` x `h` grid, row 0 north, column 0 west.
/// The bounds are the centres of the corner cells.
#[wasm_bindgen]
pub fn set_terrain(heights: Vec<f32>, w: u32, h: u32, south: f64, west: f64, north: f64, east: f64) {
    *PENDING_TERRAIN.lock().unwrap() =
        Some(terrain::TerrainData { heights, w: w as usize, h: h as usize, south, west, north, east });
}

/// The next map is flat.
#[wasm_bindgen]
pub fn clear_terrain() {
    *PENDING_TERRAIN.lock().unwrap() = None;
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

/// Hand Overpass-style JSON (`{"elements":[...]}`) to the game, centred on lat/lon.
#[wasm_bindgen]
pub fn load_map(json: String, lat: f64, lon: f64) {
    *PENDING_MAP.lock().unwrap() = Some(MapRequest { json, lat, lon, start: None });
}

/// Like `load_map`, with the car starting at a given spot and compass heading (0 = north, 90 = east).
#[wasm_bindgen]
pub fn load_map_at(json: String, lat: f64, lon: f64, start_lat: f64, start_lon: f64, heading_deg: f32) {
    *PENDING_MAP.lock().unwrap() = Some(MapRequest { json, lat, lon, start: Some((start_lat, start_lon, heading_deg)) });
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
    #[wasm_bindgen(js_namespace = window, js_name = driveMapReady)]
    fn drive_map_ready(ok: bool, message: &str);
}

#[cfg(not(target_arch = "wasm32"))]
fn drive_hud(_: f32, _: bool) {}
#[cfg(not(target_arch = "wasm32"))]
fn drive_map_ready(_: bool, _: &str) {}

// ---------- Game ----------

#[wasm_bindgen]
pub fn run_game() {
    App::new()
        .insert_resource(ClearColor(Color::srgb(0.62, 0.76, 0.90)))
        .insert_resource(AmbientLight { color: Color::WHITE, brightness: 650.0, ..default() })
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Drive Vibe".into(),
                canvas: Some("#game".into()),
                fit_canvas_to_parent: true,
                prevent_default_event_handling: false,
                ..default()
            }),
            ..default()
        }))
        .init_resource::<World2d>()
        .init_resource::<CamMode>()
        .add_systems(Startup, setup)
        .add_systems(Update, (load_pending_map, ui_commands, drive_car, follow_camera).chain())
        .run();
}

#[derive(Component)]
struct MapEntity;

#[derive(Component)]
struct Car {
    heading: f32,
    speed: f32,
    steer: f32,
    on_road: bool,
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

#[derive(Resource, Default)]
struct World2d {
    loaded: bool,
    spawn: Vec2,
    spawn_heading: f32,
    /// Building footprints and road segments bucketed on a grid for quick lookups.
    buildings: Vec<Vec<Vec2>>,
    building_grid: HashMap<(i32, i32), Vec<u32>>,
    roads: Vec<(Vec2, Vec2, f32)>,
    road_grid: HashMap<(i32, i32), Vec<u32>>,
    lo: Vec2,
    hi: Vec2,
    terrain: Option<terrain::Terrain>,
}

const CELL: f32 = 24.0;

fn cell(p: Vec2) -> (i32, i32) {
    ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32)
}

impl World2d {
    fn ground(&self, p: Vec2) -> f32 {
        self.terrain.as_ref().map_or(0.0, |t| t.height(p))
    }
    fn inside_building(&self, p: Vec2) -> bool {
        let Some(list) = self.building_grid.get(&cell(p)) else { return false };
        list.iter().any(|&i| osm::point_in_ring(p, &self.buildings[i as usize]))
    }
    fn on_road(&self, p: Vec2) -> bool {
        let Some(list) = self.road_grid.get(&cell(p)) else { return false };
        list.iter().any(|&i| {
            let (a, b, half) = self.roads[i as usize];
            let ab = b - a;
            let t = ((p - a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            (a + ab * t).distance(p) <= half + 0.6
        })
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
    commands.spawn((
        DirectionalLight { illuminance: 9_000.0, shadows_enabled: false, ..default() },
        Transform::default().looking_at(Vec3::new(-0.45, -1.0, -0.3), Vec3::Y),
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
            Car { heading: 0.0, speed: 0.0, steer: 0.0, on_road: true },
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

fn load_pending_map(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut mats: ResMut<Assets<StandardMaterial>>,
    old: Query<Entity, With<MapEntity>>,
    mut world2d: ResMut<World2d>,
    mut car: Query<(&mut Car, &mut Transform), Without<GroundPlane>>,
    mut plane: Query<&mut Transform, With<GroundPlane>>,
) {
    let Some(req) = PENDING_MAP.lock().unwrap().take() else { return };
    let terrain_data = PENDING_TERRAIN.lock().unwrap().take();
    let map = match osm::parse(&req.json, req.lat, req.lon) {
        Ok(m) => m,
        Err(e) => {
            drive_map_ready(false, &e);
            return;
        }
    };
    for e in &old {
        commands.entity(e).despawn();
    }

    let terrain = terrain_data.and_then(|d| terrain::Terrain::new(d, &osm::Projector::new(req.lat, req.lon)));
    let built = mesh::build(&map, terrain.as_ref());
    let mut add = |buf: mesh::MeshBuf, mat: StandardMaterial| {
        if buf.is_empty() {
            return;
        }
        commands.spawn((Mesh3d(meshes.add(buf.into_mesh())), MeshMaterial3d(mats.add(mat)), MapEntity));
    };
    let flat = |rough: f32| StandardMaterial {
        base_color: Color::WHITE,
        perceptual_roughness: rough,
        cull_mode: None,
        ..default()
    };
    if let Some(t) = &terrain {
        add(t.mesh(&map), StandardMaterial { cull_mode: None, ..flat(1.0) });
    }
    if let Ok(mut pt) = plane.single_mut() {
        pt.translation.y = if terrain.is_some() { -2.0 } else { 0.0 };
    }
    add(built.areas, flat(1.0));
    add(built.roads, flat(0.95));
    add(built.marks, flat(0.8));
    add(built.buildings, StandardMaterial { double_sided: true, ..flat(0.9) });

    // Collision and road lookups.
    let mut w = World2d { loaded: true, lo: Vec2::splat(f32::MAX), hi: Vec2::splat(f32::MIN), terrain, ..default() };
    for b in &map.buildings {
        let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
        for p in &b.ring {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let (c0, c1) = (cell(lo), cell(hi));
        if (c1.0 - c0.0 + 1) * (c1.1 - c0.1 + 1) > 400 {
            continue; // huge footprint: skip for collisions
        }
        let i = w.buildings.len() as u32;
        for cx in c0.0..=c1.0 {
            for cz in c0.1..=c1.1 {
                w.building_grid.entry((cx, cz)).or_default().push(i);
            }
        }
        w.buildings.push(b.ring.clone());
    }
    let mut best: Option<(f32, Vec2, f32)> = None;
    for r in &map.roads {
        let half = r.width * 0.5;
        for s in r.pts.windows(2) {
            let (a, b) = (s[0], s[1]);
            let i = w.roads.len() as u32;
            w.roads.push((a, b, half));
            let (lo, hi) = (a.min(b) - Vec2::splat(half + 1.0), a.max(b) + Vec2::splat(half + 1.0));
            let (c0, c1) = (cell(lo), cell(hi));
            for cx in c0.0..=c1.0 {
                for cz in c0.1..=c1.1 {
                    w.road_grid.entry((cx, cz)).or_default().push(i);
                }
            }
            w.lo = w.lo.min(a.min(b));
            w.hi = w.hi.max(a.max(b));
            if r.class.drivable() && r.class != osm::RoadClass::Service {
                let mid = (a + b) * 0.5;
                let len = a.distance(b);
                // Prefer a straight-ish stretch near the middle of the area.
                let score = mid.length() - len.min(40.0) * 0.5;
                if len > 8.0 && best.is_none_or(|(s, _, _)| score < s) {
                    let d = b - a;
                    best = Some((score, mid, f32::atan2(-d.x, -d.y)));
                }
            }
        }
    }
    if let Some((slat, slon, deg)) = req.start {
        w.spawn = osm::Projector::new(req.lat, req.lon).project(slat, slon);
        w.spawn_heading = -deg.to_radians();
        w.lo = w.lo.min(w.spawn);
        w.hi = w.hi.max(w.spawn);
    } else if let Some((_, p, h)) = best {
        w.spawn = p;
        w.spawn_heading = h;
    }
    let msg = format!("{} roads, {} buildings", map.roads.len(), map.buildings.len());
    *world2d = w;
    if let Ok((mut c, mut t)) = car.single_mut() {
        place_car(&world2d, &mut c, &mut t);
    }
    drive_map_ready(true, &msg);
}

fn place_car(w: &World2d, car: &mut Car, t: &mut Transform) {
    car.heading = w.spawn_heading;
    car.speed = 0.0;
    car.steer = 0.0;
    t.translation = Vec3::new(w.spawn.x, w.ground(w.spawn), w.spawn.y);
    t.rotation = Quat::from_rotation_y(car.heading);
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
    car.on_road = !world2d.loaded || world2d.on_road(pos);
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
    let pitch = f32::atan2(world2d.ground(pos + fwd0 * 1.5) - world2d.ground(pos - fwd0 * 1.5), 3.0);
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
    let blocked = world2d.loaded && {
        let lead = next + fwd * 2.0 * if v >= 0.0 { 1.0 } else { -1.0 };
        world2d.inside_building(next) || world2d.inside_building(lead)
    };
    if blocked {
        v = -v * 0.25;
    } else {
        t.translation.x = next.x;
        t.translation.z = next.y;
    }
    // Stay inside the loaded area.
    if world2d.loaded {
        let p = Vec2::new(t.translation.x, t.translation.z);
        let q = p.clamp(world2d.lo - Vec2::splat(40.0), world2d.hi + Vec2::splat(40.0));
        if q != p {
            t.translation.x = q.x;
            t.translation.z = q.y;
            v *= 0.5;
        }
    }
    car.speed = v;

    // Sit on the ground, tilted to the slope.
    let p = Vec2::new(t.translation.x, t.translation.z);
    let right = Vec2::new(car.heading.cos(), -car.heading.sin());
    let gy = world2d.ground(p);
    let pitch = f32::atan2(world2d.ground(p + fwd * 1.5) - world2d.ground(p - fwd * 1.5), 3.0);
    let roll = f32::atan2(world2d.ground(p + right * 0.9) - world2d.ground(p - right * 0.9), 1.8);
    t.translation.y = gy;
    t.rotation = Quat::from_rotation_y(car.heading) * Quat::from_rotation_x(pitch) * Quat::from_rotation_z(roll);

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

/// Parses and meshes map data without the engine running; used to check data files.
/// Returns a short summary, or the error.
#[wasm_bindgen]
pub fn check_map(json: String, lat: f64, lon: f64) -> String {
    match osm::parse(&json, lat, lon) {
        Ok(map) => {
            let terrain = PENDING_TERRAIN.lock().unwrap().take()
                .and_then(|d| terrain::Terrain::new(d, &osm::Projector::new(lat, lon)));
            let m = mesh::build(&map, terrain.as_ref());
            let ground_tris = terrain.as_ref().map_or(0, |t| t.mesh(&map).idx.len() / 3);
            format!(
                "ground_tris={ground_tris} roads={} buildings={} areas={} road_tris={} building_tris={} mark_tris={}",
                map.roads.len(),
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

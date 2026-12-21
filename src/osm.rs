//! Turns OpenStreetMap data (Overpass JSON format) into simple 2D shapes in local meters.
//!
//! Coordinates: x grows east, z grows south (so north is -z, matching Bevy's forward axis).

use bevy::math::Vec2;
use serde::Deserialize;
use std::collections::HashMap;

#[derive(Deserialize)]
pub struct OsmDoc {
    #[serde(default)]
    pub elements: Vec<Element>,
}

#[derive(Deserialize)]
pub struct Element {
    #[serde(rename = "type")]
    pub kind: String,
    pub id: i64,
    pub lat: Option<f64>,
    pub lon: Option<f64>,
    pub nodes: Option<Vec<i64>>,
    pub tags: Option<HashMap<String, String>>,
    pub members: Option<Vec<Member>>,
}

#[derive(Deserialize)]
pub struct Member {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(rename = "ref")]
    pub reference: i64,
    #[serde(default)]
    pub role: String,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum RoadClass {
    Motorway,
    Trunk,
    Primary,
    Secondary,
    Tertiary,
    Residential,
    Service,
    Path,
}

impl RoadClass {
    pub fn from_tag(v: &str) -> Option<Self> {
        Some(match v {
            "motorway" | "motorway_link" => Self::Motorway,
            "trunk" | "trunk_link" => Self::Trunk,
            "primary" | "primary_link" => Self::Primary,
            "secondary" | "secondary_link" => Self::Secondary,
            "tertiary" | "tertiary_link" => Self::Tertiary,
            "residential" | "unclassified" | "living_street" | "road" => Self::Residential,
            "service" | "track" => Self::Service,
            "footway" | "path" | "cycleway" | "pedestrian" | "steps" | "bridleway" => Self::Path,
            _ => return None,
        })
    }
    /// Default full width in meters.
    pub fn width(self) -> f32 {
        match self {
            Self::Motorway => 14.0,
            Self::Trunk => 12.0,
            Self::Primary => 11.0,
            Self::Secondary => 9.5,
            Self::Tertiary => 8.5,
            Self::Residential => 7.0,
            Self::Service => 4.5,
            Self::Path => 2.2,
        }
    }
    /// Draw order: higher classes sit slightly higher to avoid flicker where roads overlap.
    pub fn rank(self) -> u32 {
        match self {
            Self::Path => 0,
            Self::Service => 1,
            Self::Residential => 2,
            Self::Tertiary => 3,
            Self::Secondary => 4,
            Self::Primary => 5,
            Self::Trunk => 6,
            Self::Motorway => 7,
        }
    }
    pub fn drivable(self) -> bool {
        !matches!(self, Self::Path)
    }
    pub fn color(self) -> [f32; 4] {
        match self {
            Self::Motorway | Self::Trunk => [0.17, 0.17, 0.19, 1.0],
            Self::Primary | Self::Secondary => [0.20, 0.20, 0.22, 1.0],
            Self::Tertiary | Self::Residential => [0.24, 0.24, 0.26, 1.0],
            Self::Service => [0.33, 0.33, 0.34, 1.0],
            Self::Path => [0.66, 0.62, 0.54, 1.0],
        }
    }
    pub fn center_line(self) -> bool {
        matches!(
            self,
            Self::Primary | Self::Secondary | Self::Tertiary | Self::Residential | Self::Trunk
        )
    }
}

pub struct Road {
    pub class: RoadClass,
    pub width: f32,
    pub oneway: bool,
    /// Tagged as a bridge: drawn at deck height, not on the ground.
    pub bridge: bool,
    /// Vertical order where roads cross: the `layer` tag, or 1 for an untagged bridge, -1 for an
    /// untagged tunnel, else 0.
    pub layer: i8,
    pub pts: Vec<Vec2>,
    pub node_ids: Vec<i64>,
}

pub struct Building {
    pub ring: Vec<Vec2>,
    pub height: f32,
    pub seed: u32,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum AreaKind {
    Water,
    Park,
}

pub struct Area {
    pub kind: AreaKind,
    pub ring: Vec<Vec2>,
}

pub struct MapData {
    pub roads: Vec<Road>,
    pub buildings: Vec<Building>,
    pub areas: Vec<Area>,
    pub node_use: HashMap<i64, u32>,
}

pub struct Projector {
    lat0: f64,
    lon0: f64,
    kx: f64,
    kz: f64,
}

impl Projector {
    pub fn new(lat0: f64, lon0: f64) -> Self {
        let kz = 111_132.92 - 559.82 * (2.0 * lat0.to_radians()).cos();
        let kx = 111_412.84 * lat0.to_radians().cos();
        Self { lat0, lon0, kx, kz }
    }
    pub fn project(&self, lat: f64, lon: f64) -> Vec2 {
        Vec2::new(
            ((lon - self.lon0) * self.kx) as f32,
            (-(lat - self.lat0) * self.kz) as f32,
        )
    }
}

fn parse_len(s: &str) -> Option<f32> {
    let t: String = s
        .trim()
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == ',')
        .map(|c| if c == ',' { '.' } else { c })
        .collect();
    let v: f32 = t.parse().ok()?;
    if s.contains('\'') || s.contains("ft") {
        Some(v * 0.3048)
    } else {
        Some(v)
    }
}

fn hash(id: i64) -> u32 {
    let mut x = id as u64 ^ 0x9E37_79B9_7F4A_7C15;
    x ^= x >> 31;
    x = x.wrapping_mul(0xBF58_476D_1CE4_E5B9);
    x ^= x >> 29;
    (x & 0xFFFF_FFFF) as u32
}

fn building_height(tags: &HashMap<String, String>, seed: u32) -> f32 {
    if let Some(h) = tags.get("height").and_then(|s| parse_len(s)) {
        if h > 1.5 {
            return h.min(500.0);
        }
    }
    if let Some(l) = tags.get("building:levels").and_then(|s| parse_len(s)) {
        if l >= 1.0 {
            return (l * 3.2 + 1.5).min(500.0);
        }
    }
    let jitter = (seed % 1000) as f32 / 1000.0;
    match tags.get("building").map(|s| s.as_str()).unwrap_or("yes") {
        "house" | "detached" | "semidetached_house" | "bungalow" | "cabin" => 6.0 + jitter * 2.5,
        "garage" | "garages" | "shed" | "carport" | "hut" | "roof" => 3.0 + jitter,
        "terrace" | "residential" => 8.0 + jitter * 6.0,
        "apartments" => 12.0 + jitter * 12.0,
        "commercial" | "office" | "retail" => 10.0 + jitter * 14.0,
        "industrial" | "warehouse" => 8.0 + jitter * 4.0,
        "church" | "cathedral" => 15.0 + jitter * 10.0,
        _ => 7.0 + jitter * 8.0,
    }
}

/// Removes the repeated closing point and drops degenerate rings.
fn clean_ring(mut pts: Vec<Vec2>) -> Option<Vec<Vec2>> {
    if pts.len() >= 2 && pts[0].distance(*pts.last().unwrap()) < 0.01 {
        pts.pop();
    }
    pts.dedup_by(|a, b| a.distance(*b) < 0.05);
    if pts.len() < 3 {
        return None;
    }
    // Make counter-clockwise in (x, z) with the shoelace sign used by the mesher.
    if signed_area(&pts) < 0.0 {
        pts.reverse();
    }
    if signed_area(&pts).abs() < 2.0 {
        return None;
    }
    Some(pts)
}

pub fn signed_area(pts: &[Vec2]) -> f32 {
    let mut a = 0.0;
    for i in 0..pts.len() {
        let p = pts[i];
        let q = pts[(i + 1) % pts.len()];
        a += p.x * q.y - q.x * p.y;
    }
    a * 0.5
}

/// Joins open ways from a multipolygon into closed rings.
fn assemble_rings(mut parts: Vec<Vec<i64>>) -> Vec<Vec<i64>> {
    let mut rings = Vec::new();
    while let Some(mut cur) = parts.pop() {
        let mut guard = 0;
        while cur.first() != cur.last() && guard < 500 {
            guard += 1;
            let end = *cur.last().unwrap();
            let Some(i) = parts
                .iter()
                .position(|p| p.first() == Some(&end) || p.last() == Some(&end))
            else {
                break;
            };
            let mut next = parts.swap_remove(i);
            if next.first() != Some(&end) {
                next.reverse();
            }
            cur.extend(next.into_iter().skip(1));
        }
        if cur.len() >= 4 && cur.first() == cur.last() {
            rings.push(cur);
        }
    }
    rings
}

pub fn parse(json: &str, lat0: f64, lon0: f64) -> Result<MapData, String> {
    let doc: OsmDoc = serde_json::from_str(json).map_err(|e| format!("Bad map data: {e}"))?;
    let proj = Projector::new(lat0, lon0);

    let mut nodes: HashMap<i64, Vec2> = HashMap::new();
    let mut ways: HashMap<i64, Vec<i64>> = HashMap::new();
    for e in &doc.elements {
        match e.kind.as_str() {
            "node" => {
                if let (Some(lat), Some(lon)) = (e.lat, e.lon) {
                    nodes.insert(e.id, proj.project(lat, lon));
                }
            }
            "way" => {
                if let Some(n) = &e.nodes {
                    ways.insert(e.id, n.clone());
                }
            }
            _ => {}
        }
    }

    let to_pts = |ids: &[i64]| -> Vec<Vec2> { ids.iter().filter_map(|i| nodes.get(i).copied()).collect() };

    let mut roads = Vec::new();
    let mut buildings = Vec::new();
    let mut areas = Vec::new();
    let mut node_use: HashMap<i64, u32> = HashMap::new();

    for e in &doc.elements {
        let Some(tags) = &e.tags else { continue };
        let tag = |k: &str| tags.get(k).map(|s| s.as_str());
        match e.kind.as_str() {
            "way" => {
                let Some(ids) = &e.nodes else { continue };
                if let Some(hw) = tag("highway") {
                    if tag("area") == Some("yes") {
                        continue;
                    }
                    let Some(class) = RoadClass::from_tag(hw) else { continue };
                    let pts = to_pts(ids);
                    if pts.len() < 2 {
                        continue;
                    }
                    let mut width = class.width();
                    if let Some(w) = tag("width").and_then(parse_len) {
                        if (2.0..40.0).contains(&w) {
                            width = w;
                        }
                    } else if let Some(l) = tag("lanes").and_then(parse_len) {
                        if (1.0..=10.0).contains(&l) && class.drivable() {
                            width = (l * 3.4).max(class.width() * 0.7);
                        }
                    }
                    let oneway = matches!(tag("oneway"), Some("yes") | Some("1") | Some("-1"))
                        || matches!(hw, "motorway" | "motorway_link")
                        || tag("junction") == Some("roundabout");
                    for id in ids {
                        *node_use.entry(*id).or_insert(0) += 1;
                    }
                    let bridge = tag("bridge").is_some_and(|b| b != "no");
                    let tunnel = tag("tunnel").is_some_and(|t| t != "no");
                    let layer = tag("layer")
                        .and_then(|l| l.trim().parse::<f32>().ok())
                        .map(|l| l.round().clamp(-5.0, 5.0) as i8)
                        .unwrap_or(if bridge { 1 } else if tunnel { -1 } else { 0 });
                    roads.push(Road { class, width, oneway, bridge, layer, pts, node_ids: ids.clone() });
                } else if tag("building").is_some_and(|b| b != "no")
                    || tag("building:part").is_some_and(|b| b != "no")
                {
                    if let Some(ring) = clean_ring(to_pts(ids)) {
                        let seed = hash(e.id);
                        buildings.push(Building { ring, height: building_height(tags, seed), seed });
                    }
                } else if let Some(kind) = area_kind(&tag) {
                    if let Some(ring) = clean_ring(to_pts(ids)) {
                        areas.push(Area { kind, ring });
                    }
                }
            }
            "relation" => {
                let is_building = tag("building").is_some_and(|b| b != "no");
                let kind = area_kind(&tag);
                if !is_building && kind.is_none() {
                    continue;
                }
                let Some(members) = &e.members else { continue };
                let outers: Vec<Vec<i64>> = members
                    .iter()
                    .filter(|m| m.kind == "way" && (m.role == "outer" || m.role.is_empty()))
                    .filter_map(|m| ways.get(&m.reference).cloned())
                    .collect();
                for ring_ids in assemble_rings(outers) {
                    let Some(ring) = clean_ring(to_pts(&ring_ids)) else { continue };
                    if is_building {
                        let seed = hash(e.id);
                        buildings.push(Building { ring, height: building_height(tags, seed), seed });
                    } else if let Some(k) = kind {
                        areas.push(Area { kind: k, ring });
                    }
                }
            }
            _ => {}
        }
    }

    if roads.is_empty() && buildings.is_empty() {
        return Err("No roads or buildings found in this area.".into());
    }
    Ok(MapData { roads, buildings, areas, node_use })
}

fn area_kind<'a>(tag: &impl Fn(&str) -> Option<&'a str>) -> Option<AreaKind> {
    if tag("natural") == Some("water")
        || tag("waterway") == Some("riverbank")
        || matches!(tag("landuse"), Some("reservoir") | Some("basin"))
    {
        return Some(AreaKind::Water);
    }
    if matches!(tag("leisure"), Some("park") | Some("garden") | Some("pitch") | Some("golf_course"))
        || matches!(
            tag("landuse"),
            Some("grass") | Some("forest") | Some("meadow") | Some("recreation_ground") | Some("village_green")
        )
        || matches!(tag("natural"), Some("wood") | Some("grassland") | Some("scrub"))
    {
        return Some(AreaKind::Park);
    }
    None
}

pub fn point_in_ring(p: Vec2, ring: &[Vec2]) -> bool {
    let mut inside = false;
    let n = ring.len();
    let mut j = n - 1;
    for i in 0..n {
        let a = ring[i];
        let b = ring[j];
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            inside = !inside;
        }
        j = i;
    }
    inside
}

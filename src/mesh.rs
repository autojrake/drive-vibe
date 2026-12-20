//! Builds render meshes (roads, markings, buildings, parks, water) from parsed map shapes.
//! With a terrain, roads and markings follow the ground and buildings sit on it.

use crate::osm::{AreaKind, MapData, RoadClass};
use crate::terrain::Terrain;
use bevy::asset::RenderAssetUsages;
use bevy::math::{Vec2, Vec3};
use bevy::render::mesh::{Indices, Mesh, PrimitiveTopology};

#[derive(Default)]
pub struct MeshBuf {
    pub pos: Vec<[f32; 3]>,
    pub nrm: Vec<[f32; 3]>,
    pub col: Vec<[f32; 4]>,
    pub idx: Vec<u32>,
}

impl MeshBuf {
    pub fn push_vertex(&mut self, p: Vec3, n: Vec3, c: [f32; 4]) -> u32 {
        let i = self.pos.len() as u32;
        self.pos.push(p.to_array());
        self.nrm.push(n.to_array());
        self.col.push(c);
        i
    }
    /// Quad from two left/right pairs (a, b) then (c, d), facing up.
    fn quad(&mut self, a: Vec3, b: Vec3, c: Vec3, d: Vec3, col: [f32; 4]) {
        let i0 = self.push_vertex(a, Vec3::Y, col);
        let i1 = self.push_vertex(b, Vec3::Y, col);
        let i2 = self.push_vertex(c, Vec3::Y, col);
        let i3 = self.push_vertex(d, Vec3::Y, col);
        self.idx.extend_from_slice(&[i0, i2, i1, i1, i2, i3]);
    }
    fn disc(&mut self, c: Vec2, r: f32, ground: &impl Fn(Vec2) -> f32, lift: f32, col: [f32; 4]) {
        let seg = 12;
        let center = self.push_vertex(Vec3::new(c.x, ground(c) + lift, c.y), Vec3::Y, col);
        let first = self.pos.len() as u32;
        for k in 0..seg {
            let a = k as f32 / seg as f32 * std::f32::consts::TAU;
            let p = c + Vec2::new(a.cos(), a.sin()) * r;
            self.push_vertex(Vec3::new(p.x, ground(p) + lift, p.y), Vec3::Y, col);
        }
        for k in 0..seg {
            self.idx.extend_from_slice(&[center, first + (k + 1) % seg, first + k]);
        }
    }
    fn polygon(&mut self, ring: &[Vec2], y: f32, col: [f32; 4]) {
        let flat: Vec<f64> = ring.iter().flat_map(|p| [p.x as f64, p.y as f64]).collect();
        let Ok(tris) = earcutr::earcut(&flat, &[], 2) else { return };
        let base = self.pos.len() as u32;
        for p in ring {
            self.push_vertex(Vec3::new(p.x, y, p.y), Vec3::Y, col);
        }
        for t in tris.chunks(3) {
            if t.len() == 3 {
                self.idx.extend_from_slice(&[base + t[0] as u32, base + t[2] as u32, base + t[1] as u32]);
            }
        }
    }
    pub fn is_empty(&self) -> bool {
        self.idx.is_empty()
    }
    pub fn into_mesh(self) -> Mesh {
        Mesh::new(PrimitiveTopology::TriangleList, RenderAssetUsages::RENDER_WORLD)
            .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, self.pos)
            .with_inserted_attribute(Mesh::ATTRIBUTE_NORMAL, self.nrm)
            .with_inserted_attribute(Mesh::ATTRIBUTE_COLOR, self.col)
            .with_inserted_indices(Indices::U32(self.idx))
    }
}

/// Height of a road class above the ground: higher classes sit slightly higher to avoid flicker.
fn road_lift(class: RoadClass, terrain: bool) -> f32 {
    (if terrain { 0.22 } else { 0.03 }) + class.rank() as f32 * 0.012
}

fn perp(d: Vec2) -> Vec2 {
    Vec2::new(-d.y, d.x)
}

/// Adds points so no segment is longer than `step` (so roads can follow the ground).
fn densify(pts: &[Vec2], step: f32) -> Vec<Vec2> {
    let mut out = Vec::with_capacity(pts.len() * 2);
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let n = (a.distance(b) / step).ceil().clamp(1.0, 10_000.0) as usize;
        for k in 0..n {
            out.push(a.lerp(b, k as f32 / n as f32));
        }
    }
    out.push(*pts.last().unwrap());
    out
}

/// Left/right offsets for a polyline with mitred joins.
fn offsets(pts: &[Vec2], half: f32) -> Vec<(Vec2, Vec2)> {
    let n = pts.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let d_prev = if i > 0 { (pts[i] - pts[i - 1]).normalize_or_zero() } else { Vec2::ZERO };
        let d_next = if i + 1 < n { (pts[i + 1] - pts[i]).normalize_or_zero() } else { Vec2::ZERO };
        let (nrm, scale) = if d_prev == Vec2::ZERO {
            (perp(d_next), 1.0)
        } else if d_next == Vec2::ZERO {
            (perp(d_prev), 1.0)
        } else {
            let m = (perp(d_prev) + perp(d_next)).normalize_or_zero();
            if m == Vec2::ZERO {
                (perp(d_next), 1.0)
            } else {
                (m, 1.0 / m.dot(perp(d_next)).max(0.5))
            }
        };
        let off = nrm * half * scale;
        out.push((pts[i] + off, pts[i] - off));
    }
    out
}

pub struct BuiltMeshes {
    pub roads: MeshBuf,
    pub marks: MeshBuf,
    pub buildings: MeshBuf,
    pub areas: MeshBuf,
}

const BUILDING_COLORS: [[f32; 3]; 7] = [
    [0.86, 0.83, 0.77],
    [0.78, 0.74, 0.68],
    [0.70, 0.52, 0.42],
    [0.62, 0.64, 0.68],
    [0.88, 0.86, 0.82],
    [0.74, 0.70, 0.60],
    [0.55, 0.58, 0.62],
];

pub fn build(map: &MapData, terrain: Option<&Terrain>) -> BuiltMeshes {
    let ground = |p: Vec2| terrain.map_or(0.0, |t| t.height(p));
    let at = |p: Vec2, lift: f32| Vec3::new(p.x, ground(p) + lift, p.y);
    let mut roads = MeshBuf::default();
    let mut marks = MeshBuf::default();
    let mut buildings = MeshBuf::default();
    let mut areas = MeshBuf::default();

    // Flat maps draw parks and water as polygons; with terrain they're painted on the ground mesh.
    if terrain.is_none() {
        for a in &map.areas {
            let (y, col) = match a.kind {
                AreaKind::Park => (0.008, [0.33, 0.52, 0.27, 1.0]),
                AreaKind::Water => (0.016, [0.22, 0.42, 0.66, 1.0]),
            };
            areas.polygon(&a.ring, y, col);
        }
    }

    let step = if terrain.is_some() { 4.0 } else { 1.0e9 };
    for r in &map.roads {
        let lift = road_lift(r.class, terrain.is_some());
        let col = r.class.color();
        let half = r.width * 0.5;
        let pts = densify(&r.pts, step);
        let off = offsets(&pts, half);
        for i in 0..off.len() - 1 {
            let (l0, r0) = off[i];
            let (l1, r1) = off[i + 1];
            roads.quad(at(l0, lift), at(r0, lift), at(l1, lift), at(r1, lift), col);
        }
        // Round off ends and junctions so connecting roads have no gaps.
        for (k, p) in r.pts.iter().enumerate() {
            let end = k == 0 || k + 1 == r.pts.len();
            let shared = r.node_ids.get(k).and_then(|id| map.node_use.get(id)).copied().unwrap_or(0) > 1;
            if end || shared {
                roads.disc(*p, half * 1.02, &ground, lift - 0.001, col);
            }
        }

        // Dashed center line (solid yellow on bigger two-way roads).
        if r.class.center_line() && !r.oneway && r.width >= 6.0 {
            let major = matches!(r.class, RoadClass::Primary | RoadClass::Trunk | RoadClass::Secondary);
            let (mcol, dash, gap) = if major {
                ([0.93, 0.76, 0.18, 1.0], 1.0e9, 0.0)
            } else {
                ([0.92, 0.92, 0.88, 1.0], 3.0, 5.0)
            };
            let total: f32 = r.pts.windows(2).map(|w| w[0].distance(w[1])).sum();
            let mut along = 0.0f32;
            let pts = densify(&r.pts, 4.0);
            for w in pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                let len = a.distance(b);
                if len < 0.01 {
                    continue;
                }
                let d = (b - a) / len;
                let pw = perp(d) * 0.09;
                let mut t = 0.0;
                while t < len {
                    let phase = (along + t) % (dash + gap);
                    let (on, rem) = if phase < dash { (true, dash - phase) } else { (false, dash + gap - phase) };
                    let step = rem.min(len - t).max(0.01);
                    // Leave the road's ends (junctions) clear.
                    let s0 = (along + t).max(3.0) - along;
                    let s1 = (along + t + step).min(total - 3.0) - along;
                    if on && s1 > s0 {
                        let p0 = a + d * s0;
                        let p1 = a + d * s1;
                        let y = lift + 0.006;
                        marks.quad(at(p0 + pw, y), at(p0 - pw, y), at(p1 + pw, y), at(p1 - pw, y), mcol);
                    }
                    t += step;
                }
                along += len;
            }
        }
    }

    for b in &map.buildings {
        let base = BUILDING_COLORS[(b.seed as usize) % BUILDING_COLORS.len()];
        let shade = 0.92 + ((b.seed >> 8) % 100) as f32 / 1000.0;
        let wall = [base[0] * shade, base[1] * shade, base[2] * shade, 1.0];
        let roof = [base[0] * 0.62, base[1] * 0.62, base[2] * 0.64, 1.0];
        // Sit on the lowest corner, reach the building's height above the highest one.
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for p in &b.ring {
            let g = ground(*p);
            lo = lo.min(g);
            hi = hi.max(g);
        }
        let y0 = if terrain.is_some() { lo - 0.6 } else { 0.0 };
        let y1 = hi + b.height;
        let n = b.ring.len();
        for i in 0..n {
            let p = b.ring[i];
            let q = b.ring[(i + 1) % n];
            let e = q - p;
            if e.length() < 0.01 {
                continue;
            }
            // Ring is counter-clockwise in (x, z): outward normal is (e.z, -e.x).
            let nn = Vec3::new(e.y, 0.0, -e.x).normalize();
            let i0 = buildings.push_vertex(Vec3::new(p.x, y0, p.y), nn, wall);
            let i1 = buildings.push_vertex(Vec3::new(q.x, y0, q.y), nn, wall);
            let i2 = buildings.push_vertex(Vec3::new(q.x, y1, q.y), nn, wall);
            let i3 = buildings.push_vertex(Vec3::new(p.x, y1, p.y), nn, wall);
            buildings.idx.extend_from_slice(&[i0, i1, i2, i0, i2, i3]);
        }
        buildings.polygon(&b.ring, y1, roof);
    }

    BuiltMeshes { roads, marks, buildings, areas }
}

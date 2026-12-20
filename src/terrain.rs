//! Ground heights from an elevation grid (e.g. USGS 3DEP), sampled in local meters.

use crate::mesh::MeshBuf;
use crate::osm::{point_in_ring, AreaKind, MapData, Projector};
use bevy::math::{Vec2, Vec3};

/// Raw grid as handed over from the page: row 0 is the north edge, column 0 the west edge.
/// The bounds are the centres of the corner cells.
pub struct TerrainData {
    pub heights: Vec<f32>,
    pub w: usize,
    pub h: usize,
    pub south: f64,
    pub west: f64,
    pub north: f64,
    pub east: f64,
}

#[derive(Clone)]
pub struct Terrain {
    heights: Vec<f32>,
    w: usize,
    h: usize,
    x0: f32,
    z0: f32,
    dx: f32,
    dz: f32,
}

impl Terrain {
    pub fn new(d: TerrainData, proj: &Projector) -> Option<Self> {
        if d.w < 2 || d.h < 2 || d.heights.len() != d.w * d.h {
            return None;
        }
        let a = proj.project(d.north, d.west);
        let b = proj.project(d.south, d.east);
        Some(Self {
            heights: d.heights,
            w: d.w,
            h: d.h,
            x0: a.x,
            z0: a.y,
            dx: (b.x - a.x) / (d.w - 1) as f32,
            dz: (b.y - a.y) / (d.h - 1) as f32,
        })
    }

    /// Whether p lies inside the grid (heights there are real, not clamped edge values).
    pub fn contains(&self, p: Vec2) -> bool {
        let fx = (p.x - self.x0) / self.dx;
        let fz = (p.y - self.z0) / self.dz;
        fx >= 0.0 && fz >= 0.0 && fx <= (self.w - 1) as f32 && fz <= (self.h - 1) as f32
    }

    pub fn min(&self) -> f32 {
        self.heights.iter().copied().fold(f32::MAX, f32::min)
    }

    fn at(&self, i: usize, j: usize) -> f32 {
        self.heights[j * self.w + i]
    }

    /// Ground height at a point, clamped at the edges. Interpolates on the same two triangles
    /// per cell that the ground mesh draws, so roads laid on it don't sink into the ground.
    pub fn height(&self, p: Vec2) -> f32 {
        let fx = ((p.x - self.x0) / self.dx).clamp(0.0, (self.w - 1) as f32);
        let fz = ((p.y - self.z0) / self.dz).clamp(0.0, (self.h - 1) as f32);
        let i = (fx.floor() as usize).min(self.w - 2);
        let j = (fz.floor() as usize).min(self.h - 2);
        let (tx, tz) = (fx - i as f32, fz - j as f32);
        let (a, b, c, d) = (self.at(i, j), self.at(i + 1, j), self.at(i, j + 1), self.at(i + 1, j + 1));
        if tx + tz <= 1.0 {
            a + (b - a) * tx + (c - a) * tz
        } else {
            d + (c - d) * (1.0 - tx) + (b - d) * (1.0 - tz)
        }
    }

    /// Lowers the ground along the segment a-b towards heights ta (at a) and tb (at b). Fully
    /// within `inner` meters of the segment, easing back to the old ground at `outer`. Never raises.
    pub fn lower_along(&mut self, a: Vec2, b: Vec2, ta: f32, tb: f32, inner: f32, outer: f32) {
        let lo = a.min(b) - Vec2::splat(outer);
        let hi = a.max(b) + Vec2::splat(outer);
        let fi = |x: f32| (x - self.x0) / self.dx;
        let fj = |z: f32| (z - self.z0) / self.dz;
        let (ia, ib) = (fi(lo.x).min(fi(hi.x)), fi(lo.x).max(fi(hi.x)));
        let (ja, jb) = (fj(lo.y).min(fj(hi.y)), fj(lo.y).max(fj(hi.y)));
        if ib < 0.0 || jb < 0.0 || ia > (self.w - 1) as f32 || ja > (self.h - 1) as f32 {
            return;
        }
        let i0 = ia.floor().max(0.0) as usize;
        let i1 = (ib.ceil() as usize).min(self.w - 1);
        let j0 = ja.floor().max(0.0) as usize;
        let j1 = (jb.ceil() as usize).min(self.h - 1);
        let ab = b - a;
        let len2 = ab.length_squared().max(1e-6);
        for j in j0..=j1 {
            for i in i0..=i1 {
                let p = self.pos(i, j);
                let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
                let d = (a + ab * t).distance(p);
                if d >= outer {
                    continue;
                }
                let k = if d <= inner {
                    1.0
                } else {
                    let x = (outer - d) / (outer - inner);
                    x * x * (3.0 - 2.0 * x)
                };
                let target = ta + (tb - ta) * t;
                let h = &mut self.heights[j * self.w + i];
                if *h > target {
                    *h -= k * (*h - target);
                }
            }
        }
    }

    fn pos(&self, i: usize, j: usize) -> Vec2 {
        Vec2::new(self.x0 + self.dx * i as f32, self.z0 + self.dz * j as f32)
    }

    /// Ground mesh over the part of the grid inside [lo, hi] (meters), with grass, park and
    /// water colours painted onto its vertices, plus a skirt around the edge so the area doesn't
    /// look like it floats. The grid may reach past [lo, hi] so that things on the edge have
    /// heights; only the inside is drawn, so neighbouring cells meet without overlapping.
    pub fn mesh(&self, map: &MapData, lo: Vec2, hi: Vec2) -> MeshBuf {
        let full = self.mesh_full(map);
        let ci = |x: f32| (((x - self.x0) / self.dx).round().max(0.0) as usize).min(self.w - 1);
        let cj = |z: f32| (((z - self.z0) / self.dz).round().max(0.0) as usize).min(self.h - 1);
        let (i0, i1, j0, j1) = (ci(lo.x), ci(hi.x), cj(lo.y), cj(hi.y));
        if i1 <= i0 || j1 <= j0 {
            return MeshBuf::default();
        }
        full.crop(self.w, i0, i1, j0, j1, self.min() - 3.0)
    }

    fn mesh_full(&self, map: &MapData) -> (Vec<Vec3>, Vec<Vec3>, Vec<[f32; 4]>) {
        let (w, h) = (self.w, self.h);
        let mut col = vec![[0.47f32, 0.55, 0.40, 1.0]; w * h];
        // Slight variation so open ground isn't one flat colour.
        for (k, c) in col.iter_mut().enumerate() {
            let n = ((k as u32).wrapping_mul(2_654_435_761) >> 24) as f32 / 255.0;
            let s = 0.96 + n * 0.06;
            c[0] *= s;
            c[1] *= s;
            c[2] *= s;
        }
        let mut paint = |kind: AreaKind, colour: [f32; 4]| {
            for a in map.areas.iter().filter(|a| a.kind == kind) {
                let (mut lo, mut hi) = (Vec2::splat(f32::MAX), Vec2::splat(f32::MIN));
                for p in &a.ring {
                    lo = lo.min(*p);
                    hi = hi.max(*p);
                }
                let i0 = (((lo.x - self.x0) / self.dx).floor().max(0.0) as usize).min(w - 1);
                let i1 = (((hi.x - self.x0) / self.dx).ceil().max(0.0) as usize).min(w - 1);
                let j0 = (((lo.y - self.z0) / self.dz).floor().max(0.0) as usize).min(h - 1);
                let j1 = (((hi.y - self.z0) / self.dz).ceil().max(0.0) as usize).min(h - 1);
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        if point_in_ring(self.pos(i, j), &a.ring) {
                            col[j * w + i] = colour;
                        }
                    }
                }
            }
        };
        paint(AreaKind::Park, [0.33, 0.52, 0.27, 1.0]);
        paint(AreaKind::Water, [0.22, 0.42, 0.66, 1.0]);

        let mut pos = Vec::with_capacity(w * h);
        let mut nrm = Vec::with_capacity(w * h);
        for j in 0..h {
            for i in 0..w {
                let p = self.pos(i, j);
                let hl = self.at(i.saturating_sub(1), j);
                let hr = self.at((i + 1).min(w - 1), j);
                let hu = self.at(i, j.saturating_sub(1));
                let hd = self.at(i, (j + 1).min(h - 1));
                nrm.push(Vec3::new(-(hr - hl) / (2.0 * self.dx), 1.0, -(hd - hu) / (2.0 * self.dz)).normalize());
                pos.push(Vec3::new(p.x, self.at(i, j), p.y));
            }
        }
        (pos, nrm, col)
    }
}

trait Crop {
    fn crop(self, w: usize, i0: usize, i1: usize, j0: usize, j1: usize, bottom: f32) -> MeshBuf;
}

impl Crop for (Vec<Vec3>, Vec<Vec3>, Vec<[f32; 4]>) {
    fn crop(self, w: usize, i0: usize, i1: usize, j0: usize, j1: usize, bottom: f32) -> MeshBuf {
        let (pos, nrm, col) = self;
        let mut m = MeshBuf::default();
        let cw = i1 - i0 + 1;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let k = j * w + i;
                m.push_vertex(pos[k], nrm[k], col[k]);
            }
        }
        for j in 0..(j1 - j0) {
            for i in 0..(cw - 1) {
                let a = (j * cw + i) as u32;
                let b = a + 1;
                let c = a + cw as u32;
                let d = c + 1;
                m.idx.extend_from_slice(&[a, c, b, b, c, d]);
            }
        }
        // Skirt: drop the border down below the lowest ground.
        let mut border: Vec<(usize, usize)> = Vec::new();
        border.extend((i0..=i1).map(|i| (i, j0)));
        border.extend((j0 + 1..=j1).map(|j| (i1, j)));
        border.extend((i0..i1).rev().map(|i| (i, j1)));
        border.extend((j0..j1).rev().map(|j| (i0, j)));
        let skirt_col = [0.40, 0.45, 0.34, 1.0];
        for pair in border.windows(2) {
            let (p, q) = (pos[pair[0].1 * w + pair[0].0], pos[pair[1].1 * w + pair[1].0]);
            let e = q - p;
            let n = Vec3::new(e.z, 0.0, -e.x).normalize_or_zero();
            let v0 = m.push_vertex(p, n, skirt_col);
            let v1 = m.push_vertex(q, n, skirt_col);
            let v2 = m.push_vertex(Vec3::new(q.x, bottom, q.z), n, skirt_col);
            let v3 = m.push_vertex(Vec3::new(p.x, bottom, p.z), n, skirt_col);
            m.idx.extend_from_slice(&[v0, v1, v2, v0, v2, v3]);
        }
        m
    }
}

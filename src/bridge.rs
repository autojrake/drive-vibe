//! Bridges and the roads that pass under them.
//!
//! Elevation data often shows an overpass as a hill: the embankments and sometimes the deck
//! itself. Bridge roads keep that height (their deck), while the ground is cut down along the
//! roads that pass underneath, so those roads run under the bridge instead of over the hill.
//! Other roads near the cut (bridge approaches, ramps) keep the original ground's height, so
//! they still meet the bridge ends instead of dipping into the cut.

use crate::osm::{MapData, Road};
use crate::terrain::Terrain;
use bevy::math::Vec2;
use std::collections::HashSet;

/// A road's own height along its way, sampled every 4 m: a bridge deck, or a road kept at the
/// original ground's height where the ground under it was cut.
pub struct Deck {
    pub pts: Vec<Vec2>,
    /// Distance along the way at each point.
    pub s: Vec<f32>,
    /// Road height at each point.
    pub h: Vec<f32>,
    /// True for a bridge; false for a road kept above a cut.
    pub bridge: bool,
    /// Where the road sits above the ground (always, on a bridge).
    pub raised: Vec<bool>,
}

impl Deck {
    /// Whether the road is above the ground at a distance along the way.
    pub fn raised_at(&self, s: f32) -> bool {
        if self.bridge {
            return true;
        }
        let k = self.s.partition_point(|&v| v <= s);
        let a = k.saturating_sub(1).min(self.s.len() - 1);
        let b = k.min(self.s.len() - 1);
        self.raised[a] || self.raised[b]
    }

    /// Deck height at a distance along the way.
    pub fn at_s(&self, s: f32) -> f32 {
        let n = self.s.len();
        if s <= self.s[0] {
            return self.h[0];
        }
        if s >= self.s[n - 1] {
            return self.h[n - 1];
        }
        let k = self.s.partition_point(|&v| v <= s).clamp(1, n - 1);
        let (s0, s1) = (self.s[k - 1], self.s[k]);
        let t = if s1 > s0 { (s - s0) / (s1 - s0) } else { 0.0 };
        self.h[k - 1] + (self.h[k] - self.h[k - 1]) * t
    }
}

pub fn densify(pts: &[Vec2], step: f32) -> Vec<Vec2> {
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

fn cumulative(pts: &[Vec2]) -> Vec<f32> {
    let mut s = Vec::with_capacity(pts.len());
    let mut acc = 0.0;
    for (k, p) in pts.iter().enumerate() {
        if k > 0 {
            acc += pts[k - 1].distance(*p);
        }
        s.push(acc);
    }
    s
}

/// Longest bridge that spans straight between its ends. Its ends are then always inside every
/// map piece's height grid that draws part of it (the grids reach 256 m past each piece), so
/// neighbouring pieces build the same deck.
const SPAN_MAX: f32 = 240.0;

/// Decks for every bridge road (None for other roads, or when the map is flat). The deck follows
/// the original ground where that is higher (the overpass hill in the elevation data), and fills
/// dips under it (rivers and valleys): straight between the ends on shorter bridges, and from the
/// ground on either side within 120 m on longer ones. Then it's smoothed so the ride is even.
pub fn decks(map: &MapData, terrain: Option<&Terrain>) -> Vec<Option<Deck>> {
    map.roads
        .iter()
        .map(|r| {
            let t = terrain?;
            if !r.bridge {
                return None;
            }
            let pts = densify(&r.pts, 4.0);
            let s = cumulative(&pts);
            let n = pts.len();
            let total = s[n - 1];
            let o: Vec<f32> = pts.iter().map(|p| t.height(*p)).collect();
            let span = total <= SPAN_MAX && t.contains(pts[0]) && t.contains(pts[n - 1]);
            let mut fill = o.clone();
            for i in 0..n {
                let mut best = o[i];
                for d in 1..=i.min(n - 1 - i).min(30) {
                    best = best.max((o[i - d] + o[i + d]) * 0.5);
                }
                if span && total > 0.0 {
                    best = best.max(o[0] + (o[n - 1] - o[0]) * s[i] / total);
                }
                fill[i] = best;
            }
            let h = (0..n)
                .map(|i| {
                    let k = i.min(n - 1 - i).min(3);
                    fill[i - k..=i + k].iter().sum::<f32>() / (2 * k + 1) as f32
                })
                .collect();
            Some(Deck { pts, s, h, bridge: true, raised: vec![true; n] })
        })
        .collect()
}

fn seg_cross(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> Option<(f32, f32)> {
    let r = b - a;
    let q = d - c;
    let den = r.perp_dot(q);
    if den.abs() < 1e-9 {
        return None;
    }
    let t = (c - a).perp_dot(q) / den;
    let u = (c - a).perp_dot(r) / den;
    ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u)).then_some((t, u))
}

fn bbox(pts: &[Vec2]) -> (Vec2, Vec2) {
    pts.iter().fold((Vec2::splat(f32::MAX), Vec2::splat(f32::MIN)), |(lo, hi), p| (lo.min(*p), hi.max(*p)))
}

/// Point at distance `s` along a polyline with cumulative distances `cs`.
fn point_at(pts: &[Vec2], cs: &[f32], s: f32) -> Vec2 {
    let n = pts.len();
    if s <= 0.0 {
        return pts[0];
    }
    if s >= cs[n - 1] {
        return pts[n - 1];
    }
    let k = cs.partition_point(|&v| v <= s).clamp(1, n - 1);
    let (s0, s1) = (cs[k - 1], cs[k]);
    let t = if s1 > s0 { (s - s0) / (s1 - s0) } else { 0.0 };
    pts[k - 1].lerp(pts[k], t)
}

/// Where a road passes under a bridge.
struct Crossing {
    road: usize,
    /// Distance along the road.
    s: f32,
    deck: f32,
    bridge_half: f32,
}

fn crossings(map: &MapData, decks: &[Option<Deck>]) -> Vec<Crossing> {
    let mut out = Vec::new();
    let pos_of = |r: &Road, id: i64| r.node_ids.iter().position(|&n| n == id).map(|k| r.pts[k]);
    for (bi, deck) in decks.iter().enumerate() {
        let Some(deck) = deck else { continue };
        let b = &map.roads[bi];
        let (blo, bhi) = bbox(&b.pts);
        let bnodes: HashSet<i64> = b.node_ids.iter().copied().collect();
        for (ri, r) in map.roads.iter().enumerate() {
            if r.bridge || ri == bi {
                continue;
            }
            let (rlo, rhi) = bbox(&r.pts);
            if rlo.x > bhi.x || rlo.y > bhi.y || rhi.x < blo.x || rhi.y < blo.y {
                continue;
            }
            // Shared nodes are junctions, not crossings.
            let joints: Vec<Vec2> = r.node_ids.iter().filter(|n| bnodes.contains(n)).filter_map(|&n| pos_of(r, n)).collect();
            let rs = cumulative(&r.pts);
            let mut found: Vec<f32> = Vec::new();
            for k in 0..r.pts.len() - 1 {
                let (a, c) = (r.pts[k], r.pts[k + 1]);
                for m in 0..deck.pts.len() - 1 {
                    let Some((t, u)) = seg_cross(a, c, deck.pts[m], deck.pts[m + 1]) else { continue };
                    let x = a.lerp(c, t);
                    if joints.iter().any(|j| j.distance(x) < 2.0) {
                        continue;
                    }
                    let s = rs[k] + a.distance(c) * t;
                    if found.iter().any(|&f| (f - s).abs() < 3.0) {
                        continue;
                    }
                    found.push(s);
                    let ds = deck.s[m] + (deck.s[m + 1] - deck.s[m]) * u;
                    out.push(Crossing { road: ri, s, deck: deck.at_s(ds), bridge_half: b.width * 0.5 });
                }
            }
        }
    }
    out
}

/// Cuts the ground down along roads that pass under bridges, so they run under the deck rather
/// than over the hill the elevation data shows there. Returns how many crossings were found.
pub fn carve(map: &MapData, decks: &[Option<Deck>], terrain: &mut Terrain) -> (usize, Vec<bool>) {
    let list = crossings(map, decks);
    let mut under = vec![false; map.roads.len()];
    for c in &list {
        under[c.road] = true;
    }
    // Work out every cut on the untouched ground first, then apply them (each only lowers).
    let mut cuts: Vec<(Vec2, Vec2, f32, f32, f32)> = Vec::new();
    for c in &list {
        let r = &map.roads[c.road];
        let rs = cumulative(&r.pts);
        let total = *rs.last().unwrap();
        let w = c.bridge_half + 40.0;
        let (sa, sb) = ((c.s - w).max(0.0), (c.s + w).min(total));
        if sb - sa < 1.0 {
            continue;
        }
        let ga = terrain.height(point_at(&r.pts, &rs, sa));
        let gb = terrain.height(point_at(&r.pts, &rs, sb));
        let line = |s: f32| ga + (gb - ga) * (s - sa) / (sb - sa);
        // If the bridge stands well above the road's ends but not 5 m above the straight line,
        // dip the road under it.
        let lx = line(c.s);
        let dip = if c.deck - lx > 2.5 { (lx - (c.deck - 5.0)).max(0.0) } else { 0.0 };
        let target = |s: f32| line(s) - dip * (1.0 - (s - c.s).abs() / w).max(0.0);
        let half = r.width * 0.5;
        let n = ((sb - sa) / 2.0).ceil().max(1.0) as usize;
        for k in 0..n {
            let s0 = sa + (sb - sa) * k as f32 / n as f32;
            let s1 = sa + (sb - sa) * (k + 1) as f32 / n as f32;
            cuts.push((point_at(&r.pts, &rs, s0), point_at(&r.pts, &rs, s1), target(s0), target(s1), half));
        }
    }
    for (a, b, ta, tb, half) in cuts {
        terrain.lower_along(a, b, ta, tb, half + 12.0, half + 22.0);
    }
    (list.len(), under)
}

/// Keeps every road that doesn't pass under a bridge at the original ground's height where the
/// cut lowered the ground under it, so bridge approaches and ramps stay level with the bridge
/// ends. Where such a road meets a road that passes under, it eases down to that road over 30 m.
pub fn keep_heights(map: &MapData, decks: &mut [Option<Deck>], under: &[bool], orig: &Terrain, cut: &Terrain) {
    let mut joints: HashSet<i64> = HashSet::new();
    for (r, &u) in map.roads.iter().zip(under) {
        if u {
            joints.extend(r.node_ids.iter().copied());
        }
    }
    for (ri, r) in map.roads.iter().enumerate() {
        if r.bridge || under[ri] || decks[ri].is_some() {
            continue;
        }
        let pts = densify(&r.pts, 4.0);
        let diff: Vec<f32> = pts.iter().map(|p| orig.height(*p) - cut.height(*p)).collect();
        if !diff.iter().any(|&d| d > 0.05) {
            continue;
        }
        let near: Vec<Vec2> = r.node_ids.iter().zip(&r.pts).filter(|(id, _)| joints.contains(id)).map(|(_, p)| *p).collect();
        let mut h = Vec::with_capacity(pts.len());
        let mut raised = Vec::with_capacity(pts.len());
        for (p, d) in pts.iter().zip(&diff) {
            let w = near.iter().map(|j| (j.distance(*p) / 30.0).min(1.0)).fold(1.0f32, f32::min);
            let lift = d.max(0.0) * w;
            h.push(cut.height(*p) + lift);
            raised.push(lift > 0.05);
        }
        let s = cumulative(&pts);
        decks[ri] = Some(Deck { pts, s, h, bridge: false, raised });
    }
}

/// Everything above, in order: bridge decks from the original ground, the cuts under them, then
/// nearby roads kept at their original height. Returns the road heights (by road) and how many
/// places a road passes under a bridge.
pub fn shape(map: &MapData, terrain: &mut Option<Terrain>) -> (Vec<Option<Deck>>, usize) {
    let mut decks = decks(map, terrain.as_ref());
    let Some(t) = terrain.as_mut() else { return (decks, 0) };
    if decks.iter().all(|d| d.is_none()) {
        return (decks, 0);
    }
    let orig = t.clone();
    let (count, under) = carve(map, &decks, t);
    if count > 0 {
        keep_heights(map, &mut decks, &under, &orig, t);
    }
    (decks, count)
}

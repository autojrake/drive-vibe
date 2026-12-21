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

/// Decks for every bridge, and every road on a layer above the ground (None for other roads, or when the map is flat). The deck follows
/// the original ground where that is higher (the overpass hill in the elevation data), and fills
/// dips under it (rivers and valleys): straight between the ends on shorter bridges, and from the
/// ground on either side within 120 m on longer ones. Then it's smoothed so the ride is even.
pub fn decks(map: &MapData, terrain: Option<&Terrain>) -> Vec<Option<Deck>> {
    map.roads
        .iter()
        .map(|r| {
            let t = terrain?;
            if !(r.bridge || r.layer > 0) {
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

/// Clearance under a crossing road: 4.9 m (16 ft), the usual minimum for US highway overpasses,
/// which clears a 4.1 m (13 ft 6 in) semi truck.
pub const CLEARANCE: f32 = 4.9;
/// Thickness of a deck under its road surface (drawn as the bridge's side).
pub const DECK_DEPTH: f32 = 0.9;
/// Height between the road surfaces of two neighbouring layers where they cross.
pub const LAYER_GAP: f32 = CLEARANCE + DECK_DEPTH;

/// Where two roads on different layers cross.
struct Crossing {
    upper: usize,
    lower: usize,
    /// Distance along each road.
    su: f32,
    sl: f32,
    at: Vec2,
    /// How many layers apart they are, counting only the layers that cross near here.
    steps: f32,
}

fn crossings(map: &MapData) -> Vec<Crossing> {
    let mut out = Vec::new();
    let pos_of = |r: &Road, id: i64| r.node_ids.iter().position(|&n| n == id).map(|k| r.pts[k]);
    let boxes: Vec<(Vec2, Vec2)> = map.roads.iter().map(|r| bbox(&r.pts)).collect();
    let lens: Vec<Vec<f32>> = map.roads.iter().map(|r| cumulative(&r.pts)).collect();
    for i in 0..map.roads.len() {
        for j in i + 1..map.roads.len() {
            let (ri, rj) = (&map.roads[i], &map.roads[j]);
            if ri.layer == rj.layer {
                continue;
            }
            let ((alo, ahi), (blo, bhi)) = (boxes[i], boxes[j]);
            if alo.x > bhi.x || alo.y > bhi.y || ahi.x < blo.x || ahi.y < blo.y {
                continue;
            }
            let (u, l) = if ri.layer > rj.layer { (i, j) } else { (j, i) };
            let (ru, rl) = (&map.roads[u], &map.roads[l]);
            // Shared nodes are junctions, not crossings.
            let unodes: HashSet<i64> = ru.node_ids.iter().copied().collect();
            let joints: Vec<Vec2> = rl.node_ids.iter().filter(|n| unodes.contains(n)).filter_map(|&n| pos_of(rl, n)).collect();
            let mut found: Vec<f32> = Vec::new();
            for k in 0..rl.pts.len() - 1 {
                let (a, c) = (rl.pts[k], rl.pts[k + 1]);
                for m in 0..ru.pts.len() - 1 {
                    let Some((t, w)) = seg_cross(a, c, ru.pts[m], ru.pts[m + 1]) else { continue };
                    let x = a.lerp(c, t);
                    if joints.iter().any(|j| j.distance(x) < 2.0) {
                        continue;
                    }
                    let sl = lens[l][k] + a.distance(c) * t;
                    if found.iter().any(|&f| (f - sl).abs() < 3.0) {
                        continue;
                    }
                    found.push(sl);
                    let su = lens[u][m] + ru.pts[m].distance(ru.pts[m + 1]) * w;
                    out.push(Crossing { upper: u, lower: l, su, sl, at: x, steps: 1.0 });
                }
            }
        }
    }
    // Rank the layers that cross within 40 m of each crossing: each layer sits one gap above the
    // next lower layer present there (layers 0 and 2 alone are one gap apart).
    let layer = |k: usize| map.roads[k].layer;
    let steps: Vec<f32> = out
        .iter()
        .map(|c| {
            let mut present: Vec<i8> = out
                .iter()
                .filter(|o| o.at.distance(c.at) < 40.0)
                .flat_map(|o| [layer(o.upper), layer(o.lower)])
                .collect();
            present.sort_unstable();
            present.dedup();
            let rank = |l: i8| present.iter().position(|&p| p == l).unwrap_or(0) as f32;
            (rank(layer(c.upper)) - rank(layer(c.lower))).max(1.0)
        })
        .collect();
    for (c, st) in out.iter_mut().zip(steps) {
        c.steps = st;
    }
    out
}

/// Raises a deck by `add` around distance `sx` along it (flat for `flat` meters either side),
/// easing back to its own height at both ends of the way.
fn raise(d: &mut Deck, base: &[f32], sx: f32, add: f32, flat: f32) {
    let total = *d.s.last().unwrap();
    for i in 0..d.h.len() {
        let s = d.s[i];
        let k = if s < sx - flat {
            if sx - flat > 0.0 { s / (sx - flat) } else { 1.0 }
        } else if s > sx + flat {
            if total - sx - flat > 0.0 { (total - s) / (total - sx - flat) } else { 1.0 }
        } else {
            1.0
        };
        let k = k.clamp(0.0, 1.0);
        let k = k * k * (3.0 - 2.0 * k);
        d.h[i] = d.h[i].max(base[i] + add * k);
    }
}

/// Where roads on different layers cross, keeps each higher layer at least `LAYER_GAP` above the
/// next lower one. A road on the ground underneath gets the ground cut down along it: through the
/// crossing it runs straight between the ground 40 m or more either side (so it goes under an
/// overpass hill rather than over it), dipping further if that still leaves too little room. When
/// it would dip, a bridge above it is raised by half of that instead. A raised road underneath
/// (a lower bridge) raises the one above it. Returns how many crossings were found and which
/// roads had the ground cut along them.
pub fn carve(map: &MapData, decks: &mut [Option<Deck>], terrain: &mut Terrain) -> (usize, Vec<bool>) {
    let mut list = crossings(map);
    let mut under = vec![false; map.roads.len()];
    // Settle lower layers first, so a raised lower road is at its final height when the road
    // above it is checked.
    list.sort_by_key(|c| (map.roads[c.lower].layer, map.roads[c.upper].layer));
    let base: Vec<Option<Vec<f32>>> = decks.iter().map(|d| d.as_ref().map(|d| d.h.clone())).collect();
    // Work out every cut on the untouched ground first, then apply them (each only lowers).
    let mut cuts: Vec<(Vec2, Vec2, f32, f32, f32)> = Vec::new();
    for c in &list {
        let (ru, rl) = (&map.roads[c.upper], &map.roads[c.lower]);
        let need = LAYER_GAP * c.steps;
        let flat = rl.width * 0.5 + 3.0;
        let hu = decks[c.upper].as_ref().map_or_else(|| terrain.height(c.at), |d| d.at_s(c.su));
        if let Some(hl) = decks[c.lower].as_ref().map(|d| d.at_s(c.sl)) {
            let short = hl + need - hu;
            if let (true, Some(du), Some(b)) = (short > 0.0, decks[c.upper].as_mut(), &base[c.upper]) {
                let cur = du.at_s(c.su) - interp(&du.s, b, c.su);
                raise(du, b, c.su, cur + short, flat);
            }
            continue;
        }
        under[c.lower] = true;
        let rs = cumulative(&rl.pts);
        let total = *rs.last().unwrap();
        let w = ru.width * 0.5 + 40.0 + need * 4.0;
        let (sa, sb) = ((c.sl - w).max(0.0), (c.sl + w).min(total));
        if sb - sa < 1.0 {
            continue;
        }
        let ga = terrain.height(point_at(&rl.pts, &rs, sa));
        let gb = terrain.height(point_at(&rl.pts, &rs, sb));
        let line = |s: f32| ga + (gb - ga) * (s - sa) / (sb - sa);
        let mut short = (line(c.sl) + need - hu).max(0.0);
        if short > 0.0 {
            if let (Some(du), Some(b)) = (decks[c.upper].as_mut(), &base[c.upper]) {
                let up = short * 0.5;
                let cur = du.at_s(c.su) - interp(&du.s, b, c.su);
                raise(du, b, c.su, cur + up, flat);
                short -= up;
            }
        }
        let dip = short;
        let top = ru.width * 0.5 + 3.0;
        let target = |s: f32| {
            let d = (s - c.sl).abs();
            let k = if d <= top { 1.0 } else { (1.0 - (d - top) / (w - top).max(1.0)).max(0.0) };
            line(s) - dip * k
        };
        let half = rl.width * 0.5;
        let n = ((sb - sa) / 2.0).ceil().max(1.0) as usize;
        for k in 0..n {
            let s0 = sa + (sb - sa) * k as f32 / n as f32;
            let s1 = sa + (sb - sa) * (k + 1) as f32 / n as f32;
            cuts.push((point_at(&rl.pts, &rs, s0), point_at(&rl.pts, &rs, s1), target(s0), target(s1), half));
        }
    }
    for (a, b, ta, tb, half) in cuts {
        terrain.lower_along(a, b, ta, tb, half + 12.0, half + 22.0);
    }
    (list.len(), under)
}

/// Value of `v` (sampled at distances `s`) at distance `x`.
fn interp(s: &[f32], v: &[f32], x: f32) -> f32 {
    let n = s.len();
    if x <= s[0] {
        return v[0];
    }
    if x >= s[n - 1] {
        return v[n - 1];
    }
    let k = s.partition_point(|&t| t <= x).clamp(1, n - 1);
    let t = if s[k] > s[k - 1] { (x - s[k - 1]) / (s[k] - s[k - 1]) } else { 0.0 };
    v[k - 1] + (v[k] - v[k - 1]) * t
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
    if map.roads.iter().all(|r| r.layer == map.roads[0].layer) {
        return (decks, 0);
    }
    let orig = t.clone();
    let (count, under) = carve(map, &mut decks, t);
    if count > 0 {
        keep_heights(map, &mut decks, &under, &orig, t);
    }
    (decks, count)
}

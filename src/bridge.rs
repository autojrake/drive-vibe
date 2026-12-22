//! Bridges and the roads that pass under them.
//!
//! A bridge deck runs straight from one end of the bridge to the other, as bridges are built,
//! whatever the ground underneath does. Elevation data often shows an overpass as a hill (the
//! embankments and sometimes the deck itself), so the ground is cut down along the roads that
//! pass underneath, and they run under the bridge instead of over the hill.
//! Other roads near the cut (bridge approaches, ramps) keep the original ground's height, so
//! they still meet the bridge ends instead of dipping into the cut.

use crate::osm::{MapData, Road};
use crate::terrain::Terrain;
use bevy::math::Vec2;
use std::collections::{BinaryHeap, HashMap, HashSet, VecDeque};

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
    /// For a bridge: which run of joined bridge ways it belongs to, where this way starts along
    /// that run, whether it runs the other way, and the run's length.
    pub chain: usize,
    pub s0: f32,
    pub rev: bool,
    pub chain_len: f32,
}

impl Deck {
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

fn is_deck(r: &Road) -> bool {
    r.bridge || r.layer > 0
}

/// Bridge ways joined end to end (OSM often splits one bridge into several ways), as runs of
/// (road, reversed). A run stops where three or more bridge ways meet, or the layer changes.
fn chains(map: &MapData) -> Vec<Vec<(usize, bool)>> {
    let roads = &map.roads;
    let first = |i: usize| roads[i].node_ids.first().copied().unwrap_or(-1);
    let last = |i: usize| roads[i].node_ids.last().copied().unwrap_or(-2);
    let mut ends: HashMap<i64, Vec<usize>> = HashMap::new();
    for (i, r) in roads.iter().enumerate() {
        if is_deck(r) {
            ends.entry(first(i)).or_default().push(i);
            if last(i) != first(i) {
                ends.entry(last(i)).or_default().push(i);
            }
        }
    }
    let mut seen = vec![false; roads.len()];
    let mut out = Vec::new();
    for start in 0..roads.len() {
        if !is_deck(&roads[start]) || seen[start] {
            continue;
        }
        seen[start] = true;
        let layer = roads[start].layer;
        let mut run: VecDeque<(usize, bool)> = VecDeque::from([(start, false)]);
        // The next way at a node, if exactly two bridge ways meet there.
        let next_at = |node: i64, seen: &[bool]| -> Option<usize> {
            let list = ends.get(&node)?;
            if list.len() != 2 {
                return None;
            }
            list.iter().copied().find(|&j| !seen[j] && roads[j].layer == layer)
        };
        loop {
            let &(i, rev) = run.back().unwrap();
            let tail = if rev { first(i) } else { last(i) };
            let Some(j) = next_at(tail, &seen) else { break };
            seen[j] = true;
            run.push_back((j, last(j) == tail));
        }
        loop {
            let &(i, rev) = run.front().unwrap();
            let head = if rev { last(i) } else { first(i) };
            let Some(j) = next_at(head, &seen) else { break };
            seen[j] = true;
            run.push_front((j, first(j) == head));
        }
        out.push(run.into_iter().collect());
    }
    out
}

/// Decks for every bridge, and every road on a layer above the ground (None for other roads, or
/// when the map is flat), built along each run of joined bridge ways: a straight line from the
/// run's first end to its last, whatever the ground does underneath. Also returns the runs, by road.
pub fn decks(map: &MapData, terrain: Option<&Terrain>) -> (Vec<Option<Deck>>, Vec<Vec<usize>>) {
    let mut out: Vec<Option<Deck>> = map.roads.iter().map(|_| None).collect();
    let Some(t) = terrain else { return (out, Vec::new()) };
    let mut runs = Vec::new();
    for (ci, run) in chains(map).into_iter().enumerate() {
        // The run's points in order, remembering where each way starts.
        let mut pts: Vec<Vec2> = Vec::new();
        let mut starts = Vec::new();
        for &(ri, rev) in &run {
            let mut d = densify(&map.roads[ri].pts, 4.0);
            if rev {
                d.reverse();
            }
            if !pts.is_empty() {
                d.remove(0);
            }
            // Where this way starts in the run: the shared end point, or 0 for the first way.
            starts.push(pts.len().saturating_sub(1));
            pts.extend(d);
        }
        let s = cumulative(&pts);
        let n = pts.len();
        let total = s[n - 1];
        // Straight from one end of the run to the other: level, or an even ramp. The ground under
        // the bridge doesn't change it. An end only has a known height where another road meets
        // it; a bridge cut off at the edge of the loaded data ends in mid-air, so that end takes
        // the other end's height, and with neither known the bridge sits one layer up from the
        // lowest ground under it.
        let (first, last) = (run[0], run[run.len() - 1]);
        let end_node = |(ri, rev): (usize, bool), start: bool| {
            let ids = &map.roads[ri].node_ids;
            if start != rev { ids.first().copied() } else { ids.last().copied() }
        };
        let known = |id: Option<i64>| id.and_then(|id| map.node_use.get(&id)).copied().unwrap_or(0) > 1;
        let (k0, k1) = (known(end_node(first, true)), known(end_node(last, false)));
        let (g0, g1) = (t.height(pts[0]), t.height(pts[n - 1]));
        let (h0, h1) = match (k0, k1) {
            (true, true) => (g0, g1),
            (true, false) => (g0, g0),
            (false, true) => (g1, g1),
            (false, false) => {
                let low = pts.iter().map(|p| t.height(*p)).fold(f32::MAX, f32::min);
                let up = low + LAYER_GAP * f32::from(map.roads[first.0].layer.max(1));
                (up, up)
            }
        };
        let h: Vec<f32> = s.iter().map(|&sv| if total > 0.0 { h0 + (h1 - h0) * sv / total } else { h0 }).collect();
        for (&(ri, rev), &st) in run.iter().zip(&starts) {
            let own = densify(&map.roads[ri].pts, 4.0);
            let m = own.len();
            let mut hh: Vec<f32> = h[st..st + m].to_vec();
            if rev {
                hh.reverse();
            }
            let os = cumulative(&own);
            out[ri] = Some(Deck {
                pts: own,
                s: os,
                h: hh,
                bridge: true,
                raised: vec![true; m],
                chain: ci,
                s0: s[st],
                rev,
                chain_len: total,
            });
        }
        runs.push(run.iter().map(|r| r.0).collect());
    }
    (out, runs)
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

/// Raises a run of bridge ways by `add` around distance `cx` along the run (flat for `flat`
/// meters either side), easing back to its own height at both ends of the run.
fn raise(decks: &mut [Option<Deck>], base: &[Option<Vec<f32>>], run: &[usize], cx: f32, add: f32, flat: f32) {
    for &ri in run {
        let (Some(d), Some(b)) = (decks[ri].as_mut(), base[ri].as_ref()) else { continue };
        let (total, len) = (d.chain_len, *d.s.last().unwrap());
        for i in 0..d.h.len() {
            let s = if d.rev { d.s0 + (len - d.s[i]) } else { d.s0 + d.s[i] };
            let k = if s < cx - flat {
                if cx - flat > 0.0 { s / (cx - flat) } else { 1.0 }
            } else if s > cx + flat {
                if total - cx - flat > 0.0 { (total - s) / (total - cx - flat) } else { 1.0 }
            } else {
                1.0
            };
            let k = k.clamp(0.0, 1.0);
            let k = k * k * (3.0 - 2.0 * k);
            d.h[i] = d.h[i].max(b[i] + add * k);
        }
    }
}

/// Distance along a bridge's run for a distance along the bridge way itself.
fn run_s(d: &Deck, s: f32) -> f32 {
    if d.rev { d.s0 + (*d.s.last().unwrap() - s) } else { d.s0 + s }
}

/// Where roads on different layers cross, keeps each higher layer at least `LAYER_GAP` above the
/// next lower one. A road on the ground underneath gets the ground cut down along it: through the
/// crossing it runs straight between the ground 40 m or more either side (so it goes under an
/// overpass hill rather than over it), dipping further if that still leaves too little room. When
/// it would dip, a bridge above it is raised by half of that instead. A raised road underneath
/// (a lower bridge) raises the one above it. Returns how many crossings were found and which
/// roads had the ground cut along them.
pub fn carve(map: &MapData, decks: &mut [Option<Deck>], runs: &[Vec<usize>], terrain: &mut Terrain) -> (usize, Vec<bool>) {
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
            if let (true, Some(du), Some(b)) = (short > 0.0, decks[c.upper].as_ref(), &base[c.upper]) {
                let cur = du.at_s(c.su) - interp(&du.s, b, c.su);
                let (run, cx) = (du.chain, run_s(du, c.su));
                raise(decks, &base, &runs[run], cx, cur + short, flat);
            }
            continue;
        }
        under[c.lower] = true;
        let rs = cumulative(&rl.pts);
        let total = *rs.last().unwrap();
        // Wide enough that the dip stays well under a 10% grade.
        let w = ru.width * 0.5 + 40.0 + need * 10.0;
        let (sa, sb) = ((c.sl - w).max(0.0), (c.sl + w).min(total));
        if sb - sa < 1.0 {
            continue;
        }
        let ga = terrain.height(point_at(&rl.pts, &rs, sa));
        let gb = terrain.height(point_at(&rl.pts, &rs, sb));
        let line = |s: f32| ga + (gb - ga) * (s - sa) / (sb - sa);
        let mut short = (line(c.sl) + need - hu).max(0.0);
        if short > 0.0 {
            if let (Some(du), Some(b)) = (decks[c.upper].as_ref(), &base[c.upper]) {
                let up = short * 0.5;
                let cur = du.at_s(c.su) - interp(&du.s, b, c.su);
                let (run, cx) = (du.chain, run_s(du, c.su));
                raise(decks, &base, &runs[run], cx, cur + up, flat);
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
        decks[ri] = Some(Deck { pts, s, h, bridge: false, raised, chain: usize::MAX, s0: 0.0, rev: false, chain_len: 0.0 });
    }
}

/// Steepest grade a road may have: steeper stretches are bridged (raised on the lowest smooth
/// line that stays at or above the ground and joins its neighbours).
pub const MAX_GRADE: f32 = 0.10;

/// Points every 4 m along a way, and the index of each of its own nodes among them.
fn dense_nodes(pts: &[Vec2]) -> (Vec<Vec2>, Vec<usize>) {
    let mut out = Vec::with_capacity(pts.len() * 2);
    let mut at = Vec::with_capacity(pts.len());
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let n = (a.distance(b) / 4.0).ceil().clamp(1.0, 10_000.0) as usize;
        at.push(out.len());
        for k in 0..n {
            out.push(a.lerp(b, k as f32 / n as f32));
        }
    }
    at.push(out.len());
    out.push(*pts.last().unwrap());
    (out, at)
}

/// Final heights for every road. Each road starts from its own height (bridge deck, a road kept
/// above a cut, or the ground), joined to the roads it meets at the same height. Then, over the
/// whole road network at once, every point is raised to the lowest line that has no grade over
/// `MAX_GRADE`: a sharp rise gets an even ramp up to it, and a dip is bridged. Nothing is lowered,
/// so roads under bridges keep their room.
fn grade_limit(map: &MapData, decks: Vec<Option<Deck>>, cut: &Terrain) -> Vec<Option<Deck>> {
    let mut ids: HashMap<i64, usize> = HashMap::new();
    let mut base: Vec<f32> = Vec::new();
    let mut edges: Vec<Vec<(usize, f32)>> = Vec::new();
    let mut verts: Vec<Vec<usize>> = Vec::new();
    let mut dense: Vec<Vec<Vec2>> = Vec::new();
    for (ri, r) in map.roads.iter().enumerate() {
        let (pts, at) = dense_nodes(&r.pts);
        // A road is drawn level across its width, so it has to clear the highest ground anywhere
        // across it (on a hill crest the middle is higher than the edges).
        let half = r.width * 0.5;
        let across = |i: usize| {
            let (a, b) = (pts[i.saturating_sub(1)], pts[(i + 1).min(pts.len() - 1)]);
            let d = (b - a).normalize_or_zero();
            let n = Vec2::new(-d.y, d.x) * half;
            [-1.0f32, -0.5, 0.0, 0.5, 1.0].iter().map(|k| cut.height(pts[i] + n * *k)).fold(f32::MIN, f32::max)
        };
        let own: Vec<f32> = match &decks[ri] {
            Some(d) if d.h.len() == pts.len() && d.bridge => d.h.clone(),
            Some(d) if d.h.len() == pts.len() => d.h.iter().enumerate().map(|(i, h)| h.max(across(i))).collect(),
            _ => (0..pts.len()).map(across).collect(),
        };
        let mut v: Vec<usize> = Vec::with_capacity(pts.len());
        let mut node_at: HashMap<usize, i64> = HashMap::new();
        for (k, &i) in at.iter().enumerate() {
            if let Some(&id) = r.node_ids.get(k) {
                node_at.insert(i, id);
            }
        }
        for i in 0..pts.len() {
            let vid = match node_at.get(&i) {
                Some(id) => *ids.entry(*id).or_insert_with(|| {
                    base.push(f32::MIN);
                    edges.push(Vec::new());
                    base.len() - 1
                }),
                None => {
                    base.push(f32::MIN);
                    edges.push(Vec::new());
                    base.len() - 1
                }
            };
            base[vid] = base[vid].max(own[i]);
            if i > 0 {
                let len = pts[i - 1].distance(pts[i]);
                let u = v[i - 1];
                edges[u].push((vid, len));
                edges[vid].push((u, len));
            }
            v.push(vid);
        }
        verts.push(v);
        dense.push(pts);
    }
    // Highest first: each point pulls its neighbours up to within MAX_GRADE of it.
    let mut h = base.clone();
    let key = |x: f32| (x * 1000.0) as i64;
    let mut heap: BinaryHeap<(i64, usize)> = h.iter().enumerate().map(|(i, &x)| (key(x), i)).collect();
    while let Some((k, u)) = heap.pop() {
        if k != key(h[u]) {
            continue;
        }
        for &(v, len) in &edges[u] {
            let cand = h[u] - MAX_GRADE * len;
            if cand > h[v] + 0.001 {
                h[v] = cand;
                heap.push((key(cand), v));
            }
        }
    }
    let mut out = Vec::with_capacity(map.roads.len());
    for (ri, old) in decks.into_iter().enumerate() {
        let pts = std::mem::take(&mut dense[ri]);
        let hh: Vec<f32> = verts[ri].iter().map(|&v| h[v]).collect();
        let bridge = old.as_ref().is_some_and(|d| d.bridge);
        let raised: Vec<bool> = pts.iter().zip(&hh).map(|(p, y)| bridge || *y - cut.height(*p) > 0.3).collect();
        let s = cumulative(&pts);
        let (chain, s0, rev, chain_len) = old.map_or((usize::MAX, 0.0, false, 0.0), |d| (d.chain, d.s0, d.rev, d.chain_len));
        out.push(Some(Deck { pts, s, h: hh, bridge, raised, chain, s0, rev, chain_len }));
    }
    out
}

/// Everything above, in order: bridge decks from the original ground, the ground cut under them
/// and decks raised where layers cross, nearby roads kept at their original height, then grades
/// limited across the whole network. Returns every road's heights (by road; None on flat maps)
/// and how many places roads on different layers cross.
pub fn shape(map: &MapData, terrain: &mut Option<Terrain>) -> (Vec<Option<Deck>>, usize) {
    let (mut decks, runs) = decks(map, terrain.as_ref());
    let Some(t) = terrain.as_mut() else { return (decks, 0) };
    let orig = t.clone();
    let mut count = 0;
    let mut under = vec![false; map.roads.len()];
    if !map.roads.iter().all(|r| r.layer == map.roads[0].layer) {
        let (n, u) = carve(map, &mut decks, &runs, t);
        count = n;
        under = u;
    }
    if clear_under_decks(map, &decks, t) || count > 0 {
        keep_heights(map, &mut decks, &under, &orig, t);
    }
    (grade_limit(map, decks, t), count)
}

/// Keeps the ground below every bridge deck (at least the deck's thickness plus a little), so
/// hills in the elevation data can't poke up through a bridge. At the bridge's ends the deck
/// meets the ground, so the gap grows from nothing there to full over the first 12 m.
/// Returns whether any bridge was found.
fn clear_under_decks(map: &MapData, decks: &[Option<Deck>], t: &mut Terrain) -> bool {
    let mut any = false;
    for (d, r) in decks.iter().zip(&map.roads) {
        let Some(d) = d.as_ref().filter(|d| d.bridge) else { continue };
        any = true;
        let len = *d.s.last().unwrap();
        let gap = |i: usize| {
            let cs = if d.rev { d.s0 + (len - d.s[i]) } else { d.s0 + d.s[i] };
            let end = cs.min(d.chain_len - cs).max(0.0);
            d.h[i] - (DECK_DEPTH + 0.3) * (end / 12.0).min(1.0)
        };
        let half = r.width * 0.5;
        for i in 0..d.pts.len().saturating_sub(1) {
            t.lower_along(d.pts[i], d.pts[i + 1], gap(i), gap(i + 1), half + 1.0, half + 6.0);
        }
    }
    any
}

//! Deterministic Delaunay sleeve routing with obstacle exclusion and orthogonal repair.

use alloc::collections::{BTreeMap, BinaryHeap};
use alloc::vec;
use alloc::vec::Vec;
use core::cmp::Ordering;

use crate::{PlacedNode, RouteError};

/// 2D integer/float point for CDT sleeve geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pt2 {
    pub x: f64,
    pub y: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Tri {
    a: usize,
    b: usize,
    c: usize,
}

fn orient2d(a: Pt2, b: Pt2, c: Pt2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

fn in_circumcircle(p: Pt2, a: Pt2, b: Pt2, c: Pt2) -> bool {
    let ax = a.x - p.x;
    let ay = a.y - p.y;
    let bx = b.x - p.x;
    let by = b.y - p.y;
    let cx = c.x - p.x;
    let cy = c.y - p.y;
    let det = (ax * ax + ay * ay) * (bx * cy - cx * by) - (bx * bx + by * by) * (ax * cy - cx * ay)
        + (cx * cx + cy * cy) * (ax * by - bx * ay);
    let ccw = orient2d(a, b, c);
    if ccw >= 0.0 {
        det > 1e-9
    } else {
        det < -1e-9
    }
}

/// Cached Bowyer-Watson triangulation reused across port pairs.
pub struct CdtCache {
    pts: Vec<Pt2>,
    tris: Vec<Tri>,
    // Ranges in triangle edge order, including all incident triangles on
    // degenerate edges. This preserves the search's deterministic tie order.
    edges: Vec<[core::ops::Range<usize>; 3]>,
    incident: Vec<usize>,
}

impl CdtCache {
    pub fn build(points: &[Pt2]) -> Self {
        let (pts, tris) = bowyer_watson(points);
        let mut entries = Vec::with_capacity(tris.len() * 3);
        for (ti, t) in tris.iter().enumerate() {
            for (slot, (u, v)) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)].into_iter().enumerate() {
                entries.push(((u.min(v), u.max(v)), ti, slot));
            }
        }
        entries.sort_unstable();
        let mut edges = vec![[0..0, 0..0, 0..0]; tris.len()];
        let mut incident = Vec::with_capacity(entries.len());
        for group in entries.chunk_by(|a, b| a.0 == b.0) {
            let start = incident.len();
            for &(_, ti, slot) in group {
                edges[ti][slot] = start..start + group.len();
                incident.push(ti);
            }
        }
        Self {
            pts,
            tris,
            edges,
            incident,
        }
    }
}

/// Build a deterministic Bowyer-Watson Delaunay triangulation over `pts` (plus super-triangle).
fn bowyer_watson(input: &[Pt2]) -> (Vec<Pt2>, Vec<Tri>) {
    let mut pts = input.to_vec();
    if pts.is_empty() {
        return (pts, Vec::new());
    }
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for p in &pts {
        min_x = min_x.min(p.x);
        max_x = max_x.max(p.x);
        min_y = min_y.min(p.y);
        max_y = max_y.max(p.y);
    }
    let span = (max_x - min_x).max(max_y - min_y).max(10.0) * 10.0;
    let cx = 0.5 * (min_x + max_x);
    let cy = 0.5 * (min_y + max_y);
    let s0 = pts.len();
    pts.push(Pt2 {
        x: cx - span,
        y: cy - span,
    });
    pts.push(Pt2 {
        x: cx + span,
        y: cy - span,
    });
    pts.push(Pt2 {
        x: cx,
        y: cy + span,
    });

    let mut tris = vec![Tri {
        a: s0,
        b: s0 + 1,
        c: s0 + 2,
    }];

    let mut edges = Vec::new();
    let mut bad = Vec::new();
    for pi in 0..s0 {
        let p = pts[pi];
        bad.clear();
        for (ti, t) in tris.iter().enumerate() {
            if in_circumcircle(p, pts[t.a], pts[t.b], pts[t.c]) {
                bad.push(ti);
            }
        }
        edges.clear();
        for &bi in &bad {
            let t = tris[bi];
            for (u, v) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
                let key = if u < v { (u, v) } else { (v, u) };
                edges.push(key);
            }
        }
        for &bi in bad.iter().rev() {
            tris.swap_remove(bi);
        }
        edges.sort_unstable();
        for group in edges.chunk_by(|a, b| a == b) {
            if let &[(u, v)] = group {
                tris.push(Tri { a: u, b: v, c: pi });
            }
        }
    }

    tris.retain(|t| t.a < s0 && t.b < s0 && t.c < s0);
    pts.truncate(s0);
    (pts, tris)
}

fn point_in_node_interior(x: i32, y: i32, nodes: &[PlacedNode]) -> bool {
    nodes.iter().any(|n| {
        let (x0, y0, x1, y1) = crate::node_box(n);
        (x as i64) > x0 && (x as i64) < x1 && (y as i64) > y0 && (y as i64) < y1
    })
}

fn segment_hits_node(a: (i32, i32), b: (i32, i32), nodes: &[PlacedNode]) -> bool {
    if a.0 != b.0 && a.1 != b.1 {
        return true;
    }
    nodes
        .iter()
        .any(|n| crate::wire_hits_node_interior(n, a.0, a.1, b.0, b.1))
}

fn ortho_path(raw: &[(i32, i32)]) -> Vec<(i32, i32)> {
    if raw.is_empty() {
        return Vec::new();
    }
    let mut ortho: Vec<(i32, i32)> = Vec::new();
    ortho.push(raw[0]);
    for w in raw.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if x0 != x1 && y0 != y1 {
            ortho.push((x1, y0));
        }
        if ortho.last() != Some(&(x1, y1)) {
            ortho.push((x1, y1));
        }
    }
    ortho
}

fn path_clear(path: &[(i32, i32)], nodes: &[PlacedNode]) -> bool {
    path.windows(2)
        .all(|w| !segment_hits_node(w[0], w[1], nodes))
}

fn simplify_ortho(path: &[(i32, i32)]) -> Vec<(i32, i32)> {
    if path.is_empty() {
        return Vec::new();
    }
    let mut out: Vec<(i32, i32)> = Vec::with_capacity(path.len());
    out.push(path[0]);
    for &p in &path[1..] {
        if out.last() == Some(&p) {
            continue;
        }
        out.push(p);
        loop {
            let n = out.len();
            if n >= 3 && out[n - 1] == out[n - 3] {
                out.pop();
                out.pop();
                continue;
            }
            if n >= 3 {
                let a = out[n - 3];
                let b = out[n - 2];
                let c = out[n - 1];
                let collinear = (a.0 == b.0 && b.0 == c.0) || (a.1 == b.1 && b.1 == c.1);
                if collinear {
                    out.remove(n - 2);
                    continue;
                }
            }
            break;
        }
    }
    out
}

fn direct_manhattan_path(
    start: (i32, i32),
    goal: (i32, i32),
    nodes: &[PlacedNode],
) -> Option<Vec<(i32, i32)>> {
    if start == goal {
        return Some(vec![start]);
    }
    let mut candidates: Vec<Vec<(i32, i32)>> = Vec::new();
    if start.0 == goal.0 || start.1 == goal.1 {
        candidates.push(vec![start, goal]);
    } else {
        candidates.push(vec![start, (goal.0, start.1), goal]);
        candidates.push(vec![start, (start.0, goal.1), goal]);
    }
    for cand in candidates {
        let path = simplify_ortho(&cand);
        if path_clear(&path, nodes) {
            return Some(path);
        }
    }
    None
}

fn clamp_i64_i32(v: i64) -> i32 {
    v.clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

fn push_obstacle_corners(pts: &mut Vec<Pt2>, n: &PlacedNode) {
    let (x0, y0, x1, y1) = crate::node_box(n);
    pts.push(Pt2 {
        x: (x0 - 1) as f64,
        y: (y0 - 1) as f64,
    });
    pts.push(Pt2 {
        x: (x1 + 1) as f64,
        y: (y0 - 1) as f64,
    });
    pts.push(Pt2 {
        x: (x0 - 1) as f64,
        y: (y1 + 1) as f64,
    });
    pts.push(Pt2 {
        x: (x1 + 1) as f64,
        y: (y1 + 1) as f64,
    });
}

/// Orthogonal A* on a Hanan grid that stays outside node interiors.
pub fn route_ortho_avoid(
    start: (i32, i32),
    goal: (i32, i32),
    nodes: &[PlacedNode],
) -> Result<Vec<(i32, i32)>, RouteError> {
    let mut xv = vec![start.0, goal.0];
    let mut yv = vec![start.1, goal.1];
    for n in nodes {
        let (x0, y0, x1, y1) = crate::node_box(n);
        xv.extend([x0 - 1, x0, x1, x1 + 1].map(clamp_i64_i32));
        yv.extend([y0 - 1, y0, y1, y1 + 1].map(clamp_i64_i32));
    }
    for axis in [&mut xv, &mut yv] {
        axis.sort_unstable();
        axis.dedup();
    }
    let xi = |x: i32| xv.binary_search(&x).ok();
    let yi = |y: i32| yv.binary_search(&y).ok();
    let (Some(sx), Some(sy), Some(gx), Some(gy)) =
        (xi(start.0), yi(start.1), xi(goal.0), yi(goal.1))
    else {
        return checked_bbox_or_fail(start, goal, nodes);
    };

    let cols = xv.len();
    let rows = yv.len();
    // The obstacle grid can be quadratic. Keep sparse storage for this search.
    if rows.checked_mul(cols).is_none() {
        return checked_bbox_or_fail(start, goal, nodes);
    }
    let idx = |x: usize, y: usize| y * cols + x;
    let mut prev: BTreeMap<usize, usize> = BTreeMap::new();
    let mut dist: BTreeMap<usize, i64> = BTreeMap::new();
    let mut heap = BinaryHeap::new();
    let start_i = idx(sx, sy);
    let goal_i = idx(gx, gy);
    dist.insert(start_i, 0);
    prev.insert(start_i, usize::MAX);
    heap.push(HeapState {
        cost: 0,
        idx: start_i,
    });
    const DIRS: [(i32, i32); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
    while let Some(HeapState { cost, idx: cur }) = heap.pop() {
        if cur == goal_i {
            break;
        }
        if dist.get(&cur).copied().unwrap_or(i64::MAX) < cost {
            continue;
        }
        let cx = cur % cols;
        let cy = cur / cols;
        for (dx, dy) in DIRS {
            let nx = cx as i32 + dx;
            let ny = cy as i32 + dy;
            if nx < 0 || ny < 0 || nx >= cols as i32 || ny >= rows as i32 {
                continue;
            }
            let ni = idx(nx as usize, ny as usize);
            let a = (xv[cx], yv[cy]);
            let b = (xv[nx as usize], yv[ny as usize]);
            if point_in_node_interior(b.0, b.1, nodes) && b != goal && b != start {
                continue;
            }
            if segment_hits_node(a, b, nodes) {
                continue;
            }
            let step = (a.0 as i64 - b.0 as i64).abs() + (a.1 as i64 - b.1 as i64).abs();
            let next = cost.saturating_add(step.max(1));
            if next < dist.get(&ni).copied().unwrap_or(i64::MAX) {
                dist.insert(ni, next);
                prev.insert(ni, cur);
                heap.push(HeapState {
                    cost: next,
                    idx: ni,
                });
            }
        }
    }

    if !prev.contains_key(&goal_i) {
        return checked_bbox_or_fail(start, goal, nodes);
    }
    let mut chain = Vec::new();
    let mut cur = goal_i;
    while cur != usize::MAX {
        chain.push((xv[cur % cols], yv[cur / cols]));
        cur = prev[&cur];
    }
    chain.reverse();
    let path = simplify_ortho(&chain);
    if path_clear(&path, nodes) {
        Ok(path)
    } else {
        checked_bbox_or_fail(start, goal, nodes)
    }
}

#[derive(Clone, Copy, Eq, PartialEq)]
struct HeapState {
    cost: i64,
    idx: usize,
}

impl Ord for HeapState {
    fn cmp(&self, other: &Self) -> Ordering {
        other
            .cost
            .cmp(&self.cost)
            .then_with(|| other.idx.cmp(&self.idx))
    }
}

impl PartialOrd for HeapState {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

fn tri_centroid(cache: &CdtCache, ti: usize) -> Pt2 {
    let t = cache.tris[ti];
    Pt2 {
        x: (cache.pts[t.a].x + cache.pts[t.b].x + cache.pts[t.c].x) / 3.0,
        y: (cache.pts[t.a].y + cache.pts[t.b].y + cache.pts[t.c].y) / 3.0,
    }
}

fn dist2(a: Pt2, b: Pt2) -> i64 {
    let dx = a.x - b.x;
    let dy = a.y - b.y;
    libm::round(libm::sqrt(dx * dx + dy * dy) * 1024.0) as i64
}

fn point_in_tri(p: Pt2, a: Pt2, b: Pt2, c: Pt2) -> bool {
    let o1 = orient2d(a, b, p);
    let o2 = orient2d(b, c, p);
    let o3 = orient2d(c, a, p);
    let has_neg = o1 < -1e-9 || o2 < -1e-9 || o3 < -1e-9;
    let has_pos = o1 > 1e-9 || o2 > 1e-9 || o3 > 1e-9;
    !(has_neg && has_pos)
}

fn locate_triangle(cache: &CdtCache, p: Pt2) -> usize {
    for (ti, t) in cache.tris.iter().enumerate() {
        if point_in_tri(p, cache.pts[t.a], cache.pts[t.b], cache.pts[t.c]) {
            return ti;
        }
    }
    let mut best = 0usize;
    let mut best_d = f64::INFINITY;
    for ti in 0..cache.tris.len() {
        let c = tri_centroid(cache, ti);
        let d = (c.x - p.x) * (c.x - p.x) + (c.y - p.y) * (c.y - p.y);
        if d < best_d {
            best_d = d;
            best = ti;
        }
    }
    best
}

fn triangle_strip(cache: &CdtCache, start_tri: usize, goal_tri: usize) -> Vec<usize> {
    if cache.tris.is_empty() {
        return Vec::new();
    }
    let mut prev = vec![usize::MAX; cache.tris.len()];
    let mut dist = vec![i64::MAX; cache.tris.len()];
    let mut heap = BinaryHeap::new();
    dist[start_tri] = 0;
    heap.push(HeapState {
        cost: 0,
        idx: start_tri,
    });
    while let Some(HeapState { cost, idx: cur }) = heap.pop() {
        if cur == goal_tri {
            break;
        }
        if dist[cur] < cost {
            continue;
        }
        let c0 = tri_centroid(cache, cur);
        for edge in &cache.edges[cur] {
            for &nxt in &cache.incident[edge.clone()] {
                if nxt == cur {
                    continue;
                }
                let step = dist2(c0, tri_centroid(cache, nxt)).max(1);
                let next = cost.saturating_add(step);
                if next < dist[nxt] {
                    dist[nxt] = next;
                    prev[nxt] = cur;
                    heap.push(HeapState {
                        cost: next,
                        idx: nxt,
                    });
                }
            }
        }
    }
    if dist[goal_tri] == i64::MAX {
        return Vec::new();
    }
    let mut chain = Vec::new();
    let mut cur = goal_tri;
    while cur != usize::MAX {
        chain.push(cur);
        if cur == start_tri {
            break;
        }
        cur = prev[cur];
    }
    chain.reverse();
    chain
}

fn shared_edge(cache: &CdtCache, a: usize, b: usize) -> Option<(Pt2, Pt2)> {
    let ta = cache.tris[a];
    let tb = cache.tris[b];
    let va = [ta.a, ta.b, ta.c];
    let vb = [tb.a, tb.b, tb.c];
    let mut shared = Vec::new();
    for &u in &va {
        if vb.contains(&u) {
            shared.push(cache.pts[u]);
        }
    }
    if shared.len() == 2 {
        Some((shared[0], shared[1]))
    } else {
        None
    }
}

fn funnel_pull(start: Pt2, goal: Pt2, portals: &[(Pt2, Pt2)]) -> Vec<Pt2> {
    if portals.is_empty() {
        return vec![start, goal];
    }
    let mut pts = vec![start];
    let mut apex = start;
    let mut left = portals[0].0;
    let mut right = portals[0].1;
    let mut left_i = 0usize;
    let mut right_i = 0usize;
    let mut i = 1usize;
    let mut all = portals.to_vec();
    all.push((goal, goal));
    while i < all.len() {
        let (pl, pr) = all[i];
        if orient2d(apex, right, pr) <= 0.0 {
            if apex == right || orient2d(apex, left, pr) > 0.0 {
                right = pr;
                right_i = i;
            } else {
                pts.push(left);
                apex = left;
                i = left_i;
                left = apex;
                right = apex;
                left_i = i;
                right_i = i;
                i += 1;
                continue;
            }
        }
        if orient2d(apex, left, pl) >= 0.0 {
            if apex == left || orient2d(apex, right, pl) < 0.0 {
                left = pl;
                left_i = i;
            } else {
                pts.push(right);
                apex = right;
                i = right_i;
                left = apex;
                right = apex;
                left_i = i;
                right_i = i;
                i += 1;
                continue;
            }
        }
        i += 1;
    }
    if pts.last() != Some(&goal) {
        pts.push(goal);
    }
    pts
}

fn sleeve_waypoints(cache: &CdtCache, start: (i32, i32), goal: (i32, i32)) -> Vec<(i32, i32)> {
    if cache.tris.is_empty() {
        return Vec::new();
    }
    let sp = Pt2 {
        x: start.0 as f64,
        y: start.1 as f64,
    };
    let gp = Pt2 {
        x: goal.0 as f64,
        y: goal.1 as f64,
    };
    let start_tri = locate_triangle(cache, sp);
    let goal_tri = locate_triangle(cache, gp);
    let strip = triangle_strip(cache, start_tri, goal_tri);
    if strip.len() < 2 {
        return Vec::new();
    }
    let mut portals = Vec::new();
    for w in strip.windows(2) {
        if let Some((a, b)) = shared_edge(cache, w[0], w[1]) {
            // Keep a consistent left/right orientation relative to start->goal.
            if orient2d(sp, gp, a) >= orient2d(sp, gp, b) {
                portals.push((a, b));
            } else {
                portals.push((b, a));
            }
        }
    }
    let pulled = funnel_pull(sp, gp, &portals);
    let mut raw = Vec::new();
    for p in pulled.into_iter().skip(1) {
        let q = (libm::round(p.x) as i32, libm::round(p.y) as i32);
        if raw.last() != Some(&q) && q != start {
            raw.push(q);
        }
    }
    if raw.last() == Some(&goal) {
        raw.pop();
    }
    raw
}

/// Route an orthogonal sleeve from `start` to `goal` that avoids node interiors.
pub fn route_cdt_sleeve_ortho(
    start: (i32, i32),
    goal: (i32, i32),
    obstacle_corners: &[(i32, i32)],
) -> Result<Vec<(i32, i32)>, RouteError> {
    let mut nodes = Vec::new();
    // Reconstruct axis-aligned boxes from 4-corner groups when the caller packs them that way.
    if obstacle_corners.len() >= 4 && obstacle_corners.len().is_multiple_of(4) {
        for chunk in obstacle_corners.as_chunks::<4>().0 {
            let min_x = chunk.iter().map(|p| i64::from(p.0)).min().unwrap_or(0);
            let max_x = chunk.iter().map(|p| i64::from(p.0)).max().unwrap_or(0);
            let min_y = chunk.iter().map(|p| i64::from(p.1)).min().unwrap_or(0);
            let max_y = chunk.iter().map(|p| i64::from(p.1)).max().unwrap_or(0);
            let w = (max_x - min_x - 2).max(1).min(i64::from(u32::MAX)) as u32;
            let h = (max_y - min_y - 2).max(1).min(i64::from(u32::MAX)) as u32;
            nodes.push(PlacedNode {
                id: 0,
                parent_id: u32::MAX,
                x: clamp_i64_i32(min_x + 1),
                y: clamp_i64_i32(min_y + 1),
                w,
                h,
                kind: 0,
                rank_score: 0,
            });
        }
    }
    route_cdt_sleeve_nodes(start, goal, &nodes, None)
}

/// Sleeve route that uses placed nodes as obstacles and an optional reused triangulation.
pub fn route_cdt_sleeve_nodes(
    start: (i32, i32),
    goal: (i32, i32),
    nodes: &[PlacedNode],
    cache: Option<&CdtCache>,
) -> Result<Vec<(i32, i32)>, RouteError> {
    if start == goal {
        return Ok(vec![start]);
    }
    if let Some(path) = direct_manhattan_path(start, goal, nodes) {
        return Ok(path);
    }
    let owned;
    let cache_ref = if let Some(c) = cache {
        c
    } else {
        let mut pts: Vec<Pt2> = Vec::with_capacity(nodes.len() * 4 + 2);
        pts.push(Pt2 {
            x: start.0 as f64,
            y: start.1 as f64,
        });
        pts.push(Pt2 {
            x: goal.0 as f64,
            y: goal.1 as f64,
        });
        for n in nodes {
            push_obstacle_corners(&mut pts, n);
        }
        owned = CdtCache::build(&pts);
        &owned
    };

    let mut raw = vec![start];
    raw.extend(sleeve_waypoints(cache_ref, start, goal));
    if raw.last() != Some(&goal) {
        raw.push(goal);
    }
    let ortho = simplify_ortho(&ortho_path(&raw));
    if path_clear(&ortho, nodes) {
        return Ok(ortho);
    }
    if let Ok(fallback) = route_ortho_avoid(start, goal, nodes) {
        let fallback = simplify_ortho(&fallback);
        if path_clear(&fallback, nodes) {
            return Ok(fallback);
        }
    }
    checked_bbox_or_fail(start, goal, nodes)
}

fn checked_bbox_or_fail(
    start: (i32, i32),
    goal: (i32, i32),
    nodes: &[PlacedNode],
) -> Result<Vec<(i32, i32)>, RouteError> {
    match bbox_detour(start, goal, nodes) {
        Some(path) if path_clear(&path, nodes) => Ok(simplify_ortho(&path)),
        _ => Err(RouteError::RoutingFailed),
    }
}

fn bbox_detour(
    start: (i32, i32),
    goal: (i32, i32),
    nodes: &[PlacedNode],
) -> Option<Vec<(i32, i32)>> {
    let mut min_x = start.0.min(goal.0);
    let mut max_x = start.0.max(goal.0);
    let mut min_y = start.1.min(goal.1);
    let mut max_y = start.1.max(goal.1);
    for n in nodes {
        let (x0, y0, x1, y1) = crate::node_box(n);
        min_x = min_x.min(clamp_i64_i32(x0 - 2));
        min_y = min_y.min(clamp_i64_i32(y0 - 2));
        max_x = max_x.max(clamp_i64_i32(x1 + 2));
        max_y = max_y.max(clamp_i64_i32(y1 + 2));
    }
    let candidates = [
        vec![start, (start.0, min_y), (goal.0, min_y), goal],
        vec![start, (start.0, max_y), (goal.0, max_y), goal],
        vec![start, (min_x, start.1), (min_x, goal.1), goal],
        vec![start, (max_x, start.1), (max_x, goal.1), goal],
    ];
    candidates.into_iter().find(|path| path_clear(path, nodes))
}

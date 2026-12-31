//! Deterministic Delaunay sleeve routing with obstacle exclusion and orthogonal repair.

use alloc::collections::{BTreeMap, BTreeSet, VecDeque};
use alloc::vec;
use alloc::vec::Vec;

use crate::PlacedNode;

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
    edge_to_tris: BTreeMap<(usize, usize), Vec<usize>>,
}

impl CdtCache {
    pub fn build(points: &[Pt2]) -> Self {
        let (pts, tris) = bowyer_watson(points);
        let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
        for (ti, t) in tris.iter().enumerate() {
            for (u, v) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
                let key = if u < v { (u, v) } else { (v, u) };
                edge_to_tris.entry(key).or_default().push(ti);
            }
        }
        Self {
            pts,
            tris,
            edge_to_tris,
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

    let mut edge_count: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    for pi in 0..s0 {
        let p = pts[pi];
        let mut bad: Vec<usize> = Vec::new();
        for (ti, t) in tris.iter().enumerate() {
            if in_circumcircle(p, pts[t.a], pts[t.b], pts[t.c]) {
                bad.push(ti);
            }
        }
        edge_count.clear();
        for &bi in &bad {
            let t = tris[bi];
            for (u, v) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
                let key = if u < v { (u, v) } else { (v, u) };
                *edge_count.entry(key).or_insert(0) += 1;
            }
        }
        for &bi in bad.iter().rev() {
            tris.swap_remove(bi);
        }
        for (&(u, v), &cnt) in &edge_count {
            if cnt == 1 {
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
        let x0 = n.x as i64;
        let y0 = n.y as i64;
        let x1 = x0 + n.w as i64;
        let y1 = y0 + n.h as i64;
        (x as i64) > x0 && (x as i64) < x1 && (y as i64) > y0 && (y as i64) < y1
    })
}

fn segment_hits_node(a: (i32, i32), b: (i32, i32), nodes: &[PlacedNode]) -> bool {
    if a.0 != b.0 && a.1 != b.1 {
        return true;
    }
    nodes.iter().any(|n| crate_interior_hit(n, a, b))
}

fn crate_interior_hit(n: &PlacedNode, a: (i32, i32), b: (i32, i32)) -> bool {
    let nx0 = n.x as i64;
    let ny0 = n.y as i64;
    let nx1 = nx0 + n.w as i64;
    let ny1 = ny0 + n.h as i64;
    if a.0 == b.0 {
        let x = a.0 as i64;
        if x <= nx0 || x >= nx1 {
            return false;
        }
        let (lo, hi) = (a.1.min(b.1) as i64, a.1.max(b.1) as i64);
        lo.max(ny0 + 1) <= hi.min(ny1 - 1)
    } else {
        let y = a.1 as i64;
        if y <= ny0 || y >= ny1 {
            return false;
        }
        let (lo, hi) = (a.0.min(b.0) as i64, a.0.max(b.0) as i64);
        lo.max(nx0 + 1) <= hi.min(nx1 - 1)
    }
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

/// Orthogonal A* on a Hanan grid that stays outside node interiors.
pub fn route_ortho_avoid(
    start: (i32, i32),
    goal: (i32, i32),
    nodes: &[PlacedNode],
) -> Vec<(i32, i32)> {
    let mut xs: BTreeSet<i32> = BTreeSet::new();
    let mut ys: BTreeSet<i32> = BTreeSet::new();
    xs.insert(start.0);
    xs.insert(goal.0);
    ys.insert(start.1);
    ys.insert(goal.1);
    for n in nodes {
        xs.insert(n.x.saturating_sub(1));
        xs.insert(n.x);
        xs.insert(n.x.saturating_add(n.w as i32));
        xs.insert(n.x.saturating_add(n.w as i32).saturating_add(1));
        ys.insert(n.y.saturating_sub(1));
        ys.insert(n.y);
        ys.insert(n.y.saturating_add(n.h as i32));
        ys.insert(n.y.saturating_add(n.h as i32).saturating_add(1));
    }
    let xv: Vec<i32> = xs.into_iter().collect();
    let yv: Vec<i32> = ys.into_iter().collect();
    let xi = |x: i32| xv.binary_search(&x).ok();
    let yi = |y: i32| yv.binary_search(&y).ok();
    let (Some(sx), Some(sy), Some(gx), Some(gy)) =
        (xi(start.0), yi(start.1), xi(goal.0), yi(goal.1))
    else {
        return vec![start, (goal.0, start.1), goal];
    };

    let cols = xv.len();
    let rows = yv.len();
    let idx = |x: usize, y: usize| y * cols + x;
    let mut prev: BTreeMap<usize, usize> = BTreeMap::new();
    let mut q = VecDeque::new();
    let start_i = idx(sx, sy);
    let goal_i = idx(gx, gy);
    prev.insert(start_i, usize::MAX);
    q.push_back(start_i);
    const DIRS: [(i32, i32); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
    while let Some(cur) = q.pop_front() {
        if cur == goal_i {
            break;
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
            if prev.contains_key(&ni) {
                continue;
            }
            let a = (xv[cx], yv[cy]);
            let b = (xv[nx as usize], yv[ny as usize]);
            if point_in_node_interior(b.0, b.1, nodes) && b != goal && b != start {
                continue;
            }
            if segment_hits_node(a, b, nodes) {
                continue;
            }
            prev.insert(ni, cur);
            q.push_back(ni);
        }
    }

    if !prev.contains_key(&goal_i) {
        return vec![start, (goal.0, start.1), goal];
    }
    let mut chain = Vec::new();
    let mut cur = goal_i;
    while cur != usize::MAX {
        chain.push((xv[cur % cols], yv[cur / cols]));
        cur = prev[&cur];
    }
    chain.reverse();
    chain
}

fn sleeve_waypoints(cache: &CdtCache, start_idx: usize, goal_idx: usize) -> Vec<(i32, i32)> {
    if cache.tris.is_empty() {
        return Vec::new();
    }
    let start_tri = cache
        .tris
        .iter()
        .position(|t| t.a == start_idx || t.b == start_idx || t.c == start_idx)
        .unwrap_or(0);
    let goal_tri = cache
        .tris
        .iter()
        .position(|t| t.a == goal_idx || t.b == goal_idx || t.c == goal_idx)
        .unwrap_or(start_tri);

    let mut prev: BTreeMap<usize, usize> = BTreeMap::new();
    let mut queue = VecDeque::new();
    prev.insert(start_tri, usize::MAX);
    queue.push_back(start_tri);
    while let Some(cur) = queue.pop_front() {
        if cur == goal_tri {
            break;
        }
        let t = cache.tris[cur];
        for (u, v) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            if let Some(adj) = cache.edge_to_tris.get(&key) {
                for &nxt in adj {
                    if let alloc::collections::btree_map::Entry::Vacant(e) = prev.entry(nxt) {
                        e.insert(cur);
                        queue.push_back(nxt);
                    }
                }
            }
        }
    }

    let mut raw = Vec::new();
    if prev.contains_key(&goal_tri) && start_tri != goal_tri {
        let mut chain = Vec::new();
        let mut cur = goal_tri;
        while cur != usize::MAX && cur != start_tri {
            chain.push(cur);
            cur = prev[&cur];
        }
        chain.reverse();
        for ti in chain {
            let t = cache.tris[ti];
            let cx = ((cache.pts[t.a].x + cache.pts[t.b].x + cache.pts[t.c].x) / 3.0) as i32;
            let cy = ((cache.pts[t.a].y + cache.pts[t.b].y + cache.pts[t.c].y) / 3.0) as i32;
            raw.push((cx, cy));
        }
    }
    raw
}

/// Route an orthogonal sleeve from `start` to `goal` that avoids node interiors.
pub fn route_cdt_sleeve_ortho(
    start: (i32, i32),
    goal: (i32, i32),
    obstacle_corners: &[(i32, i32)],
) -> Vec<(i32, i32)> {
    let mut nodes = Vec::new();
    // Reconstruct axis-aligned boxes from 4-corner groups when the caller packs them that way.
    if obstacle_corners.len() >= 4 && obstacle_corners.len().is_multiple_of(4) {
        for chunk in obstacle_corners.chunks_exact(4) {
            let min_x = chunk.iter().map(|p| p.0).min().unwrap_or(0);
            let max_x = chunk.iter().map(|p| p.0).max().unwrap_or(0);
            let min_y = chunk.iter().map(|p| p.1).min().unwrap_or(0);
            let max_y = chunk.iter().map(|p| p.1).max().unwrap_or(0);
            nodes.push(PlacedNode {
                id: 0,
                parent_id: u32::MAX,
                x: min_x + 1,
                y: min_y + 1,
                w: (max_x - min_x - 2).max(1) as u32,
                h: (max_y - min_y - 2).max(1) as u32,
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
) -> Vec<(i32, i32)> {
    if start == goal {
        return vec![start];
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
            pts.push(Pt2 {
                x: (n.x - 1) as f64,
                y: (n.y - 1) as f64,
            });
            pts.push(Pt2 {
                x: (n.x + n.w as i32 + 1) as f64,
                y: (n.y - 1) as f64,
            });
            pts.push(Pt2 {
                x: (n.x - 1) as f64,
                y: (n.y + n.h as i32 + 1) as f64,
            });
            pts.push(Pt2 {
                x: (n.x + n.w as i32 + 1) as f64,
                y: (n.y + n.h as i32 + 1) as f64,
            });
        }
        owned = CdtCache::build(&pts);
        &owned
    };

    let mut raw = vec![start];
    // Start/goal indices are 0/1 only when the cache was built for this pair.
    if cache.is_none() {
        raw.extend(sleeve_waypoints(cache_ref, 0, 1));
    }
    if raw.last() != Some(&goal) {
        raw.push(goal);
    }
    let ortho = ortho_path(&raw);
    if path_clear(&ortho, nodes) {
        return ortho;
    }
    route_ortho_avoid(start, goal, nodes)
}

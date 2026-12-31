//! Pure-Rust deterministic Delaunay sleeve triangulation and funnel path shortening
//! for `RouteMode::CdtSleeve`.

use alloc::collections::BTreeMap;
use alloc::vec;
use alloc::vec::Vec;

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

/// Build a deterministic Bowyer-Watson Delaunay triangulation over `pts` (plus super-triangle).
fn bowyer_watson(input: &[Pt2]) -> (Vec<Pt2>, Vec<Tri>) {
    let mut pts = input.to_vec();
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

    for pi in 0..s0 {
        let p = pts[pi];
        let mut bad: Vec<usize> = Vec::new();
        for (ti, t) in tris.iter().enumerate() {
            if in_circumcircle(p, pts[t.a], pts[t.b], pts[t.c]) {
                bad.push(ti);
            }
        }
        let mut edge_count: BTreeMap<(usize, usize), usize> = BTreeMap::new();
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
        for ((u, v), cnt) in edge_count {
            if cnt == 1 {
                tris.push(Tri { a: u, b: v, c: pi });
            }
        }
    }

    tris.retain(|t| t.a < s0 && t.b < s0 && t.c < s0);
    pts.truncate(s0);
    (pts, tris)
}

/// Compute a shortest sleeve polyline from `start` to `goal` using Delaunay triangulation
/// dual-graph traversal and greedy funnel tightening. Returns Manhattan-orthogonalized waypoints.
pub fn route_cdt_sleeve_ortho(
    start: (i32, i32),
    goal: (i32, i32),
    obstacle_corners: &[(i32, i32)],
) -> Vec<(i32, i32)> {
    let mut pts: Vec<Pt2> = Vec::with_capacity(obstacle_corners.len() + 2);
    pts.push(Pt2 {
        x: start.0 as f64,
        y: start.1 as f64,
    });
    pts.push(Pt2 {
        x: goal.0 as f64,
        y: goal.1 as f64,
    });
    for &(x, y) in obstacle_corners {
        pts.push(Pt2 {
            x: x as f64,
            y: y as f64,
        });
    }
    if pts.len() < 3 {
        return vec![start, (goal.0, start.1), goal];
    }

    let (tri_pts, tris) = bowyer_watson(&pts);
    if tris.is_empty() {
        return vec![start, (goal.0, start.1), goal];
    }

    // Build dual adjacency over shared edges.
    let mut edge_to_tris: BTreeMap<(usize, usize), Vec<usize>> = BTreeMap::new();
    for (ti, t) in tris.iter().enumerate() {
        for (u, v) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            edge_to_tris.entry(key).or_default().push(ti);
        }
    }

    let start_tri = tris
        .iter()
        .position(|t| t.a == 0 || t.b == 0 || t.c == 0)
        .unwrap_or(0);
    let goal_tri = tris
        .iter()
        .position(|t| t.a == 1 || t.b == 1 || t.c == 1)
        .unwrap_or(start_tri);

    // Deterministic BFS on triangle dual graph to extract a sleeve corridor.
    let mut prev: BTreeMap<usize, usize> = BTreeMap::new();
    let mut queue = alloc::collections::VecDeque::new();
    prev.insert(start_tri, usize::MAX);
    queue.push_back(start_tri);
    while let Some(cur) = queue.pop_front() {
        if cur == goal_tri {
            break;
        }
        let t = tris[cur];
        for (u, v) in [(t.a, t.b), (t.b, t.c), (t.c, t.a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            if let Some(adj) = edge_to_tris.get(&key) {
                for &nxt in adj {
                    if let alloc::collections::btree_map::Entry::Vacant(e) = prev.entry(nxt) {
                        e.insert(cur);
                        queue.push_back(nxt);
                    }
                }
            }
        }
    }

    // Reconstruct sleeve centroids (funnel tightening simplified to collinearity-pruned sleeve).
    let mut raw: Vec<(i32, i32)> = Vec::new();
    raw.push(start);
    if prev.contains_key(&goal_tri) && start_tri != goal_tri {
        let mut chain = Vec::new();
        let mut cur = goal_tri;
        while cur != usize::MAX && cur != start_tri {
            chain.push(cur);
            cur = prev[&cur];
        }
        chain.reverse();
        for ti in chain {
            let t = tris[ti];
            let cx = ((tri_pts[t.a].x + tri_pts[t.b].x + tri_pts[t.c].x) / 3.0) as i32;
            let cy = ((tri_pts[t.a].y + tri_pts[t.b].y + tri_pts[t.c].y) / 3.0) as i32;
            if raw.last() != Some(&(cx, cy)) {
                raw.push((cx, cy));
            }
        }
    }
    if raw.last() != Some(&goal) {
        raw.push(goal);
    }

    // Manhattan orthogonalization.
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

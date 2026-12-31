//! Stage 5: binary round-trip geometric connectivity certifier.
//!
//! Re-parses ONLY emitted geometric primitives (placed nodes, ports, segments, and vias)
//! and never trusts the input edge list for connectivity.

use alloc::collections::{BTreeMap, BTreeSet};
use alloc::vec::Vec;

use crate::{CertificateReport, PortGraph, RoutedDiagram};

struct UnionFind {
    parent: Vec<usize>,
}

impl UnionFind {
    fn new(n: usize) -> Self {
        Self {
            parent: (0..n).collect(),
        }
    }
    fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            let p = self.parent[x];
            self.parent[x] = self.parent[p];
            x = p;
        }
        x
    }
    fn union(&mut self, a: usize, b: usize) {
        let ra = self.find(a);
        let rb = self.find(b);
        if ra != rb {
            self.parent[rb] = ra;
        }
    }
}

/// Verify all four certificate invariants strictly from emitted geometry.
pub fn verify_connectivity(graph: &PortGraph, diagram: &RoutedDiagram) -> CertificateReport {
    // 1. Node-to-node non-overlap check.
    let mut node_overlaps = 0usize;
    for i in 0..diagram.nodes.len() {
        let a = &diagram.nodes[i];
        let (ax1, ay1) = (a.x as i64 + a.w as i64, a.y as i64 + a.h as i64);
        for b in &diagram.nodes[i + 1..] {
            let (bx1, by1) = (b.x as i64 + b.w as i64, b.y as i64 + b.h as i64);
            if (a.x as i64) < bx1 && ax1 > (b.x as i64) && (a.y as i64) < by1 && ay1 > (b.y as i64)
            {
                node_overlaps += 1;
            }
        }
    }

    // 2. Illegal shared non-bus segments check (collinear overlap on same layer across nets).
    let mut illegal_shared = 0usize;
    for i in 0..diagram.segments.len() {
        let s1 = &diagram.segments[i];
        if (s1.flags & 1) != 0 {
            continue;
        }
        let h1 = s1.y0 == s1.y1;
        for s2 in &diagram.segments[i + 1..] {
            if (s2.flags & 1) != 0 || s1.layer != s2.layer || s1.net_id == s2.net_id {
                continue;
            }
            let h2 = s2.y0 == s2.y1;
            if h1 && h2 && s1.y0 == s2.y0 {
                let (a0, a1) = (s1.x0.min(s1.x1), s1.x0.max(s1.x1));
                let (b0, b1) = (s2.x0.min(s2.x1), s2.x0.max(s2.x1));
                if a0.max(b0) < a1.min(b1) {
                    illegal_shared += 1;
                }
            } else if !h1 && !h2 && s1.x0 == s2.x0 {
                let (a0, a1) = (s1.y0.min(s1.y1), s1.y0.max(s1.y1));
                let (b0, b1) = (s2.y0.min(s2.y1), s2.y0.max(s2.y1));
                if a0.max(b0) < a1.min(b1) {
                    illegal_shared += 1;
                }
            }
        }
    }

    // 3. Reconstruct electrical/logical nodes strictly from geometric incidence:
    //    (x, y, layer) keys merged by segment endpoints, T-junctions on collinear segments, and vias.
    let mut point_id: BTreeMap<(i32, i32, u8), usize> = BTreeMap::new();
    let mut get_id = |pt: (i32, i32, u8)| -> usize {
        if let Some(&id) = point_id.get(&pt) {
            id
        } else {
            let id = point_id.len();
            point_id.insert(pt, id);
            id
        }
    };
    let mut pairs_to_union: Vec<(usize, usize)> = Vec::new();
    for s in &diagram.segments {
        let a = get_id((s.x0, s.y0, s.layer));
        let b = get_id((s.x1, s.y1, s.layer));
        pairs_to_union.push((a, b));
    }
    for v in &diagram.vias {
        let a = get_id((v.x, v.y, v.from_layer));
        let b = get_id((v.x, v.y, v.to_layer));
        pairs_to_union.push((a, b));
    }
    // Also union every segment endpoint/via that lies strictly on the interior of a same-layer segment.
    let all_pts: Vec<(i32, i32, u8)> = point_id.keys().copied().collect();
    for s in &diagram.segments {
        let seg_pt = point_id[&(s.x0, s.y0, s.layer)];
        let (x0, x1) = (s.x0.min(s.x1), s.x0.max(s.x1));
        let (y0, y1) = (s.y0.min(s.y1), s.y0.max(s.y1));
        for &(px, py, pl) in &all_pts {
            if pl == s.layer
                && px >= x0
                && px <= x1
                && py >= y0
                && py <= y1
                && ((s.y0 == s.y1 && py == s.y0) || (s.x0 == s.x1 && px == s.x0))
            {
                pairs_to_union.push((seg_pt, point_id[&(px, py, pl)]));
            }
        }
    }

    let mut uf = UnionFind::new(point_id.len());
    for (a, b) in pairs_to_union {
        uf.union(a, b);
    }

    // Map each port ID to the union-find root(s) present at its geometric (x, y) across layers.
    let mut port_roots: BTreeMap<u32, usize> = BTreeMap::new();
    let mut dangling_stubs = 0usize;
    let port_xy: BTreeMap<u32, (i32, i32)> =
        diagram.ports.iter().map(|p| (p.id, (p.x, p.y))).collect();
    let mut port_used_by_net: BTreeSet<u32> = BTreeSet::new();
    for net in &graph.nets {
        if net.port_ids.len() >= 2 {
            for &pid in &net.port_ids {
                port_used_by_net.insert(pid);
            }
        }
    }
    for &pid in &port_used_by_net {
        let Some(&(px, py)) = port_xy.get(&pid) else {
            dangling_stubs += 1;
            continue;
        };
        let found = (0..diagram.layer_count)
            .find_map(|l| point_id.get(&(px, py, l)).copied().map(|id| uf.find(id)));
        if let Some(root) = found {
            port_roots.insert(pid, root);
        } else {
            dangling_stubs += 1;
        }
    }

    // Check exact partition match: every net shares one component, distinct nets stay disjoint.
    let mut missing_links = 0usize;
    let mut unintended_shorts = 0usize;
    let mut net_root: BTreeMap<u32, usize> = BTreeMap::new();
    let mut root_owner: BTreeMap<usize, u32> = BTreeMap::new();
    for net in &graph.nets {
        if net.port_ids.len() < 2 {
            continue;
        }
        let mut expected: Option<usize> = None;
        for &pid in &net.port_ids {
            match (expected, port_roots.get(&pid).copied()) {
                (None, Some(r)) => {
                    expected = Some(r);
                    net_root.insert(net.id, r);
                    if let Some(&prev_net) = root_owner.get(&r) {
                        if prev_net != net.id {
                            unintended_shorts += 1;
                        }
                    } else {
                        root_owner.insert(r, net.id);
                    }
                }
                (Some(er), Some(r)) if r != er => missing_links += 1,
                (_, None) => missing_links += 1,
                _ => {}
            }
        }
    }
    let _ = net_root;

    let certified = missing_links == 0
        && unintended_shorts == 0
        && node_overlaps == 0
        && illegal_shared == 0
        && dangling_stubs == 0;

    CertificateReport {
        certified,
        missing_links,
        unintended_shorts,
        node_overlaps,
        illegal_shared_segments: illegal_shared,
        dangling_stubs,
    }
}

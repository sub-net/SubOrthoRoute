//! Stage 5: binary round-trip geometric connectivity certifier.
//!
//! Re-parses ONLY emitted geometric primitives (placed nodes, ports, segments, and vias)
//! and never trusts the input edge list for connectivity.

use alloc::collections::{BTreeMap, BTreeSet};
use alloc::vec::Vec;

use crate::simd;
use crate::{CertificateReport, NetSpec, NodeSpec, PortGraph, PortSpec, RoutedDiagram, Side};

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

fn node_interior_hit(n: &crate::PlacedNode, x0: i32, y0: i32, x1: i32, y1: i32) -> bool {
    let nx = n.x;
    let ny = n.y;
    let nw = n.w;
    let nh = n.h;
    let nx0 = nx as i64;
    let ny0 = ny as i64;
    let nx1 = nx0 + nw as i64;
    let ny1 = ny0 + nh as i64;
    if x0 == x1 {
        let x = x0 as i64;
        if x <= nx0 || x >= nx1 {
            return false;
        }
        let (a, b) = ((y0.min(y1) as i64), (y0.max(y1) as i64));
        a.max(ny0) < b.min(ny1)
            && a < ny1
            && b > ny0
            && !(b <= ny0 || a >= ny1)
            && a.max(ny0 + 1) <= b.min(ny1 - 1)
    } else if y0 == y1 {
        let y = y0 as i64;
        if y <= ny0 || y >= ny1 {
            return false;
        }
        let (a, b) = ((x0.min(x1) as i64), (x0.max(x1) as i64));
        a.max(nx0 + 1) <= b.min(nx1 - 1)
    } else {
        true
    }
}

fn count_node_overlaps(diagram: &RoutedDiagram) -> usize {
    let n = diagram.nodes.len();
    if n < 2 {
        return 0;
    }
    let mut xs = Vec::with_capacity(n);
    let mut ys = Vec::with_capacity(n);
    let mut xe = Vec::with_capacity(n);
    let mut ye = Vec::with_capacity(n);
    for node in &diagram.nodes {
        xs.push(node.x);
        ys.push(node.y);
        xe.push(node.x.saturating_add(node.w as i32));
        ye.push(node.y.saturating_add(node.h as i32));
    }
    simd::count_aabb_overlaps(&xs, &ys, &xe, &ye)
}

type IntervalItem = (i32, i32, u32, u8);
type IntervalGroups = BTreeMap<(i32, u8), Vec<IntervalItem>>;

fn count_illegal_shared(diagram: &RoutedDiagram) -> usize {
    let mut groups_h: IntervalGroups = BTreeMap::new();
    let mut groups_v: IntervalGroups = BTreeMap::new();
    for s in &diagram.segments {
        if s.x0 != s.x1 && s.y0 != s.y1 {
            continue;
        }
        if s.y0 == s.y1 {
            let (lo, hi) = (s.x0.min(s.x1), s.x0.max(s.x1));
            groups_h
                .entry((s.y0, s.layer))
                .or_default()
                .push((lo, hi, s.net_id, s.flags));
        } else {
            let (lo, hi) = (s.y0.min(s.y1), s.y0.max(s.y1));
            groups_v
                .entry((s.x0, s.layer))
                .or_default()
                .push((lo, hi, s.net_id, s.flags));
        }
    }
    let mut illegal = 0usize;
    for list in groups_h.values().chain(groups_v.values()) {
        illegal += simd::count_illegal_interval_overlaps(list);
    }
    illegal
}

fn count_wire_node_hits(diagram: &RoutedDiagram) -> usize {
    let mut hits = 0usize;
    for s in &diagram.segments {
        for n in &diagram.nodes {
            if node_interior_hit(n, s.x0, s.y0, s.x1, s.y1) {
                hits += 1;
            }
        }
    }
    hits
}

/// Rebuild a `PortGraph` from decoded geometry so CLI/FFI verify can recompute the certificate.
pub fn reconstruct_graph(diagram: &RoutedDiagram) -> PortGraph {
    let nodes = diagram
        .nodes
        .iter()
        .map(|n| NodeSpec {
            id: n.id,
            parent_id: n.parent_id,
            width: n.w,
            height: n.h,
            kind: n.kind,
            depth_priority: n.rank_score / 1000,
        })
        .collect();
    let ports = diagram
        .ports
        .iter()
        .map(|p| PortSpec {
            id: p.id,
            node_id: p.node_id,
            side: p.side,
            offset: p.offset,
            group_id: p.group_id,
            fixed_order: (p.flags & 1) != 0,
        })
        .collect();

    let mut nets = Vec::with_capacity(diagram.nets.len());
    for net in &diagram.nets {
        let start = net.seg_start as usize;
        let end = start
            .saturating_add(net.seg_count as usize)
            .min(diagram.segments.len());
        let segs = &diagram.segments[start.min(diagram.segments.len())..end];
        let mut port_ids = Vec::new();
        for p in &diagram.ports {
            let touches = segs.iter().any(|s| {
                let (x0, x1) = (s.x0.min(s.x1), s.x0.max(s.x1));
                let (y0, y1) = (s.y0.min(s.y1), s.y0.max(s.y1));
                p.x >= x0
                    && p.x <= x1
                    && p.y >= y0
                    && p.y <= y1
                    && ((s.y0 == s.y1 && p.y == s.y0) || (s.x0 == s.x1 && p.x == s.x0))
            }) || diagram
                .vias
                .iter()
                .any(|v| v.net_id == net.net_id && v.x == p.x && v.y == p.y);
            if touches {
                port_ids.push(p.id);
            }
        }
        port_ids.sort_unstable();
        port_ids.dedup();
        nets.push(NetSpec {
            id: net.net_id,
            port_ids,
            kind: net.kind,
            preferred_layer: net.layer,
        });
    }
    PortGraph { nodes, ports, nets }
}

/// Verify a decoded diagram by reconstructing net membership from geometry.
pub fn verify_routed_diagram(diagram: &RoutedDiagram) -> CertificateReport {
    let graph = reconstruct_graph(diagram);
    verify_connectivity(&graph, diagram)
}

/// Verify all certificate invariants strictly from emitted geometry.
pub fn verify_connectivity(graph: &PortGraph, diagram: &RoutedDiagram) -> CertificateReport {
    let node_overlaps = count_node_overlaps(diagram);
    let illegal_shared = count_illegal_shared(diagram);
    let wire_node_hits = count_wire_node_hits(diagram);

    let mut point_id: BTreeMap<(i32, i32, u8), usize> = BTreeMap::new();
    fn get_id(point_id: &mut BTreeMap<(i32, i32, u8), usize>, pt: (i32, i32, u8)) -> usize {
        if let Some(&id) = point_id.get(&pt) {
            id
        } else {
            let id = point_id.len();
            point_id.insert(pt, id);
            id
        }
    }
    let mut pairs_to_union: Vec<(usize, usize)> = Vec::new();
    for s in &diagram.segments {
        let a = get_id(&mut point_id, (s.x0, s.y0, s.layer));
        let b = get_id(&mut point_id, (s.x1, s.y1, s.layer));
        pairs_to_union.push((a, b));
    }
    for v in &diagram.vias {
        let a = get_id(&mut point_id, (v.x, v.y, v.from_layer));
        let b = get_id(&mut point_id, (v.x, v.y, v.to_layer));
        pairs_to_union.push((a, b));
    }

    // Index points by (layer, axis) so T-junction tests are not O(s·p).
    let mut pts_on_h: BTreeMap<(i32, u8), Vec<(i32, usize)>> = BTreeMap::new();
    let mut pts_on_v: BTreeMap<(i32, u8), Vec<(i32, usize)>> = BTreeMap::new();
    for (&(px, py, pl), &id) in &point_id {
        pts_on_h.entry((py, pl)).or_default().push((px, id));
        pts_on_v.entry((px, pl)).or_default().push((py, id));
    }
    for s in &diagram.segments {
        let seg_pt = point_id[&(s.x0, s.y0, s.layer)];
        if s.y0 == s.y1 {
            let (x0, x1) = (s.x0.min(s.x1), s.x0.max(s.x1));
            if let Some(list) = pts_on_h.get(&(s.y0, s.layer)) {
                for &(px, id) in list {
                    if px >= x0 && px <= x1 {
                        pairs_to_union.push((seg_pt, id));
                    }
                }
            }
        } else if s.x0 == s.x1 {
            let (y0, y1) = (s.y0.min(s.y1), s.y0.max(s.y1));
            if let Some(list) = pts_on_v.get(&(s.x0, s.layer)) {
                for &(py, id) in list {
                    if py >= y0 && py <= y1 {
                        pairs_to_union.push((seg_pt, id));
                    }
                }
            }
        }
    }

    // Same-layer perpendicular crossings of different nets are shorts.
    let mut horiz: Vec<&crate::WireSegment> = Vec::new();
    let mut vert: Vec<&crate::WireSegment> = Vec::new();
    for s in &diagram.segments {
        if s.y0 == s.y1 && s.x0 != s.x1 {
            horiz.push(s);
        } else if s.x0 == s.x1 && s.y0 != s.y1 {
            vert.push(s);
        }
    }
    for h in &horiz {
        let (hx0, hx1) = (h.x0.min(h.x1), h.x0.max(h.x1));
        for v in &vert {
            if h.layer != v.layer || h.net_id == v.net_id {
                continue;
            }
            let (vy0, vy1) = (v.y0.min(v.y1), v.y0.max(v.y1));
            if v.x0 >= hx0 && v.x0 <= hx1 && h.y0 >= vy0 && h.y0 <= vy1 {
                let a = get_id(&mut point_id, (v.x0, h.y0, h.layer));
                let b = point_id[&(h.x0, h.y0, h.layer)];
                pairs_to_union.push((a, b));
                let c = point_id[&(v.x0, v.y0, v.layer)];
                pairs_to_union.push((a, c));
            }
        }
    }

    let mut uf = UnionFind::new(point_id.len());
    for (a, b) in pairs_to_union {
        uf.union(a, b);
    }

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

    let mut missing_links = 0usize;
    let mut unintended_shorts = 0usize;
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

    let certified = missing_links == 0
        && unintended_shorts == 0
        && node_overlaps == 0
        && illegal_shared == 0
        && dangling_stubs == 0
        && wire_node_hits == 0;

    CertificateReport {
        certified,
        missing_links,
        unintended_shorts,
        node_overlaps,
        illegal_shared_segments: illegal_shared,
        dangling_stubs,
        wire_node_hits,
    }
}

#[allow(dead_code)]
fn _side_keep() -> Side {
    Side::North
}

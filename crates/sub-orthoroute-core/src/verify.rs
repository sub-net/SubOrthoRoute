//! Stage 5: binary round-trip geometric connectivity certifier.
//!
//! Re-parses ONLY emitted geometric primitives (placed nodes, ports, segments, and vias)
//! and never trusts the input edge list for connectivity.

use alloc::collections::{BTreeMap, BTreeSet};
use alloc::vec;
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
    crate::wire_hits_node_interior(n, x0, y0, x1, y1)
}

fn node_id_index(nodes: &[crate::PlacedNode]) -> BTreeMap<u32, usize> {
    nodes.iter().enumerate().map(|(i, n)| (n.id, i)).collect()
}

fn parent_index_vec(
    nodes: &[crate::PlacedNode],
    id_to_idx: &BTreeMap<u32, usize>,
) -> Vec<Option<usize>> {
    nodes
        .iter()
        .map(|n| {
            if n.parent_id == u32::MAX {
                None
            } else {
                id_to_idx.get(&n.parent_id).copied()
            }
        })
        .collect()
}

/// O(N) check: `id != u32::MAX`, unique IDs, no self-parent, no dangling parent, no cycles.
fn hierarchy_pairs_are_valid(
    n: usize,
    id_at: impl Fn(usize) -> u32,
    parent_at: impl Fn(usize) -> u32,
) -> bool {
    if n == 0 {
        return true;
    }
    let mut id_to_idx: BTreeMap<u32, usize> = BTreeMap::new();
    for i in 0..n {
        let id = id_at(i);
        if id == u32::MAX {
            return false;
        }
        if id_to_idx.insert(id, i).is_some() {
            return false;
        }
    }
    let mut parent_idx = vec![None; n];
    for (i, slot) in parent_idx.iter_mut().enumerate() {
        let id = id_at(i);
        let parent_id = parent_at(i);
        if parent_id == u32::MAX {
            continue;
        }
        if parent_id == id {
            return false;
        }
        let Some(&p) = id_to_idx.get(&parent_id) else {
            return false;
        };
        *slot = Some(p);
    }
    // 0 = unseen, 1 = on the current walk, 2 = finished.
    let mut color = vec![0u8; n];
    for start in 0..n {
        if color[start] == 2 {
            continue;
        }
        let mut cur = start;
        loop {
            if color[cur] == 1 {
                return false;
            }
            if color[cur] == 2 {
                break;
            }
            color[cur] = 1;
            match parent_idx[cur] {
                Some(p) => cur = p,
                None => break,
            }
        }
        cur = start;
        loop {
            if color[cur] == 2 {
                break;
            }
            color[cur] = 2;
            match parent_idx[cur] {
                Some(p) => cur = p,
                None => break,
            }
        }
    }
    true
}

/// O(N) check: `id != u32::MAX`, unique IDs, no self-parent, no dangling parent, no cycles.
pub(crate) fn placed_hierarchy_is_valid(nodes: &[crate::PlacedNode]) -> bool {
    hierarchy_pairs_are_valid(nodes.len(), |i| nodes[i].id, |i| nodes[i].parent_id)
}

/// O(N) check of the supplied graph hierarchy, matching `placed_hierarchy_is_valid`.
pub(crate) fn graph_hierarchy_is_valid(nodes: &[NodeSpec]) -> bool {
    hierarchy_pairs_are_valid(nodes.len(), |i| nodes[i].id, |i| nodes[i].parent_id)
}

/// Exact segment coverage, ownership, orthogonality, and layer checks.
///
/// Matches `decode_sor1`: `layer_count` is in `1..=16`, every net range stays
/// inside `segments`, no segment is covered twice, every covered segment has
/// `seg.net_id == net.net_id`, every segment is covered once, every segment is
/// orthogonal with a legal layer, every segment and via references an existing
/// `net_id`, and every via uses legal layers.
pub(crate) fn routed_geometry_error(
    nets: &[crate::RoutedNet],
    segments: &[crate::WireSegment],
    vias: &[crate::Via],
    layer_count: u8,
) -> Option<crate::RouteError> {
    if layer_count == 0 || layer_count > 16 {
        return Some(crate::RouteError::InvalidLayerCount);
    }
    let mut covered = vec![false; segments.len()];
    for net in nets {
        let Some(end) = net.seg_start.checked_add(net.seg_count) else {
            return Some(crate::RouteError::InvalidGeometry);
        };
        if (end as usize) > segments.len() {
            return Some(crate::RouteError::InvalidGeometry);
        }
        let start = net.seg_start as usize;
        let end = end as usize;
        for i in start..end {
            if covered[i] {
                return Some(crate::RouteError::InvalidGeometry);
            }
            covered[i] = true;
            if segments[i].net_id != net.net_id {
                return Some(crate::RouteError::InvalidGeometry);
            }
        }
    }
    if covered.iter().any(|&c| !c) {
        return Some(crate::RouteError::InvalidGeometry);
    }
    let net_ids: BTreeSet<u32> = nets.iter().map(|n| n.net_id).collect();
    for s in segments {
        if s.x0 != s.x1 && s.y0 != s.y1 {
            return Some(crate::RouteError::InvalidGeometry);
        }
        if s.layer >= layer_count {
            return Some(crate::RouteError::InvalidLayerCount);
        }
        if !net_ids.contains(&s.net_id) {
            return Some(crate::RouteError::InvalidGeometry);
        }
    }
    for v in vias {
        if v.from_layer >= layer_count || v.to_layer >= layer_count {
            return Some(crate::RouteError::InvalidLayerCount);
        }
        if !net_ids.contains(&v.net_id) {
            return Some(crate::RouteError::InvalidGeometry);
        }
    }
    None
}

fn port_attached_to_node(node: &crate::PlacedNode, port: &crate::PlacedPort) -> bool {
    if node.w == 0 || node.h == 0 {
        return false;
    }
    let (x0, y0, x1, y1) = crate::node_box(node);
    let off = i64::from(port.offset);
    let px = i64::from(port.x);
    let py = i64::from(port.y);
    match port.side {
        Side::North => px == x0 + off && py == y0 && off <= i64::from(node.w),
        Side::South => px == x0 + off && py == y1 && off <= i64::from(node.w),
        Side::West => px == x0 && py == y0 + off && off <= i64::from(node.h),
        Side::East => px == x1 && py == y0 + off && off <= i64::from(node.h),
    }
}

/// O(N + P) port ownership, uniqueness, side, and geometric attachment check.
/// Returns `(ok, offending_count)`.
fn ports_and_nets_agree(graph: &PortGraph, diagram: &RoutedDiagram) -> (bool, usize) {
    let mut bad = 0usize;
    let mut ok = true;

    let mut graph_port_ids = BTreeSet::new();
    for p in &graph.ports {
        if !graph_port_ids.insert(p.id) {
            ok = false;
            bad += 1;
        }
    }
    let mut diagram_port_ids = BTreeSet::new();
    for p in &diagram.ports {
        if !diagram_port_ids.insert(p.id) {
            ok = false;
            bad += 1;
        }
    }
    if diagram.ports.len() != graph.ports.len() {
        ok = false;
        bad += 1;
    }

    let mut diagram_ports: BTreeMap<u32, &crate::PlacedPort> = BTreeMap::new();
    for p in &diagram.ports {
        diagram_ports.entry(p.id).or_insert(p);
    }
    let mut diagram_nodes: BTreeMap<u32, &crate::PlacedNode> = BTreeMap::new();
    for n in &diagram.nodes {
        diagram_nodes.entry(n.id).or_insert(n);
    }

    for gp in &graph.ports {
        match diagram_ports.get(&gp.id) {
            Some(dp) if dp.node_id == gp.node_id && dp.side == gp.side => {
                if !diagram_nodes.contains_key(&gp.node_id) {
                    ok = false;
                    bad += 1;
                }
            }
            _ => {
                ok = false;
                bad += 1;
            }
        }
    }

    for p in &diagram.ports {
        let Some(node) = diagram_nodes.get(&p.node_id) else {
            ok = false;
            bad += 1;
            continue;
        };
        if !port_attached_to_node(node, p) {
            ok = false;
            bad += 1;
        }
    }

    (ok, bad)
}

/// Validate `graph.nets` and `diagram.nets`, then require exact membership agreement.
/// Returns `(ok, offending_count)`.
fn nets_agree(graph: &PortGraph, diagram: &RoutedDiagram) -> (bool, usize) {
    let mut bad = 0usize;
    let mut ok = true;

    let graph_port_ids: BTreeSet<u32> = graph.ports.iter().map(|p| p.id).collect();
    let diagram_port_ids: BTreeSet<u32> = diagram.ports.iter().map(|p| p.id).collect();

    let mut graph_net_ids = BTreeSet::new();
    let mut graph_all_net_ports = BTreeSet::new();
    for net in &graph.nets {
        if !graph_net_ids.insert(net.id) {
            ok = false;
            bad += 1;
        }
        if net.port_ids.len() < 2 {
            ok = false;
            bad += 1;
        }
        let mut seen = BTreeSet::new();
        for &pid in &net.port_ids {
            if !graph_port_ids.contains(&pid) {
                ok = false;
                bad += 1;
            }
            if !seen.insert(pid) {
                ok = false;
                bad += 1;
            }
            if !graph_all_net_ports.insert(pid) {
                ok = false;
                bad += 1;
            }
        }
    }

    let mut diagram_net_ids = BTreeSet::new();
    let mut diagram_all_net_ports = BTreeSet::new();
    let mut diagram_members: BTreeMap<u32, BTreeSet<u32>> = BTreeMap::new();
    for net in &diagram.nets {
        if !diagram_net_ids.insert(net.net_id) {
            ok = false;
            bad += 1;
        }
        if net.port_ids.len() < 2 {
            ok = false;
            bad += 1;
        }
        if net.layer >= diagram.layer_count {
            ok = false;
            bad += 1;
        }
        match net.seg_start.checked_add(net.seg_count) {
            Some(end) if (end as usize) <= diagram.segments.len() => {}
            _ => {
                ok = false;
                bad += 1;
            }
        }
        let mut seen = BTreeSet::new();
        for &pid in &net.port_ids {
            if !diagram_port_ids.contains(&pid) {
                ok = false;
                bad += 1;
            }
            if !seen.insert(pid) {
                ok = false;
                bad += 1;
            }
            if !diagram_all_net_ports.insert(pid) {
                ok = false;
                bad += 1;
            }
        }
        diagram_members.entry(net.net_id).or_insert(seen);
    }

    if diagram.nets.len() != graph.nets.len() {
        ok = false;
        bad += 1;
    }
    for net in &graph.nets {
        match diagram_members.get(&net.id) {
            Some(members) => {
                let expected: BTreeSet<u32> = net.port_ids.iter().copied().collect();
                if members != &expected {
                    ok = false;
                    bad += 1;
                }
            }
            None => {
                ok = false;
                bad += 1;
            }
        }
    }

    (ok, bad)
}

fn graph_diagram_parents_agree(graph: &PortGraph, diagram: &RoutedDiagram) -> bool {
    if diagram.nodes.len() != graph.nodes.len() {
        return false;
    }
    let mut graph_parents: BTreeMap<u32, u32> = BTreeMap::new();
    for node in &graph.nodes {
        if graph_parents.insert(node.id, node.parent_id).is_some() {
            return false;
        }
    }
    for node in &diagram.nodes {
        match graph_parents.get(&node.id) {
            Some(&parent_id) if parent_id == node.parent_id => {}
            _ => return false,
        }
    }
    true
}

/// Positive node sizes, and placed sizes at least as large as the original graph.
/// Returns `(ok, offending_count)`.
fn node_sizes_agree(graph: &PortGraph, diagram: &RoutedDiagram) -> (bool, usize) {
    let mut bad = 0usize;
    let mut specs: BTreeMap<u32, (u32, u32)> = BTreeMap::new();
    for spec in &graph.nodes {
        if spec.width == 0 || spec.height == 0 {
            bad += 1;
        }
        specs.entry(spec.id).or_insert((spec.width, spec.height));
    }
    for placed in &diagram.nodes {
        if placed.w == 0 || placed.h == 0 {
            bad += 1;
            continue;
        }
        if let Some(&(width, height)) = specs.get(&placed.id) {
            if placed.w < width || placed.h < height {
                bad += 1;
            }
        }
    }
    (bad == 0, bad)
}

fn is_parent_flags(parent_idx: &[Option<usize>], hierarchy_ok: bool) -> Vec<bool> {
    let mut is_parent = vec![false; parent_idx.len()];
    if !hierarchy_ok {
        return is_parent;
    }
    for p in parent_idx.iter().flatten() {
        is_parent[*p] = true;
    }
    is_parent
}

fn is_ancestor_idx(parent_idx: &[Option<usize>], mut node: usize, ancestor: usize) -> bool {
    let mut guard = 0usize;
    while let Some(p) = parent_idx[node] {
        if p == ancestor {
            return true;
        }
        node = p;
        guard += 1;
        if guard > parent_idx.len() {
            return false;
        }
    }
    false
}

fn node_aabb_fits_i32(n: &crate::PlacedNode) -> bool {
    let (x0, y0, x1, y1) = crate::node_box(n);
    let lo = i32::MIN as i64;
    let hi = i32::MAX as i64;
    x0 >= lo && x0 <= hi && y0 >= lo && y0 <= hi && x1 >= lo && x1 <= hi && y1 >= lo && y1 <= hi
}

fn child_inside_parent(parent: &crate::PlacedNode, child: &crate::PlacedNode) -> bool {
    let (px0, py0, px1, py1) = crate::node_box(parent);
    let (cx0, cy0, cx1, cy1) = crate::node_box(child);
    cx0 >= px0 && cy0 >= py0 && cx1 <= px1 && cy1 <= py1
}

fn aabb_overlap_nodes(a: &crate::PlacedNode, b: &crate::PlacedNode) -> bool {
    let (ax0, ay0, ax1, ay1) = crate::node_box(a);
    let (bx0, by0, bx1, by1) = crate::node_box(b);
    ax0 < bx1 && ax1 > bx0 && ay0 < by1 && ay1 > by0
}

fn count_node_overlaps_simd(diagram: &RoutedDiagram) -> usize {
    let n = diagram.nodes.len();
    let mut xs = Vec::with_capacity(n);
    let mut ys = Vec::with_capacity(n);
    let mut xe = Vec::with_capacity(n);
    let mut ye = Vec::with_capacity(n);
    for node in &diagram.nodes {
        let (x0, y0, x1, y1) = crate::node_box(node);
        xs.push(x0 as i32);
        ys.push(y0 as i32);
        xe.push(x1 as i32);
        ye.push(y1 as i32);
    }
    simd::count_aabb_overlaps(&xs, &ys, &xe, &ye)
}

fn count_node_overlaps(diagram: &RoutedDiagram, hierarchy_ok: bool) -> usize {
    let n = diagram.nodes.len();
    if n < 2 {
        return 0;
    }
    let hierarchical = diagram.nodes.iter().any(|node| node.parent_id != u32::MAX);
    let overflow = diagram.nodes.iter().any(|node| !node_aabb_fits_i32(node));
    if hierarchy_ok && !hierarchical && !overflow {
        return count_node_overlaps_simd(diagram);
    }
    let id_to_idx = node_id_index(&diagram.nodes);
    let parent_idx = parent_index_vec(&diagram.nodes, &id_to_idx);
    let mut overlaps = 0usize;
    if !hierarchy_ok {
        overlaps += 1;
    }
    for i in 0..n {
        for j in (i + 1)..n {
            let a = &diagram.nodes[i];
            let b = &diagram.nodes[j];
            let a_in_b = hierarchy_ok && is_ancestor_idx(&parent_idx, i, j);
            let b_in_a = hierarchy_ok && is_ancestor_idx(&parent_idx, j, i);
            if a_in_b || b_in_a {
                let (parent, child) = if a_in_b { (b, a) } else { (a, b) };
                if !child_inside_parent(parent, child) {
                    overlaps += 1;
                }
            } else if aabb_overlap_nodes(a, b) {
                overlaps += 1;
            }
        }
    }
    overlaps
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

fn count_wire_node_hits(diagram: &RoutedDiagram, hierarchy_ok: bool) -> usize {
    let id_to_idx = node_id_index(&diagram.nodes);
    let parent_idx = parent_index_vec(&diagram.nodes, &id_to_idx);
    let is_parent = is_parent_flags(&parent_idx, hierarchy_ok);
    let mut hits = 0usize;
    for s in &diagram.segments {
        for (i, n) in diagram.nodes.iter().enumerate() {
            // Parent containers are not solid. Child interiors still count.
            if is_parent[i] {
                continue;
            }
            if node_interior_hit(n, s.x0, s.y0, s.x1, s.y1) {
                hits += 1;
            }
        }
    }
    hits
}

/// Rebuild a `PortGraph` from decoded geometry and serialized net memberships.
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
        nets.push(NetSpec {
            id: net.net_id,
            port_ids: net.port_ids.clone(),
            kind: net.kind,
            preferred_layer: net.layer,
        });
    }
    PortGraph { nodes, ports, nets }
}

fn insert_endpoint(point_id: &mut BTreeMap<(i32, i32, u8), usize>, pt: (i32, i32, u8)) -> usize {
    if let Some(&id) = point_id.get(&pt) {
        id
    } else {
        let id = point_id.len();
        point_id.insert(pt, id);
        id
    }
}

/// Geometry Union-Find over segment endpoints and via endpoints only.
///
/// Crossing intersection points are never inserted. Same-layer perpendicular
/// crossings union the two segment endpoint ids directly.
fn build_geom_conn(
    segments: &[crate::WireSegment],
    vias: &[crate::Via],
) -> (BTreeMap<(i32, i32, u8), usize>, UnionFind) {
    let mut point_id: BTreeMap<(i32, i32, u8), usize> = BTreeMap::new();
    for s in segments {
        insert_endpoint(&mut point_id, (s.x0, s.y0, s.layer));
        insert_endpoint(&mut point_id, (s.x1, s.y1, s.layer));
    }
    for v in vias {
        insert_endpoint(&mut point_id, (v.x, v.y, v.from_layer));
        insert_endpoint(&mut point_id, (v.x, v.y, v.to_layer));
    }

    let mut uf = UnionFind::new(point_id.len());
    for s in segments {
        let a = point_id[&(s.x0, s.y0, s.layer)];
        let b = point_id[&(s.x1, s.y1, s.layer)];
        uf.union(a, b);
    }
    for v in vias {
        let a = point_id[&(v.x, v.y, v.from_layer)];
        let b = point_id[&(v.x, v.y, v.to_layer)];
        uf.union(a, b);
    }

    let mut pts_on_h: BTreeMap<(i32, u8), Vec<(i32, usize)>> = BTreeMap::new();
    let mut pts_on_v: BTreeMap<(i32, u8), Vec<(i32, usize)>> = BTreeMap::new();
    for (&(px, py, pl), &id) in &point_id {
        pts_on_h.entry((py, pl)).or_default().push((px, id));
        pts_on_v.entry((px, pl)).or_default().push((py, id));
    }
    for s in segments {
        let seg_pt = point_id[&(s.x0, s.y0, s.layer)];
        if s.y0 == s.y1 {
            let (x0, x1) = (s.x0.min(s.x1), s.x0.max(s.x1));
            if let Some(list) = pts_on_h.get(&(s.y0, s.layer)) {
                for &(px, id) in list {
                    if px >= x0 && px <= x1 {
                        uf.union(seg_pt, id);
                    }
                }
            }
        } else if s.x0 == s.x1 {
            let (y0, y1) = (s.y0.min(s.y1), s.y0.max(s.y1));
            if let Some(list) = pts_on_v.get(&(s.x0, s.layer)) {
                for &(py, id) in list {
                    if py >= y0 && py <= y1 {
                        uf.union(seg_pt, id);
                    }
                }
            }
        }
    }

    let mut horiz: Vec<(i32, i32, i32, u8, usize)> = Vec::new();
    let mut vert: Vec<(i32, i32, i32, u8, usize)> = Vec::new();
    for s in segments {
        if s.y0 == s.y1 && s.x0 != s.x1 {
            let (hx0, hx1) = (s.x0.min(s.x1), s.x0.max(s.x1));
            horiz.push((hx0, hx1, s.y0, s.layer, point_id[&(s.x0, s.y0, s.layer)]));
        } else if s.x0 == s.x1 && s.y0 != s.y1 {
            let (vy0, vy1) = (s.y0.min(s.y1), s.y0.max(s.y1));
            vert.push((vy0, vy1, s.x0, s.layer, point_id[&(s.x0, s.y0, s.layer)]));
        }
    }
    for &(hx0, hx1, hy, h_layer, h_ep_id) in &horiz {
        for &(vy0, vy1, vx, v_layer, v_ep_id) in &vert {
            if h_layer == v_layer && vx >= hx0 && vx <= hx1 && hy >= vy0 && hy <= vy1 {
                uf.union(h_ep_id, v_ep_id);
            }
        }
    }

    (point_id, uf)
}

fn net_owned_geometry(
    diagram: &RoutedDiagram,
    net_id: u32,
    segs_by_net: &BTreeMap<u32, Vec<usize>>,
    vias_by_net: &BTreeMap<u32, Vec<usize>>,
) -> (Vec<crate::WireSegment>, Vec<crate::Via>) {
    let mut segs = Vec::new();
    if let Some(list) = segs_by_net.get(&net_id) {
        segs.extend(list.iter().map(|&i| diagram.segments[i]));
    }
    let mut vias = Vec::new();
    if let Some(list) = vias_by_net.get(&net_id) {
        vias.extend(list.iter().map(|&i| diagram.vias[i]));
    }
    (segs, vias)
}

/// Connectivity of one net using only segments and vias that declare `net_id`.
fn own_net_missing(
    diagram: &RoutedDiagram,
    net_id: u32,
    port_ids: &[u32],
    port_xy: &BTreeMap<u32, (i32, i32)>,
    segs_by_net: &BTreeMap<u32, Vec<usize>>,
    vias_by_net: &BTreeMap<u32, Vec<usize>>,
) -> usize {
    let (segs, vias) = net_owned_geometry(diagram, net_id, segs_by_net, vias_by_net);
    let (point_id, mut uf) = build_geom_conn(&segs, &vias);
    own_port_missing(
        diagram.layer_count,
        port_ids,
        port_xy,
        &segs,
        &vias,
        &point_id,
        &mut uf,
    )
}

fn segment_covers_xy(s: &crate::WireSegment, x: i32, y: i32) -> bool {
    if s.y0 == s.y1 {
        s.y0 == y && x >= s.x0.min(s.x1) && x <= s.x0.max(s.x1)
    } else if s.x0 == s.x1 {
        s.x0 == x && y >= s.y0.min(s.y1) && y <= s.y0.max(s.y1)
    } else {
        false
    }
}

fn owned_layer_root(
    segs: &[crate::WireSegment],
    vias: &[crate::Via],
    point_id: &BTreeMap<(i32, i32, u8), usize>,
    uf: &mut UnionFind,
    pt: (i32, i32, u8),
) -> Option<usize> {
    let (x, y, layer) = pt;
    let mut touches = false;
    let mut interior_root = None;
    for s in segs {
        if s.layer == layer && segment_covers_xy(s, x, y) {
            touches = true;
            if interior_root.is_none() {
                interior_root = point_id.get(&(s.x0, s.y0, s.layer)).copied();
            }
        }
    }
    if !touches {
        for v in vias {
            if v.x == x && v.y == y && (v.from_layer == layer || v.to_layer == layer) {
                touches = true;
                break;
            }
        }
    }
    if !touches {
        return None;
    }
    if let Some(&id) = point_id.get(&pt) {
        return Some(uf.find(id));
    }
    interior_root.map(|id| uf.find(id))
}

/// Roots of every layer on which this net's own wires or vias touch `(x, y)`.
fn owned_port_roots(
    layer_count: u8,
    segs: &[crate::WireSegment],
    vias: &[crate::Via],
    point_id: &BTreeMap<(i32, i32, u8), usize>,
    uf: &mut UnionFind,
    x: i32,
    y: i32,
) -> BTreeSet<usize> {
    let mut roots = BTreeSet::new();
    for layer in 0..layer_count {
        if let Some(root) = owned_layer_root(segs, vias, point_id, uf, (x, y, layer)) {
            roots.insert(root);
        }
    }
    roots
}

fn collect_port_root_sets(
    layer_count: u8,
    port_ids: &[u32],
    port_xy: &BTreeMap<u32, (i32, i32)>,
    segs: &[crate::WireSegment],
    vias: &[crate::Via],
    point_id: &BTreeMap<(i32, i32, u8), usize>,
    uf: &mut UnionFind,
) -> (Vec<BTreeSet<usize>>, usize) {
    let mut port_roots = Vec::with_capacity(port_ids.len());
    let mut missing_ports = 0usize;
    for &pid in port_ids {
        let Some(&(px, py)) = port_xy.get(&pid) else {
            missing_ports += 1;
            port_roots.push(BTreeSet::new());
            continue;
        };
        let roots = owned_port_roots(layer_count, segs, vias, point_id, uf, px, py);
        if roots.is_empty() {
            missing_ports += 1;
        }
        port_roots.push(roots);
    }
    (port_roots, missing_ports)
}

/// Ports that share any touched root belong to one connected component.
fn missing_links_from_port_roots(port_roots: &[BTreeSet<usize>], missing_ports: usize) -> usize {
    let n = port_roots.len();
    let mut uf = UnionFind::new(n);
    let mut root_ports: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, roots) in port_roots.iter().enumerate() {
        for &root in roots {
            root_ports.entry(root).or_default().push(i);
        }
    }
    for ports in root_ports.values() {
        for pair in ports.windows(2) {
            uf.union(pair[0], pair[1]);
        }
    }
    let mut components = BTreeSet::new();
    for (i, roots) in port_roots.iter().enumerate() {
        if !roots.is_empty() {
            components.insert(uf.find(i));
        }
    }
    (components.len() + missing_ports).saturating_sub(1)
}

fn own_port_missing(
    layer_count: u8,
    port_ids: &[u32],
    port_xy: &BTreeMap<u32, (i32, i32)>,
    segs: &[crate::WireSegment],
    vias: &[crate::Via],
    point_id: &BTreeMap<(i32, i32, u8), usize>,
    uf: &mut UnionFind,
) -> usize {
    let (port_roots, missing_ports) =
        collect_port_root_sets(layer_count, port_ids, port_xy, segs, vias, point_id, uf);
    missing_links_from_port_roots(&port_roots, missing_ports)
}

fn shared_port_membership_count<'a, I>(nets: I) -> usize
where
    I: IntoIterator<Item = (u32, &'a [u32])>,
{
    let mut owners: BTreeMap<u32, BTreeSet<u32>> = BTreeMap::new();
    for (net_id, port_ids) in nets {
        for &pid in port_ids {
            owners.entry(pid).or_default().insert(net_id);
        }
    }
    owners.values().filter(|nets| nets.len() > 1).count()
}

/// Verify a decoded diagram against serialized expected net memberships.
pub fn verify_routed_diagram(diagram: &RoutedDiagram) -> CertificateReport {
    let graph = reconstruct_graph(diagram);
    verify_connectivity(&graph, diagram)
}

/// Verify all certificate invariants strictly from emitted geometry.
pub fn verify_connectivity(graph: &PortGraph, diagram: &RoutedDiagram) -> CertificateReport {
    let (sizes_ok, bad_sizes) = node_sizes_agree(graph, diagram);
    let hierarchy_ok = graph_hierarchy_is_valid(&graph.nodes)
        && placed_hierarchy_is_valid(&diagram.nodes)
        && graph_diagram_parents_agree(graph, diagram);
    let (ports_ok, bad_ports) = ports_and_nets_agree(graph, diagram);
    let (mut nets_ok, mut bad_nets) = nets_agree(graph, diagram);
    if routed_geometry_error(
        &diagram.nets,
        &diagram.segments,
        &diagram.vias,
        diagram.layer_count,
    )
    .is_some()
    {
        nets_ok = false;
        bad_nets += 1;
    }
    let mut node_overlaps = count_node_overlaps(diagram, hierarchy_ok);
    if !hierarchy_ok && diagram.nodes.len() < 2 {
        node_overlaps = node_overlaps.saturating_add(1);
    }
    if bad_sizes > 0 {
        node_overlaps = node_overlaps.saturating_add(bad_sizes);
    }
    let illegal_shared = count_illegal_shared(diagram);
    let wire_node_hits = count_wire_node_hits(diagram, hierarchy_ok);

    let (point_id, mut uf) = build_geom_conn(&diagram.segments, &diagram.vias);

    let mut segs_by_net: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (i, s) in diagram.segments.iter().enumerate() {
        segs_by_net.entry(s.net_id).or_default().push(i);
    }
    let mut vias_by_net: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (i, v) in diagram.vias.iter().enumerate() {
        vias_by_net.entry(v.net_id).or_default().push(i);
    }

    let mut dangling_stubs = bad_ports;
    let port_xy: BTreeMap<u32, (i32, i32)> =
        diagram.ports.iter().map(|p| (p.id, (p.x, p.y))).collect();
    let shared_ports = shared_port_membership_count(
        graph
            .nets
            .iter()
            .map(|net| (net.id, net.port_ids.as_slice())),
    )
    .max(shared_port_membership_count(
        diagram
            .nets
            .iter()
            .map(|net| (net.net_id, net.port_ids.as_slice())),
    ));
    if shared_ports > 0 {
        nets_ok = false;
    }

    let mut missing_links = bad_nets;
    let mut unintended_shorts = shared_ports;
    let mut root_owner: BTreeMap<usize, u32> = BTreeMap::new();
    for net in &graph.nets {
        if net.port_ids.len() < 2 {
            continue;
        }
        let (segs, vias) = net_owned_geometry(diagram, net.id, &segs_by_net, &vias_by_net);
        let (port_root_sets, missing_ports) = collect_port_root_sets(
            diagram.layer_count,
            &net.port_ids,
            &port_xy,
            &segs,
            &vias,
            &point_id,
            &mut uf,
        );
        dangling_stubs += missing_ports;
        let global_missing = missing_links_from_port_roots(&port_root_sets, missing_ports);
        let own_missing = own_net_missing(
            diagram,
            net.id,
            &net.port_ids,
            &port_xy,
            &segs_by_net,
            &vias_by_net,
        );
        missing_links += global_missing.max(own_missing);

        // Claim every distinct global component touched by this net's own
        // segments and vias. Port coordinates are not a layer-blind claim.
        let mut net_roots_seen: BTreeSet<usize> = BTreeSet::new();
        if let Some(list) = segs_by_net.get(&net.id) {
            for &i in list {
                let s = &diagram.segments[i];
                if let Some(&id) = point_id.get(&(s.x0, s.y0, s.layer)) {
                    net_roots_seen.insert(uf.find(id));
                }
                if let Some(&id) = point_id.get(&(s.x1, s.y1, s.layer)) {
                    net_roots_seen.insert(uf.find(id));
                }
            }
        }
        if let Some(list) = vias_by_net.get(&net.id) {
            for &i in list {
                let v = &diagram.vias[i];
                if let Some(&id) = point_id.get(&(v.x, v.y, v.from_layer)) {
                    net_roots_seen.insert(uf.find(id));
                }
                if let Some(&id) = point_id.get(&(v.x, v.y, v.to_layer)) {
                    net_roots_seen.insert(uf.find(id));
                }
            }
        }
        for r in net_roots_seen {
            if let Some(&prev_net) = root_owner.get(&r) {
                if prev_net != net.id {
                    unintended_shorts += 1;
                }
            } else {
                root_owner.insert(r, net.id);
            }
        }
    }

    let certified = hierarchy_ok
        && sizes_ok
        && ports_ok
        && nets_ok
        && missing_links == 0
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

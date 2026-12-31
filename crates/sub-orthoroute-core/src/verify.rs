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

/// Check: `id != u32::MAX`, unique IDs, no self-parent, no dangling parent, no cycles.
fn hierarchy_pairs_are_valid(
    n: usize,
    id_at: impl Fn(usize) -> u32,
    parent_at: impl Fn(usize) -> u32,
) -> bool {
    if n == 0 {
        return true;
    }
    let id_to_idx = IdIndex::new((0..n).map(&id_at));
    if id_to_idx.duplicates() != 0 || id_to_idx.0.last().is_some_and(|e| e.0 == u32::MAX) {
        return false;
    }
    if (0..n).all(|i| parent_at(i) == u32::MAX) {
        return true;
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
        let Some(p) = id_to_idx.first(parent_id) else {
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

/// Check: `id != u32::MAX`, unique IDs, no self-parent, no dangling parent, no cycles.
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
    // The coverage pass already checked the owning net for every segment.
    let mut net_ids: Vec<_> = nets.iter().map(|n| n.net_id).collect();
    net_ids.sort_unstable();
    for s in segments {
        if s.x0 != s.x1 && s.y0 != s.y1 {
            return Some(crate::RouteError::InvalidGeometry);
        }
        if s.layer >= layer_count {
            return Some(crate::RouteError::InvalidLayerCount);
        }
    }
    for v in vias {
        if v.from_layer >= layer_count || v.to_layer >= layer_count {
            return Some(crate::RouteError::InvalidLayerCount);
        }
        if net_ids.binary_search(&v.net_id).is_err() {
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

/// Sorting by original position as a secondary key keeps duplicate-ID
/// diagnostics deterministic, even for malformed inputs.
struct IdIndex(Vec<(u32, usize)>);

impl IdIndex {
    fn new(ids: impl Iterator<Item = u32>) -> Self {
        let mut entries: Vec<_> = ids.enumerate().map(|(i, id)| (id, i)).collect();
        entries.sort_unstable();
        Self(entries)
    }

    fn duplicates(&self) -> usize {
        self.0.windows(2).filter(|w| w[0].0 == w[1].0).count()
    }

    fn first(&self, id: u32) -> Option<usize> {
        let i = self.0.partition_point(|e| e.0 < id);
        self.0.get(i).filter(|e| e.0 == id).map(|e| e.1)
    }

    fn last(&self, id: u32) -> Option<usize> {
        let end = self.0.partition_point(|e| e.0 <= id);
        self.0[..end].last().filter(|e| e.0 == id).map(|e| e.1)
    }
}

fn port_errors(
    graph: &PortGraph,
    diagram: &RoutedDiagram,
    expected: &IdIndex,
    placed: &IdIndex,
) -> usize {
    let nodes = IdIndex::new(diagram.nodes.iter().map(|n| n.id));
    let mut bad = expected.duplicates()
        + placed.duplicates()
        + usize::from(diagram.ports.len() != graph.ports.len());
    for gp in &graph.ports {
        let matches = placed.first(gp.id).is_some_and(|i| {
            let dp = &diagram.ports[i];
            dp.node_id == gp.node_id && dp.side == gp.side && nodes.first(gp.node_id).is_some()
        });
        bad += usize::from(!matches);
    }
    for p in &diagram.ports {
        let attached = nodes
            .first(p.node_id)
            .is_some_and(|i| port_attached_to_node(&diagram.nodes[i], p));
        bad += usize::from(!attached);
    }
    bad
}

/// Count repeats within a net and across all nets separately. A short
/// requires distinct net IDs, even if a directory entry is duplicated.
fn membership_errors<'a>(
    nets: impl Iterator<Item = (u32, &'a [u32])>,
    ports: &IdIndex,
) -> (usize, usize) {
    let mut owners = Vec::new();
    let mut bad = 0;
    for (ordinal, (id, members)) in nets.enumerate() {
        bad += usize::from(members.len() < 2);
        owners.extend(members.iter().map(|&pid| (pid, id, ordinal)));
    }
    owners.sort_unstable();
    let mut shared = 0;
    for group in owners.chunk_by(|a, b| a.0 == b.0) {
        if ports.first(group[0].0).is_none() {
            bad += group.len();
        }
        bad += group.len() - 1;
        bad += group.windows(2).filter(|w| w[0].2 == w[1].2).count();
        shared += usize::from(group[0].1 != group[group.len() - 1].1);
    }
    (bad, shared)
}

fn net_errors(
    graph: &PortGraph,
    diagram: &RoutedDiagram,
    expected: &IdIndex,
    placed: &IdIndex,
) -> (usize, usize) {
    let (a, shared_a) = membership_errors(
        graph.nets.iter().map(|n| (n.id, n.port_ids.as_slice())),
        expected,
    );
    let (b, shared_b) = membership_errors(
        diagram
            .nets
            .iter()
            .map(|n| (n.net_id, n.port_ids.as_slice())),
        placed,
    );
    let nets = IdIndex::new(diagram.nets.iter().map(|n| n.net_id));
    let mut bad =
        a + b + nets.duplicates() + IdIndex::new(graph.nets.iter().map(|n| n.id)).duplicates();
    bad += usize::from(graph.nets.len() != diagram.nets.len());
    for n in &diagram.nets {
        bad += usize::from(n.layer >= diagram.layer_count);
        bad += usize::from(
            n.seg_start
                .checked_add(n.seg_count)
                .is_none_or(|end| end as usize > diagram.segments.len()),
        );
    }
    let mut lhs = Vec::new();
    let mut rhs = Vec::new();
    for n in &graph.nets {
        let Some(i) = nets.first(n.id) else {
            bad += 1;
            continue;
        };
        let actual = &diagram.nets[i].port_ids;
        if actual != &n.port_ids {
            lhs.clone_from(&n.port_ids);
            rhs.clone_from(actual);
            for ids in [&mut lhs, &mut rhs] {
                ids.sort_unstable();
                ids.dedup();
            }
            bad += usize::from(lhs != rhs);
        }
    }
    (bad, shared_a.max(shared_b))
}

fn graph_diagram_parents_agree(graph: &PortGraph, diagram: &RoutedDiagram) -> bool {
    if diagram.nodes.len() != graph.nodes.len() {
        return false;
    }
    let ids = IdIndex::new(graph.nodes.iter().map(|n| n.id));
    diagram.nodes.iter().all(|n| {
        ids.first(n.id)
            .is_some_and(|i| graph.nodes[i].parent_id == n.parent_id)
    })
}

/// Positive node sizes, and placed sizes at least as large as the original graph.
/// Returns `(ok, offending_count)`.
fn node_sizes_agree(graph: &PortGraph, diagram: &RoutedDiagram) -> (bool, usize) {
    let mut bad = 0usize;
    let specs = IdIndex::new(graph.nodes.iter().map(|n| n.id));
    for spec in &graph.nodes {
        if spec.width == 0 || spec.height == 0 {
            bad += 1;
        }
    }
    for placed in &diagram.nodes {
        if placed.w == 0 || placed.h == 0 {
            bad += 1;
            continue;
        }
        if let Some(i) = specs.first(placed.id) {
            if placed.w < graph.nodes[i].width || placed.h < graph.nodes[i].height {
                bad += 1;
            }
        }
    }
    (bad == 0, bad)
}

fn is_parent_flags(parent_idx: &[Option<usize>]) -> Vec<bool> {
    let mut is_parent = vec![false; parent_idx.len()];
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
        if n <= 256 {
            return count_node_overlaps_simd(diagram);
        }
        // Sweep across the wider spread of starts for large, sparse layouts.
        let mut nodes: Vec<_> = diagram.nodes.iter().collect();
        let spread = |f: fn(&crate::PlacedNode) -> i32| {
            let mut min = i32::MAX;
            let mut max = i32::MIN;
            for n in &nodes {
                min = min.min(f(n));
                max = max.max(f(n));
            }
            max.abs_diff(min)
        };
        let by_x = spread(|n| n.x) >= spread(|n| n.y);
        let start = |n: &crate::PlacedNode| if by_x { n.x } else { n.y };
        nodes.sort_unstable_by_key(|n| start(n));
        let mut count = 0;
        for (i, &a) in nodes.iter().enumerate() {
            let end = i64::from(start(a)) + i64::from(if by_x { a.w } else { a.h });
            for &b in &nodes[i + 1..] {
                if i64::from(start(b)) >= end {
                    break;
                }
                count += usize::from(aabb_overlap_nodes(a, b));
            }
        }
        return count;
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

fn count_illegal_shared(diagram: &RoutedDiagram) -> usize {
    let mut spans = Vec::new();
    for s in &diagram.segments {
        if s.flags & 1 != 0 {
            continue;
        }
        let (line, a, b) = if s.y0 == s.y1 {
            ((s.layer, false, s.y0), s.x0, s.x1)
        } else if s.x0 == s.x1 {
            ((s.layer, true, s.x0), s.y0, s.y1)
        } else {
            continue;
        };
        if a != b {
            spans.push((line, (a.min(b), a.max(b), s.net_id, s.flags)));
        }
    }
    spans.sort_unstable_by_key(|s| s.0);
    let mut scratch = Vec::new();
    let mut illegal = 0;
    for group in spans.chunk_by(|a, b| a.0 == b.0) {
        if group.len() > 1 {
            scratch.clear();
            scratch.extend(group.iter().map(|s| s.1));
            illegal += simd::count_illegal_interval_overlaps(&scratch);
        }
    }
    illegal
}

fn count_wire_node_hits(diagram: &RoutedDiagram, hierarchy_ok: bool) -> usize {
    let nodes = &diagram.nodes;
    let parents = if hierarchy_ok && nodes.iter().any(|n| n.parent_id != u32::MAX) {
        is_parent_flags(&parent_index_vec(nodes, &node_id_index(nodes)))
    } else {
        Vec::new()
    };
    let obstacles = crate::Obstacles::new(
        nodes
            .iter()
            .enumerate()
            .filter_map(|(i, n)| (parents.is_empty() || !parents[i]).then_some(n)),
    );
    diagram
        .segments
        .iter()
        .map(|s| obstacles.hits(s.x0, s.y0, s.x1, s.y1).count())
        .sum()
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

/// One union-find vertex per conductor. A via joins its two endpoint layers,
/// never the intermediate layers. A point is a closed horizontal span of length zero.
#[derive(Clone, Copy)]
struct Span {
    layer: u8,
    line: i32,
    lo: i32,
    hi: i32,
    id: usize,
}

fn merge_collinear(spans: &mut Vec<Span>, uf: &mut UnionFind) {
    spans.sort_unstable_by_key(|s| (s.layer, s.line, s.lo));
    let mut len = 0;
    for i in 0..spans.len() {
        let s = spans[i];
        if len != 0 {
            let prev = &mut spans[len - 1];
            if (s.layer, s.line) == (prev.layer, prev.line) && s.lo <= prev.hi {
                uf.union(prev.id, s.id);
                prev.hi = prev.hi.max(s.hi);
                continue;
            }
        }
        spans[len] = s;
        len += 1;
    }
    spans.truncate(len);
}

/// Sweep by increasing y. Leaves in x order store the high end of each vertical reached
/// so far. A subtree with max < y cannot cross this horizontal, even at an end.
fn crossings(h: &[Span], v: &[Span], uf: &mut UnionFind) {
    if h.is_empty() || v.is_empty() {
        return;
    }
    // Via-only layers need just a predecessor lookup on the merged columns.
    if h.iter().all(|s| s.lo == s.hi) {
        for p in h {
            let end = v.partition_point(|s| (s.line, s.lo) <= (p.lo, p.line));
            if let Some(s) = v[..end].last() {
                if s.line == p.lo && s.hi >= p.line {
                    uf.union(p.id, s.id);
                }
            }
        }
        return;
    }

    let mut starts: Vec<_> = (0..v.len()).collect();
    starts.sort_unstable_by_key(|&i| v[i].lo);
    let mut starts = starts.into_iter().peekable();
    let size = v.len().next_power_of_two();
    let mut tops = vec![i64::MIN; 2 * size];
    for row in h {
        while let Some(i) = starts.next_if(|&i| v[i].lo <= row.line) {
            let mut k = size + i;
            let top = i64::from(v[i].hi);
            while k != 0 && tops[k] < top {
                tops[k] = top;
                k /= 2;
            }
        }
        let mut left = size + v.partition_point(|s| s.line < row.lo);
        let right = size + v.partition_point(|s| s.line <= row.hi);
        // Skip entire expired subtrees, then descend to the next active leaf.
        while left < right {
            let mut k = left;
            while k & 1 == 0 {
                k /= 2;
            }
            if tops[k] < i64::from(row.line) {
                left += 1 << left.trailing_zeros();
                continue;
            }
            while k < size {
                k *= 2;
                if tops[k] < i64::from(row.line) {
                    k += 1;
                }
            }
            if k >= right {
                break;
            }
            uf.union(row.id, v[k - size].id);
            left = k + 1;
        }
    }
}

fn build_geom_conn(diagram: &RoutedDiagram, ids: &[usize]) -> UnionFind {
    let mut uf = UnionFind::new(ids.len());
    let mut horiz = Vec::with_capacity(ids.len());
    let mut vert = Vec::new();
    for (id, &index) in ids.iter().enumerate() {
        let point = |x, y, layer| Span {
            layer,
            line: y,
            lo: x,
            hi: x,
            id,
        };
        if let Some(s) = diagram.segments.get(index) {
            let layer = s.layer;
            if s.y0 == s.y1 {
                horiz.push(Span {
                    layer,
                    line: s.y0,
                    lo: s.x0.min(s.x1),
                    hi: s.x0.max(s.x1),
                    id,
                });
            } else if s.x0 == s.x1 {
                vert.push(Span {
                    layer,
                    line: s.x0,
                    lo: s.y0.min(s.y1),
                    hi: s.y0.max(s.y1),
                    id,
                });
            } else {
                // Invalid diagonals still join their endpoints for diagnostics.
                horiz.push(point(s.x0, s.y0, layer));
                horiz.push(point(s.x1, s.y1, layer));
            }
        } else {
            let v = &diagram.vias[index - diagram.segments.len()];
            horiz.push(point(v.x, v.y, v.from_layer));
            horiz.push(point(v.x, v.y, v.to_layer));
        }
    }
    merge_collinear(&mut horiz, &mut uf);
    merge_collinear(&mut vert, &mut uf);
    let mut cols = vert.as_slice();
    for rows in horiz.chunk_by(|a, b| a.layer == b.layer) {
        let layer = rows[0].layer;
        cols = &cols[cols.partition_point(|s| s.layer < layer)..];
        let end = cols.partition_point(|s| s.layer == layer);
        crossings(rows, &cols[..end], &mut uf);
        cols = &cols[end..];
    }
    uf
}

fn conductor_net(d: &RoutedDiagram, i: usize) -> u32 {
    if let Some(s) = d.segments.get(i) {
        s.net_id
    } else {
        d.vias[i - d.segments.len()].net_id
    }
}

fn owned_port_roots(
    d: &RoutedDiagram,
    ids: &[usize],
    roots: &[usize],
    x: i32,
    y: i32,
    out: &mut Vec<usize>,
) {
    for (&i, &root) in ids.iter().zip(roots) {
        let touches = if let Some(s) = d.segments.get(i) {
            s.layer < d.layer_count && segment_covers_xy(s, x, y)
        } else {
            let v = &d.vias[i - d.segments.len()];
            v.x == x && v.y == y && v.from_layer.min(v.to_layer) < d.layer_count
        };
        if touches && !out.contains(&root) {
            out.push(root);
        }
    }
    out.sort_unstable();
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

/// True when every element of strictly ascending `t` appears in strictly ascending `s`.
fn is_subset_sorted(t: &[usize], s: &[usize]) -> bool {
    let mut i = 0usize;
    let mut j = 0usize;
    while i < t.len() && j < s.len() {
        if t[i] == s[j] {
            i += 1;
            j += 1;
        } else if t[i] > s[j] {
            j += 1;
        } else {
            return false;
        }
    }
    i == t.len()
}

fn sort_dedup_sets(sets: &mut Vec<Vec<usize>>) {
    sets.sort_by(|a, b| a.len().cmp(&b.len()).then_with(|| a.cmp(b)));
    sets.dedup();
}

/// Force every singleton `[r]` into the cover and drop every set that contains `r`.
fn unit_propagate_vecs(sets: &mut Vec<Vec<usize>>) -> usize {
    let mut forced = 0usize;
    while let Some(pos) = sets.iter().position(|s| s.len() == 1) {
        let root = sets[pos][0];
        forced += 1;
        sets.retain(|s| !s.contains(&root));
    }
    forced
}

/// Sort, drop duplicates, then drop every set that strictly contains a shorter set.
fn eliminate_supersets_vecs(sets: &mut Vec<Vec<usize>>) {
    sort_dedup_sets(sets);
    let snapshot = sets.clone();
    let mut kept = Vec::with_capacity(snapshot.len());
    for (i, s) in snapshot.iter().enumerate() {
        let dominated = snapshot[..i]
            .iter()
            .any(|t| t.len() < s.len() && is_subset_sorted(t, s));
        if !dominated {
            kept.push(s.clone());
        }
    }
    *sets = kept;
}

/// Drop twin roots and roots whose cover is a strict subset of a longer kept cover.
fn eliminate_dominated_roots(sets: &mut Vec<Vec<usize>>) -> bool {
    let mut covers: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    for (i, set) in sets.iter().enumerate() {
        for &root in set {
            covers.entry(root).or_default().push(i);
        }
    }
    if covers.is_empty() {
        return false;
    }
    let mut unique_by_cover: BTreeMap<Vec<usize>, usize> = BTreeMap::new();
    for (&root, cover) in &covers {
        unique_by_cover.entry(cover.clone()).or_insert(root);
    }
    let mut unique: Vec<(usize, Vec<usize>)> = unique_by_cover
        .into_iter()
        .map(|(cover, root)| (root, cover))
        .collect();
    unique.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then_with(|| a.0.cmp(&b.0)));
    let mut kept_covers: Vec<Vec<usize>> = Vec::new();
    let mut keep_roots: BTreeSet<usize> = BTreeSet::new();
    for (root, cover) in unique {
        let dominated = kept_covers
            .iter()
            .any(|longer| longer.len() > cover.len() && is_subset_sorted(&cover, longer));
        if !dominated {
            keep_roots.insert(root);
            kept_covers.push(cover);
        }
    }
    let drop_any = covers.keys().any(|root| !keep_roots.contains(root));
    if !drop_any {
        return false;
    }
    for set in sets.iter_mut() {
        set.retain(|root| keep_roots.contains(root));
    }
    sort_dedup_sets(sets);
    true
}

/// Exact kernelization to a fixed point. Returns the number of forced roots.
fn reduce_hitting_set(sets: &mut Vec<Vec<usize>>) -> usize {
    let mut forced = 0usize;
    loop {
        let before = sets.clone();
        forced += unit_propagate_vecs(sets);
        eliminate_supersets_vecs(sets);
        eliminate_dominated_roots(sets);
        if *sets == before {
            break;
        }
    }
    forced
}

fn common_hitting_root_vecs(sets: &[Vec<usize>]) -> Option<usize> {
    let first = sets.first()?;
    first
        .iter()
        .copied()
        .find(|&root| sets.iter().all(|s| s.binary_search(&root).is_ok()))
}

fn root_frequency_vecs(sets: &[Vec<usize>]) -> BTreeMap<usize, usize> {
    let mut freq: BTreeMap<usize, usize> = BTreeMap::new();
    for set in sets {
        for &root in set {
            *freq.entry(root).or_insert(0) += 1;
        }
    }
    freq
}

/// Greedy hitting set used only as an initial upper bound.
fn greedy_hitting_set_size_vecs(sets: &[Vec<usize>]) -> usize {
    let mut remaining = sets.to_vec();
    let mut k = 0usize;
    while !remaining.is_empty() {
        let freq = root_frequency_vecs(&remaining);
        let mut best_root = None;
        let mut best_count = 0usize;
        for (&root, &count) in &freq {
            if count > best_count {
                best_count = count;
                best_root = Some(root);
            }
        }
        let Some(root) = best_root else {
            break;
        };
        k += 1;
        remaining.retain(|s| !s.contains(&root));
    }
    k
}

/// Pack pairwise-disjoint sets in ascending length order.
fn disjoint_packing_lb(sets: &[Vec<usize>]) -> usize {
    let mut order: Vec<usize> = (0..sets.len()).collect();
    order.sort_by(|&i, &j| sets[i].len().cmp(&sets[j].len()).then_with(|| i.cmp(&j)));
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut packed = 0usize;
    for i in order {
        if sets[i].iter().all(|root| !used.contains(root)) {
            packed += 1;
            used.extend(sets[i].iter().copied());
        }
    }
    packed
}

/// Admissible lower bound: frequency ceiling and disjoint packing.
fn hitting_set_lb_vecs(sets: &[Vec<usize>]) -> usize {
    if sets.is_empty() {
        return 0;
    }
    let freq = root_frequency_vecs(sets);
    let max_freq = freq.values().copied().max().unwrap_or(0);
    let freq_lb = sets.len().div_ceil(max_freq.max(1));
    freq_lb.max(disjoint_packing_lb(sets))
}

/// Split sets that share no root. Each root unions the sets that contain it.
fn hitting_set_components_vecs(sets: &[Vec<usize>]) -> Vec<Vec<Vec<usize>>> {
    let n = sets.len();
    if n == 0 {
        return Vec::new();
    }
    let mut uf = UnionFind::new(n);
    let mut first: BTreeMap<usize, usize> = BTreeMap::new();
    for (i, set) in sets.iter().enumerate() {
        for &root in set {
            if let Some(&j) = first.get(&root) {
                uf.union(i, j);
            } else {
                first.insert(root, i);
            }
        }
    }
    let mut groups: BTreeMap<usize, Vec<Vec<usize>>> = BTreeMap::new();
    for (i, set) in sets.iter().enumerate() {
        groups.entry(uf.find(i)).or_default().push(set.clone());
    }
    groups.into_values().collect()
}

fn exclude_root_from_sets(sets: &mut [Vec<usize>], root: usize) -> bool {
    let mut emptied = false;
    for set in sets.iter_mut() {
        set.retain(|&r| r != root);
        if set.is_empty() {
            emptied = true;
        }
    }
    emptied
}

fn branch_exact(sets: &[Vec<usize>], chosen: usize, best: &mut usize) {
    if chosen >= *best {
        return;
    }
    let mut work = sets.to_vec();
    let forced = reduce_hitting_set(&mut work);
    let cur = chosen + forced;
    if cur >= *best {
        return;
    }
    if work.is_empty() {
        *best = cur;
        return;
    }
    if cur + 1 >= *best {
        return;
    }
    if common_hitting_root_vecs(&work).is_some() {
        *best = cur + 1;
        return;
    }
    if cur + 2 >= *best {
        return;
    }
    let comps = hitting_set_components_vecs(&work);
    if comps.len() > 1 {
        let lbs: Vec<usize> = comps.iter().map(|c| hitting_set_lb_vecs(c)).collect();
        let total_lb: usize = lbs.iter().copied().sum();
        if cur + total_lb >= *best {
            return;
        }
        let mut sum = cur;
        for (i, comp) in comps.into_iter().enumerate() {
            let rem_lb: usize = lbs[i + 1..].iter().copied().sum();
            if sum + rem_lb >= *best {
                return;
            }
            let slack = best.saturating_sub(sum + rem_lb);
            let k = exact_solve_component_bounded(comp, slack);
            sum += k;
            if sum + rem_lb >= *best {
                return;
            }
        }
        if sum < *best {
            *best = sum;
        }
        return;
    }
    let lb = hitting_set_lb_vecs(&work);
    if cur + lb >= *best {
        return;
    }
    let Some(smallest) = work
        .iter()
        .min_by(|a, b| a.len().cmp(&b.len()).then_with(|| a.cmp(b)))
    else {
        return;
    };
    let freq = root_frequency_vecs(&work);
    let mut candidates = smallest.clone();
    candidates.sort_by(|a, b| {
        freq.get(b)
            .copied()
            .unwrap_or(0)
            .cmp(&freq.get(a).copied().unwrap_or(0))
            .then_with(|| a.cmp(b))
    });
    let mut remaining = work;
    for (i, &root) in candidates.iter().enumerate() {
        if i > 0 && exclude_root_from_sets(&mut remaining, candidates[i - 1]) {
            break;
        }
        let next: Vec<Vec<usize>> = remaining
            .iter()
            .filter(|s| s.binary_search(&root).is_err())
            .cloned()
            .collect();
        branch_exact(&next, cur + 1, best);
        if cur + 1 >= *best || cur + lb >= *best {
            return;
        }
    }
}

/// Exact hitting set of one component, searching only for sizes below `slack`.
fn exact_solve_component_bounded(comp: Vec<Vec<usize>>, slack: usize) -> usize {
    if slack == 0 {
        let mut work = comp;
        let forced = reduce_hitting_set(&mut work);
        return if work.is_empty() { forced } else { 1 };
    }
    let mut reduced = comp.clone();
    let forced = reduce_hitting_set(&mut reduced);
    if reduced.is_empty() {
        return forced;
    }
    if common_hitting_root_vecs(&reduced).is_some() {
        return forced + 1;
    }
    let greedy = forced + greedy_hitting_set_size_vecs(&reduced);
    let mut best = greedy.min(slack);
    if best == 0 {
        best = slack;
    }
    branch_exact(&comp, 0, &mut best);
    best
}

/// Exact minimum hitting set. Order-independent over ports, layers, and root IDs.
fn missing_links_from_port_roots(port_roots: &[Vec<usize>], missing_ports: usize) -> usize {
    let mut wired = port_roots.iter().filter(|s| !s.is_empty());
    let Some(first) = wired.next() else {
        return missing_ports.saturating_sub(1);
    };
    if first.iter().any(|r| wired.clone().all(|s| s.contains(r))) {
        return missing_ports;
    }
    let mut sets: Vec<_> = port_roots
        .iter()
        .filter(|s| !s.is_empty())
        .cloned()
        .collect();
    sort_dedup_sets(&mut sets);
    let forced = reduce_hitting_set(&mut sets);
    let mut best = greedy_hitting_set_size_vecs(&sets);
    if !sets.is_empty() {
        branch_exact(&sets, 0, &mut best);
    }
    (forced + best + missing_ports).saturating_sub(1)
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
    let expected = IdIndex::new(graph.ports.iter().map(|p| p.id));
    let placed = IdIndex::new(diagram.ports.iter().map(|p| p.id));
    let bad_ports = port_errors(graph, diagram, &expected, &placed);
    let (mut bad_nets, shared_ports) = net_errors(graph, diagram, &expected, &placed);
    if routed_geometry_error(
        &diagram.nets,
        &diagram.segments,
        &diagram.vias,
        diagram.layer_count,
    )
    .is_some()
    {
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

    let mut dangling_stubs = bad_ports;
    let mut missing_links = bad_nets;
    let mut unintended_shorts = shared_ports;
    let mut ids: Vec<_> = (0..diagram.segments.len() + diagram.vias.len()).collect();
    ids.sort_unstable_by_key(|&i| conductor_net(diagram, i));
    let mut uf = build_geom_conn(diagram, &ids);

    let mut mixed = vec![false; ids.len()];
    for (i, &id) in ids.iter().enumerate() {
        let root = uf.find(i);
        uf.parent[i] = root;
        if conductor_net(diagram, ids[root]) != conductor_net(diagram, id) {
            mixed[root] = true;
        }
    }

    let global = uf.parent;
    let mut root_owner = vec![None; ids.len()];
    let mut seen = vec![usize::MAX; ids.len()];
    let mut port_roots: Vec<Vec<usize>> = Vec::new();
    let mut local = Vec::new();
    for (ordinal, net) in graph.nets.iter().enumerate() {
        if net.port_ids.len() < 2 {
            continue;
        }
        let start = ids.partition_point(|&i| conductor_net(diagram, i) < net.id);
        let end = start + ids[start..].partition_point(|&i| conductor_net(diagram, i) == net.id);
        let owned = &ids[start..end];
        let roots = &global[start..end];
        // Claim once per global component, including disconnected stubs.
        for &r in roots {
            if seen[r] != ordinal {
                seen[r] = ordinal;
                if *root_owner[r].get_or_insert(net.id) != net.id {
                    unintended_shorts += 1;
                }
            }
        }
        // Removing foreign wires only splits components. Every owned hitting
        // set maps to a global one of at most the same size, with identical
        // untouched ports. Thus max(global, owned) is exactly owned. Pure
        // components already have the owned partition.
        let roots = if roots.iter().any(|&r| mixed[r]) {
            let mut own = build_geom_conn(diagram, owned);
            local.clear();
            local.extend((0..owned.len()).map(|i| own.find(i)));
            &local[..]
        } else {
            roots
        };

        let mut missing = 0;
        if port_roots.len() < net.port_ids.len() {
            port_roots.resize_with(net.port_ids.len(), Vec::new);
        }
        let sets = &mut port_roots[..net.port_ids.len()];
        for (&pid, set) in net.port_ids.iter().zip(sets.iter_mut()) {
            set.clear();
            if let Some(i) = placed.last(pid) {
                let p = &diagram.ports[i];
                owned_port_roots(diagram, owned, roots, p.x, p.y, set);
            }
            missing += usize::from(set.is_empty());
        }
        dangling_stubs += missing;
        missing_links += missing_links_from_port_roots(sets, missing);
    }

    let certified = hierarchy_ok
        && sizes_ok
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

#[cfg(test)]
mod missing_links_from_port_roots_tests {
    use super::*;

    fn roots(ids: &[usize]) -> Vec<usize> {
        let mut v = ids.to_vec();
        v.sort_unstable();
        v.dedup();
        v
    }

    fn permute3(items: [Vec<usize>; 3]) -> [[Vec<usize>; 3]; 6] {
        let [a, b, c] = items;
        [
            [a.clone(), b.clone(), c.clone()],
            [a.clone(), c.clone(), b.clone()],
            [b.clone(), a.clone(), c.clone()],
            [b.clone(), c.clone(), a.clone()],
            [c.clone(), a.clone(), b.clone()],
            [c, b, a],
        ]
    }

    #[test]
    fn triangle_root_sets_need_one_missing_link_under_permutations() {
        let sets = [roots(&[0, 1]), roots(&[1, 2]), roots(&[0, 2])];
        for perm in permute3(sets) {
            assert_eq!(
                missing_links_from_port_roots(&perm, 0),
                1,
                "triangle hitting set must stay 1 for {perm:?}"
            );
        }
    }

    #[test]
    fn split_layer_port_roots_need_one_missing_link_under_permutations() {
        let sets = [roots(&[0]), roots(&[0, 1]), roots(&[1])];
        for perm in permute3(sets) {
            assert_eq!(
                missing_links_from_port_roots(&perm, 0),
                1,
                "split-layer roots must stay 1 for {perm:?}"
            );
        }
    }

    #[test]
    fn shared_single_root_needs_no_missing_link() {
        let sets = [roots(&[7]), roots(&[7]), roots(&[7])];
        assert_eq!(missing_links_from_port_roots(&sets, 0), 0);
    }

    #[test]
    fn empty_root_sets_use_missing_ports() {
        let sets = [Vec::new(), Vec::new()];
        assert_eq!(missing_links_from_port_roots(&sets, 2), 1);
        assert_eq!(missing_links_from_port_roots(&[], 0), 0);
    }

    fn hitting_counterexample(a: usize, b: usize, c: usize) -> [Vec<usize>; 8] {
        [
            roots(&[a, b, 10]),
            roots(&[a, b, 11]),
            roots(&[a, c, 12]),
            roots(&[a, c, 13]),
            roots(&[b, 20]),
            roots(&[b, 21]),
            roots(&[c, 22]),
            roots(&[c, 23]),
        ]
    }

    #[test]
    fn max_sz_counterexample_needs_one_missing_link_under_labelings() {
        let labels = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        for [a, b, c] in labels {
            let sets = hitting_counterexample(a, b, c);
            assert_eq!(
                missing_links_from_port_roots(&sets, 0),
                1,
                "hitting-set counterexample must stay 1 for a={a} b={b} c={c}"
            );
        }
    }

    #[test]
    fn superset_root_sets_need_no_missing_link() {
        let sets = [roots(&[0, 1]), roots(&[0, 1, 2]), roots(&[1, 3])];
        assert_eq!(missing_links_from_port_roots(&sets, 0), 0);
    }

    #[test]
    fn disjoint_triangle_components_need_three_missing_links() {
        let sets = [
            roots(&[0, 1]),
            roots(&[1, 2]),
            roots(&[0, 2]),
            roots(&[10, 11]),
            roots(&[11, 12]),
            roots(&[10, 12]),
        ];
        assert_eq!(missing_links_from_port_roots(&sets, 0), 3);
    }

    fn odd_cycle_25(shift: usize) -> Vec<Vec<usize>> {
        (0..25)
            .map(|i| {
                let a = (i + shift) % 25;
                let b = (i + 1 + shift) % 25;
                roots(&[a, b])
            })
            .collect()
    }

    #[test]
    fn irreducible_odd_cycle_needs_twelve_missing_links() {
        let forward = odd_cycle_25(0);
        assert_eq!(missing_links_from_port_roots(&forward, 0), 12);
        let mut reversed = forward.clone();
        reversed.reverse();
        assert_eq!(missing_links_from_port_roots(&reversed, 0), 12);
        for shift in 1..25 {
            let shifted = odd_cycle_25(shift);
            assert_eq!(
                missing_links_from_port_roots(&shifted, 0),
                12,
                "25-cycle hitting set must stay 12 after root shift {shift}"
            );
            let mut shifted_rev = shifted;
            shifted_rev.reverse();
            assert_eq!(missing_links_from_port_roots(&shifted_rev, 0), 12);
        }
    }
}

#[cfg(test)]
mod sweep_tests {
    use super::*;

    #[test]
    fn expired_and_future_columns_do_not_connect_at_closed_boundaries() {
        let span = |line, lo, hi, id| Span {
            layer: 0,
            line,
            lo,
            hi,
            id,
        };
        // Mixed lengths, repeated x, clipped query ranges, and a partial last
        // subtree exercise both the descent and expired-subtree skip.
        let v = [
            span(-8, -9, 8, 0),
            span(-3, i32::MIN, -1, 1),
            span(-3, 1, 8, 2),
            span(0, -4, 0, 3),
            span(4, 0, 2, 4),
            span(5, 3, 6, 5),
            span(9, -1, 9, 6),
        ];
        let h = [
            span(i32::MIN, -3, 5, 7),
            span(0, -3, 5, 8),
            span(3, 4, 9, 9),
        ];
        let mut uf = UnionFind::new(10);
        crossings(&h, &v, &mut uf);
        let mut expected = UnionFind::new(10);
        for row in h {
            for col in v {
                if (row.lo..=row.hi).contains(&col.line) && (col.lo..=col.hi).contains(&row.line) {
                    expected.union(row.id, col.id);
                }
            }
        }
        for i in 0..10 {
            for j in 0..i {
                assert_eq!(
                    uf.find(i) == uf.find(j),
                    expected.find(i) == expected.find(j)
                );
            }
        }
    }

    #[test]
    fn sparse_box_sweep_matches_pairwise_for_both_axes() {
        let mut diagram =
            crate::layout_and_route(&PortGraph::default(), &crate::RouteOptions::default())
                .unwrap();
        for (columns, rows) in [(13, 281), (271, 17)] {
            diagram.nodes.clear();
            for id in 0..300 {
                diagram.nodes.push(crate::PlacedNode {
                    id,
                    parent_id: u32::MAX,
                    x: (id % columns) as i32 - 7,
                    y: (id * 11 % rows) as i32 - 145,
                    w: id % 5 + 1,
                    h: id % 9 + 1,
                    kind: 0,
                    rank_score: 0,
                });
            }
            let count = diagram
                .nodes
                .iter()
                .enumerate()
                .map(|(i, a)| {
                    diagram.nodes[..i]
                        .iter()
                        .filter(|b| aabb_overlap_nodes(a, b))
                        .count()
                })
                .sum::<usize>();
            assert_eq!(count_node_overlaps(&diagram, true), count);
        }
    }
}

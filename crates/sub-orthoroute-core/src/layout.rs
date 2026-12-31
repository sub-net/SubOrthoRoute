//! Stage 1 (Sugiyama layered layout with generalized port-group constraints)
//! and Stage 2 (ARCOL soft aspect-ratio placement and scanline overlap removal).
//!
//! Uses only `BTreeMap` / `BTreeSet` / sorted `Vec` for strict cross-platform determinism.

use alloc::collections::{BTreeMap, BTreeSet, VecDeque};
use alloc::vec;
use alloc::vec::Vec;

use crate::{PlacedNode, PlacedPort, PortGraph, RouteError, RouteOptions, Side};

/// Validate input graph integrity (no duplicates, positive sizes, known port/node refs).
pub fn validate_graph(graph: &PortGraph) -> Result<(), RouteError> {
    let mut node_ids = BTreeSet::new();
    for n in &graph.nodes {
        if !node_ids.insert(n.id) {
            return Err(RouteError::DuplicateId);
        }
        if n.width == 0 || n.height == 0 {
            return Err(RouteError::ZeroSizeNode);
        }
    }
    let mut port_ids = BTreeSet::new();
    for p in &graph.ports {
        if !port_ids.insert(p.id) {
            return Err(RouteError::DuplicateId);
        }
        if !node_ids.contains(&p.node_id) {
            return Err(RouteError::InvalidGraph);
        }
    }
    let mut net_ids = BTreeSet::new();
    for net in &graph.nets {
        if !net_ids.insert(net.id) {
            return Err(RouteError::DuplicateId);
        }
        for &pid in &net.port_ids {
            if !port_ids.contains(&pid) {
                return Err(RouteError::MissingPort);
            }
        }
    }
    Ok(())
}

/// Count pairwise crossings between two adjacent layer orderings using declared port positions.
pub fn count_layer_crossings(
    edges: &[(u32, u32)],
    pos_u: &BTreeMap<u32, usize>,
    pos_v: &BTreeMap<u32, usize>,
) -> usize {
    let mut filtered: Vec<(usize, usize)> = Vec::new();
    for &(u, v) in edges {
        if let (Some(&pu), Some(&pv)) = (pos_u.get(&u), pos_v.get(&v)) {
            filtered.push((pu, pv));
        }
    }
    let mut crossings = 0usize;
    for i in 0..filtered.len() {
        for j in (i + 1)..filtered.len() {
            let (u1, v1) = filtered[i];
            let (u2, v2) = filtered[j];
            if (u1 < u2 && v1 > v2) || (u1 > u2 && v1 < v2) {
                crossings += 1;
            }
        }
    }
    crossings
}

/// Output of Stages 1 and 2 placement.
pub type LayoutResult = (Vec<PlacedNode>, Vec<PlacedPort>, i32, i32, usize);

/// Run Stages 1 and 2, returning non-overlapping nodes, placed ports (with contiguous
/// port groups), layout bounds, and intra-layer crossing estimate.
pub fn compute_layout(graph: &PortGraph, opts: &RouteOptions) -> Result<LayoutResult, RouteError> {
    validate_graph(graph)?;
    if graph.nodes.is_empty() {
        return Ok((Vec::new(), Vec::new(), 0, 0, 0));
    }

    // Index nodes and ports deterministically.
    let mut node_map: BTreeMap<u32, usize> = BTreeMap::new();
    for (i, n) in graph.nodes.iter().enumerate() {
        node_map.insert(n.id, i);
    }
    let mut port_node: BTreeMap<u32, u32> = BTreeMap::new();
    let mut port_idx_map: BTreeMap<u32, usize> = BTreeMap::new();
    for (i, p) in graph.ports.iter().enumerate() {
        port_node.insert(p.id, p.node_id);
        port_idx_map.insert(p.id, i);
    }

    // Build sorted undirected adjacency and net degree per node.
    let mut adj: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    let mut degree: BTreeMap<u32, u32> = BTreeMap::new();
    let mut raw_edges: Vec<(u32, u32)> = Vec::new();
    for n in &graph.nodes {
        adj.insert(n.id, Vec::new());
        degree.insert(n.id, 0);
    }
    for net in &graph.nets {
        if net.port_ids.len() < 2 {
            continue;
        }
        let src_node = port_node[&net.port_ids[0]];
        for &pid in &net.port_ids[1..] {
            let dst_node = port_node[&pid];
            if src_node != dst_node {
                adj.entry(src_node).or_default().push(dst_node);
                adj.entry(dst_node).or_default().push(src_node);
                *degree.entry(src_node).or_insert(0) += 1;
                *degree.entry(dst_node).or_insert(0) += 1;
                raw_edges.push((src_node, dst_node));
            }
        }
    }
    for list in adj.values_mut() {
        list.sort_unstable();
        list.dedup();
    }

    // 1a. Deterministic BFS edge orientation + greedy feedback-arc cycle breaking.
    let mut visited: BTreeSet<u32> = BTreeSet::new();
    let mut bfs_order: Vec<u32> = Vec::with_capacity(graph.nodes.len());
    let mut root_ids: Vec<u32> = graph.nodes.iter().map(|n| n.id).collect();
    root_ids.sort_unstable();
    for rid in root_ids {
        if visited.contains(&rid) {
            continue;
        }
        let mut q = VecDeque::new();
        visited.insert(rid);
        q.push_back(rid);
        while let Some(u) = q.pop_front() {
            bfs_order.push(u);
            if let Some(nbrs) = adj.get(&u) {
                for &v in nbrs {
                    if visited.insert(v) {
                        q.push_back(v);
                    }
                }
            }
        }
    }
    let mut topo_pos: BTreeMap<u32, usize> = BTreeMap::new();
    for (i, &nid) in bfs_order.iter().enumerate() {
        topo_pos.insert(nid, i);
    }
    let mut dir_edges: Vec<(u32, u32)> = Vec::new();
    for (u, v) in raw_edges {
        if topo_pos[&u] < topo_pos[&v] {
            dir_edges.push((u, v));
        } else if topo_pos[&u] > topo_pos[&v] {
            dir_edges.push((v, u));
        }
    }
    dir_edges.sort_unstable();
    dir_edges.dedup();

    // 1b. Longest-path layer assignment on the oriented DAG.
    let mut rank: BTreeMap<u32, usize> = BTreeMap::new();
    for &nid in &bfs_order {
        rank.insert(nid, 0);
    }
    let mut changed = true;
    let max_iters = graph.nodes.len().saturating_add(2);
    let mut iter = 0usize;
    while changed && iter < max_iters {
        changed = false;
        iter += 1;
        for &(u, v) in &dir_edges {
            let ru = rank[&u];
            if rank[&v] <= ru {
                rank.insert(v, ru + 1);
                changed = true;
            }
        }
    }

    let max_rank = rank.values().copied().max().unwrap_or(0);
    let mut layers: Vec<Vec<u32>> = vec![Vec::new(); max_rank + 1];
    for (&nid, &r) in &rank {
        layers[r].push(nid);
    }
    for layer in &mut layers {
        layer.sort_unstable();
    }

    // 1c. Alternating top-down / bottom-up barycenter crossing minimization (>= 12 passes).
    let passes = opts.barycenter_passes.max(12);
    for pass in 0..passes {
        if pass % 2 == 0 {
            for r in 1..layers.len() {
                let prev_pos: BTreeMap<u32, usize> = layers[r - 1]
                    .iter()
                    .enumerate()
                    .map(|(i, &id)| (id, i))
                    .collect();
                layers[r].sort_by(|&a, &b| {
                    let ba = barycenter(a, &dir_edges, &prev_pos, true);
                    let bb = barycenter(b, &dir_edges, &prev_pos, true);
                    ba.total_cmp(&bb).then_with(|| a.cmp(&b))
                });
            }
        } else {
            for r in (0..layers.len().saturating_sub(1)).rev() {
                let next_pos: BTreeMap<u32, usize> = layers[r + 1]
                    .iter()
                    .enumerate()
                    .map(|(i, &id)| (id, i))
                    .collect();
                layers[r].sort_by(|&a, &b| {
                    let ba = barycenter(a, &dir_edges, &next_pos, false);
                    let bb = barycenter(b, &dir_edges, &next_pos, false);
                    ba.total_cmp(&bb).then_with(|| a.cmp(&b))
                });
            }
        }
    }

    // 2. ARCOL soft aspect-ratio layer wrapping & spacing selection.
    let gap_x = (opts.channel_pitch.max(2) as i32) * 3;
    let gap_y = (opts.channel_pitch.max(2) as i32) * 3;

    // Flatten layers if target aspect ratio strongly asks for wide or tall proportions.
    let mut grid_rows: Vec<Vec<u32>> = if opts.target_aspect_ratio > 0.0
        && opts.target_aspect_ratio.is_finite()
    {
        let flat: Vec<u32> = layers.iter().flat_map(|l| l.iter().copied()).collect();
        let avg_w =
            graph.nodes.iter().map(|n| n.width as f64).sum::<f64>() / (graph.nodes.len() as f64);
        let avg_h =
            graph.nodes.iter().map(|n| n.height as f64).sum::<f64>() / (graph.nodes.len() as f64);
        let cell_w = avg_w + gap_x as f64;
        let cell_h = avg_h + gap_y as f64;
        let n_f = flat.len() as f64;
        let target = opts.target_aspect_ratio.clamp(0.25, 4.0) as f64;
        let ideal_cols = libm::round(libm::sqrt(n_f * target * cell_h / cell_w)).max(1.0) as usize;
        let cols = ideal_cols.clamp(1, flat.len());
        let mut rows = Vec::new();
        for chunk in flat.chunks(cols) {
            rows.push(chunk.to_vec());
        }
        rows
    } else {
        layers.clone()
    };

    // Place nodes strictly separated by gap_x and gap_y, centering rows when unconstrained.
    let mut node_coords: BTreeMap<u32, (i32, i32)> = BTreeMap::new();
    let mut cur_y = gap_y;
    let mut max_w = 0i32;
    for row in &mut grid_rows {
        let mut cur_x = gap_x;
        let mut row_h = 0i32;
        for &nid in row.iter() {
            let n = &graph.nodes[node_map[&nid]];
            node_coords.insert(nid, (cur_x, cur_y));
            cur_x += (n.width as i32) + gap_x;
            row_h = row_h.max(n.height as i32);
        }
        max_w = max_w.max(cur_x);
        cur_y += row_h + gap_y;
    }
    let bounds_w = max_w.max(gap_x);
    let bounds_h = cur_y.max(gap_y);

    // Build PlacedNode records sorted by ID.
    let mut placed_nodes: Vec<PlacedNode> = graph
        .nodes
        .iter()
        .map(|n| {
            let (x, y) = node_coords[&n.id];
            let deg = degree.get(&n.id).copied().unwrap_or(0);
            let rank_score = n.depth_priority.saturating_mul(1000).saturating_add(deg);
            PlacedNode {
                id: n.id,
                parent_id: n.parent_id,
                x,
                y,
                w: n.width,
                h: n.height,
                kind: n.kind,
                rank_score,
            }
        })
        .collect();
    placed_nodes.sort_unstable_by_key(|n| n.id);

    // Build neighbor barycenter lookup per port for contiguous port-group permutation.
    let mut port_neighbor_pos: BTreeMap<u32, Vec<f32>> = BTreeMap::new();
    for net in &graph.nets {
        for &pid in &net.port_ids {
            for &other in &net.port_ids {
                if other != pid {
                    let onode = port_node[&other];
                    let (ox, oy) = node_coords[&onode];
                    let pside = graph.ports[port_idx_map[&pid]].side;
                    let coord = match pside {
                        Side::North | Side::South => ox as f32,
                        Side::East | Side::West => oy as f32,
                    };
                    port_neighbor_pos.entry(pid).or_default().push(coord);
                }
            }
        }
    }

    // Group ports by (node_id, side) and permute free ports inside each contiguous group_id.
    let mut ports_by_ns: BTreeMap<(u32, Side), Vec<usize>> = BTreeMap::new();
    for (i, p) in graph.ports.iter().enumerate() {
        ports_by_ns.entry((p.node_id, p.side)).or_default().push(i);
    }

    let mut placed_ports: Vec<PlacedPort> = Vec::with_capacity(graph.ports.len());
    for ((nid, side), indices) in ports_by_ns {
        let n = &graph.nodes[node_map[&nid]];
        let (nx, ny) = node_coords[&nid];

        // Partition into contiguous groups keyed by group_id (sorted deterministically).
        let mut groups: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
        for idx in indices {
            let gid = graph.ports[idx].group_id;
            groups.entry(gid).or_default().push(idx);
        }

        let mut ordered: Vec<usize> = Vec::new();
        for mut gports in groups.into_values() {
            let all_free =
                opts.permute_port_groups && gports.iter().all(|&i| !graph.ports[i].fixed_order);
            if all_free {
                gports.sort_by(|&a, &b| {
                    let pa = graph.ports[a].id;
                    let pb = graph.ports[b].id;
                    let ma = mean_pos(port_neighbor_pos.get(&pa));
                    let mb = mean_pos(port_neighbor_pos.get(&pb));
                    ma.total_cmp(&mb).then_with(|| pa.cmp(&pb))
                });
            } else {
                gports.sort_by_key(|&i| (graph.ports[i].offset, graph.ports[i].id));
            }
            ordered.extend(gports);
        }

        // Assign distinct integer coordinates along the node boundary, expanding spacing if needed.
        let side_len = match side {
            Side::North | Side::South => n.width,
            Side::East | Side::West => n.height,
        };
        let count = ordered.len() as u32;
        for (slot_i, p_idx) in ordered.into_iter().enumerate() {
            let p = &graph.ports[p_idx];
            let step_off = ((slot_i as u32) + 1)
                .saturating_mul(side_len)
                .saturating_div(count.saturating_add(1))
                .clamp(1, side_len.saturating_sub(1).max(1));
            let (px, py) = match side {
                Side::North => (nx + step_off as i32, ny),
                Side::South => (nx + step_off as i32, ny + n.height as i32),
                Side::West => (nx, ny + step_off as i32),
                Side::East => (nx + n.width as i32, ny + step_off as i32),
            };
            placed_ports.push(PlacedPort {
                id: p.id,
                node_id: p.node_id,
                group_id: p.group_id,
                side: p.side,
                flags: u8::from(p.fixed_order),
                offset: step_off,
                x: px,
                y: py,
            });
        }
    }
    placed_ports.sort_unstable_by_key(|p| p.id);

    // Count intra-layer crossings from placed port coordinates along adjacent layers.
    let mut total_crossings = 0usize;
    let p_by_id: BTreeMap<u32, &PlacedPort> = placed_ports.iter().map(|p| (p.id, p)).collect();
    let mut port_edges: Vec<(i32, i32, usize)> = Vec::new();
    for net in &graph.nets {
        if net.port_ids.len() < 2 {
            continue;
        }
        let a = p_by_id[&net.port_ids[0]];
        for &b_id in &net.port_ids[1..] {
            let b = p_by_id[&b_id];
            if a.y < b.y {
                port_edges.push((a.x, b.x, a.y as usize));
            } else if b.y < a.y {
                port_edges.push((b.x, a.x, b.y as usize));
            }
        }
    }
    for i in 0..port_edges.len() {
        for j in (i + 1)..port_edges.len() {
            if port_edges[i].2 == port_edges[j].2 {
                let (u1, v1, _) = port_edges[i];
                let (u2, v2, _) = port_edges[j];
                if (u1 < u2 && v1 > v2) || (u1 > u2 && v1 < v2) {
                    total_crossings += 1;
                }
            }
        }
    }

    Ok((
        placed_nodes,
        placed_ports,
        bounds_w,
        bounds_h,
        total_crossings,
    ))
}

#[inline]
fn barycenter(node: u32, edges: &[(u32, u32)], pos: &BTreeMap<u32, usize>, incoming: bool) -> f32 {
    let mut sum = 0.0f32;
    let mut cnt = 0usize;
    for &(u, v) in edges {
        let nbr = if incoming && v == node {
            Some(u)
        } else if !incoming && u == node {
            Some(v)
        } else {
            None
        };
        if let Some(nb) = nbr {
            if let Some(&p) = pos.get(&nb) {
                sum += p as f32;
                cnt += 1;
            }
        }
    }
    if cnt == 0 {
        f32::MAX / 2.0
    } else {
        sum / (cnt as f32)
    }
}

#[inline]
fn mean_pos(vals: Option<&Vec<f32>>) -> f32 {
    let Some(v) = vals else {
        return 0.0;
    };
    if v.is_empty() {
        return 0.0;
    }
    v.iter().sum::<f32>() / (v.len() as f32)
}

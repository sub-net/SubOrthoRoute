//! Stage 1 (Sugiyama layered layout with generalized port-group constraints)
//! and Stage 2 (ARCOL soft aspect-ratio placement and scanline overlap removal).
//!
//! Uses only `BTreeMap` / `BTreeSet` / sorted `Vec` for strict cross-platform determinism.

use alloc::collections::{BTreeMap, BTreeSet, VecDeque};
use alloc::vec;
use alloc::vec::Vec;

use crate::{PlacedNode, PlacedPort, PortGraph, RouteError, RouteOptions, Side};

fn u32_to_i32(v: u32) -> Result<i32, RouteError> {
    i32::try_from(v).map_err(|_| RouteError::InvalidGraph)
}

/// Validate input graph integrity (no duplicates, positive sizes, known port/node refs).
pub fn validate_graph(graph: &PortGraph) -> Result<(), RouteError> {
    let mut node_ids = BTreeSet::new();
    for n in &graph.nodes {
        if !node_ids.insert(n.id) {
            return Err(RouteError::DuplicateId);
        }
        if n.id == u32::MAX {
            return Err(RouteError::InvalidGraph);
        }
        if n.width == 0 || n.height == 0 {
            return Err(RouteError::ZeroSizeNode);
        }
        let _ = u32_to_i32(n.width)?;
        let _ = u32_to_i32(n.height)?;
    }
    for n in &graph.nodes {
        if n.parent_id != u32::MAX && !node_ids.contains(&n.parent_id) {
            return Err(RouteError::InvalidGraph);
        }
        if n.parent_id == n.id {
            return Err(RouteError::InvalidGraph);
        }
    }
    // Parent cycles are illegal.
    for n in &graph.nodes {
        let mut seen = BTreeSet::new();
        let mut cur = n.parent_id;
        while cur != u32::MAX {
            if !seen.insert(cur) {
                return Err(RouteError::InvalidGraph);
            }
            let Some(p) = graph.nodes.iter().find(|x| x.id == cur) else {
                break;
            };
            cur = p.parent_id;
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
        if net.port_ids.len() < 2 {
            return Err(RouteError::InvalidGraph);
        }
        let mut seen_in_net = BTreeSet::new();
        for &pid in &net.port_ids {
            if !port_ids.contains(&pid) {
                return Err(RouteError::MissingPort);
            }
            if !seen_in_net.insert(pid) {
                return Err(RouteError::DuplicateId);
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

fn barycenter_cached(nbrs: Option<&Vec<u32>>, pos: &BTreeMap<u32, usize>) -> f32 {
    let Some(list) = nbrs else {
        return f32::MAX / 2.0;
    };
    let mut sum = 0.0f32;
    let mut cnt = 0usize;
    for &nb in list {
        if let Some(&p) = pos.get(&nb) {
            sum += p as f32;
            cnt += 1;
        }
    }
    if cnt == 0 {
        f32::MAX / 2.0
    } else {
        sum / (cnt as f32)
    }
}

fn resize_nodes_for_ports(graph: &PortGraph, sizes: &mut BTreeMap<u32, (u32, u32)>) {
    let mut side_counts: BTreeMap<(u32, Side), u32> = BTreeMap::new();
    for p in &graph.ports {
        *side_counts.entry((p.node_id, p.side)).or_insert(0) += 1;
    }
    for (&(nid, side), &count) in &side_counts {
        let Some(sz) = sizes.get_mut(&nid) else {
            continue;
        };
        let need = count.saturating_add(1);
        match side {
            Side::North | Side::South => sz.0 = sz.0.max(need),
            Side::East | Side::West => sz.1 = sz.1.max(need),
        }
    }
}

fn nest_children(
    graph: &PortGraph,
    node_map: &BTreeMap<u32, usize>,
    coords: &mut BTreeMap<u32, (i32, i32)>,
    sizes: &mut BTreeMap<u32, (u32, u32)>,
) {
    let mut children: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for n in &graph.nodes {
        if n.parent_id != u32::MAX {
            children.entry(n.parent_id).or_default().push(n.id);
        }
    }
    for list in children.values_mut() {
        list.sort_unstable();
    }

    let mut order: Vec<u32> = graph.nodes.iter().map(|n| n.id).collect();
    order.sort_by_key(|id| {
        let mut depth = 0u32;
        let mut cur = graph.nodes[node_map[id]].parent_id;
        while cur != u32::MAX {
            depth += 1;
            cur = graph.nodes[node_map[&cur]].parent_id;
        }
        core::cmp::Reverse(depth)
    });

    for id in order {
        let Some(kids) = children.get(&id) else {
            continue;
        };
        if kids.is_empty() {
            continue;
        }
        let (px, py) = coords[&id];
        let pad = 2i32;
        let mut min_x = i32::MAX;
        let mut min_y = i32::MAX;
        let mut max_x = i32::MIN;
        let mut max_y = i32::MIN;
        for &kid in kids {
            let (kx, ky) = coords[&kid];
            let (kw, kh) = sizes[&kid];
            min_x = min_x.min(kx);
            min_y = min_y.min(ky);
            max_x = max_x.max(kx.saturating_add(kw as i32));
            max_y = max_y.max(ky.saturating_add(kh as i32));
        }
        let dx = (px + pad) - min_x;
        let dy = (py + pad) - min_y;
        for &kid in kids {
            let (kx, ky) = coords[&kid];
            coords.insert(kid, (kx.saturating_add(dx), ky.saturating_add(dy)));
        }
        let need_w = (max_x - min_x + pad * 2).max(1) as u32;
        let need_h = (max_y - min_y + pad * 2).max(1) as u32;
        let (ow, oh) = sizes[&id];
        sizes.insert(id, (ow.max(need_w), oh.max(need_h)));
    }
}

fn parent_map(graph: &PortGraph) -> BTreeMap<u32, u32> {
    graph.nodes.iter().map(|n| (n.id, n.parent_id)).collect()
}

fn is_ancestor(parents: &BTreeMap<u32, u32>, mut node: u32, ancestor: u32) -> bool {
    let mut guard = 0usize;
    while let Some(&p) = parents.get(&node) {
        if p == u32::MAX || guard > parents.len() {
            return false;
        }
        if p == ancestor {
            return true;
        }
        node = p;
        guard += 1;
    }
    false
}

fn collect_descendants(parents: &BTreeMap<u32, u32>, root: u32) -> Vec<u32> {
    let mut out = Vec::new();
    for &id in parents.keys() {
        if id != root && is_ancestor(parents, id, root) {
            out.push(id);
        }
    }
    out
}

fn shift_tree(
    coords: &mut BTreeMap<u32, (i32, i32)>,
    parents: &BTreeMap<u32, u32>,
    root: u32,
    dx: i32,
    dy: i32,
) {
    if let Some(&(x, y)) = coords.get(&root) {
        coords.insert(root, (x.saturating_add(dx), y.saturating_add(dy)));
    }
    for id in collect_descendants(parents, root) {
        if let Some(&(x, y)) = coords.get(&id) {
            coords.insert(id, (x.saturating_add(dx), y.saturating_add(dy)));
        }
    }
}

fn contain_children(
    graph: &PortGraph,
    coords: &mut BTreeMap<u32, (i32, i32)>,
    sizes: &mut BTreeMap<u32, (u32, u32)>,
) {
    let parents = parent_map(graph);
    let mut children: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for n in &graph.nodes {
        if n.parent_id != u32::MAX {
            children.entry(n.parent_id).or_default().push(n.id);
        }
    }
    let mut order: Vec<u32> = graph.nodes.iter().map(|n| n.id).collect();
    order.sort_by_key(|id| {
        let mut depth = 0u32;
        let mut cur = parents[id];
        while cur != u32::MAX {
            depth += 1;
            cur = parents[&cur];
        }
        core::cmp::Reverse(depth)
    });
    let pad = 2i32;
    for id in order {
        let Some(kids) = children.get(&id) else {
            continue;
        };
        if kids.is_empty() {
            continue;
        }
        let (px, py) = coords[&id];
        let mut min_x = i32::MAX;
        let mut min_y = i32::MAX;
        let mut max_x = i32::MIN;
        let mut max_y = i32::MIN;
        for &kid in kids {
            let (kx, ky) = coords[&kid];
            let (kw, kh) = sizes[&kid];
            min_x = min_x.min(kx);
            min_y = min_y.min(ky);
            max_x = max_x.max(kx.saturating_add(kw as i32));
            max_y = max_y.max(ky.saturating_add(kh as i32));
        }
        if min_x < px + pad || min_y < py + pad {
            let dx = (px + pad) - min_x.min(px + pad);
            let dy = (py + pad) - min_y.min(py + pad);
            for &kid in kids {
                shift_tree(coords, &parents, kid, dx, dy);
            }
            max_x = max_x.saturating_add(dx);
            max_y = max_y.saturating_add(dy);
        }
        let need_w = (max_x - px + pad).max(1) as u32;
        let need_h = (max_y - py + pad).max(1) as u32;
        let (ow, oh) = sizes[&id];
        sizes.insert(id, (ow.max(need_w), oh.max(need_h)));
    }
}

fn separate_overlaps(
    graph: &PortGraph,
    coords: &mut BTreeMap<u32, (i32, i32)>,
    sizes: &BTreeMap<u32, (u32, u32)>,
) {
    let parents = parent_map(graph);
    let mut ids: Vec<u32> = coords.keys().copied().collect();
    ids.sort_unstable();
    for _ in 0..ids.len().saturating_mul(4).max(1) {
        let mut moved = false;
        for i in 0..ids.len() {
            for j in (i + 1)..ids.len() {
                let a = ids[i];
                let b = ids[j];
                if is_ancestor(&parents, a, b) || is_ancestor(&parents, b, a) {
                    continue;
                }
                let (ax, ay) = coords[&a];
                let (bx, by) = coords[&b];
                let (aw, ah) = sizes[&a];
                let (bw, bh) = sizes[&b];
                let ax1 = ax.saturating_add(aw as i32);
                let ay1 = ay.saturating_add(ah as i32);
                let bx1 = bx.saturating_add(bw as i32);
                let by1 = by.saturating_add(bh as i32);
                if ax < bx1 && ax1 > bx && ay < by1 && ay1 > by {
                    let nx = ax1.saturating_add(2);
                    let dx = nx.saturating_sub(bx);
                    shift_tree(coords, &parents, b, dx, 0);
                    moved = true;
                }
            }
        }
        if !moved {
            break;
        }
    }
}

/// Run Stages 1 and 2, returning non-overlapping nodes, placed ports (with contiguous
/// port groups), layout bounds, and intra-layer crossing estimate.
pub fn compute_layout(graph: &PortGraph, opts: &RouteOptions) -> Result<LayoutResult, RouteError> {
    validate_graph(graph)?;
    if graph.nodes.is_empty() {
        return Ok((Vec::new(), Vec::new(), 0, 0, 0));
    }
    let pitch = u32_to_i32(opts.channel_pitch.max(2))?;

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

    let mut adj: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    let mut degree: BTreeMap<u32, u32> = BTreeMap::new();
    let mut raw_edges: Vec<(u32, u32)> = Vec::new();
    for n in &graph.nodes {
        adj.insert(n.id, Vec::new());
        degree.insert(n.id, 0);
        if n.parent_id != u32::MAX {
            adj.entry(n.id).or_default().push(n.parent_id);
            adj.entry(n.parent_id).or_default().push(n.id);
            raw_edges.push((n.parent_id, n.id));
        }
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

    let mut incoming: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    let mut outgoing: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for &(u, v) in &dir_edges {
        outgoing.entry(u).or_default().push(v);
        incoming.entry(v).or_default().push(u);
    }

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
                    let ba = barycenter_cached(incoming.get(&a), &prev_pos);
                    let bb = barycenter_cached(incoming.get(&b), &prev_pos);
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
                    let ba = barycenter_cached(outgoing.get(&a), &next_pos);
                    let bb = barycenter_cached(outgoing.get(&b), &next_pos);
                    ba.total_cmp(&bb).then_with(|| a.cmp(&b))
                });
            }
        }
    }

    let gap_x = pitch.checked_mul(3).ok_or(RouteError::InvalidGraph)?;
    let gap_y = gap_x;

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

    let mut node_coords: BTreeMap<u32, (i32, i32)> = BTreeMap::new();
    let mut sizes: BTreeMap<u32, (u32, u32)> = BTreeMap::new();
    let mut cur_y = gap_y;
    let mut max_w = 0i32;
    for row in &mut grid_rows {
        let mut cur_x = gap_x;
        let mut row_h = 0i32;
        for &nid in row.iter() {
            let n = &graph.nodes[node_map[&nid]];
            node_coords.insert(nid, (cur_x, cur_y));
            sizes.insert(nid, (n.width, n.height));
            let w = u32_to_i32(n.width)?;
            let h = u32_to_i32(n.height)?;
            cur_x = cur_x
                .checked_add(w)
                .and_then(|v| v.checked_add(gap_x))
                .ok_or(RouteError::InvalidGraph)?;
            row_h = row_h.max(h);
        }
        max_w = max_w.max(cur_x);
        cur_y = cur_y
            .checked_add(row_h)
            .and_then(|v| v.checked_add(gap_y))
            .ok_or(RouteError::InvalidGraph)?;
    }

    resize_nodes_for_ports(graph, &mut sizes);
    nest_children(graph, &node_map, &mut node_coords, &mut sizes);
    separate_overlaps(graph, &mut node_coords, &sizes);
    contain_children(graph, &mut node_coords, &mut sizes);
    separate_overlaps(graph, &mut node_coords, &sizes);
    contain_children(graph, &mut node_coords, &mut sizes);

    let mut bounds_w = gap_x;
    let mut bounds_h = gap_y;
    for (&id, &(x, y)) in &node_coords {
        let (w, h) = sizes[&id];
        bounds_w = bounds_w.max(x.saturating_add(w as i32).saturating_add(gap_x));
        bounds_h = bounds_h.max(y.saturating_add(h as i32).saturating_add(gap_y));
    }
    let _ = max_w;

    let mut placed_nodes: Vec<PlacedNode> = graph
        .nodes
        .iter()
        .map(|n| {
            let (x, y) = node_coords[&n.id];
            let (w, h) = sizes[&n.id];
            let deg = degree.get(&n.id).copied().unwrap_or(0);
            let rank_score = n.depth_priority.saturating_mul(1000).saturating_add(deg);
            PlacedNode {
                id: n.id,
                parent_id: n.parent_id,
                x,
                y,
                w,
                h,
                kind: n.kind,
                rank_score,
            }
        })
        .collect();
    placed_nodes.sort_unstable_by_key(|n| n.id);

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

    let mut ports_by_ns: BTreeMap<(u32, Side), Vec<usize>> = BTreeMap::new();
    for (i, p) in graph.ports.iter().enumerate() {
        ports_by_ns.entry((p.node_id, p.side)).or_default().push(i);
    }

    let mut placed_ports: Vec<PlacedPort> = Vec::with_capacity(graph.ports.len());
    for ((nid, side), indices) in ports_by_ns {
        let (nx, ny) = node_coords[&nid];
        let (nw, nh) = sizes[&nid];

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

        let side_len = match side {
            Side::North | Side::South => nw,
            Side::East | Side::West => nh,
        };
        let count = ordered.len() as u32;
        let mut used_off = BTreeSet::new();
        for (slot_i, p_idx) in ordered.into_iter().enumerate() {
            let p = &graph.ports[p_idx];
            let mut step_off = ((slot_i as u32) + 1)
                .saturating_mul(side_len)
                .saturating_div(count.saturating_add(1))
                .clamp(1, side_len.saturating_sub(1).max(1));
            while !used_off.insert(step_off) {
                step_off = step_off.saturating_add(1);
                if step_off >= side_len {
                    step_off = 1;
                    break;
                }
            }
            let (px, py) = match side {
                Side::North => (nx + step_off as i32, ny),
                Side::South => (nx + step_off as i32, ny + nh as i32),
                Side::West => (nx, ny + step_off as i32),
                Side::East => (nx + nw as i32, ny + step_off as i32),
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
fn mean_pos(vals: Option<&Vec<f32>>) -> f32 {
    let Some(v) = vals else {
        return 0.0;
    };
    if v.is_empty() {
        return 0.0;
    }
    v.iter().sum::<f32>() / (v.len() as f32)
}

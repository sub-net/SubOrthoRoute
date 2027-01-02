//! Stage 3: deterministic multi-layer orthogonal channel/bus router + CDT sleeve fallback.

use alloc::collections::BTreeMap;
use alloc::vec;
use alloc::vec::Vec;

use crate::cdt::{route_cdt_sleeve_nodes, CdtCache, Pt2};
use crate::layout::compute_layout;
use crate::pyramid::try_build_tile_pyramid;
use crate::sor1::{decode_sor1, encode_sor1};
use crate::verify::verify_connectivity;
use crate::{
    BeltCell, PlacedNode, PlacedPort, PortGraph, RouteError, RouteMode, RouteOptions,
    RoutedDiagram, RoutedNet, Side, Via, WireSegment, FLAG_CERTIFIED, FLAG_HAS_SLEEVES,
    FLAG_HAS_TILE_PYRAMID, FLAG_ORIGIN_BOTTOM_LEFT, MAX_ZOOM,
};

type Occupied = Vec<(i32, i32, u32)>;

/// Direct lookup around the port cluster for repeated outward track probes.
/// Single-layer routing needs ordered range queries, so keeps all tracks sparse.
#[derive(Default)]
struct IntervalMap {
    first: i64,
    layers: usize,
    slots: Vec<usize>,
    tracks: Vec<Occupied>,
    sparse: BTreeMap<(i32, u8), Occupied>,
}

impl IntervalMap {
    fn columns(ports: &[PlacedPort], layers: usize) -> Self {
        if layers < 2 || ports.is_empty() {
            return Self::default();
        }
        // The column search never walks more than 4096 places either way.
        let radius = ports.len().min(4096);
        Self {
            first: i64::from(ports[0].x) - radius as i64,
            layers,
            slots: vec![usize::MAX; (2 * radius + 1) * layers],
            ..Self::default()
        }
    }

    fn slot(&self, x: i32, layer: u8) -> Option<usize> {
        let col = usize::try_from(i64::from(x) - self.first).ok()?;
        if self.layers == 0 || col >= self.slots.len() / self.layers {
            return None;
        }
        let i = col * self.layers + usize::from(layer);
        (i < self.slots.len()).then_some(i)
    }

    fn free(&self, x: i32, layer: u8, y0: i32, y1: i32, net_id: u32) -> bool {
        let list = if let Some(i) = self.slot(x, layer) {
            self.tracks.get(self.slots[i])
        } else {
            self.sparse.get(&(x, layer))
        };
        let (lo, hi) = (y0.min(y1), y0.max(y1));
        list.is_none_or(|l| l.iter().all(|&(a, b, id)| net_id == id || hi < a || lo > b))
    }

    fn occupy(&mut self, x: i32, layer: u8, y0: i32, y1: i32, net_id: u32) {
        let list = if let Some(i) = self.slot(x, layer) {
            if self.slots[i] == usize::MAX {
                self.slots[i] = self.tracks.len();
                self.tracks.push(Vec::new());
            }
            &mut self.tracks[self.slots[i]]
        } else {
            self.sparse.entry((x, layer)).or_default()
        };
        list.push((y0.min(y1), y0.max(y1), net_id));
    }

    fn crosses_foreign(&self, line: i32, start: i32, end: i32, net_id: u32) -> bool {
        debug_assert!(self.slots.is_empty());
        self.sparse
            .range((start.min(end), 0)..=(start.max(end), 0))
            .any(|(&(_, layer), list)| {
                layer == 0
                    && list
                        .iter()
                        .any(|&(a, b, id)| id != net_id && a <= line && line <= b)
            })
    }
}

fn escape_point_lane(p: &PlacedPort, lane: i32) -> Option<(i32, i32)> {
    let (dx, dy) = p.side.normal();
    Some((
        p.x.checked_add(dx.checked_mul(lane)?)?,
        p.y.checked_add(dy.checked_mul(lane)?)?,
    ))
}

fn require_escape(p: &PlacedPort) -> Result<(i32, i32), RouteError> {
    escape_point_lane(p, 1).ok_or(RouteError::RoutingFailed)
}

fn column_hits_node(nodes: &[PlacedNode], x: i32, y0: i32, y1: i32) -> bool {
    nodes
        .iter()
        .any(|n| crate::wire_hits_node_interior(n, x, y0, x, y1))
}

fn row_hits_node(nodes: &[PlacedNode], y: i32, x0: i32, x1: i32) -> bool {
    nodes
        .iter()
        .any(|n| crate::wire_hits_node_interior(n, x0, y, x1, y))
}

fn checked_add_i32(a: i32, b: i32) -> Result<i32, RouteError> {
    a.checked_add(b).ok_or(RouteError::InvalidGraph)
}

fn translate_diagram(diagram: &mut RoutedDiagram, dx: i32, dy: i32) -> Result<(), RouteError> {
    for n in &mut diagram.nodes {
        n.x = n.x.checked_add(dx).ok_or(RouteError::InvalidGraph)?;
        n.y = n.y.checked_add(dy).ok_or(RouteError::InvalidGraph)?;
    }
    for p in &mut diagram.ports {
        p.x = p.x.checked_add(dx).ok_or(RouteError::InvalidGraph)?;
        p.y = p.y.checked_add(dy).ok_or(RouteError::InvalidGraph)?;
    }
    for s in &mut diagram.segments {
        s.x0 = s.x0.checked_add(dx).ok_or(RouteError::InvalidGraph)?;
        s.y0 = s.y0.checked_add(dy).ok_or(RouteError::InvalidGraph)?;
        s.x1 = s.x1.checked_add(dx).ok_or(RouteError::InvalidGraph)?;
        s.y1 = s.y1.checked_add(dy).ok_or(RouteError::InvalidGraph)?;
    }
    for v in &mut diagram.vias {
        v.x = v.x.checked_add(dx).ok_or(RouteError::InvalidGraph)?;
        v.y = v.y.checked_add(dy).ok_or(RouteError::InvalidGraph)?;
    }
    for c in &mut diagram.cells {
        c.x = c.x.checked_add(dx).ok_or(RouteError::InvalidGraph)?;
        c.y = c.y.checked_add(dy).ok_or(RouteError::InvalidGraph)?;
    }
    Ok(())
}

fn diagram_extents(diagram: &RoutedDiagram) -> Result<(i32, i32, i32, i32), RouteError> {
    let mut min_x = 0i32;
    let mut min_y = 0i32;
    let mut max_x = 0i32;
    let mut max_y = 0i32;
    let mut see = |x: i32, y: i32| {
        min_x = min_x.min(x);
        min_y = min_y.min(y);
        max_x = max_x.max(x);
        max_y = max_y.max(y);
    };
    for n in &diagram.nodes {
        see(n.x, n.y);
        see(
            n.x.checked_add(n.w as i32)
                .ok_or(RouteError::InvalidGraph)?,
            n.y.checked_add(n.h as i32)
                .ok_or(RouteError::InvalidGraph)?,
        );
    }
    for p in &diagram.ports {
        see(p.x, p.y);
    }
    for s in &diagram.segments {
        see(s.x0, s.y0);
        see(s.x1, s.y1);
    }
    for v in &diagram.vias {
        see(v.x, v.y);
    }
    Ok((min_x, min_y, max_x, max_y))
}

fn normalize_diagram_origin(diagram: &mut RoutedDiagram) -> Result<(), RouteError> {
    let (min_x, min_y, _, _) = diagram_extents(diagram)?;
    let dx = if min_x < 0 {
        min_x.checked_neg().ok_or(RouteError::InvalidGraph)?
    } else {
        0
    };
    let dy = if min_y < 0 {
        min_y.checked_neg().ok_or(RouteError::InvalidGraph)?
    } else {
        0
    };
    if dx != 0 || dy != 0 {
        translate_diagram(diagram, dx, dy)?;
    }
    let (_, _, max_x, max_y) = diagram_extents(diagram)?;
    diagram.bounds_w = checked_add_i32(max_x, 2)?;
    diagram.bounds_h = checked_add_i32(max_y, 2)?;
    Ok(())
}

struct RouteBuf<'a> {
    segments: &'a mut Vec<WireSegment>,
    vias: &'a mut Vec<Via>,
    cells: &'a mut Vec<BeltCell>,
    used_v: &'a mut IntervalMap,
    used_h: &'a mut IntervalMap,
    max_x: &'a mut i32,
    max_y: &'a mut i32,
    crossing_count: &'a mut u32,
    keepouts: &'a [(i32, i32, u32)],
}

fn point_on_ortho_segment(px: i32, py: i32, x0: i32, y0: i32, x1: i32, y1: i32) -> bool {
    if y0 == y1 {
        py == y0 && px >= x0.min(x1) && px <= x0.max(x1)
    } else if x0 == x1 {
        px == x0 && py >= y0.min(y1) && py <= y0.max(y1)
    } else {
        false
    }
}

fn segment_hits_foreign_keepout(
    keepouts: &[(i32, i32, u32)],
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    net_id: u32,
) -> bool {
    keepouts
        .iter()
        .any(|&(px, py, owner)| owner != net_id && point_on_ortho_segment(px, py, x0, y0, x1, y1))
}

fn path_hits_foreign_keepout(buf: &RouteBuf<'_>, pts: &[(i32, i32)], net_id: u32) -> bool {
    pts.windows(2)
        .any(|w| segment_hits_foreign_keepout(buf.keepouts, w[0].0, w[0].1, w[1].0, w[1].1, net_id))
}

fn planned_paths_block_ports(
    planned: &[Vec<(i32, i32)>],
    ports: &[PlacedPort],
    spine: &[(i32, i32)],
) -> bool {
    for (i, path) in planned.iter().enumerate() {
        for (j, other) in ports.iter().enumerate() {
            if i == j {
                continue;
            }
            let Some(esc) = escape_point_lane(other, 1) else {
                return true;
            };
            for w in path.windows(2) {
                if point_on_ortho_segment(other.x, other.y, w[0].0, w[0].1, w[1].0, w[1].1)
                    || point_on_ortho_segment(esc.0, esc.1, w[0].0, w[0].1, w[1].0, w[1].1)
                {
                    return true;
                }
            }
        }
    }
    if spine.len() >= 2 {
        for other in ports {
            let Some(esc) = escape_point_lane(other, 1) else {
                return true;
            };
            if point_on_ortho_segment(
                other.x, other.y, spine[0].0, spine[0].1, spine[1].0, spine[1].1,
            ) || point_on_ortho_segment(
                esc.0, esc.1, spine[0].0, spine[0].1, spine[1].0, spine[1].1,
            ) {
                return true;
            }
        }
    }
    false
}

/// Lazy outward walk from `origin` across `[lo, hi]`. Yields left, then right, at each step.
struct OutwardCoords {
    origin: i64,
    lo: i64,
    hi: i64,
    delta: u32,
    emit_right: bool,
    finished: bool,
}

fn outward_coords(origin: i32, lo: i32, hi: i32) -> OutwardCoords {
    OutwardCoords {
        origin: i64::from(origin),
        lo: i64::from(lo),
        hi: i64::from(hi),
        delta: 1,
        emit_right: false,
        finished: lo > hi,
    }
}

impl Iterator for OutwardCoords {
    type Item = i32;

    fn next(&mut self) -> Option<i32> {
        while !self.finished {
            let delta = i64::from(self.delta);
            if !self.emit_right {
                self.emit_right = true;
                let left = self.origin - delta;
                if left >= self.lo && left <= self.hi {
                    return Some(left as i32);
                }
                continue;
            }
            self.emit_right = false;
            let left = self.origin - delta;
            let right = self.origin + delta;
            let emit = if right >= self.lo && right <= self.hi {
                Some(right as i32)
            } else {
                None
            };
            let left_done = left < self.lo;
            let right_done = right > self.hi;
            if self.delta == u32::MAX || (left_done && right_done) {
                self.finished = true;
            } else {
                self.delta += 1;
            }
            if emit.is_some() {
                return emit;
            }
        }
        None
    }
}

fn port_keepouts(ports: &[PlacedPort], nets: &[crate::NetSpec]) -> Vec<(i32, i32, u32)> {
    let mut owner: BTreeMap<u32, u32> = BTreeMap::new();
    for net in nets {
        for &pid in &net.port_ids {
            owner.insert(pid, net.id);
        }
    }
    let mut keepouts = Vec::with_capacity(ports.len().saturating_mul(2));
    for p in ports {
        let net_id = owner.get(&p.id).copied().unwrap_or(u32::MAX);
        keepouts.push((p.x, p.y, net_id));
        if let Some(esc) = escape_point_lane(p, 1) {
            if esc != (p.x, p.y) {
                keepouts.push((esc.0, esc.1, net_id));
            }
        }
    }
    keepouts
}

#[allow(clippy::too_many_arguments)]
fn push_seg(
    buf: &mut RouteBuf<'_>,
    x0: i32,
    y0: i32,
    x1: i32,
    y1: i32,
    net_id: u32,
    layer: u8,
    flags: u8,
) {
    if x0 == x1 && y0 == y1 {
        return;
    }
    buf.segments.push(WireSegment {
        x0,
        y0,
        x1,
        y1,
        net_id,
        layer,
        flags,
    });
    *buf.max_x = (*buf.max_x).max(x0).max(x1);
    *buf.max_y = (*buf.max_y).max(y0).max(y1);
    if y0 == y1 {
        buf.used_h.occupy(y0, layer, x0, x1, net_id);
        buf.cells.push(BeltCell {
            x: x0,
            y: y0,
            incoming: Some(if x1 >= x0 { Side::West } else { Side::East }),
            outgoing: Some(if x1 >= x0 { Side::East } else { Side::West }),
            layer,
            is_via: false,
            net_id,
        });
    } else {
        buf.used_v.occupy(x0, layer, y0, y1, net_id);
        buf.cells.push(BeltCell {
            x: x0,
            y: y0,
            incoming: Some(if y1 >= y0 { Side::North } else { Side::South }),
            outgoing: Some(if y1 >= y0 { Side::South } else { Side::North }),
            layer,
            is_via: false,
            net_id,
        });
    }
}

fn push_via(buf: &mut RouteBuf<'_>, x: i32, y: i32, net_id: u32, from: u8, to: u8) {
    if from == to {
        return;
    }
    buf.vias.push(Via {
        x,
        y,
        net_id,
        from_layer: from,
        to_layer: to,
    });
    *buf.crossing_count = buf.crossing_count.saturating_add(1);
}

fn emit_polyline(
    buf: &mut RouteBuf<'_>,
    pts: &[(i32, i32)],
    net_id: u32,
    h_layer: u8,
    v_layer: u8,
    flags: u8,
) {
    for w in pts.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if x0 == x1 && y0 == y1 {
            continue;
        }
        if y0 == y1 {
            push_seg(buf, x0, y0, x1, y1, net_id, h_layer, flags);
            if h_layer != v_layer && x0 != x1 {
                // vias land at bends later
            }
        } else if x0 == x1 {
            push_seg(buf, x0, y0, x1, y1, net_id, v_layer, flags);
        } else {
            push_seg(buf, x0, y0, x1, y0, net_id, h_layer, flags);
            if h_layer != v_layer {
                push_via(buf, x1, y0, net_id, h_layer, v_layer);
            }
            push_seg(buf, x1, y0, x1, y1, net_id, v_layer, flags);
        }
    }
    // Insert vias at H/V bends.
    if h_layer != v_layer {
        for w in pts.windows(3) {
            let a = w[0];
            let b = w[1];
            let c = w[2];
            let ab_h = a.1 == b.1;
            let bc_h = b.1 == c.1;
            if ab_h != bc_h {
                push_via(buf, b.0, b.1, net_id, h_layer, v_layer);
            }
        }
        if pts.len() >= 2 {
            let a = pts[0];
            let b = pts[1];
            if a.1 == b.1 && h_layer != v_layer {
                // start on H, later vertical handled by bends
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn connect_escape_to_trunk(
    buf: &mut RouteBuf<'_>,
    nodes: &crate::Obstacles<'_>,
    start: (i32, i32),
    trunk_y: i32,
    net_id: u32,
    h_layer: u8,
    v_layer: u8,
    flags: u8,
    layers: usize,
    start_layer: u8,
) -> Result<i32, RouteError> {
    let (sx, sy) = start;
    let try_col = |x: i32, v_layer: u8| -> bool {
        buf.used_v.free(x, v_layer, sy, trunk_y, net_id)
            && nodes.hits(x, sy, x, trunk_y).next().is_none()
    };

    let mut chosen_x = sx;
    let mut chosen_l = v_layer;
    let mut found = false;
    if layers >= 2 {
        for cand in (1..layers).step_by(2) {
            if try_col(sx, cand as u8) {
                chosen_l = cand as u8;
                found = true;
                break;
            }
        }
    } else if try_col(sx, 0) {
        chosen_l = 0;
        found = true;
    }

    if !found {
        let mut step = 1i32;
        loop {
            for dir in [1i32, -1] {
                let Some(cx) = sx.checked_add(dir * step) else {
                    continue;
                };
                if try_col(cx, v_layer)
                    && nodes.hits(sx, sy, cx, sy).next().is_none()
                    && buf.used_h.free(sy, h_layer, sx, cx, net_id)
                {
                    chosen_x = cx;
                    chosen_l = if layers >= 2 { v_layer } else { 0 };
                    found = true;
                    break;
                }
            }
            if found {
                break;
            }
            step = step.checked_add(1).ok_or(RouteError::RoutingFailed)?;
            if step > 4096 {
                return Err(RouteError::RoutingFailed);
            }
        }
    }

    if chosen_x != sx {
        if start_layer != h_layer {
            push_via(buf, sx, sy, net_id, start_layer, h_layer);
        }
        push_seg(buf, sx, sy, chosen_x, sy, net_id, h_layer, flags);
        if h_layer != chosen_l {
            push_via(buf, chosen_x, sy, net_id, h_layer, chosen_l);
        }
    } else if start_layer != chosen_l {
        push_via(buf, sx, sy, net_id, start_layer, chosen_l);
    }
    if sy != trunk_y {
        push_seg(
            buf, chosen_x, sy, chosen_x, trunk_y, net_id, chosen_l, flags,
        );
        if chosen_l != h_layer {
            push_via(buf, chosen_x, trunk_y, net_id, chosen_l, h_layer);
        }
    }
    Ok(chosen_x)
}

fn segment_on_node_boundary(nodes: &[PlacedNode], x0: i32, y0: i32, x1: i32, y1: i32) -> bool {
    nodes.iter().any(|n| {
        let nx0 = n.x;
        let ny0 = n.y;
        let Some(nx1) = n.x.checked_add(n.w as i32) else {
            return false;
        };
        let Some(ny1) = n.y.checked_add(n.h as i32) else {
            return false;
        };
        if x0 == x1 && (x0 == nx0 || x0 == nx1) {
            let (lo, hi) = (y0.min(y1), y0.max(y1));
            lo < ny1 && hi > ny0
        } else if y0 == y1 && (y0 == ny0 || y0 == ny1) {
            let (lo, hi) = (x0.min(x1), x0.max(x1));
            lo < nx1 && hi > nx0
        } else {
            false
        }
    })
}

fn path_legal(buf: &RouteBuf<'_>, nodes: &[PlacedNode], pts: &[(i32, i32)], net_id: u32) -> bool {
    for w in pts.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if x0 == x1 && y0 == y1 {
            continue;
        }
        if x0 != x1 && y0 != y1 {
            return false;
        }
        if segment_on_node_boundary(nodes, x0, y0, x1, y1) {
            return false;
        }
        if segment_hits_foreign_keepout(buf.keepouts, x0, y0, x1, y1, net_id) {
            return false;
        }
        if y0 == y1 {
            if row_hits_node(nodes, y0, x0, x1)
                || !buf.used_h.free(y0, 0, x0, x1, net_id)
                || buf.used_v.crosses_foreign(y0, x0, x1, net_id)
            {
                return false;
            }
        } else if column_hits_node(nodes, x0, y0, y1)
            || !buf.used_v.free(x0, 0, y0, y1, net_id)
            || buf.used_h.crosses_foreign(x0, y0, y1, net_id)
        {
            return false;
        }
    }
    true
}

fn path_legal_occupy_only(buf: &RouteBuf<'_>, pts: &[(i32, i32)], net_id: u32) -> bool {
    for w in pts.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        if y0 == y1 {
            if !buf.used_h.free(y0, 0, x0, x1, net_id)
                || buf.used_v.crosses_foreign(y0, x0, x1, net_id)
            {
                return false;
            }
        } else if x0 == x1
            && (!buf.used_v.free(x0, 0, y0, y1, net_id)
                || buf.used_h.crosses_foreign(x0, y0, y1, net_id))
        {
            return false;
        }
    }
    true
}

fn emit_path(buf: &mut RouteBuf<'_>, pts: &[(i32, i32)], net_id: u32, flags: u8) {
    for w in pts.windows(2) {
        push_seg(buf, w[0].0, w[0].1, w[1].0, w[1].1, net_id, 0, flags);
    }
}

fn stub_legal(buf: &RouteBuf<'_>, nodes: &[PlacedNode], p: &PlacedPort, net_id: u32) -> bool {
    let start = (p.x, p.y);
    let Some(esc) = escape_point_lane(p, 1) else {
        return false;
    };
    if start == esc {
        return true;
    }
    let stub = [start, esc];
    !(row_hits_node(nodes, p.y, p.x, esc.0)
        || column_hits_node(nodes, p.x, p.y, esc.1)
        || !path_legal_occupy_only(buf, &stub, net_id)
        || path_hits_foreign_keepout(buf, &stub, net_id))
}

fn connect_to_vspine(
    buf: &RouteBuf<'_>,
    nodes: &[PlacedNode],
    esc: (i32, i32),
    spine_x: i32,
    net_id: u32,
    y_lo: i32,
    y_hi: i32,
) -> Option<Vec<(i32, i32)>> {
    let direct = vec![esc, (spine_x, esc.1)];
    if path_legal(buf, nodes, &direct, net_id) {
        return Some(direct);
    }
    for gy in outward_coords(esc.1, y_lo, y_hi) {
        let detour = vec![esc, (esc.0, gy), (spine_x, gy)];
        if path_legal(buf, nodes, &detour, net_id) {
            return Some(detour);
        }
    }
    None
}

fn connect_to_hspine(
    buf: &RouteBuf<'_>,
    nodes: &[PlacedNode],
    esc: (i32, i32),
    spine_y: i32,
    net_id: u32,
    x_lo: i32,
    x_hi: i32,
) -> Option<Vec<(i32, i32)>> {
    let direct = vec![esc, (esc.0, spine_y)];
    if path_legal(buf, nodes, &direct, net_id) {
        return Some(direct);
    }
    for gx in outward_coords(esc.0, x_lo, x_hi) {
        let detour = vec![esc, (gx, esc.1), (gx, spine_y)];
        if path_legal(buf, nodes, &detour, net_id) {
            return Some(detour);
        }
    }
    None
}

#[allow(clippy::too_many_arguments)]
fn try_vertical_spine(
    buf: &mut RouteBuf<'_>,
    nodes: &[PlacedNode],
    ports: &[PlacedPort],
    net_id: u32,
    flags: u8,
    spine_x: i32,
    y_lo: i32,
    y_hi: i32,
    max_right: i32,
    max_bottom: i32,
) -> bool {
    let mut planned: Vec<Vec<(i32, i32)>> = Vec::new();
    let mut ys = Vec::new();
    for p in ports {
        if !stub_legal(buf, nodes, p, net_id) {
            return false;
        }
        let start = (p.x, p.y);
        let Some(esc) = escape_point_lane(p, 1) else {
            return false;
        };
        let Some(path) = connect_to_vspine(buf, nodes, esc, spine_x, net_id, y_lo, y_hi) else {
            return false;
        };
        if let Some(&(_, y)) = path.last() {
            ys.push(y);
        }
        let mut full = vec![start];
        full.extend(path);
        planned.push(full);
    }
    if ys.is_empty() {
        return false;
    }
    let y0 = *ys.iter().min().unwrap();
    let y1 = *ys.iter().max().unwrap();
    let spine = [(spine_x, y0), (spine_x, y1)];
    if y0 != y1 && !path_legal(buf, nodes, &spine, net_id) {
        return false;
    }
    if planned
        .iter()
        .any(|path| path_hits_foreign_keepout(buf, path, net_id))
        || (y0 != y1 && path_hits_foreign_keepout(buf, &spine, net_id))
        || planned_paths_block_ports(&planned, ports, &spine)
    {
        return false;
    }
    for path in &planned {
        emit_path(buf, path, net_id, flags);
    }
    if y0 != y1 {
        emit_path(buf, &spine, net_id, flags);
    }
    *buf.max_x = (*buf.max_x).max(spine_x).max(max_right);
    *buf.max_y = (*buf.max_y).max(y1).max(max_bottom);
    if spine_x < 0 {
        *buf.max_x = (*buf.max_x).max(0);
    }
    true
}

#[allow(clippy::too_many_arguments)]
fn try_horizontal_spine(
    buf: &mut RouteBuf<'_>,
    nodes: &[PlacedNode],
    ports: &[PlacedPort],
    net_id: u32,
    flags: u8,
    spine_y: i32,
    x_lo: i32,
    x_hi: i32,
    max_right: i32,
    max_bottom: i32,
) -> bool {
    let mut planned: Vec<Vec<(i32, i32)>> = Vec::new();
    let mut xs = Vec::new();
    for p in ports {
        if !stub_legal(buf, nodes, p, net_id) {
            return false;
        }
        let start = (p.x, p.y);
        let Some(esc) = escape_point_lane(p, 1) else {
            return false;
        };
        let Some(path) = connect_to_hspine(buf, nodes, esc, spine_y, net_id, x_lo, x_hi) else {
            return false;
        };
        if let Some(&(x, _)) = path.last() {
            xs.push(x);
        }
        let mut full = vec![start];
        full.extend(path);
        planned.push(full);
    }
    if xs.is_empty() {
        return false;
    }
    let x0 = *xs.iter().min().unwrap();
    let x1 = *xs.iter().max().unwrap();
    let spine = [(x0, spine_y), (x1, spine_y)];
    if x0 != x1 && !path_legal(buf, nodes, &spine, net_id) {
        return false;
    }
    if planned
        .iter()
        .any(|path| path_hits_foreign_keepout(buf, path, net_id))
        || (x0 != x1 && path_hits_foreign_keepout(buf, &spine, net_id))
        || planned_paths_block_ports(&planned, ports, &spine)
    {
        return false;
    }
    for path in &planned {
        emit_path(buf, path, net_id, flags);
    }
    if x0 != x1 {
        emit_path(buf, &spine, net_id, flags);
    }
    *buf.max_x = (*buf.max_x).max(x1).max(max_right);
    *buf.max_y = (*buf.max_y).max(spine_y).max(max_bottom);
    if spine_y < 0 {
        *buf.max_y = (*buf.max_y).max(0);
    }
    true
}

fn route_single_layer_net(
    buf: &mut RouteBuf<'_>,
    nodes: &[PlacedNode],
    ports: &[PlacedPort],
    net_id: u32,
    flags: u8,
    track_i: usize,
) -> Result<(), RouteError> {
    let min_left = nodes.iter().map(|n| n.x).min().unwrap_or(0);
    let mut max_right = 0i32;
    for n in nodes {
        max_right = max_right.max(
            n.x.checked_add(n.w as i32)
                .ok_or(RouteError::InvalidGraph)?,
        );
    }
    let min_top = nodes.iter().map(|n| n.y).min().unwrap_or(0);
    let mut max_bottom = 0i32;
    for n in nodes {
        max_bottom = max_bottom.max(
            n.y.checked_add(n.h as i32)
                .ok_or(RouteError::InvalidGraph)?,
        );
    }
    let prefer_h = ports
        .iter()
        .all(|p| matches!(p.side, Side::North | Side::South));
    let track = i32::try_from(track_i).map_err(|_| RouteError::RoutingFailed)?;

    for extra in 0..32i32 {
        let pad = extra.checked_mul(2).ok_or(RouteError::RoutingFailed)?;
        let track_pad = track.checked_mul(2).ok_or(RouteError::RoutingFailed)?;
        let right = max_right
            .checked_add(2)
            .and_then(|v| v.checked_add(track_pad))
            .and_then(|v| v.checked_add(pad))
            .ok_or(RouteError::RoutingFailed)?;
        let left = min_left
            .checked_sub(2)
            .and_then(|v| v.checked_sub(track_pad))
            .and_then(|v| v.checked_sub(pad))
            .ok_or(RouteError::RoutingFailed)?;
        let top = min_top
            .checked_sub(2)
            .and_then(|v| v.checked_sub(track_pad))
            .and_then(|v| v.checked_sub(pad))
            .ok_or(RouteError::RoutingFailed)?;
        let bottom = max_bottom
            .checked_add(2)
            .and_then(|v| v.checked_add(track_pad))
            .and_then(|v| v.checked_add(pad))
            .ok_or(RouteError::RoutingFailed)?;
        let detour = 8i32.checked_add(pad).ok_or(RouteError::RoutingFailed)?;
        let y_lo = min_top
            .checked_sub(detour)
            .ok_or(RouteError::RoutingFailed)?;
        let y_hi = max_bottom
            .checked_add(detour)
            .ok_or(RouteError::RoutingFailed)?;
        let x_lo = min_left
            .checked_sub(detour)
            .ok_or(RouteError::RoutingFailed)?;
        let x_hi = max_right
            .checked_add(detour)
            .ok_or(RouteError::RoutingFailed)?;

        let v_spines = if ports.iter().all(|p| p.side == Side::West) {
            [left, right]
        } else {
            [right, left]
        };
        let h_spines = if ports.iter().all(|p| p.side == Side::South) {
            [bottom, top]
        } else {
            [top, bottom]
        };
        let v_first = !prefer_h;
        if v_first {
            for spine_x in v_spines {
                if try_vertical_spine(
                    buf, nodes, ports, net_id, flags, spine_x, y_lo, y_hi, max_right, max_bottom,
                ) {
                    return Ok(());
                }
            }
        }
        for spine_y in h_spines {
            if try_horizontal_spine(
                buf, nodes, ports, net_id, flags, spine_y, x_lo, x_hi, max_right, max_bottom,
            ) {
                return Ok(());
            }
        }
        if !v_first {
            for spine_x in v_spines {
                if try_vertical_spine(
                    buf, nodes, ports, net_id, flags, spine_x, y_lo, y_hi, max_right, max_bottom,
                ) {
                    return Ok(());
                }
            }
        }
    }
    Err(RouteError::RoutingFailed)
}

pub fn layout_and_route(
    graph: &PortGraph,
    opts: &RouteOptions,
) -> Result<RoutedDiagram, RouteError> {
    if opts.layer_count == 0 || opts.layer_count > 16 {
        return Err(RouteError::InvalidLayerCount);
    }
    if opts.max_zoom > MAX_ZOOM {
        return Err(RouteError::InvalidMaxZoom);
    }
    if !opts.tile_size_m.is_finite() || opts.tile_size_m <= 0.0 {
        return Err(RouteError::InvalidScale);
    }
    if !opts.target_aspect_ratio.is_finite() || opts.target_aspect_ratio < 0.0 {
        return Err(RouteError::InvalidHeader);
    }

    let (nodes, ports, base_w, base_h, layout_crossings) = compute_layout(graph, opts)?;
    // compute_layout orders both tables by id. Validated references are present.
    let mut is_parent = vec![false; nodes.len()];
    for n in &nodes {
        if n.parent_id != u32::MAX {
            if let Ok(p) = nodes.binary_search_by_key(&n.parent_id, |n| n.id) {
                is_parent[p] = true;
            }
        }
    }
    let obstacles: Vec<PlacedNode> = nodes
        .iter()
        .copied()
        .enumerate()
        .filter(|(i, _)| !is_parent[*i])
        .map(|(_, n)| n)
        .collect();

    let mut routed_nets: Vec<RoutedNet> = Vec::with_capacity(graph.nets.len());
    let mut segments: Vec<WireSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut cells: Vec<BeltCell> = Vec::new();
    let mut max_x = base_w;
    let mut max_y = base_h;
    let mut crossing_count = layout_crossings as u32;

    let layers = opts.layer_count as usize;
    let mut used_v = IntervalMap::columns(&ports, layers);
    let mut used_h = IntervalMap::default();
    let keepouts = if layers == 1 {
        port_keepouts(&ports, &graph.nets)
    } else {
        Vec::new()
    };
    let obstacle_index = crate::Obstacles::new(obstacles.iter());
    let min_top = nodes.iter().map(|n| n.y).min().unwrap_or(0);
    let mut stub_ports = Vec::new();

    let mut net_indices: Vec<usize> = (0..graph.nets.len()).collect();
    net_indices.sort_by_key(|&i| graph.nets[i].id);

    let cdt_cache = if opts.mode == RouteMode::CdtSleeve {
        let mut pts: Vec<Pt2> = Vec::new();
        for p in &ports {
            pts.push(Pt2 {
                x: p.x as f64,
                y: p.y as f64,
            });
        }
        for n in &obstacles {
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
        Some(CdtCache::build(&pts))
    } else {
        None
    };

    for (track_i, ni) in net_indices.into_iter().enumerate() {
        let net = &graph.nets[ni];
        let seg_start = segments.len() as u32;
        let base_layer = if layers >= 2 {
            let h_pairs = layers.div_ceil(2);
            (((net.preferred_layer as usize) % h_pairs) * 2) as u8
        } else {
            0
        };
        let vert_layer = if layers >= 2 {
            (base_layer + 1).min((layers - 1) as u8)
        } else {
            0
        };
        let is_bus = u8::from(net.kind == 1 || opts.mode == RouteMode::BusRail);

        if net.port_ids.len() >= 2 {
            stub_ports.clear();
            for &pid in &net.port_ids {
                let i = ports
                    .binary_search_by_key(&pid, |p| p.id)
                    .map_err(|_| RouteError::MissingPort)?;
                stub_ports.push(ports[i]);
            }

            let mut buf = RouteBuf {
                segments: &mut segments,
                vias: &mut vias,
                cells: &mut cells,
                used_v: &mut used_v,
                used_h: &mut used_h,
                max_x: &mut max_x,
                max_y: &mut max_y,
                crossing_count: &mut crossing_count,
                keepouts: &keepouts,
            };

            if layers == 1 {
                route_single_layer_net(
                    &mut buf,
                    &obstacles,
                    &stub_ports,
                    net.id,
                    u8::from(net.kind == 1),
                    track_i,
                )?;
            } else if opts.mode == RouteMode::CdtSleeve {
                let sleeve_flags = u8::from(net.kind == 1) | 2;
                let p0 = stub_ports[0];
                let e0 = require_escape(&p0)?;
                let stub0 = if p0.y == e0.1 { base_layer } else { vert_layer };
                push_seg(
                    &mut buf,
                    p0.x,
                    p0.y,
                    e0.0,
                    e0.1,
                    net.id,
                    stub0,
                    sleeve_flags,
                );
                if stub0 != base_layer {
                    push_via(&mut buf, e0.0, e0.1, net.id, stub0, base_layer);
                }
                for p1 in stub_ports.iter().skip(1) {
                    let e1 = require_escape(p1)?;
                    let stub1 = if p1.y == e1.1 { base_layer } else { vert_layer };
                    push_seg(
                        &mut buf,
                        p1.x,
                        p1.y,
                        e1.0,
                        e1.1,
                        net.id,
                        stub1,
                        sleeve_flags,
                    );
                    if stub1 != base_layer {
                        push_via(&mut buf, e1.0, e1.1, net.id, stub1, base_layer);
                    }
                    let pts = route_cdt_sleeve_nodes(e0, e1, &obstacles, cdt_cache.as_ref())?;
                    emit_polyline(&mut buf, &pts, net.id, base_layer, vert_layer, sleeve_flags);
                    if vert_layer != base_layer {
                        push_via(&mut buf, e0.0, e0.1, net.id, base_layer, vert_layer);
                        push_via(&mut buf, e1.0, e1.1, net.id, base_layer, vert_layer);
                    }
                }
            } else {
                // ChannelGrid uses in-gap channels. BusRail uses rails below the layout.
                let trunk_y = if opts.mode == RouteMode::ChannelGrid {
                    // ChannelGrid trunks sit in the gap above the layout, not on BusRail rails.
                    let track = i32::try_from(track_i).map_err(|_| RouteError::InvalidGraph)?;
                    min_top
                        .checked_sub(3)
                        .and_then(|v| v.checked_sub(track.checked_mul(2)?))
                        .ok_or(RouteError::InvalidGraph)?
                } else {
                    let track = i32::try_from(track_i).map_err(|_| RouteError::InvalidGraph)?;
                    base_h
                        .checked_add(2)
                        .and_then(|v| v.checked_add(track.checked_mul(2)?))
                        .ok_or(RouteError::InvalidGraph)?
                };
                *buf.max_y = (*buf.max_y).max(trunk_y);

                let mut min_tx = i32::MAX;
                let mut max_tx = i32::MIN;
                for p in &stub_ports {
                    let esc = require_escape(p)?;
                    let stub_layer = if p.y == esc.1 { base_layer } else { vert_layer };
                    push_seg(&mut buf, p.x, p.y, esc.0, esc.1, net.id, stub_layer, is_bus);
                    let chosen = match connect_escape_to_trunk(
                        &mut buf,
                        &obstacle_index,
                        esc,
                        trunk_y,
                        net.id,
                        base_layer,
                        vert_layer,
                        is_bus,
                        layers,
                        stub_layer,
                    ) {
                        Ok(x) => x,
                        Err(_) => {
                            let path =
                                crate::cdt::route_ortho_avoid(esc, (esc.0, trunk_y), &obstacles)?;
                            emit_polyline(&mut buf, &path, net.id, base_layer, vert_layer, is_bus);
                            if vert_layer != base_layer {
                                push_via(&mut buf, esc.0, trunk_y, net.id, vert_layer, base_layer);
                            }
                            esc.0
                        }
                    };
                    min_tx = min_tx.min(chosen);
                    max_tx = max_tx.max(chosen);
                }
                if min_tx < max_tx {
                    push_seg(
                        &mut buf, min_tx, trunk_y, max_tx, trunk_y, net.id, base_layer, is_bus,
                    );
                }
            }
        }

        let seg_count = (segments.len() as u32) - seg_start;
        routed_nets.push(RoutedNet {
            net_id: net.id,
            kind: net.kind,
            layer: base_layer,
            seg_start,
            seg_count,
            port_ids: net.port_ids.clone(),
        });
    }

    let mut flags = 0u8;
    if opts.origin_bottom_left {
        flags |= FLAG_ORIGIN_BOTTOM_LEFT;
    }
    if opts.mode == RouteMode::CdtSleeve {
        flags |= FLAG_HAS_SLEEVES;
    }

    let mut diagram = RoutedDiagram {
        flags,
        route_mode: opts.mode,
        layer_count: opts.layer_count,
        tile_size_m: opts.tile_size_m,
        target_aspect_ratio: opts.target_aspect_ratio,
        bounds_w: checked_add_i32(max_x, 2)?,
        bounds_h: checked_add_i32(max_y, 2)?,
        crossing_count,
        nodes,
        ports,
        nets: routed_nets,
        segments,
        vias,
        cells,
        pyramid: Default::default(),
    };

    normalize_diagram_origin(&mut diagram)?;

    if opts.max_zoom > 0 {
        diagram.pyramid = try_build_tile_pyramid(&diagram, opts.max_zoom)?;
        if !diagram.pyramid.tiles.is_empty() {
            diagram.flags |= FLAG_HAS_TILE_PYRAMID;
        }
    }

    let cert = verify_connectivity(graph, &diagram);
    if cert.certified {
        if let Ok(bytes) = encode_sor1(&diagram) {
            if let Ok(decoded) = decode_sor1(&bytes) {
                if verify_connectivity(graph, &decoded).certified {
                    diagram.flags |= FLAG_CERTIFIED;
                }
            }
        }
    }

    Ok(diagram)
}

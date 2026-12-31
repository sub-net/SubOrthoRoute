//! Stage 3: deterministic multi-layer orthogonal channel/bus router + CDT sleeve fallback.

use alloc::collections::BTreeMap;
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

type IntervalMap = BTreeMap<(i32, u8), Vec<(i32, i32, u32)>>;

fn escape_point(p: &PlacedPort) -> (i32, i32) {
    let (dx, dy) = p.side.normal();
    (p.x + dx, p.y + dy)
}

fn column_hits_node(nodes: &[PlacedNode], x: i32, y0: i32, y1: i32) -> bool {
    let (lo, hi) = (y0.min(y1), y0.max(y1));
    nodes.iter().any(|n| {
        let nx0 = n.x;
        let nx1 = n.x.saturating_add(n.w as i32);
        let ny0 = n.y;
        let ny1 = n.y.saturating_add(n.h as i32);
        x > nx0 && x < nx1 && lo.max(ny0 + 1) <= hi.min(ny1 - 1)
    })
}

fn row_hits_node(nodes: &[PlacedNode], y: i32, x0: i32, x1: i32) -> bool {
    let (lo, hi) = (x0.min(x1), x0.max(x1));
    nodes.iter().any(|n| {
        let nx0 = n.x;
        let nx1 = n.x.saturating_add(n.w as i32);
        let ny0 = n.y;
        let ny1 = n.y.saturating_add(n.h as i32);
        y > ny0 && y < ny1 && lo.max(nx0 + 1) <= hi.min(nx1 - 1)
    })
}

fn free_v(map: &IntervalMap, x: i32, layer: u8, y0: i32, y1: i32, net_id: u32) -> bool {
    let (lo, hi) = (y0.min(y1), y0.max(y1));
    map.get(&(x, layer)).is_none_or(|list| {
        list.iter()
            .all(|&(a, b, oid)| oid == net_id || hi <= a || lo >= b)
    })
}

fn free_h(map: &IntervalMap, y: i32, layer: u8, x0: i32, x1: i32, net_id: u32) -> bool {
    let (lo, hi) = (x0.min(x1), x0.max(x1));
    map.get(&(y, layer)).is_none_or(|list| {
        list.iter()
            .all(|&(a, b, oid)| oid == net_id || hi <= a || lo >= b)
    })
}

fn occupy_v(map: &mut IntervalMap, x: i32, layer: u8, y0: i32, y1: i32, net_id: u32) {
    let (lo, hi) = (y0.min(y1), y0.max(y1));
    map.entry((x, layer)).or_default().push((lo, hi, net_id));
}

fn occupy_h(map: &mut IntervalMap, y: i32, layer: u8, x0: i32, x1: i32, net_id: u32) {
    let (lo, hi) = (x0.min(x1), x0.max(x1));
    map.entry((y, layer)).or_default().push((lo, hi, net_id));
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
        occupy_h(buf.used_h, y0, layer, x0, x1, net_id);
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
        occupy_v(buf.used_v, x0, layer, y0, y1, net_id);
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
    nodes: &[PlacedNode],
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
        !column_hits_node(nodes, x, sy, trunk_y)
            && free_v(buf.used_v, x, v_layer, sy, trunk_y, net_id)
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
                let cx = sx + dir * step;
                if try_col(cx, v_layer)
                    && !row_hits_node(nodes, sy, sx, cx)
                    && free_h(buf.used_h, sy, h_layer, sx, cx, net_id)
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
            step += 1;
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

fn route_single_layer_net(
    buf: &mut RouteBuf<'_>,
    nodes: &[PlacedNode],
    ports: &[PlacedPort],
    net_id: u32,
    flags: u8,
    track_i: usize,
    bounds_w: i32,
) -> Result<(), RouteError> {
    // Each net owns a unique column to the right of the layout. Ports jog to that
    // column on their escape row, then the column joins the net. Later nets sit
    // further right so their jogs do not share a column with earlier nets.
    let col = bounds_w + 4 + (track_i as i32) * 2;
    let mut ys = Vec::new();
    for p in ports {
        let esc = escape_point(p);
        push_seg(buf, p.x, p.y, esc.0, esc.1, net_id, 0, flags);
        if esc.0 != col {
            if row_hits_node(nodes, esc.1, esc.0, col)
                || !free_h(buf.used_h, esc.1, 0, esc.0, col, net_id)
            {
                return Err(RouteError::RoutingFailed);
            }
            push_seg(buf, esc.0, esc.1, col, esc.1, net_id, 0, flags);
        }
        ys.push(esc.1);
    }
    if let (Some(&min_y), Some(&max_y)) = (ys.iter().min(), ys.iter().max()) {
        if min_y < max_y {
            push_seg(buf, col, min_y, col, max_y, net_id, 0, flags);
        }
    }
    Ok(())
}

/// Run Stages 1–5 end-to-end: layout, port-group ordering, ARCOL compaction,
/// multi-layer routing, tile pyramid generation, and round-trip connectivity certification.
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
    let port_map: BTreeMap<u32, PlacedPort> = ports.iter().map(|&p| (p.id, p)).collect();

    let mut routed_nets: Vec<RoutedNet> = Vec::with_capacity(graph.nets.len());
    let mut segments: Vec<WireSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut cells: Vec<BeltCell> = Vec::new();
    let mut max_x = base_w;
    let mut max_y = base_h;
    let mut crossing_count = layout_crossings as u32;

    let layers = opts.layer_count as usize;
    let mut used_v: IntervalMap = BTreeMap::new();
    let mut used_h: IntervalMap = BTreeMap::new();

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
        for n in &nodes {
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
            let mut stub_ports: Vec<PlacedPort> = Vec::with_capacity(net.port_ids.len());
            for &pid in &net.port_ids {
                stub_ports.push(port_map[&pid]);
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
            };

            if layers == 1 {
                route_single_layer_net(
                    &mut buf,
                    &nodes,
                    &stub_ports,
                    net.id,
                    u8::from(net.kind == 1),
                    track_i,
                    base_w,
                )?;
            } else if opts.mode == RouteMode::CdtSleeve {
                let sleeve_flags = u8::from(net.kind == 1) | 2;
                let p0 = stub_ports[0];
                let e0 = escape_point(&p0);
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
                    let e1 = escape_point(p1);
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
                    let pts = route_cdt_sleeve_nodes(e0, e1, &nodes, cdt_cache.as_ref());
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
                    let min_top = nodes.iter().map(|n| n.y).min().unwrap_or(0);
                    min_top.saturating_sub(3 + (track_i as i32) * 2)
                } else {
                    base_h + 2 + (track_i as i32) * 2
                };
                *buf.max_y = (*buf.max_y).max(trunk_y);

                let mut min_tx = i32::MAX;
                let mut max_tx = i32::MIN;
                for p in &stub_ports {
                    let esc = escape_point(p);
                    let stub_layer = if p.y == esc.1 { base_layer } else { vert_layer };
                    push_seg(&mut buf, p.x, p.y, esc.0, esc.1, net.id, stub_layer, is_bus);
                    let chosen = match connect_escape_to_trunk(
                        &mut buf, &nodes, esc, trunk_y, net.id, base_layer, vert_layer, is_bus,
                        layers, stub_layer,
                    ) {
                        Ok(x) => x,
                        Err(_) => {
                            let path = crate::cdt::route_ortho_avoid(esc, (esc.0, trunk_y), &nodes);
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
        bounds_w: max_x + 2,
        bounds_h: max_y + 2,
        crossing_count,
        nodes,
        ports,
        nets: routed_nets,
        segments,
        vias,
        cells,
        pyramid: Default::default(),
    };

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

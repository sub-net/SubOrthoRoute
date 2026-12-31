//! Stage 3: deterministic multi-layer orthogonal channel/bus router + CDT sleeve fallback.

use alloc::collections::BTreeMap;
use alloc::vec::Vec;

use crate::cdt::route_cdt_sleeve_ortho;
use crate::layout::compute_layout;
use crate::pyramid::build_tile_pyramid;
use crate::verify::verify_connectivity;
use crate::{
    BeltCell, PlacedPort, PortGraph, RouteError, RouteMode, RouteOptions, RoutedDiagram, RoutedNet,
    Side, Via, WireSegment, FLAG_CERTIFIED, FLAG_HAS_SLEEVES, FLAG_HAS_TILE_PYRAMID,
    FLAG_ORIGIN_BOTTOM_LEFT,
};

/// Run Stages 1–5 end-to-end: layout, port-group ordering, ARCOL compaction,
/// multi-layer routing, tile pyramid generation, and round-trip connectivity certification.
pub fn layout_and_route(
    graph: &PortGraph,
    opts: &RouteOptions,
) -> Result<RoutedDiagram, RouteError> {
    if opts.layer_count == 0 || opts.layer_count > 16 {
        return Err(RouteError::InvalidLayerCount);
    }
    if !opts.tile_size_m.is_finite() || opts.tile_size_m <= 0.0 {
        return Err(RouteError::InvalidScale);
    }
    if !opts.target_aspect_ratio.is_finite() || opts.target_aspect_ratio < 0.0 {
        return Err(RouteError::InvalidHeader);
    }

    let (nodes, ports, base_w, base_h, layout_crossings) = compute_layout(graph, opts)?;
    let port_map: BTreeMap<u32, PlacedPort> = ports.iter().map(|&p| (p.id, p)).collect();

    // Assign each net a distinct trunk rail offset on alternating H/V layers so segments
    // of distinct nets never overlap collinearly on the same layer.
    let mut routed_nets: Vec<RoutedNet> = Vec::with_capacity(graph.nets.len());
    let mut segments: Vec<WireSegment> = Vec::new();
    let mut vias: Vec<Via> = Vec::new();
    let mut cells: Vec<BeltCell> = Vec::new();
    let mut max_x = base_w;
    let mut max_y = base_h;
    let mut crossing_count = layout_crossings as u32;

    let layers = opts.layer_count as usize;
    let obstacle_corners: Vec<(i32, i32)> = nodes
        .iter()
        .flat_map(|n| {
            [
                (n.x - 1, n.y - 1),
                (n.x + n.w as i32 + 1, n.y - 1),
                (n.x - 1, n.y + n.h as i32 + 1),
                (n.x + n.w as i32 + 1, n.y + n.h as i32 + 1),
            ]
        })
        .collect();

    type IntervalMap = BTreeMap<(i32, u8), Vec<(i32, i32, u32)>>;
    // Track occupied collinear intervals per (coord, layer) to guarantee zero illegal overlaps.
    let mut used_v: IntervalMap = BTreeMap::new();
    let mut used_h: IntervalMap = BTreeMap::new();
    let free_v = |map: &IntervalMap, x: i32, layer: u8, y0: i32, y1: i32, net_id: u32| -> bool {
        let (lo, hi) = (y0.min(y1), y0.max(y1));
        map.get(&(x, layer)).is_none_or(|list| {
            list.iter()
                .all(|&(a, b, oid)| oid == net_id || hi <= a || lo >= b)
        })
    };
    let free_h = |map: &IntervalMap, y: i32, layer: u8, x0: i32, x1: i32, net_id: u32| -> bool {
        let (lo, hi) = (x0.min(x1), x0.max(x1));
        map.get(&(y, layer)).is_none_or(|list| {
            list.iter()
                .all(|&(a, b, oid)| oid == net_id || hi <= a || lo >= b)
        })
    };

    // Sort nets deterministically by ID.
    let mut net_indices: Vec<usize> = (0..graph.nets.len()).collect();
    net_indices.sort_by_key(|&i| graph.nets[i].id);

    for (track_i, ni) in net_indices.into_iter().enumerate() {
        let net = &graph.nets[ni];
        let seg_start = segments.len() as u32;
        let base_layer = if layers >= 2 {
            // Strict H/V layer parity: even layers carry horizontal trunks, odd layers carry vertical drops.
            let h_pairs = layers.div_ceil(2);
            (((net.preferred_layer as usize) % h_pairs) * 2) as u8
        } else {
            0
        };

        if net.port_ids.len() >= 2 {
            // Assign dedicated per-net Manhattan corridor coordinate outside node interiors.
            let trunk_y = base_h + 2 + (track_i as i32) * 2;
            let vert_layer = if layers >= 2 {
                (base_layer + 1).min((layers - 1) as u8)
            } else {
                0
            };
            let is_bus = u8::from(net.kind == 1);

            if opts.mode == RouteMode::CdtSleeve {
                let p0 = port_map[&net.port_ids[0]];
                for &pid in &net.port_ids[1..] {
                    let p1 = port_map[&pid];
                    let pts = route_cdt_sleeve_ortho((p0.x, p0.y), (p1.x, p1.y), &obstacle_corners);
                    for w in pts.windows(2) {
                        if w[0] != w[1] {
                            segments.push(WireSegment {
                                x0: w[0].0,
                                y0: w[0].1,
                                x1: w[1].0,
                                y1: w[1].1,
                                net_id: net.id,
                                layer: base_layer,
                                flags: is_bus | 2,
                            });
                            max_x = max_x.max(w[0].0).max(w[1].0);
                            max_y = max_y.max(w[0].1).max(w[1].1);
                        }
                    }
                }
            } else {
                // Dedicated multi-layer Manhattan drop-lane routing:
                // Horizontal segments stay on even layers and vertical drops stay on odd layers,
                // linked by explicit Vias so perpendicular crossings never short!
                let mut stub_ports: Vec<PlacedPort> = Vec::with_capacity(net.port_ids.len());
                for &pid in &net.port_ids {
                    stub_ports.push(port_map[&pid]);
                }
                max_y = max_y.max(trunk_y);

                let mut min_tx = i32::MAX;
                let mut max_tx = i32::MIN;
                for (p_i, p) in stub_ports.iter().enumerate() {
                    max_x = max_x.max(p.x);
                    let mut chosen_x = p.x;
                    let mut chosen_l = vert_layer;
                    let mut found_direct = false;
                    // Search odd vertical layers first (preserving H/V parity).
                    for cand in (1..layers).step_by(2) {
                        let cand_l = cand as u8;
                        if free_v(&used_v, p.x, cand_l, p.y, trunk_y, net.id) {
                            chosen_l = cand_l;
                            found_direct = true;
                            break;
                        }
                    }
                    if !found_direct && layers == 1 && free_v(&used_v, p.x, 0, p.y, trunk_y, net.id)
                    {
                        chosen_l = 0;
                        found_direct = true;
                    }
                    if !found_direct {
                        // Jog horizontally on an even layer to a free vertical column.
                        let mut dx = 1i32;
                        loop {
                            let cx = p.x + dx;
                            if free_h(&used_h, p.y, base_layer, p.x, cx, net.id)
                                && free_v(&used_v, cx, vert_layer, p.y, trunk_y, net.id)
                            {
                                chosen_x = cx;
                                chosen_l = vert_layer;
                                segments.push(WireSegment {
                                    x0: p.x,
                                    y0: p.y,
                                    x1: cx,
                                    y1: p.y,
                                    net_id: net.id,
                                    layer: base_layer,
                                    flags: is_bus,
                                });
                                if base_layer != vert_layer {
                                    vias.push(Via {
                                        x: cx,
                                        y: p.y,
                                        net_id: net.id,
                                        from_layer: base_layer,
                                        to_layer: vert_layer,
                                    });
                                }
                                let (lx, hx) = (p.x.min(cx), p.x.max(cx));
                                used_h
                                    .entry((p.y, base_layer))
                                    .or_default()
                                    .push((lx, hx, net.id));
                                max_x = max_x.max(cx);
                                break;
                            }
                            dx += 1;
                            if dx > 1024 {
                                return Err(RouteError::RoutingFailed);
                            }
                        }
                    }

                    min_tx = min_tx.min(chosen_x);
                    max_tx = max_tx.max(chosen_x);
                    if p.y != trunk_y {
                        segments.push(WireSegment {
                            x0: chosen_x,
                            y0: p.y,
                            x1: chosen_x,
                            y1: trunk_y,
                            net_id: net.id,
                            layer: chosen_l,
                            flags: is_bus,
                        });
                        let (ly, hy) = (p.y.min(trunk_y), p.y.max(trunk_y));
                        used_v
                            .entry((chosen_x, chosen_l))
                            .or_default()
                            .push((ly, hy, net.id));
                        if chosen_l != base_layer {
                            vias.push(Via {
                                x: chosen_x,
                                y: trunk_y,
                                net_id: net.id,
                                from_layer: chosen_l,
                                to_layer: base_layer,
                            });
                            crossing_count = crossing_count.saturating_add(1);
                        }
                        let step_y = if trunk_y > p.y { 1 } else { -1 };
                        let mut cy = p.y;
                        while cy != trunk_y {
                            cells.push(BeltCell {
                                x: chosen_x,
                                y: cy,
                                incoming: Some(if step_y > 0 { Side::North } else { Side::South }),
                                outgoing: Some(if step_y > 0 { Side::South } else { Side::North }),
                                layer: chosen_l,
                                is_via: false,
                                net_id: net.id,
                            });
                            cy += step_y;
                        }
                        cells.push(BeltCell {
                            x: chosen_x,
                            y: trunk_y,
                            incoming: Some(if step_y > 0 { Side::North } else { Side::South }),
                            outgoing: Some(if p_i == 0 { Side::East } else { Side::West }),
                            layer: base_layer,
                            is_via: chosen_l != base_layer,
                            net_id: net.id,
                        });
                    }
                }
                if min_tx < max_tx {
                    segments.push(WireSegment {
                        x0: min_tx,
                        y0: trunk_y,
                        x1: max_tx,
                        y1: trunk_y,
                        net_id: net.id,
                        layer: base_layer,
                        flags: is_bus,
                    });
                    used_h
                        .entry((trunk_y, base_layer))
                        .or_default()
                        .push((min_tx, max_tx, net.id));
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
        diagram.pyramid = build_tile_pyramid(&diagram, opts.max_zoom);
        if !diagram.pyramid.tiles.is_empty() {
            diagram.flags |= FLAG_HAS_TILE_PYRAMID;
        }
    }

    let cert = verify_connectivity(graph, &diagram);
    if cert.certified {
        diagram.flags |= FLAG_CERTIFIED;
    }

    Ok(diagram)
}

//! Regression tests for dual-review Blocker and Major defects.

use sub_orthoroute_core::{
    crc32c, decode_sor1, encode_sor1, layout_and_route, try_build_tile_pyramid,
    verify_connectivity, verify_routed_diagram, NetSpec, NodeSpec, PlacedNode, PlacedPort,
    PortGraph, PortSpec, RouteError, RouteMode, RouteOptions, RoutedDiagram, RoutedNet, Side,
    TilePyramid, TileRecord, Via, WireSegment, FLAG_CERTIFIED, MAX_ZOOM,
};

fn synth_graph(node_count: u32) -> PortGraph {
    let mut nodes = Vec::new();
    let mut ports = Vec::new();
    let mut nets = Vec::new();
    for i in 0..node_count {
        nodes.push(NodeSpec {
            id: i,
            parent_id: u32::MAX,
            width: 8,
            height: 6,
            kind: 0,
            depth_priority: 1,
        });
        ports.push(PortSpec {
            id: 100 + i * 2,
            node_id: i,
            side: Side::South,
            offset: 1,
            group_id: 1,
            fixed_order: false,
        });
        ports.push(PortSpec {
            id: 100 + i * 2 + 1,
            node_id: i,
            side: Side::North,
            offset: 1,
            group_id: 2,
            fixed_order: false,
        });
    }
    for i in 0..node_count.saturating_sub(1) {
        nets.push(NetSpec {
            id: i,
            port_ids: vec![100 + i * 2, 100 + (i + 1) * 2 + 1],
            kind: 0,
            preferred_layer: 0,
        });
    }
    PortGraph { nodes, ports, nets }
}

fn recrc(bytes: &mut [u8]) {
    let payload_len = u64::from_le_bytes(bytes[52..60].try_into().unwrap()) as usize;
    let payload_end = 64 + payload_len;
    let pcrc = crc32c(&bytes[64..payload_end]);
    bytes[payload_end..payload_end + 4].copy_from_slice(&pcrc.to_le_bytes());
    let hc = crc32c(&bytes[0..60]);
    bytes[60..64].copy_from_slice(&hc.to_le_bytes());
}

#[test]
fn sparse_port_ids_roundtrip_and_decode_verify() {
    let g = synth_graph(6);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(d.ports.iter().any(|p| p.id == 100));
    let bytes = encode_sor1(&d).unwrap();
    let decoded = decode_sor1(&bytes).unwrap();
    let ids: Vec<u32> = decoded.ports.iter().map(|p| p.id).collect();
    assert!(ids.contains(&100));
    assert!(ids.contains(&111));
    let cert = verify_connectivity(&g, &decoded);
    assert!(cert.certified, "{cert:?}");
    let recon = verify_routed_diagram(&decoded);
    assert!(recon.certified, "{recon:?}");
}

#[test]
fn flag_flip_without_geometry_fails_recomputed_verify() {
    let g = synth_graph(4);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let mut bytes = encode_sor1(&d).unwrap();
    bytes[5] &= !FLAG_CERTIFIED;
    recrc(&mut bytes);
    let decoded = decode_sor1(&bytes).unwrap();
    assert_eq!(decoded.flags & FLAG_CERTIFIED, 0);
    // Geometry is still valid, so a real verify still certifies.
    assert!(verify_connectivity(&g, &decoded).certified);

    // Break a segment endpoint so connectivity fails even if the flag is set.
    let mut bad = encode_sor1(&d).unwrap();
    bad[5] |= FLAG_CERTIFIED;
    let node_bytes = d.nodes.len() * 32;
    let port_bytes = d.ports.len() * 32;
    let net_bytes = d.nets.len() * 16;
    let membership_bytes: usize = d.nets.iter().map(|n| 4 + n.port_ids.len() * 4).sum();
    let seg0 = 64 + node_bytes + port_bytes + net_bytes + membership_bytes;
    let x0 = i32::from_le_bytes(bad[seg0..seg0 + 4].try_into().unwrap());
    let y0 = i32::from_le_bytes(bad[seg0 + 4..seg0 + 8].try_into().unwrap());
    let x1 = i32::from_le_bytes(bad[seg0 + 8..seg0 + 12].try_into().unwrap());
    let y1 = i32::from_le_bytes(bad[seg0 + 12..seg0 + 16].try_into().unwrap());
    if x0 == x1 {
        bad[seg0 + 12..seg0 + 16].copy_from_slice(&(y1 + 17).to_le_bytes());
    } else {
        bad[seg0 + 8..seg0 + 12].copy_from_slice(&(x1 + 17).to_le_bytes());
    }
    let _ = y0;
    recrc(&mut bad);
    let decoded = decode_sor1(&bad).unwrap();
    assert!(!verify_connectivity(&g, &decoded).certified);
}

#[test]
fn tile_item_overlap_is_rejected() {
    let g = synth_graph(4);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let mut bytes = encode_sor1(&d).unwrap();
    let decoded = decode_sor1(&bytes).unwrap();
    if decoded.pyramid.tiles.len() < 2 {
        return;
    }
    let node_bytes = decoded.nodes.len() * 32;
    let port_bytes = decoded.ports.len() * 32;
    let net_bytes = decoded.nets.len() * 16;
    let membership_bytes: usize = decoded.nets.iter().map(|n| 4 + n.port_ids.len() * 4).sum();
    let seg_bytes = decoded.segments.len() * 24;
    let via_bytes = decoded.vias.len() * 16;
    let tile0 = 64 + node_bytes + port_bytes + net_bytes + membership_bytes + seg_bytes + via_bytes;
    // Force tile 1 to reuse tile 0's item range.
    let tile1 = tile0 + 24;
    bytes[tile1 + 12..tile1 + 16].copy_from_slice(&0u32.to_le_bytes());
    recrc(&mut bytes);
    assert_eq!(
        decode_sor1(&bytes).unwrap_err(),
        RouteError::InvalidGeometry
    );
}

#[test]
fn leftover_payload_diagonal_and_bad_net_layer_rejected() {
    let g = synth_graph(3);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let bytes = encode_sor1(&d).unwrap();

    let mut diag = bytes.clone();
    let node_bytes = d.nodes.len() * 32;
    let port_bytes = d.ports.len() * 32;
    let net_bytes = d.nets.len() * 16;
    let membership_bytes: usize = d.nets.iter().map(|n| 4 + n.port_ids.len() * 4).sum();
    let seg0 = 64 + node_bytes + port_bytes + net_bytes + membership_bytes;
    // Make first segment diagonal.
    diag[seg0 + 8..seg0 + 12].copy_from_slice(&(d.segments[0].x0 + 3).to_le_bytes());
    diag[seg0 + 12..seg0 + 16].copy_from_slice(&(d.segments[0].y0 + 3).to_le_bytes());
    recrc(&mut diag);
    assert_eq!(decode_sor1(&diag).unwrap_err(), RouteError::InvalidGeometry);

    let mut layer = bytes.clone();
    let net0 = 64 + node_bytes + port_bytes;
    layer[net0 + 5] = 15;
    recrc(&mut layer);
    assert_eq!(
        decode_sor1(&layer).unwrap_err(),
        RouteError::InvalidLayerCount
    );
}

#[test]
fn max_zoom_64_is_rejected() {
    let g = synth_graph(3);
    let opts = RouteOptions {
        max_zoom: 64,
        ..RouteOptions::default()
    };
    assert_eq!(
        layout_and_route(&g, &opts).unwrap_err(),
        RouteError::InvalidMaxZoom
    );
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert_eq!(
        try_build_tile_pyramid(&d, 64).unwrap_err(),
        RouteError::InvalidMaxZoom
    );
    const { assert!(MAX_ZOOM < 64) };
}

#[test]
fn layer_count_one_has_no_shorts() {
    let g = synth_graph(8);
    let opts = RouteOptions {
        layer_count: 1,
        mode: RouteMode::BusRail,
        ..RouteOptions::default()
    };
    let d = layout_and_route(&g, &opts).unwrap();
    let cert = verify_connectivity(&g, &d);
    assert!(cert.certified, "{cert:?}");
    assert_eq!(cert.unintended_shorts, 0);
}

#[test]
fn channel_grid_and_bus_rail_emit_distinct_geometry() {
    let g = synth_graph(8);
    let grid = layout_and_route(
        &g,
        &RouteOptions {
            mode: RouteMode::ChannelGrid,
            ..RouteOptions::default()
        },
    )
    .unwrap();
    let bus = layout_and_route(
        &g,
        &RouteOptions {
            mode: RouteMode::BusRail,
            ..RouteOptions::default()
        },
    )
    .unwrap();
    assert_ne!(grid.segments, bus.segments);
    assert!(verify_connectivity(&g, &grid).certified);
    assert!(verify_connectivity(&g, &bus).certified);
}

#[test]
fn parent_id_changes_layout() {
    let mut g = synth_graph(4);
    let flat = layout_and_route(&g, &RouteOptions::default()).unwrap();
    g.nodes[1].parent_id = 0;
    g.nodes[2].parent_id = 0;
    let nested = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let flat_xy: Vec<_> = flat
        .nodes
        .iter()
        .map(|n| (n.id, n.x, n.y, n.w, n.h))
        .collect();
    let nest_xy: Vec<_> = nested
        .nodes
        .iter()
        .map(|n| (n.id, n.x, n.y, n.w, n.h))
        .collect();
    assert_ne!(flat_xy, nest_xy);
}

#[test]
fn cdt_sleeve_avoids_node_interiors() {
    let g = synth_graph(8);
    let d = layout_and_route(
        &g,
        &RouteOptions {
            mode: RouteMode::CdtSleeve,
            layer_count: 2,
            ..RouteOptions::default()
        },
    )
    .unwrap();
    let cert = verify_connectivity(&g, &d);
    assert_eq!(cert.wire_node_hits, 0, "{cert:?}");
    assert!(cert.certified, "{cert:?}");
}

#[test]
fn wire_through_node_fails_certificate() {
    let g = synth_graph(2);
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let n = d.nodes[0];
    d.segments.push(sub_orthoroute_core::WireSegment {
        x0: n.x + 1,
        y0: n.y + 1,
        x1: n.x + 1,
        y1: n.y + (n.h as i32) - 1,
        net_id: 0,
        layer: 0,
        flags: 0,
    });
    let cert = verify_connectivity(&g, &d);
    assert!(cert.wire_node_hits > 0);
    assert!(!cert.certified);
}

#[test]
fn oversized_node_dimension_is_rejected() {
    let g = PortGraph {
        nodes: vec![NodeSpec {
            id: 0,
            parent_id: u32::MAX,
            width: (i32::MAX as u32) + 1,
            height: 4,
            kind: 0,
            depth_priority: 0,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    assert_eq!(
        layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
        RouteError::InvalidGraph
    );
}

#[test]
fn unequal_aabb_slices_are_rejected() {
    let xs = [0i32, 4];
    let ys = [0i32];
    let xe = [2i32, 6];
    let ye = [2i32, 6];
    let panicked = std::panic::catch_unwind(|| {
        sub_orthoroute_core::simd::count_aabb_overlaps(&xs, &ys, &xe, &ye)
    });
    assert!(panicked.is_err());
}

#[test]
fn removed_escape_stub_fails_serialized_verify() {
    let g = synth_graph(2);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let bytes = encode_sor1(&d).unwrap();
    let decoded = decode_sor1(&bytes).unwrap();
    assert!(verify_routed_diagram(&decoded).certified);
    assert!(!decoded.nets[0].port_ids.is_empty());

    // Drop one escape stub. Serialized membership still names both ports.
    let mut rebuilt = encode_sor1(&{
        let mut cut = decoded.clone();
        cut.segments.remove(0);
        cut.nets[0].seg_count = cut.nets[0].seg_count.saturating_sub(1);
        for n in cut.nets.iter_mut().skip(1) {
            n.seg_start = n.seg_start.saturating_sub(1);
        }
        cut
    })
    .unwrap();
    recrc(&mut rebuilt);
    let broken = decode_sor1(&rebuilt).unwrap();
    let cert = verify_routed_diagram(&broken);
    assert!(!cert.certified, "{cert:?}");
    assert!(
        cert.missing_links > 0 || cert.dangling_stubs > 0,
        "{cert:?}"
    );
}

#[test]
fn width_one_node_crossing_fails_certificate() {
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 1,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 1,
                node_id: 0,
                side: Side::West,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 2,
                node_id: 1,
                side: Side::East,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
        ],
        nets: vec![NetSpec {
            id: 0,
            port_ids: vec![1, 2],
            kind: 0,
            preferred_layer: 0,
        }],
    };
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let n = d.nodes.iter().find(|n| n.id == 0).copied().unwrap();
    d.segments.push(sub_orthoroute_core::WireSegment {
        x0: n.x - 2,
        y0: n.y + 2,
        x1: n.x + n.w as i32 + 2,
        y1: n.y + 2,
        net_id: 99,
        layer: 0,
        flags: 0,
    });
    let cert = verify_connectivity(&g, &d);
    assert!(cert.wire_node_hits > 0, "{cert:?}");
    assert!(!cert.certified);
}

#[test]
fn parallel_east_port_nets_do_not_short() {
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 1,
                node_id: 0,
                side: Side::East,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 2,
                node_id: 0,
                side: Side::East,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 3,
                node_id: 1,
                side: Side::East,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 4,
                node_id: 1,
                side: Side::East,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
        ],
        nets: vec![
            NetSpec {
                id: 0,
                port_ids: vec![1, 3],
                kind: 0,
                preferred_layer: 0,
            },
            NetSpec {
                id: 1,
                port_ids: vec![2, 4],
                kind: 0,
                preferred_layer: 0,
            },
        ],
    };
    let d = layout_and_route(
        &g,
        &RouteOptions {
            layer_count: 1,
            mode: RouteMode::BusRail,
            ..RouteOptions::default()
        },
    )
    .unwrap();
    let cert = verify_connectivity(&g, &d);
    assert_eq!(cert.unintended_shorts, 0, "{cert:?}");
    assert!(cert.certified, "{cert:?}");
}

#[test]
fn huge_width_does_not_panic() {
    let g = PortGraph {
        nodes: vec![NodeSpec {
            id: 0,
            parent_id: u32::MAX,
            width: (i32::MAX - 12) as u32,
            height: 4,
            kind: 0,
            depth_priority: 0,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    let result = std::panic::catch_unwind(|| layout_and_route(&g, &RouteOptions::default()));
    assert!(result.is_ok(), "layout panicked on wide node");
}

#[test]
fn nested_children_stay_inside_parent() {
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 20,
                height: 16,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: 0,
                width: 6,
                height: 4,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: 0,
                width: 6,
                height: 4,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 3,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let parent = d.nodes.iter().find(|n| n.id == 0).unwrap();
    for child in d.nodes.iter().filter(|n| n.parent_id == 0) {
        assert!(child.x >= parent.x, "{child:?} vs {parent:?}");
        assert!(child.y >= parent.y, "{child:?} vs {parent:?}");
        assert!(
            child.x + child.w as i32 <= parent.x + parent.w as i32,
            "{child:?} vs {parent:?}"
        );
        assert!(
            child.y + child.h as i32 <= parent.y + parent.h as i32,
            "{child:?} vs {parent:?}"
        );
    }
}

#[test]
fn cached_cdt_route_uses_sleeve_around_obstacle() {
    let nodes = [sub_orthoroute_core::PlacedNode {
        id: 0,
        parent_id: u32::MAX,
        x: 10,
        y: 10,
        w: 8,
        h: 8,
        kind: 0,
        rank_score: 0,
    }];
    let mut pts = vec![
        sub_orthoroute_core::cdt::Pt2 { x: 4.0, y: 14.0 },
        sub_orthoroute_core::cdt::Pt2 { x: 24.0, y: 14.0 },
    ];
    for n in &nodes {
        pts.push(sub_orthoroute_core::cdt::Pt2 {
            x: (n.x - 1) as f64,
            y: (n.y - 1) as f64,
        });
        pts.push(sub_orthoroute_core::cdt::Pt2 {
            x: (n.x + n.w as i32 + 1) as f64,
            y: (n.y - 1) as f64,
        });
        pts.push(sub_orthoroute_core::cdt::Pt2 {
            x: (n.x - 1) as f64,
            y: (n.y + n.h as i32 + 1) as f64,
        });
        pts.push(sub_orthoroute_core::cdt::Pt2 {
            x: (n.x + n.w as i32 + 1) as f64,
            y: (n.y + n.h as i32 + 1) as f64,
        });
    }
    let cache = sub_orthoroute_core::cdt::CdtCache::build(&pts);
    let path =
        sub_orthoroute_core::cdt::route_cdt_sleeve_nodes((4, 14), (24, 14), &nodes, Some(&cache))
            .expect("cached sleeve");
    assert!(path.len() >= 2, "{path:?}");
    assert_eq!(path[0], (4, 14));
    assert_eq!(*path.last().unwrap(), (24, 14));
    for w in path.windows(2) {
        let a = w[0];
        let b = w[1];
        assert!(a.0 == b.0 || a.1 == b.1, "non-ortho {a:?}->{b:?}");
        if a.1 == b.1 {
            let (lo, hi) = (a.0.min(b.0), a.0.max(b.0));
            assert!(
                !(a.1 > 10 && a.1 < 18 && lo < 18 && hi > 10),
                "cached path crossed width interior: {path:?}"
            );
        }
    }
}

#[test]
fn channel_grid_stays_inside_non_negative_view() {
    let g = synth_graph(8);
    let d = layout_and_route(
        &g,
        &RouteOptions {
            mode: RouteMode::ChannelGrid,
            ..RouteOptions::default()
        },
    )
    .unwrap();
    for s in &d.segments {
        assert!(s.y0 >= 0 && s.y1 >= 0, "{s:?}");
        assert!(s.x0 >= 0 && s.x1 >= 0, "{s:?}");
        assert!(
            s.y0 < d.bounds_h && s.y1 < d.bounds_h,
            "{s:?} bounds {}",
            d.bounds_h
        );
    }
}

#[test]
fn decode_rejects_orphan_segments() {
    let g = synth_graph(3);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let mut orphan = d.clone();
    orphan.segments.push(sub_orthoroute_core::WireSegment {
        x0: 0,
        y0: 0,
        x1: 4,
        y1: 0,
        net_id: orphan.nets[0].net_id,
        layer: 0,
        flags: 0,
    });
    assert_eq!(
        encode_sor1(&orphan).unwrap_err(),
        RouteError::InvalidGeometry
    );
    let cert = verify_connectivity(&g, &orphan);
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.missing_links > 0, "{cert:?}");
}

fn same_side_parallel_graph(side: Side) -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 1,
                node_id: 0,
                side,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 2,
                node_id: 0,
                side,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 3,
                node_id: 1,
                side,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 4,
                node_id: 1,
                side,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
        ],
        nets: vec![
            NetSpec {
                id: 0,
                port_ids: vec![1, 3],
                kind: 0,
                preferred_layer: 0,
            },
            NetSpec {
                id: 1,
                port_ids: vec![2, 4],
                kind: 0,
                preferred_layer: 0,
            },
        ],
    }
}

fn assert_single_layer_side(side: Side, swap_nets: bool) {
    let mut g = same_side_parallel_graph(side);
    if swap_nets {
        g.nets[0].port_ids = vec![2, 4];
        g.nets[1].port_ids = vec![1, 3];
    }
    let d = layout_and_route(
        &g,
        &RouteOptions {
            layer_count: 1,
            mode: RouteMode::BusRail,
            ..RouteOptions::default()
        },
    )
    .unwrap_or_else(|e| panic!("{side:?} swap={swap_nets} routing failed: {e:?}"));
    let cert = verify_connectivity(&g, &d);
    assert_eq!(
        cert.unintended_shorts, 0,
        "{side:?} swap={swap_nets} {cert:?}"
    );
    assert!(cert.certified, "{side:?} swap={swap_nets} {cert:?}");
}

#[test]
fn parallel_east_port_nets_both_orders_certify() {
    assert_single_layer_side(Side::East, false);
    assert_single_layer_side(Side::East, true);
}

#[test]
fn parallel_west_port_nets_do_not_short() {
    assert_single_layer_side(Side::West, false);
    assert_single_layer_side(Side::West, true);
}

#[test]
fn parallel_north_port_nets_do_not_short() {
    assert_single_layer_side(Side::North, false);
    assert_single_layer_side(Side::North, true);
}

#[test]
fn parallel_south_port_nets_do_not_short() {
    assert_single_layer_side(Side::South, false);
    assert_single_layer_side(Side::South, true);
}

fn sealed_width_one_wall() -> [sub_orthoroute_core::PlacedNode; 5] {
    [
        sub_orthoroute_core::PlacedNode {
            id: 0,
            parent_id: u32::MAX,
            x: 0,
            y: 0,
            w: 22,
            h: 6,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 1,
            parent_id: u32::MAX,
            x: 0,
            y: 16,
            w: 22,
            h: 6,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 2,
            parent_id: u32::MAX,
            x: 0,
            y: 5,
            w: 4,
            h: 12,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 3,
            parent_id: u32::MAX,
            x: 18,
            y: 5,
            w: 4,
            h: 12,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 4,
            parent_id: u32::MAX,
            x: 10,
            y: 5,
            w: 1,
            h: 12,
            kind: 0,
            rank_score: 0,
        },
    ]
}

fn sealed_height_one_wall() -> [sub_orthoroute_core::PlacedNode; 5] {
    [
        sub_orthoroute_core::PlacedNode {
            id: 0,
            parent_id: u32::MAX,
            x: 0,
            y: 0,
            w: 6,
            h: 22,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 1,
            parent_id: u32::MAX,
            x: 16,
            y: 0,
            w: 6,
            h: 22,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 2,
            parent_id: u32::MAX,
            x: 5,
            y: 0,
            w: 12,
            h: 4,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 3,
            parent_id: u32::MAX,
            x: 5,
            y: 18,
            w: 12,
            h: 4,
            kind: 0,
            rank_score: 0,
        },
        sub_orthoroute_core::PlacedNode {
            id: 4,
            parent_id: u32::MAX,
            x: 5,
            y: 10,
            w: 12,
            h: 1,
            kind: 0,
            rank_score: 0,
        },
    ]
}

#[test]
fn surrounded_width_one_wall_returns_routing_failed() {
    let nodes = sealed_width_one_wall();
    assert_eq!(
        sub_orthoroute_core::cdt::route_cdt_sleeve_nodes((6, 10), (14, 10), &nodes, None)
            .unwrap_err(),
        RouteError::RoutingFailed
    );
    assert_eq!(
        sub_orthoroute_core::cdt::route_cdt_sleeve_nodes((14, 10), (6, 10), &nodes, None)
            .unwrap_err(),
        RouteError::RoutingFailed
    );
}

#[test]
fn surrounded_height_one_wall_returns_routing_failed() {
    let nodes = sealed_height_one_wall();
    assert_eq!(
        sub_orthoroute_core::cdt::route_cdt_sleeve_nodes((10, 6), (10, 14), &nodes, None)
            .unwrap_err(),
        RouteError::RoutingFailed
    );
    assert_eq!(
        sub_orthoroute_core::cdt::route_cdt_sleeve_nodes((10, 14), (10, 6), &nodes, None)
            .unwrap_err(),
        RouteError::RoutingFailed
    );
}

fn path_manhattan(path: &[(i32, i32)]) -> i32 {
    path.windows(2)
        .map(|w| (w[0].0 - w[1].0).abs() + (w[0].1 - w[1].1).abs())
        .sum()
}

fn path_backtracks(path: &[(i32, i32)]) -> bool {
    for w in path.windows(3) {
        let (a, b, c) = (w[0], w[1], w[2]);
        if a.0 == b.0 && b.0 == c.0 {
            let d0 = (b.1 - a.1).signum();
            let d1 = (c.1 - b.1).signum();
            if d0 != 0 && d1 == -d0 {
                return true;
            }
        }
        if a.1 == b.1 && b.1 == c.1 {
            let d0 = (b.0 - a.0).signum();
            let d1 = (c.0 - b.0).signum();
            if d0 != 0 && d1 == -d0 {
                return true;
            }
        }
    }
    false
}

#[test]
fn unobstructed_cached_cdt_strip_is_manhattan_without_backtrack() {
    let pts = vec![
        sub_orthoroute_core::cdt::Pt2 { x: 0.0, y: 0.0 },
        sub_orthoroute_core::cdt::Pt2 { x: 10.0, y: 8.0 },
        sub_orthoroute_core::cdt::Pt2 { x: 3.0, y: 1.0 },
        sub_orthoroute_core::cdt::Pt2 { x: 7.0, y: 2.0 },
        sub_orthoroute_core::cdt::Pt2 { x: 4.0, y: 6.0 },
        sub_orthoroute_core::cdt::Pt2 { x: 8.0, y: 5.0 },
    ];
    let cache = sub_orthoroute_core::cdt::CdtCache::build(&pts);
    let path = sub_orthoroute_core::cdt::route_cdt_sleeve_nodes((0, 0), (10, 8), &[], Some(&cache))
        .unwrap();
    assert_eq!(path.first().copied(), Some((0, 0)));
    assert_eq!(path.last().copied(), Some((10, 8)));
    assert_eq!(path_manhattan(&path), 18, "{path:?}");
    assert!(!path_backtracks(&path), "{path:?}");
}

#[test]
fn nested_parent_child_containment_certifies() {
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 20,
                height: 16,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: 0,
                width: 6,
                height: 4,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: 0,
                width: 6,
                height: 4,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let parent = d.nodes.iter().find(|n| n.id == 0).unwrap();
    for child in d.nodes.iter().filter(|n| n.parent_id == 0) {
        assert!(child.x >= parent.x, "{child:?} vs {parent:?}");
        assert!(child.y >= parent.y, "{child:?} vs {parent:?}");
        assert!(
            child.x + child.w as i32 <= parent.x + parent.w as i32,
            "{child:?} vs {parent:?}"
        );
        assert!(
            child.y + child.h as i32 <= parent.y + parent.h as i32,
            "{child:?} vs {parent:?}"
        );
    }
    let cert = verify_connectivity(&g, &d);
    assert_eq!(cert.node_overlaps, 0, "{cert:?}");
    assert!(cert.certified, "{cert:?}");
}

#[test]
fn port_resize_keeps_child_inside_parent_without_interior_crossings() {
    let mut ports = Vec::new();
    let mut nets = Vec::new();
    for i in 0..12 {
        ports.push(PortSpec {
            id: i + 1,
            node_id: 1,
            side: Side::North,
            offset: i + 1,
            group_id: 1,
            fixed_order: true,
        });
    }
    ports.push(PortSpec {
        id: 100,
        node_id: 2,
        side: Side::South,
        offset: 1,
        group_id: 1,
        fixed_order: true,
    });
    nets.push(NetSpec {
        id: 0,
        port_ids: vec![1, 100],
        kind: 0,
        preferred_layer: 0,
    });
    ports.push(PortSpec {
        id: 20,
        node_id: 1,
        side: Side::East,
        offset: 1,
        group_id: 2,
        fixed_order: true,
    });
    ports.push(PortSpec {
        id: 21,
        node_id: 2,
        side: Side::West,
        offset: 1,
        group_id: 2,
        fixed_order: true,
    });
    nets.push(NetSpec {
        id: 20,
        port_ids: vec![20, 21],
        kind: 0,
        preferred_layer: 0,
    });
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 20,
                height: 16,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: 0,
                width: 6,
                height: 8,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: u32::MAX,
                width: 16,
                height: 8,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports,
        nets,
    };
    for mode in [
        RouteMode::ChannelGrid,
        RouteMode::BusRail,
        RouteMode::CdtSleeve,
    ] {
        let d = layout_and_route(
            &g,
            &RouteOptions {
                mode,
                layer_count: 4,
                ..RouteOptions::default()
            },
        )
        .unwrap_or_else(|e| panic!("{mode:?} failed: {e:?}"));
        let parent = d.nodes.iter().find(|n| n.id == 0).unwrap();
        let child = d.nodes.iter().find(|n| n.id == 1).unwrap();
        assert!(child.w >= 13, "{mode:?} child not resized: {child:?}");
        assert!(child.x >= parent.x, "{mode:?} {child:?} vs {parent:?}");
        assert!(child.y >= parent.y, "{mode:?} {child:?} vs {parent:?}");
        assert!(
            child.x + child.w as i32 <= parent.x + parent.w as i32,
            "{mode:?} {child:?} vs {parent:?}"
        );
        assert!(
            child.y + child.h as i32 <= parent.y + parent.h as i32,
            "{mode:?} {child:?} vs {parent:?}"
        );
        let east = d.ports.iter().find(|p| p.id == 20).unwrap();
        assert_eq!(
            east.x,
            child.x + child.w as i32,
            "{mode:?} east port inside resized node: {east:?} {child:?}"
        );
        let cert = verify_connectivity(&g, &d);
        assert_eq!(cert.wire_node_hits, 0, "{mode:?} {cert:?}");
        assert_eq!(cert.unintended_shorts, 0, "{mode:?} {cert:?}");
        assert!(cert.certified, "{mode:?} {cert:?}");
    }
}

fn tamper_never_certifies(bytes: &mut [u8], graph: &PortGraph) {
    recrc(bytes);
    match decode_sor1(bytes) {
        Err(_) => {}
        Ok(decoded) => {
            let recon = verify_routed_diagram(&decoded);
            assert!(!recon.certified, "{recon:?}");
            let cert = verify_connectivity(graph, &decoded);
            assert!(!cert.certified, "{cert:?}");
        }
    }
}

#[test]
fn self_parent_does_not_hide_wire_hit() {
    let g = synth_graph(2);
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let n = d.nodes[0];
    d.segments.push(sub_orthoroute_core::WireSegment {
        x0: n.x + 1,
        y0: n.y + 1,
        x1: n.x + 1,
        y1: n.y + (n.h as i32) - 1,
        net_id: 0,
        layer: 0,
        flags: 0,
    });
    let before = verify_connectivity(&g, &d);
    assert!(before.wire_node_hits > 0, "{before:?}");
    assert!(!before.certified);

    d.nodes[0].parent_id = d.nodes[0].id;
    let after = verify_connectivity(&g, &d);
    assert!(after.wire_node_hits > 0, "{after:?}");
    assert!(!after.certified, "{after:?}");
    let recon = verify_routed_diagram(&d);
    assert!(!recon.certified, "{recon:?}");

    let clean = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let mut bytes = encode_sor1(&clean).unwrap();
    let idx = clean
        .nodes
        .iter()
        .position(|n| n.id == clean.nodes[0].id)
        .unwrap();
    let parent_off = 64 + idx * 32 + 4;
    bytes[parent_off..parent_off + 4].copy_from_slice(&clean.nodes[idx].id.to_le_bytes());
    tamper_never_certifies(&mut bytes, &g);
    match decode_sor1(&bytes) {
        Err(RouteError::InvalidGraph) => {}
        Err(e) => panic!("unexpected decode error {e:?}"),
        Ok(decoded) => {
            assert!(!verify_routed_diagram(&decoded).certified);
            assert!(!verify_connectivity(&g, &decoded).certified);
        }
    }
}

#[test]
fn mutual_parent_coincident_nodes_fail_certificate() {
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: 1,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: 0,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    assert_eq!(
        layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
        RouteError::InvalidGraph
    );

    let mut d = layout_and_route(&synth_graph(2), &RouteOptions::default()).unwrap();
    d.nodes[0].x = 4;
    d.nodes[0].y = 4;
    d.nodes[0].w = 8;
    d.nodes[0].h = 6;
    d.nodes[0].parent_id = d.nodes[1].id;
    d.nodes[1].x = 4;
    d.nodes[1].y = 4;
    d.nodes[1].w = 8;
    d.nodes[1].h = 6;
    d.nodes[1].parent_id = d.nodes[0].id;
    let cert = verify_connectivity(&g, &d);
    assert!(cert.node_overlaps >= 1, "{cert:?}");
    assert!(!cert.certified, "{cert:?}");
    let recon = verify_routed_diagram(&d);
    assert!(!recon.certified, "{recon:?}");

    assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::InvalidGraph);

    let clean = layout_and_route(&synth_graph(2), &RouteOptions::default()).unwrap();
    let mut bytes = encode_sor1(&clean).unwrap();
    let n0 = clean
        .nodes
        .iter()
        .position(|n| n.id == clean.nodes[0].id)
        .unwrap();
    let n1 = clean
        .nodes
        .iter()
        .position(|n| n.id == clean.nodes[1].id)
        .unwrap();
    bytes[64 + n0 * 32 + 4..64 + n0 * 32 + 8].copy_from_slice(&clean.nodes[1].id.to_le_bytes());
    bytes[64 + n1 * 32 + 4..64 + n1 * 32 + 8].copy_from_slice(&clean.nodes[0].id.to_le_bytes());
    tamper_never_certifies(&mut bytes, &g);
}

#[test]
fn layout_rejects_self_parent_and_dangling_parent() {
    let mut g = synth_graph(2);
    g.nodes[0].parent_id = g.nodes[0].id;
    assert_eq!(
        layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
        RouteError::InvalidGraph
    );
    g.nodes[0].parent_id = 99;
    assert_eq!(
        layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
        RouteError::InvalidGraph
    );
}

#[test]
fn overflowing_flat_aabb_overlap_fails_certificate() {
    let g = synth_graph(2);
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    d.nodes[0].x = -1;
    d.nodes[0].y = 0;
    d.nodes[0].w = 2_147_483_648;
    d.nodes[0].h = 4;
    d.nodes[0].parent_id = u32::MAX;
    d.nodes[1].x = 0;
    d.nodes[1].y = 0;
    d.nodes[1].w = 4;
    d.nodes[1].h = 4;
    d.nodes[1].parent_id = u32::MAX;
    let cert = verify_connectivity(&g, &d);
    assert!(cert.node_overlaps >= 1, "{cert:?}");
    assert!(!cert.certified, "{cert:?}");
}

#[test]
fn cdt_obstacle_ending_at_i32_max_does_not_panic() {
    let nodes = [sub_orthoroute_core::PlacedNode {
        id: 0,
        parent_id: u32::MAX,
        x: i32::MAX - 10,
        y: 0,
        w: 10,
        h: 8,
        kind: 0,
        rank_score: 0,
    }];
    let result = std::panic::catch_unwind(|| {
        sub_orthoroute_core::cdt::route_cdt_sleeve_nodes(
            (i32::MAX - 20, 4),
            (i32::MAX, 4),
            &nodes,
            None,
        )
    });
    assert!(result.is_ok(), "uncached CDT panicked at i32::MAX");
}

#[test]
fn tampered_diagram_parent_id_keeps_overlap_and_wire_hit() {
    let g = synth_graph(2);
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    d.nodes[1].x = d.nodes[0].x;
    d.nodes[1].y = d.nodes[0].y;
    d.nodes[1].w = d.nodes[0].w;
    d.nodes[1].h = d.nodes[0].h;
    let n = d.nodes[0];
    let last_net = d
        .nets
        .iter()
        .max_by_key(|net| net.seg_start + net.seg_count)
        .map(|net| net.net_id)
        .unwrap();
    d.segments.push(sub_orthoroute_core::WireSegment {
        x0: n.x + 1,
        y0: n.y + 1,
        x1: n.x + 1,
        y1: n.y + (n.h as i32) - 1,
        net_id: last_net,
        layer: 0,
        flags: 0,
    });
    if let Some(net) = d
        .nets
        .iter_mut()
        .find(|net| net.seg_start + net.seg_count == (d.segments.len() as u32) - 1)
    {
        net.seg_count += 1;
    }
    let before = verify_connectivity(&g, &d);
    assert!(before.node_overlaps > 0, "{before:?}");
    assert!(before.wire_node_hits > 0, "{before:?}");
    assert!(!before.certified, "{before:?}");

    d.nodes[1].parent_id = d.nodes[0].id;
    let after = verify_connectivity(&g, &d);
    assert!(after.node_overlaps > 0, "{after:?}");
    assert!(after.wire_node_hits > 0, "{after:?}");
    assert!(!after.certified, "{after:?}");

    let bytes = encode_sor1(&d).unwrap();
    let decoded = decode_sor1(&bytes).unwrap();
    let roundtrip = verify_connectivity(&g, &decoded);
    assert!(roundtrip.node_overlaps > 0, "{roundtrip:?}");
    assert!(roundtrip.wire_node_hits > 0, "{roundtrip:?}");
    assert!(!roundtrip.certified, "{roundtrip:?}");
}

#[test]
fn invalid_graph_hierarchy_fails_against_clean_diagram() {
    let g = synth_graph(2);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&g, &d).certified);

    let mut bad = g.clone();
    bad.nodes[0].parent_id = bad.nodes[0].id;
    let cert = verify_connectivity(&bad, &d);
    assert!(!cert.certified, "{cert:?}");

    bad.nodes[0].parent_id = 99;
    let cert = verify_connectivity(&bad, &d);
    assert!(!cert.certified, "{cert:?}");

    bad.nodes[0].parent_id = bad.nodes[1].id;
    bad.nodes[1].parent_id = bad.nodes[0].id;
    let cert = verify_connectivity(&bad, &d);
    assert!(!cert.certified, "{cert:?}");
}

#[test]
fn sentinel_max_node_id_is_rejected_everywhere() {
    let g = PortGraph {
        nodes: vec![NodeSpec {
            id: u32::MAX,
            parent_id: u32::MAX,
            width: 8,
            height: 6,
            kind: 0,
            depth_priority: 1,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    assert_eq!(
        layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
        RouteError::InvalidGraph
    );

    let clean_g = PortGraph {
        nodes: vec![NodeSpec {
            id: 0,
            parent_id: u32::MAX,
            width: 8,
            height: 6,
            kind: 0,
            depth_priority: 1,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    let mut d = layout_and_route(&clean_g, &RouteOptions::default()).unwrap();
    d.nodes[0].id = u32::MAX;
    d.nodes[0].parent_id = u32::MAX;
    let cert = verify_connectivity(&clean_g, &d);
    assert!(!cert.certified, "{cert:?}");
    let recon = verify_routed_diagram(&d);
    assert!(!recon.certified, "{recon:?}");

    let clean = layout_and_route(&clean_g, &RouteOptions::default()).unwrap();
    let cert = verify_connectivity(&g, &clean);
    assert!(!cert.certified, "{cert:?}");

    let mut bytes = encode_sor1(&clean).unwrap();
    bytes[64..68].copy_from_slice(&u32::MAX.to_le_bytes());
    bytes[68..72].copy_from_slice(&u32::MAX.to_le_bytes());
    recrc(&mut bytes);
    assert_eq!(decode_sor1(&bytes).unwrap_err(), RouteError::InvalidGraph);
}

fn two_port_graph() -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 29,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 301,
                node_id: 29,
                side: Side::South,
                offset: 1,
                group_id: 1,
                fixed_order: false,
            },
            PortSpec {
                id: 902,
                node_id: 2,
                side: Side::North,
                offset: 1,
                group_id: 2,
                fixed_order: false,
            },
        ],
        nets: vec![NetSpec {
            id: 0,
            port_ids: vec![301, 902],
            kind: 0,
            preferred_layer: 0,
        }],
    }
}

fn assert_uncertified_direct_and_roundtrip(
    graph: &PortGraph,
    diagram: &sub_orthoroute_core::RoutedDiagram,
) {
    let cert = verify_connectivity(graph, diagram);
    assert!(!cert.certified, "{cert:?}");
    let recon = verify_routed_diagram(diagram);
    assert!(!recon.certified, "{recon:?}");
    let bytes = encode_sor1(diagram).unwrap();
    let decoded = decode_sor1(&bytes).unwrap();
    let cert = verify_connectivity(graph, &decoded);
    assert!(!cert.certified, "{cert:?}");
    let recon = verify_routed_diagram(&decoded);
    assert!(!recon.certified, "{recon:?}");
}

fn wide_obstacle_box() -> (i64, i64, i64, i64) {
    let min_x = -10i64;
    let max_x = i64::from(i32::MAX);
    let min_y = 0i64;
    let max_y = 8i64;
    let w = (max_x - min_x - 2).max(1).min(i64::from(u32::MAX));
    let h = (max_y - min_y - 2).max(1).min(i64::from(u32::MAX));
    let x0 = min_x + 1;
    let y0 = min_y + 1;
    (x0, y0, x0 + w, y0 + h)
}

fn ortho_segment_hits_box(seg: (i32, i32, i32, i32), box_: (i64, i64, i64, i64)) -> bool {
    let (x0, y0, x1, y1) = seg;
    let (nx0, ny0, nx1, ny1) = box_;
    if x0 == x1 {
        let x = i64::from(x0);
        if x <= nx0 || x >= nx1 {
            return false;
        }
        let lo = i64::from(y0.min(y1));
        let hi = i64::from(y0.max(y1));
        lo < ny1 && hi > ny0
    } else if y0 == y1 {
        let y = i64::from(y0);
        if y <= ny0 || y >= ny1 {
            return false;
        }
        let lo = i64::from(x0.min(x1));
        let hi = i64::from(x0.max(x1));
        lo < nx1 && hi > nx0
    } else {
        true
    }
}

#[test]
fn cdt_sleeve_ortho_wide_obstacle_routes_clear() {
    let corners = [(-10, 0), (i32::MAX, 0), (i32::MAX, 8), (-10, 8)];
    let start = (-20, 4);
    let goal = (i32::MAX, 20);
    let result = std::panic::catch_unwind(|| {
        sub_orthoroute_core::cdt::route_cdt_sleeve_ortho(start, goal, &corners)
    });
    let path = result
        .expect("route_cdt_sleeve_ortho panicked on x=-10..i32::MAX")
        .expect("wide obstacle route failed");
    assert!(path.len() >= 2, "path has no segments: {path:?}");
    assert_eq!(path[0], start);
    assert_eq!(*path.last().unwrap(), goal);
    let obstacle = wide_obstacle_box();
    let mut segs = 0usize;
    for w in path.windows(2) {
        let (x0, y0) = w[0];
        let (x1, y1) = w[1];
        assert!(
            x0 == x1 || y0 == y1,
            "non-orthogonal segment {x0},{y0} -> {x1},{y1}"
        );
        if x0 != x1 || y0 != y1 {
            segs += 1;
        }
        assert!(
            !ortho_segment_hits_box((x0, y0, x1, y1), obstacle),
            "segment {x0},{y0} -> {x1},{y1} hits the wide obstacle"
        );
    }
    assert!(
        segs > 0,
        "path has no non-empty orthogonal segments: {path:?}"
    );
}

#[test]
fn detached_or_misowned_ports_fail_certification() {
    let g = two_port_graph();
    let clean = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&g, &clean).certified);
    assert!(verify_routed_diagram(&clean).certified);

    let mut misowned = clean.clone();
    let port = misowned.ports.iter_mut().find(|p| p.id == 301).unwrap();
    port.node_id = 2;
    assert_uncertified_direct_and_roundtrip(&g, &misowned);

    let mut moved = clean.clone();
    let node = moved.nodes.iter_mut().find(|n| n.id == 29).unwrap();
    node.x = node.x.saturating_add(20);
    assert_uncertified_direct_and_roundtrip(&g, &moved);
}

#[test]
fn repeated_port_membership_in_a_net_is_rejected() {
    let mut g = two_port_graph();
    g.nets[0].port_ids = vec![301, 902, 301];
    assert_eq!(
        sub_orthoroute_core::layout::validate_graph(&g).unwrap_err(),
        RouteError::DuplicateId
    );
    assert_eq!(
        layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
        RouteError::DuplicateId
    );

    let clean_g = two_port_graph();
    let mut d = layout_and_route(&clean_g, &RouteOptions::default()).unwrap();
    d.nets[0].port_ids = vec![301, 902, 301];
    assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::DuplicateId);

    let cert = verify_connectivity(
        &g,
        &layout_and_route(&clean_g, &RouteOptions::default()).unwrap(),
    );
    assert!(!cert.certified, "{cert:?}");
}

#[test]
fn million_tall_three_node_single_layer_routes_fast() {
    let mut nodes = Vec::new();
    let mut ports = Vec::new();
    let mut nets = Vec::new();
    for i in 0..3 {
        nodes.push(NodeSpec {
            id: i,
            parent_id: u32::MAX,
            width: 8,
            height: 1_000_000,
            kind: 0,
            depth_priority: 1,
        });
        ports.push(PortSpec {
            id: 100 + i * 2,
            node_id: i,
            side: Side::South,
            offset: 1,
            group_id: 1,
            fixed_order: false,
        });
        ports.push(PortSpec {
            id: 100 + i * 2 + 1,
            node_id: i,
            side: Side::North,
            offset: 1,
            group_id: 2,
            fixed_order: false,
        });
    }
    for i in 0..2 {
        nets.push(NetSpec {
            id: i,
            port_ids: vec![100 + i * 2, 100 + (i + 1) * 2 + 1],
            kind: 0,
            preferred_layer: 0,
        });
    }
    let g = PortGraph { nodes, ports, nets };
    let t0 = std::time::Instant::now();
    let d = layout_and_route(
        &g,
        &RouteOptions {
            layer_count: 1,
            mode: RouteMode::BusRail,
            ..RouteOptions::default()
        },
    )
    .unwrap();
    let elapsed = t0.elapsed();
    let cert = verify_connectivity(&g, &d);
    assert!(cert.certified, "{cert:?}");
    assert!(
        elapsed.as_secs() < 5,
        "1_000_000-tall 3-node route took {elapsed:?}"
    );
}

fn unpadded_payload_len(d: &sub_orthoroute_core::RoutedDiagram) -> usize {
    d.nodes.len() * 32
        + d.ports.len() * 32
        + d.nets.len() * 16
        + d.nets
            .iter()
            .map(|n| 4 + n.port_ids.len() * 4)
            .sum::<usize>()
        + d.segments.len() * 24
        + d.vias.len() * 16
        + d.pyramid.tiles.len() * 24
        + d.pyramid
            .tiles
            .iter()
            .map(|t| t.node_ids.len() * 4)
            .sum::<usize>()
}

fn craft_first_net_membership(
    diagram: &sub_orthoroute_core::RoutedDiagram,
    ids: &[u32],
) -> Vec<u8> {
    let bytes = encode_sor1(diagram).unwrap();
    let mem_off =
        64 + diagram.nodes.len() * 32 + diagram.ports.len() * 32 + diagram.nets.len() * 16;
    let old_count = u32::from_le_bytes(bytes[mem_off..mem_off + 4].try_into().unwrap()) as usize;
    let old_first = 4 + old_count * 4;
    let unpadded = unpadded_payload_len(diagram);

    let mut payload = Vec::new();
    payload.extend_from_slice(&bytes[64..mem_off]);
    payload.extend_from_slice(&(ids.len() as u32).to_le_bytes());
    for &id in ids {
        payload.extend_from_slice(&id.to_le_bytes());
    }
    payload.extend_from_slice(&bytes[mem_off + old_first..64 + unpadded]);
    let pad = (8 - (payload.len() % 8)) % 8;
    payload.resize(payload.len() + pad, 0);

    let mut out = bytes[..64].to_vec();
    out[52..60].copy_from_slice(&(payload.len() as u64).to_le_bytes());
    out.extend_from_slice(&payload);
    out.extend_from_slice(&0u32.to_le_bytes());
    recrc(&mut out);
    out
}

fn drop_first_segment(diagram: &mut sub_orthoroute_core::RoutedDiagram) {
    diagram.segments.remove(0);
    diagram.nets[0].seg_count = diagram.nets[0].seg_count.saturating_sub(1);
    for net in diagram.nets.iter_mut().skip(1) {
        net.seg_start = net.seg_start.saturating_sub(1);
    }
}

fn assert_uncertified_missing(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.missing_links > 0, "{cert:?}");
}

#[test]
fn undersized_nets_are_rejected_everywhere() {
    let clean_g = two_port_graph();
    let clean = layout_and_route(&clean_g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&clean_g, &clean).certified);
    assert!(verify_routed_diagram(&clean).certified);

    for members in [vec![902u32], Vec::new()] {
        let mut g = clean_g.clone();
        g.nets[0].port_ids = members.clone();
        assert_eq!(
            sub_orthoroute_core::layout::validate_graph(&g).unwrap_err(),
            RouteError::InvalidGraph
        );
        assert_eq!(
            layout_and_route(&g, &RouteOptions::default()).unwrap_err(),
            RouteError::InvalidGraph
        );

        let mut d = clean.clone();
        d.nets[0].port_ids = members.clone();
        assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::InvalidGraph);

        let crafted = craft_first_net_membership(&clean, &members);
        assert_eq!(
            decode_sor1(&crafted).unwrap_err(),
            RouteError::InvalidGeometry
        );

        let cert = verify_connectivity(&g, &clean);
        assert_uncertified_missing(&cert);
        let cert = verify_connectivity(&clean_g, &d);
        assert_uncertified_missing(&cert);
        let recon = verify_routed_diagram(&d);
        assert_uncertified_missing(&recon);

        let mut cut = clean.clone();
        drop_first_segment(&mut cut);
        cut.nets[0].port_ids = members;
        let cert = verify_connectivity(&clean_g, &cut);
        assert!(!cert.certified, "{cert:?}");
        let recon = verify_routed_diagram(&cut);
        assert!(!recon.certified, "{recon:?}");
        assert_eq!(encode_sor1(&cut).unwrap_err(), RouteError::InvalidGraph);
    }
}

#[test]
fn diagram_only_malformed_nets_fail_direct_verify() {
    let g = two_port_graph();
    let clean = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&g, &clean).certified);

    let mut repeated = clean.clone();
    repeated.nets[0].port_ids = vec![301, 902, 301];
    assert_uncertified_missing(&verify_connectivity(&g, &repeated));

    let mut duplicate_id = clean.clone();
    duplicate_id.nets.push(duplicate_id.nets[0].clone());
    assert_uncertified_missing(&verify_connectivity(&g, &duplicate_id));

    let mut unknown = clean.clone();
    unknown.nets[0].port_ids = vec![301, 9999];
    assert_uncertified_missing(&verify_connectivity(&g, &unknown));

    let mut missing = clean.clone();
    missing.nets.clear();
    assert_uncertified_missing(&verify_connectivity(&g, &missing));

    let mut mismatched = clean.clone();
    mismatched.nets[0].net_id = 99;
    assert_uncertified_missing(&verify_connectivity(&g, &mismatched));
}

#[test]
fn encode_rejects_duplicate_placed_ports() {
    let g = two_port_graph();
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    d.ports.push(d.ports[0]);
    assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::DuplicateId);
}

fn crossing_graph() -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 3,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 1,
                node_id: 0,
                side: Side::South,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 2,
                node_id: 1,
                side: Side::South,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 3,
                node_id: 2,
                side: Side::South,
                offset: 4,
                group_id: 2,
                fixed_order: true,
            },
            PortSpec {
                id: 4,
                node_id: 3,
                side: Side::North,
                offset: 4,
                group_id: 2,
                fixed_order: true,
            },
        ],
        nets: vec![
            NetSpec {
                id: 0,
                port_ids: vec![1, 2],
                kind: 0,
                preferred_layer: 0,
            },
            NetSpec {
                id: 1,
                port_ids: vec![3, 4],
                kind: 0,
                preferred_layer: 0,
            },
        ],
    }
}

fn crossing_diagram() -> RoutedDiagram {
    RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 1,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 32,
        bounds_h: 32,
        crossing_count: 1,
        nodes: vec![
            PlacedNode {
                id: 0,
                parent_id: u32::MAX,
                x: 0,
                y: 0,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 1,
                parent_id: u32::MAX,
                x: 20,
                y: 0,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 2,
                parent_id: u32::MAX,
                x: 10,
                y: -20,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 3,
                parent_id: u32::MAX,
                x: 10,
                y: 22,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
        ],
        ports: vec![
            PlacedPort {
                id: 1,
                node_id: 0,
                group_id: 1,
                side: Side::South,
                flags: 1,
                offset: 4,
                x: 4,
                y: 6,
            },
            PlacedPort {
                id: 2,
                node_id: 1,
                group_id: 1,
                side: Side::South,
                flags: 1,
                offset: 4,
                x: 24,
                y: 6,
            },
            PlacedPort {
                id: 3,
                node_id: 2,
                group_id: 2,
                side: Side::South,
                flags: 1,
                offset: 4,
                x: 14,
                y: -14,
            },
            PlacedPort {
                id: 4,
                node_id: 3,
                group_id: 2,
                side: Side::North,
                flags: 1,
                offset: 4,
                x: 14,
                y: 22,
            },
        ],
        nets: vec![
            RoutedNet {
                net_id: 0,
                kind: 0,
                layer: 0,
                seg_start: 0,
                seg_count: 3,
                port_ids: vec![1, 2],
            },
            RoutedNet {
                net_id: 1,
                kind: 0,
                layer: 0,
                seg_start: 3,
                seg_count: 1,
                port_ids: vec![3, 4],
            },
        ],
        segments: vec![
            WireSegment {
                x0: 4,
                y0: 6,
                x1: 4,
                y1: 10,
                net_id: 0,
                layer: 0,
                flags: 0,
            },
            WireSegment {
                x0: 4,
                y0: 10,
                x1: 24,
                y1: 10,
                net_id: 0,
                layer: 0,
                flags: 0,
            },
            WireSegment {
                x0: 24,
                y0: 10,
                x1: 24,
                y1: 6,
                net_id: 0,
                layer: 0,
                flags: 0,
            },
            WireSegment {
                x0: 14,
                y0: -14,
                x1: 14,
                y1: 22,
                net_id: 1,
                layer: 0,
                flags: 0,
            },
        ],
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    }
}

fn reassign_crossing_segment(diagram: &RoutedDiagram) -> RoutedDiagram {
    let mut stolen = diagram.clone();
    let trunk = stolen.segments[1];
    stolen.segments = vec![
        stolen.segments[0],
        stolen.segments[2],
        stolen.segments[3],
        WireSegment { net_id: 1, ..trunk },
    ];
    stolen.nets[0].seg_start = 0;
    stolen.nets[0].seg_count = 2;
    stolen.nets[1].seg_start = 2;
    stolen.nets[1].seg_count = 2;
    stolen
}

fn assert_shorted(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.unintended_shorts >= 1, "{cert:?}");
}

#[test]
fn reassigned_same_layer_crossing_is_a_short() {
    let g = crossing_graph();
    let clean = crossing_diagram();
    let clean_cert = verify_connectivity(&g, &clean);
    assert!(
        clean_cert.unintended_shorts >= 1,
        "clean crossing must short: {clean_cert:?}"
    );
    assert!(!clean_cert.certified, "{clean_cert:?}");

    let stolen = reassign_crossing_segment(&clean);
    assert_shorted(&verify_connectivity(&g, &stolen));
    assert_shorted(&verify_routed_diagram(&stolen));

    let bytes = encode_sor1(&stolen).expect("reassigned coverage must round-trip");
    let decoded = decode_sor1(&bytes).expect("reassigned SOR1 must decode");
    assert_shorted(&verify_connectivity(&g, &decoded));
    assert_shorted(&verify_routed_diagram(&decoded));
}

#[test]
fn uncovered_or_misowned_segments_fail_encode_and_verify() {
    let g = two_port_graph();
    let clean = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&g, &clean).certified);
    encode_sor1(&clean).unwrap();

    let mut uncovered = clean.clone();
    uncovered.nets[0].seg_count = 0;
    assert_eq!(
        encode_sor1(&uncovered).unwrap_err(),
        RouteError::InvalidGeometry
    );
    assert_uncertified_missing(&verify_connectivity(&g, &uncovered));
    assert_uncertified_missing(&verify_routed_diagram(&uncovered));

    let g2 = crossing_graph();
    let two = crossing_diagram();
    encode_sor1(&two).unwrap();

    let mut overlap = two.clone();
    overlap.nets[1].seg_start = overlap.nets[0].seg_start;
    overlap.nets[1].seg_count = overlap.nets[0].seg_count;
    assert_eq!(
        encode_sor1(&overlap).unwrap_err(),
        RouteError::InvalidGeometry
    );
    assert_uncertified_missing(&verify_connectivity(&g2, &overlap));

    let mut mismatched = clean.clone();
    mismatched.segments[0].net_id = 99;
    assert_eq!(
        encode_sor1(&mismatched).unwrap_err(),
        RouteError::InvalidGeometry
    );
    assert_uncertified_missing(&verify_connectivity(&g, &mismatched));

    let mut diagonal = clean.clone();
    diagonal.segments[0].x1 = diagonal.segments[0].x0 + 3;
    diagonal.segments[0].y1 = diagonal.segments[0].y0 + 3;
    assert_eq!(
        encode_sor1(&diagonal).unwrap_err(),
        RouteError::InvalidGeometry
    );
    assert_uncertified_missing(&verify_connectivity(&g, &diagonal));

    let mut bad_layer = clean.clone();
    bad_layer.segments[0].layer = bad_layer.layer_count;
    assert_eq!(
        encode_sor1(&bad_layer).unwrap_err(),
        RouteError::InvalidLayerCount
    );
    assert_uncertified_missing(&verify_connectivity(&g, &bad_layer));
}

fn two_node_netless_graph() -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: Vec::new(),
        nets: Vec::new(),
    }
}

fn two_node_netless_diagram() -> RoutedDiagram {
    RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 2,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 32,
        bounds_h: 16,
        crossing_count: 0,
        nodes: vec![
            PlacedNode {
                id: 0,
                parent_id: u32::MAX,
                x: 0,
                y: 0,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 1,
                parent_id: u32::MAX,
                x: 16,
                y: 0,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
        ],
        ports: Vec::new(),
        nets: Vec::new(),
        segments: Vec::new(),
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    }
}

fn craft_empty_net_unknown_via_bytes() -> Vec<u8> {
    let clean = two_node_netless_diagram();
    let bytes = encode_sor1(&clean).expect("empty two-node diagram must encode");
    let payload_len = u64::from_le_bytes(bytes[52..60].try_into().unwrap()) as usize;
    let unpadded = clean.nodes.len() * 32;
    let mut payload = bytes[64..64 + payload_len].to_vec();
    payload.truncate(unpadded);
    payload.extend_from_slice(&0i32.to_le_bytes());
    payload.extend_from_slice(&0i32.to_le_bytes());
    payload.extend_from_slice(&99u32.to_le_bytes());
    payload.push(0);
    payload.push(1);
    payload.extend_from_slice(&0u16.to_le_bytes());
    let pad = (8 - (payload.len() % 8)) % 8;
    payload.resize(payload.len() + pad, 0);
    let mut out = bytes[..64].to_vec();
    out[28..32].copy_from_slice(&1u32.to_le_bytes());
    out[52..60].copy_from_slice(&(payload.len() as u64).to_le_bytes());
    out.extend_from_slice(&payload);
    out.extend_from_slice(&0u32.to_le_bytes());
    recrc(&mut out);
    out
}

#[test]
fn empty_net_unknown_via_is_rejected_everywhere() {
    let g = two_node_netless_graph();
    let mut d = two_node_netless_diagram();
    assert!(verify_connectivity(&g, &d).certified);
    assert!(verify_routed_diagram(&d).certified);
    encode_sor1(&d).unwrap();

    d.vias.push(Via {
        x: 0,
        y: 0,
        net_id: 99,
        from_layer: 0,
        to_layer: 1,
    });
    assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::InvalidGeometry);
    let cert = verify_connectivity(&g, &d);
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.missing_links > 0, "{cert:?}");
    let recon = verify_routed_diagram(&d);
    assert!(!recon.certified, "{recon:?}");

    let crafted = craft_empty_net_unknown_via_bytes();
    assert_eq!(
        decode_sor1(&crafted).unwrap_err(),
        RouteError::InvalidGeometry
    );
}

fn assert_invalid_layer_count(graph: &PortGraph, diagram: &RoutedDiagram) {
    assert_eq!(
        encode_sor1(diagram).unwrap_err(),
        RouteError::InvalidLayerCount
    );
    let cert = verify_connectivity(graph, diagram);
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.missing_links > 0, "{cert:?}");
    let recon = verify_routed_diagram(diagram);
    assert!(!recon.certified, "{recon:?}");
    assert!(recon.missing_links > 0, "{recon:?}");
}

#[test]
fn invalid_layer_count_fails_both_certifiers() {
    let g = two_port_graph();
    let clean = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&g, &clean).certified);
    assert!(verify_routed_diagram(&clean).certified);

    let mut too_many = clean.clone();
    too_many.layer_count = 17;
    assert_invalid_layer_count(&g, &too_many);

    let empty_g = two_node_netless_graph();
    let mut empty = two_node_netless_diagram();
    assert!(verify_connectivity(&empty_g, &empty).certified);
    empty.layer_count = 0;
    assert_invalid_layer_count(&empty_g, &empty);

    empty.layer_count = 17;
    assert_invalid_layer_count(&empty_g, &empty);
}

fn shortened_crossing_stub(reverse_ports: bool) -> (PortGraph, RoutedDiagram) {
    let mut g = crossing_graph();
    let mut d = crossing_diagram();
    d.segments[0].y1 = 8;
    if reverse_ports {
        g.nets[0].port_ids = vec![2, 1];
        d.nets[0].port_ids = vec![2, 1];
    }
    (g, d)
}

fn assert_shortened_stub_diagnostics(cert: &sub_orthoroute_core::CertificateReport) {
    assert_eq!(cert.missing_links, 1, "{cert:?}");
    assert_eq!(cert.unintended_shorts, 1, "{cert:?}");
    assert!(!cert.certified, "{cert:?}");
}

#[test]
fn shortened_crossing_stub_diagnostics_ignore_port_order() {
    for reverse in [false, true] {
        let (g, d) = shortened_crossing_stub(reverse);
        assert_shortened_stub_diagnostics(&verify_connectivity(&g, &d));
        assert_shortened_stub_diagnostics(&verify_routed_diagram(&d));
    }
}

fn assert_uncertified_overlaps(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.node_overlaps > 0, "{cert:?}");
}

#[test]
fn shrunk_obstacle_fails_against_original_graph() {
    let g = synth_graph(2);
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    assert!(verify_connectivity(&g, &d).certified);
    let n = d.nodes.iter_mut().find(|n| n.id == 0).unwrap();
    assert_eq!((n.w, n.h), (8, 6));
    n.h = 1;

    assert_uncertified_overlaps(&verify_connectivity(&g, &d));

    let bytes = encode_sor1(&d).expect("height-1 node must still encode");
    let decoded = decode_sor1(&bytes).expect("height-1 node must decode");
    assert_uncertified_overlaps(&verify_connectivity(&g, &decoded));
}

fn portless_node_graph(width: u32, height: u32) -> PortGraph {
    PortGraph {
        nodes: vec![NodeSpec {
            id: 0,
            parent_id: u32::MAX,
            width,
            height,
            kind: 0,
            depth_priority: 1,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
    }
}

fn portless_node_diagram(w: u32, h: u32) -> RoutedDiagram {
    RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 1,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 16,
        bounds_h: 16,
        crossing_count: 0,
        nodes: vec![PlacedNode {
            id: 0,
            parent_id: u32::MAX,
            x: 0,
            y: 0,
            w,
            h,
            kind: 0,
            rank_score: 0,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
        segments: Vec::new(),
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    }
}

#[test]
fn zero_size_portless_node_fails_both_certifiers() {
    let clean_g = portless_node_graph(8, 6);
    let clean = portless_node_diagram(8, 6);
    assert!(verify_connectivity(&clean_g, &clean).certified);
    assert!(verify_routed_diagram(&clean).certified);

    let zero_g = portless_node_graph(0, 6);
    let zero_d = portless_node_diagram(0, 6);
    assert_uncertified_overlaps(&verify_connectivity(&zero_g, &zero_d));
    assert_uncertified_overlaps(&verify_connectivity(&clean_g, &zero_d));
    assert_uncertified_overlaps(&verify_routed_diagram(&zero_d));

    let zero_h = portless_node_diagram(8, 0);
    assert_uncertified_overlaps(&verify_connectivity(&clean_g, &zero_h));
    assert_uncertified_overlaps(&verify_routed_diagram(&zero_h));
}

#[test]
fn encode_rejects_unknown_tile_node_id() {
    let g = synth_graph(4);
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    encode_sor1(&d).unwrap();
    if let Some(tile) = d
        .pyramid
        .tiles
        .iter_mut()
        .find(|tile| !tile.node_ids.is_empty())
    {
        tile.node_ids[0] = 99;
    } else {
        d.pyramid.tiles.push(TileRecord {
            z: 0,
            flags: 0,
            tx: 0,
            ty: 0,
            node_ids: vec![99],
        });
    }
    assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::InvalidGeometry);
}

fn three_port_split_graph(port_ids: Vec<u32>) -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 1,
                node_id: 0,
                side: Side::South,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 2,
                node_id: 1,
                side: Side::South,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 3,
                node_id: 2,
                side: Side::North,
                offset: 4,
                group_id: 1,
                fixed_order: true,
            },
        ],
        nets: vec![NetSpec {
            id: 0,
            port_ids,
            kind: 0,
            preferred_layer: 0,
        }],
    }
}

fn three_port_split_diagram(port_ids: Vec<u32>) -> RoutedDiagram {
    RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 1,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 40,
        bounds_h: 32,
        crossing_count: 0,
        nodes: vec![
            PlacedNode {
                id: 0,
                parent_id: u32::MAX,
                x: 0,
                y: 0,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 1,
                parent_id: u32::MAX,
                x: 20,
                y: 0,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 2,
                parent_id: u32::MAX,
                x: 20,
                y: 20,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
        ],
        ports: vec![
            PlacedPort {
                id: 1,
                node_id: 0,
                group_id: 1,
                side: Side::South,
                flags: 1,
                offset: 4,
                x: 4,
                y: 6,
            },
            PlacedPort {
                id: 2,
                node_id: 1,
                group_id: 1,
                side: Side::South,
                flags: 1,
                offset: 4,
                x: 24,
                y: 6,
            },
            PlacedPort {
                id: 3,
                node_id: 2,
                group_id: 1,
                side: Side::North,
                flags: 1,
                offset: 4,
                x: 24,
                y: 20,
            },
        ],
        nets: vec![RoutedNet {
            net_id: 0,
            kind: 0,
            layer: 0,
            seg_start: 0,
            seg_count: 2,
            port_ids,
        }],
        segments: vec![
            WireSegment {
                x0: 4,
                y0: 6,
                x1: 4,
                y1: 10,
                net_id: 0,
                layer: 0,
                flags: 0,
            },
            WireSegment {
                x0: 24,
                y0: 6,
                x1: 24,
                y1: 20,
                net_id: 0,
                layer: 0,
                flags: 0,
            },
        ],
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    }
}

fn assert_one_missing_link(cert: &sub_orthoroute_core::CertificateReport) {
    assert_eq!(cert.missing_links, 1, "{cert:?}");
    assert!(!cert.certified, "{cert:?}");
}

#[test]
fn three_port_missing_links_ignore_port_order() {
    for port_ids in [vec![1, 2, 3], vec![3, 2, 1]] {
        let g = three_port_split_graph(port_ids.clone());
        let d = three_port_split_diagram(port_ids);
        assert_one_missing_link(&verify_connectivity(&g, &d));
        assert_one_missing_link(&verify_routed_diagram(&d));

        let bytes = encode_sor1(&d).expect("split 3-port net must encode");
        let decoded = decode_sor1(&bytes).expect("split 3-port net must decode");
        assert_one_missing_link(&verify_connectivity(&g, &decoded));
        assert_one_missing_link(&verify_routed_diagram(&decoded));
    }
}

fn nested_overflow_graph(side: Side) -> PortGraph {
    let (width, height) = match side {
        Side::East | Side::West => (2_147_483_635, 6),
        Side::North | Side::South => (8, 2_147_483_635),
    };
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: 1,
                width,
                height,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![PortSpec {
            id: 1,
            node_id: 2,
            side,
            offset: 1,
            group_id: 1,
            fixed_order: true,
        }],
        nets: Vec::new(),
    }
}

#[test]
fn nested_child_extent_overflow_returns_invalid_graph() {
    for side in [Side::East, Side::South, Side::North, Side::West] {
        let g = nested_overflow_graph(side);
        let result = std::panic::catch_unwind(|| layout_and_route(&g, &RouteOptions::default()));
        let routed = result.unwrap_or_else(|_| panic!("{side:?} nested overflow panicked"));
        assert_eq!(
            routed.unwrap_err(),
            RouteError::InvalidGraph,
            "{side:?} nested overflow"
        );
    }
}

fn hierarchical_isolated_graph() -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 20,
                height: 16,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: 0,
                width: 6,
                height: 4,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 2,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 3,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 20,
                node_id: 1,
                side: Side::East,
                offset: 1,
                group_id: 2,
                fixed_order: true,
            },
            PortSpec {
                id: 21,
                node_id: 2,
                side: Side::West,
                offset: 1,
                group_id: 2,
                fixed_order: true,
            },
        ],
        nets: vec![NetSpec {
            id: 20,
            port_ids: vec![20, 21],
            kind: 0,
            preferred_layer: 0,
        }],
    }
}

fn assert_shrunk_isolated_keeps_hierarchy(cert: &sub_orthoroute_core::CertificateReport) {
    assert_eq!(cert.wire_node_hits, 0, "{cert:?}");
    assert_eq!(cert.node_overlaps, 1, "{cert:?}");
    assert!(!cert.certified, "{cert:?}");
}

#[test]
fn shrunk_isolated_node_keeps_hierarchy_exemptions() {
    let g = hierarchical_isolated_graph();
    let mut d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let clean = verify_connectivity(&g, &d);
    assert!(clean.certified, "{clean:?}");
    assert_eq!(clean.wire_node_hits, 0, "{clean:?}");
    assert_eq!(clean.node_overlaps, 0, "{clean:?}");

    let isolated = d.nodes.iter_mut().find(|n| n.id == 3).unwrap();
    isolated.h = 1;
    assert_shrunk_isolated_keeps_hierarchy(&verify_connectivity(&g, &d));

    let bytes = encode_sor1(&d).expect("shrunk isolated node must encode");
    let decoded = decode_sor1(&bytes).expect("shrunk isolated node must decode");
    assert_shrunk_isolated_keeps_hierarchy(&verify_connectivity(&g, &decoded));
}

fn wide_east_overflow_graph() -> PortGraph {
    let mut ports = Vec::new();
    let mut nets = Vec::new();
    for i in 0..8u32 {
        ports.push(PortSpec {
            id: i + 1,
            node_id: 0,
            side: Side::East,
            offset: i + 1,
            group_id: 1,
            fixed_order: true,
        });
        ports.push(PortSpec {
            id: i + 9,
            node_id: 1,
            side: Side::East,
            offset: i + 1,
            group_id: 1,
            fixed_order: true,
        });
        nets.push(NetSpec {
            id: i,
            port_ids: vec![i + 1, i + 9],
            kind: 0,
            preferred_layer: 0,
        });
    }
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 2_147_483_635,
                height: 16,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 2_147_483_635,
                height: 16,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports,
        nets,
    }
}

#[test]
fn wide_east_parallel_nets_do_not_panic_on_column_search() {
    let g = wide_east_overflow_graph();
    let opts = RouteOptions {
        layer_count: 2,
        ..RouteOptions::default()
    };
    let result = std::panic::catch_unwind(|| layout_and_route(&g, &opts));
    let routed = result.expect("wide East parallel nets panicked");
    if let Ok(d) = routed {
        let cert = verify_connectivity(&g, &d);
        let _ = cert.certified;
    }
}

fn east_pair_graph(node_a: u32, node_b: u32, port_a: u32, port_b: u32, net_id: u32) -> PortGraph {
    PortGraph {
        nodes: vec![
            NodeSpec {
                id: node_a,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: node_b,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: port_a,
                node_id: node_a,
                side: Side::East,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: port_b,
                node_id: node_b,
                side: Side::East,
                offset: 1,
                group_id: 1,
                fixed_order: true,
            },
        ],
        nets: vec![NetSpec {
            id: net_id,
            port_ids: vec![port_a, port_b],
            kind: 0,
            preferred_layer: 0,
        }],
    }
}

fn shift_diagram(diagram: &mut RoutedDiagram, dx: i32) {
    for n in &mut diagram.nodes {
        n.x += dx;
    }
    for p in &mut diagram.ports {
        p.x += dx;
    }
    for s in &mut diagram.segments {
        s.x0 += dx;
        s.x1 += dx;
    }
    for v in &mut diagram.vias {
        v.x += dx;
    }
}

fn two_certified_five_segment_nets() -> (PortGraph, RoutedDiagram) {
    let opts = RouteOptions {
        layer_count: 1,
        mode: RouteMode::BusRail,
        ..RouteOptions::default()
    };
    let g0 = east_pair_graph(0, 1, 1, 2, 0);
    let g1 = east_pair_graph(2, 3, 3, 4, 1);
    let d0 = layout_and_route(&g0, &opts).expect("first East-pair net must route");
    let mut d1 = layout_and_route(&g1, &opts).expect("second East-pair net must route");
    assert_eq!(d0.nets[0].seg_count, 5, "{:?}", d0.nets);
    assert_eq!(d1.nets[0].seg_count, 5, "{:?}", d1.nets);
    assert!(verify_connectivity(&g0, &d0).certified);
    assert!(verify_connectivity(&g1, &d1).certified);
    shift_diagram(&mut d1, 40);

    let mut g = g0;
    g.nodes.extend(g1.nodes);
    g.ports.extend(g1.ports);
    g.nets.extend(g1.nets);

    let mut d = d0;
    let seg_start = d.segments.len() as u32;
    d.nodes.extend(d1.nodes);
    d.ports.extend(d1.ports);
    d.segments.extend(d1.segments);
    d.vias.extend(d1.vias);
    d.cells.extend(d1.cells);
    let mut net1 = d1.nets[0].clone();
    net1.seg_start = seg_start;
    d.nets.push(net1);
    d.bounds_w = d.bounds_w.max(d1.bounds_w.saturating_add(40));
    d.bounds_h = d.bounds_h.max(d1.bounds_h);
    let cert = verify_connectivity(&g, &d);
    assert!(cert.certified, "{cert:?}");
    (g, d)
}

fn reassign_second_net_first_segment(diagram: &RoutedDiagram) -> RoutedDiagram {
    let mut stolen = diagram.clone();
    let i0 = stolen
        .nets
        .iter()
        .position(|n| n.net_id == 0)
        .expect("net 0");
    let i1 = stolen
        .nets
        .iter()
        .position(|n| n.net_id == 1)
        .expect("net 1");
    let start0 = stolen.nets[i0].seg_start as usize;
    let start1 = stolen.nets[i1].seg_start as usize;
    let mut segs = stolen.segments[start0..start0 + 5].to_vec();
    let mut moved = stolen.segments[start1];
    moved.net_id = stolen.nets[i0].net_id;
    segs.push(moved);
    segs.extend_from_slice(&stolen.segments[start1 + 1..start1 + 5]);
    stolen.segments = segs;
    stolen.nets[i0].seg_start = 0;
    stolen.nets[i0].seg_count = 6;
    stolen.nets[i1].seg_start = 6;
    stolen.nets[i1].seg_count = 4;
    stolen
}

fn assert_reassigned_own_geometry_fails(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(!cert.certified, "{cert:?}");
    assert!(cert.missing_links > 0, "{cert:?}");
}

#[test]
fn reassigned_owned_segment_fails_certificate() {
    let (g, clean) = two_certified_five_segment_nets();
    let stolen = reassign_second_net_first_segment(&clean);
    assert_reassigned_own_geometry_fails(&verify_connectivity(&g, &stolen));
    assert_reassigned_own_geometry_fails(&verify_routed_diagram(&stolen));

    let bytes = encode_sor1(&stolen).expect("reassigned 6/4 coverage must encode");
    let decoded = decode_sor1(&bytes).expect("reassigned SOR1 must decode");
    assert_reassigned_own_geometry_fails(&verify_connectivity(&g, &decoded));
    assert_reassigned_own_geometry_fails(&verify_routed_diagram(&decoded));
}

fn concealed_layer_crossing_diagram() -> RoutedDiagram {
    let mut d = crossing_diagram();
    d.layer_count = 2;
    for s in &mut d.segments {
        s.layer = 1;
    }
    for n in &mut d.nets {
        n.layer = 1;
    }
    let mut dup = d.segments[3];
    dup.layer = 0;
    d.segments.push(dup);
    d.nets[1].seg_count = 2;
    d
}

#[test]
fn lower_layer_duplicate_cannot_conceal_crossing_short() {
    let g = crossing_graph();
    let d = concealed_layer_crossing_diagram();
    assert_shorted(&verify_connectivity(&g, &d));
    assert_shorted(&verify_routed_diagram(&d));

    let bytes = encode_sor1(&d).expect("concealed crossing must encode");
    let decoded = decode_sor1(&bytes).expect("concealed crossing SOR1 must decode");
    assert_shorted(&verify_connectivity(&g, &decoded));
    assert_shorted(&verify_routed_diagram(&decoded));
}

fn crossing_grid_128() -> (PortGraph, RoutedDiagram) {
    let mut segments = Vec::with_capacity(258);
    for i in 0..128 {
        segments.push(WireSegment {
            x0: 0,
            y0: i,
            x1: 127,
            y1: i,
            net_id: 0,
            layer: 0,
            flags: 0,
        });
    }
    for j in 0..128 {
        segments.push(WireSegment {
            x0: j,
            y0: -1,
            x1: j,
            y1: 128,
            net_id: 0,
            layer: 0,
            flags: 0,
        });
    }
    segments.push(WireSegment {
        x0: -2,
        y0: 0,
        x1: 0,
        y1: 0,
        net_id: 0,
        layer: 0,
        flags: 0,
    });
    segments.push(WireSegment {
        x0: 127,
        y0: 127,
        x1: 130,
        y1: 127,
        net_id: 0,
        layer: 0,
        flags: 0,
    });
    let g = PortGraph {
        nodes: vec![
            NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
            NodeSpec {
                id: 1,
                parent_id: u32::MAX,
                width: 8,
                height: 6,
                kind: 0,
                depth_priority: 1,
            },
        ],
        ports: vec![
            PortSpec {
                id: 1,
                node_id: 0,
                side: Side::East,
                offset: 3,
                group_id: 1,
                fixed_order: true,
            },
            PortSpec {
                id: 2,
                node_id: 1,
                side: Side::West,
                offset: 3,
                group_id: 1,
                fixed_order: true,
            },
        ],
        nets: vec![NetSpec {
            id: 0,
            port_ids: vec![1, 2],
            kind: 0,
            preferred_layer: 0,
        }],
    };
    let d = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 1,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 140,
        bounds_h: 140,
        crossing_count: 128 * 128,
        nodes: vec![
            PlacedNode {
                id: 0,
                parent_id: u32::MAX,
                x: -10,
                y: -3,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
            PlacedNode {
                id: 1,
                parent_id: u32::MAX,
                x: 130,
                y: 124,
                w: 8,
                h: 6,
                kind: 0,
                rank_score: 0,
            },
        ],
        ports: vec![
            PlacedPort {
                id: 1,
                node_id: 0,
                group_id: 1,
                side: Side::East,
                flags: 1,
                offset: 3,
                x: -2,
                y: 0,
            },
            PlacedPort {
                id: 2,
                node_id: 1,
                group_id: 1,
                side: Side::West,
                flags: 1,
                offset: 3,
                x: 130,
                y: 127,
            },
        ],
        nets: vec![RoutedNet {
            net_id: 0,
            kind: 0,
            layer: 0,
            seg_start: 0,
            seg_count: 258,
            port_ids: vec![1, 2],
        }],
        segments,
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    };
    (g, d)
}

#[test]
fn crossing_grid_128_certifies_quickly_in_debug() {
    let (g, d) = crossing_grid_128();
    assert_eq!(d.segments.len(), 258);
    let t0 = std::time::Instant::now();
    let cert = verify_connectivity(&g, &d);
    let elapsed = t0.elapsed();
    assert!(cert.certified, "{cert:?}");
    assert!(
        elapsed.as_millis() < 50,
        "128x128 crossing grid verify took {elapsed:?} (prior debug time 594 ms)"
    );
    let recon = verify_routed_diagram(&d);
    assert!(recon.certified, "{recon:?}");
    let bytes = encode_sor1(&d).expect("128x128 crossing grid must encode");
    let decoded = decode_sor1(&bytes).expect("128x128 crossing grid must decode");
    assert!(verify_connectivity(&g, &decoded).certified);
    assert!(verify_routed_diagram(&decoded).certified);
}

fn layered_port_pass_diagram(net0_layer: u8, net1_layer: u8, split: bool) -> RoutedDiagram {
    let mut d = crossing_diagram();
    d.layer_count = 2;
    d.crossing_count = 0;
    for s in &mut d.segments {
        s.layer = if s.net_id == 0 {
            net0_layer
        } else {
            net1_layer
        };
    }
    d.nets[0].layer = net0_layer;
    d.nets[1].layer = net1_layer;
    d.segments[0].y1 = 22;
    d.segments[1].y0 = 22;
    d.segments[1].y1 = 22;
    d.segments[2].y0 = 22;
    if split {
        let horiz = d.segments[1];
        d.segments[1] = WireSegment { x1: 14, ..horiz };
        d.segments.insert(
            2,
            WireSegment {
                x0: 14,
                y0: 22,
                x1: 24,
                y1: 22,
                net_id: 0,
                layer: net0_layer,
                flags: 0,
            },
        );
        d.nets[0].seg_count = 4;
        d.nets[1].seg_start = 4;
        d.nets[1].seg_count = 1;
    }
    d
}

fn assert_certified_clean(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(cert.certified, "{cert:?}");
    assert_eq!(cert.unintended_shorts, 0, "{cert:?}");
    assert_eq!(cert.missing_links, 0, "{cert:?}");
    assert_eq!(cert.dangling_stubs, 0, "{cert:?}");
}

#[test]
fn layered_port_pass_is_subdivision_invariant() {
    let g = crossing_graph();
    for (net0_layer, net1_layer) in [(1u8, 0u8), (0, 1)] {
        for split in [false, true] {
            let d = layered_port_pass_diagram(net0_layer, net1_layer, split);
            assert_certified_clean(&verify_connectivity(&g, &d));
            assert_certified_clean(&verify_routed_diagram(&d));

            let bytes = encode_sor1(&d).expect("layered port pass must encode");
            let decoded = decode_sor1(&bytes).expect("layered port pass SOR1 must decode");
            assert_certified_clean(&verify_connectivity(&g, &decoded));
            assert_certified_clean(&verify_routed_diagram(&decoded));
        }
    }
}

fn rewrite_all_memberships(diagram: &RoutedDiagram, memberships: &[Vec<u32>]) -> Vec<u8> {
    let bytes = encode_sor1(diagram).unwrap();
    let mem_off =
        64 + diagram.nodes.len() * 32 + diagram.ports.len() * 32 + diagram.nets.len() * 16;
    let old_mem: usize = diagram.nets.iter().map(|n| 4 + n.port_ids.len() * 4).sum();
    let unpadded = unpadded_payload_len(diagram);

    let mut payload = Vec::new();
    payload.extend_from_slice(&bytes[64..mem_off]);
    for ids in memberships {
        payload.extend_from_slice(&(ids.len() as u32).to_le_bytes());
        for &id in ids {
            payload.extend_from_slice(&id.to_le_bytes());
        }
    }
    payload.extend_from_slice(&bytes[mem_off + old_mem..64 + unpadded]);
    let pad = (8 - (payload.len() % 8)) % 8;
    payload.resize(payload.len() + pad, 0);

    let mut out = bytes[..64].to_vec();
    out[52..60].copy_from_slice(&(payload.len() as u64).to_le_bytes());
    out.extend_from_slice(&payload);
    out.extend_from_slice(&0u32.to_le_bytes());
    recrc(&mut out);
    out
}

fn shared_port_membership_fixture(
    reverse_graph: bool,
    reverse_diag: bool,
) -> (PortGraph, RoutedDiagram) {
    let mut g = crossing_graph();
    g.nets[0].port_ids = vec![1, 2, 4];
    g.nets[1].port_ids = vec![1, 2];
    let mut d = layered_port_pass_diagram(0, 1, true);
    d.nets[0].port_ids = vec![1, 2, 4];
    d.nets[1].port_ids = vec![1, 2];
    d.nets[0].layer = 0;
    d.nets[1].layer = 1;
    d.segments = vec![
        WireSegment {
            x0: 4,
            y0: 6,
            x1: 4,
            y1: 22,
            net_id: 0,
            layer: 0,
            flags: 0,
        },
        WireSegment {
            x0: 4,
            y0: 22,
            x1: 14,
            y1: 22,
            net_id: 0,
            layer: 0,
            flags: 0,
        },
        WireSegment {
            x0: 14,
            y0: 22,
            x1: 24,
            y1: 22,
            net_id: 0,
            layer: 0,
            flags: 0,
        },
        WireSegment {
            x0: 24,
            y0: 22,
            x1: 24,
            y1: 6,
            net_id: 0,
            layer: 0,
            flags: 0,
        },
        WireSegment {
            x0: 4,
            y0: 6,
            x1: 4,
            y1: 10,
            net_id: 1,
            layer: 1,
            flags: 0,
        },
        WireSegment {
            x0: 4,
            y0: 10,
            x1: 24,
            y1: 10,
            net_id: 1,
            layer: 1,
            flags: 0,
        },
        WireSegment {
            x0: 24,
            y0: 10,
            x1: 24,
            y1: 6,
            net_id: 1,
            layer: 1,
            flags: 0,
        },
    ];
    d.nets[0].seg_start = 0;
    d.nets[0].seg_count = 4;
    d.nets[1].seg_start = 4;
    d.nets[1].seg_count = 3;
    if reverse_graph {
        g.nets.reverse();
    }
    if reverse_diag {
        d.nets.reverse();
    }
    (g, d)
}

fn assert_same_uncertified(
    a: &sub_orthoroute_core::CertificateReport,
    b: &sub_orthoroute_core::CertificateReport,
) {
    assert!(!a.certified, "{a:?}");
    assert!(!b.certified, "{b:?}");
    assert_eq!(a.certified, b.certified, "{a:?} vs {b:?}");
    assert_eq!(a.missing_links, b.missing_links, "{a:?} vs {b:?}");
    assert_eq!(a.unintended_shorts, b.unintended_shorts, "{a:?} vs {b:?}");
    assert_eq!(a.node_overlaps, b.node_overlaps, "{a:?} vs {b:?}");
    assert_eq!(
        a.illegal_shared_segments, b.illegal_shared_segments,
        "{a:?} vs {b:?}"
    );
    assert_eq!(a.dangling_stubs, b.dangling_stubs, "{a:?} vs {b:?}");
    assert_eq!(a.wire_node_hits, b.wire_node_hits, "{a:?} vs {b:?}");
}

#[test]
fn shared_port_membership_is_rejected_independent_of_net_order() {
    let (g01, d01) = shared_port_membership_fixture(false, false);
    assert_eq!(
        sub_orthoroute_core::layout::validate_graph(&g01).unwrap_err(),
        RouteError::DuplicateId
    );
    assert_eq!(
        layout_and_route(&g01, &RouteOptions::default()).unwrap_err(),
        RouteError::DuplicateId
    );
    assert_eq!(encode_sor1(&d01).unwrap_err(), RouteError::DuplicateId);

    let mut legal = d01.clone();
    legal.nets[0].port_ids = vec![1, 2];
    legal.nets[1].port_ids = vec![3, 4];
    let crafted = rewrite_all_memberships(&legal, &[vec![1, 2, 4], vec![1, 2]]);
    assert_eq!(decode_sor1(&crafted).unwrap_err(), RouteError::DuplicateId);

    let baseline_conn = verify_connectivity(&g01, &d01);
    let baseline_recon = verify_routed_diagram(&d01);
    assert!(!baseline_conn.certified, "{baseline_conn:?}");
    assert!(!baseline_recon.certified, "{baseline_recon:?}");

    for reverse_graph in [false, true] {
        for reverse_diag in [false, true] {
            let (g, d) = shared_port_membership_fixture(reverse_graph, reverse_diag);
            assert_eq!(
                sub_orthoroute_core::layout::validate_graph(&g).unwrap_err(),
                RouteError::DuplicateId
            );
            assert_eq!(encode_sor1(&d).unwrap_err(), RouteError::DuplicateId);
            let conn = verify_connectivity(&g, &d);
            let recon = verify_routed_diagram(&d);
            assert_same_uncertified(&baseline_conn, &conn);
            assert_same_uncertified(&baseline_recon, &recon);
            assert_same_uncertified(&conn, &recon);
        }
    }

    let (g10, _) = shared_port_membership_fixture(true, false);
    assert_eq!(g10.nets[0].id, 1);
    assert_eq!(g10.nets[1].id, 0);
}

fn own_net_interior_port_fixture(layer: u8, split: bool) -> (PortGraph, RoutedDiagram) {
    let mut g = crossing_graph();
    g.nodes.retain(|n| n.id != 2);
    g.ports.retain(|p| p.id != 3);
    g.nets = vec![NetSpec {
        id: 0,
        port_ids: vec![1, 2, 4],
        kind: 0,
        preferred_layer: layer,
    }];
    let mut d = layered_port_pass_diagram(layer, 1, split);
    d.nodes.retain(|n| n.id != 2);
    d.ports.retain(|p| p.id != 3);
    d.nets = vec![RoutedNet {
        net_id: 0,
        kind: 0,
        layer,
        seg_start: 0,
        seg_count: if split { 4 } else { 3 },
        port_ids: vec![1, 2, 4],
    }];
    d.segments.retain(|s| s.net_id == 0);
    d.crossing_count = 0;
    (g, d)
}

#[test]
fn own_net_interior_port_is_subdivision_invariant() {
    for layer in [0u8, 1] {
        for split in [false, true] {
            let (g, d) = own_net_interior_port_fixture(layer, split);
            assert_certified_clean(&verify_connectivity(&g, &d));
            assert_certified_clean(&verify_routed_diagram(&d));

            let bytes = encode_sor1(&d).expect("own-net interior port must encode");
            let decoded = decode_sor1(&bytes).expect("own-net interior port SOR1 must decode");
            assert_certified_clean(&verify_connectivity(&g, &decoded));
            assert_certified_clean(&verify_routed_diagram(&decoded));
        }
    }
}

fn split_y22_layer_bridge_fixture(
    layer_a: u8,
    layer_b: u8,
    port_ids: Vec<u32>,
    with_via: bool,
) -> (PortGraph, RoutedDiagram) {
    let (mut g, mut d) = own_net_interior_port_fixture(layer_a, true);
    g.nets[0].port_ids = port_ids.clone();
    d.nets[0].port_ids = port_ids;
    d.nets[0].layer = layer_a;
    d.segments[0].layer = layer_a;
    d.segments[1].layer = layer_a;
    d.segments[2].layer = layer_b;
    d.segments[3].layer = layer_b;
    if with_via {
        d.vias.push(Via {
            x: 14,
            y: 22,
            net_id: 0,
            from_layer: 0,
            to_layer: 1,
        });
    }
    (g, d)
}

fn assert_layer_bridge_uncertified(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(!cert.certified, "{cert:?}");
    assert_eq!(cert.missing_links, 1, "{cert:?}");
    assert_eq!(cert.unintended_shorts, 0, "{cert:?}");
}

fn port_orders_124() -> [Vec<u32>; 6] {
    [
        vec![1, 2, 4],
        vec![1, 4, 2],
        vec![2, 1, 4],
        vec![2, 4, 1],
        vec![4, 1, 2],
        vec![4, 2, 1],
    ]
}

#[test]
fn split_y22_layer_bridge_without_via_is_uncertified() {
    for (layer_a, layer_b) in [(0u8, 1u8), (1, 0)] {
        for port_ids in port_orders_124() {
            let (g, d) = split_y22_layer_bridge_fixture(layer_a, layer_b, port_ids.clone(), false);
            assert_layer_bridge_uncertified(&verify_connectivity(&g, &d));
            assert_layer_bridge_uncertified(&verify_routed_diagram(&d));

            let bytes = encode_sor1(&d).expect("split y=22 layer bridge must encode");
            let decoded = decode_sor1(&bytes).expect("split y=22 layer bridge SOR1 must decode");
            assert_layer_bridge_uncertified(&verify_connectivity(&g, &decoded));
            assert_layer_bridge_uncertified(&verify_routed_diagram(&decoded));
        }
    }
}

#[test]
fn split_y22_layer_bridge_with_via_certifies() {
    for (layer_a, layer_b) in [(0u8, 1u8), (1, 0)] {
        for port_ids in port_orders_124() {
            let (g, d) = split_y22_layer_bridge_fixture(layer_a, layer_b, port_ids.clone(), true);
            assert_certified_clean(&verify_connectivity(&g, &d));
            assert_certified_clean(&verify_routed_diagram(&d));

            let bytes = encode_sor1(&d).expect("split y=22 via bridge must encode");
            let decoded = decode_sor1(&bytes).expect("split y=22 via bridge SOR1 must decode");
            assert_certified_clean(&verify_connectivity(&g, &decoded));
            assert_certified_clean(&verify_routed_diagram(&decoded));
        }
    }
}

#[derive(Clone, Copy)]
enum TwentyFivePortSegOrder {
    Original,
    SwapFirstTwo,
    Reversed,
}

fn twenty_five_port_three_layer_fixture(
    order: TwentyFivePortSegOrder,
) -> (PortGraph, RoutedDiagram) {
    let mut nodes = Vec::new();
    let mut ports = Vec::new();
    let mut placed_nodes = Vec::new();
    let mut placed_ports = Vec::new();
    let mut port_ids = Vec::new();
    for i in 0..25u32 {
        let x = 10 * i as i32;
        nodes.push(NodeSpec {
            id: i,
            parent_id: u32::MAX,
            width: 8,
            height: 6,
            kind: 0,
            depth_priority: 1,
        });
        ports.push(PortSpec {
            id: i + 1,
            node_id: i,
            side: Side::North,
            offset: 4,
            group_id: 1,
            fixed_order: true,
        });
        placed_nodes.push(PlacedNode {
            id: i,
            parent_id: u32::MAX,
            x,
            y: 22,
            w: 8,
            h: 6,
            kind: 0,
            rank_score: 0,
        });
        placed_ports.push(PlacedPort {
            id: i + 1,
            node_id: i,
            group_id: 1,
            side: Side::North,
            flags: 1,
            offset: 4,
            x: 4 + 10 * i as i32,
            y: 22,
        });
        port_ids.push(i + 1);
    }
    let mut segments = vec![
        WireSegment {
            x0: 64,
            y0: 22,
            x1: 184,
            y1: 22,
            net_id: 0,
            layer: 1,
            flags: 0,
        },
        WireSegment {
            x0: 4,
            y0: 22,
            x1: 124,
            y1: 22,
            net_id: 0,
            layer: 0,
            flags: 0,
        },
        WireSegment {
            x0: 134,
            y0: 22,
            x1: 244,
            y1: 22,
            net_id: 0,
            layer: 0,
            flags: 0,
        },
    ];
    for i in 0..25 {
        let x = 4 + 10 * i;
        segments.push(WireSegment {
            x0: x,
            y0: 22,
            x1: x,
            y1: 21,
            net_id: 0,
            layer: 2,
            flags: 0,
        });
    }
    match order {
        TwentyFivePortSegOrder::Original => {}
        TwentyFivePortSegOrder::SwapFirstTwo => segments.swap(0, 1),
        TwentyFivePortSegOrder::Reversed => segments.reverse(),
    }
    let graph = PortGraph {
        nodes,
        ports,
        nets: vec![NetSpec {
            id: 0,
            port_ids: port_ids.clone(),
            kind: 0,
            preferred_layer: 0,
        }],
    };
    let diagram = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 3,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 256,
        bounds_h: 32,
        crossing_count: 0,
        nodes: placed_nodes,
        ports: placed_ports,
        nets: vec![RoutedNet {
            net_id: 0,
            kind: 0,
            layer: 0,
            seg_start: 0,
            seg_count: segments.len() as u32,
            port_ids,
        }],
        segments,
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    };
    (graph, diagram)
}

fn assert_twenty_five_port_uncertified(cert: &sub_orthoroute_core::CertificateReport) {
    assert!(!cert.certified, "{cert:?}");
    assert_eq!(cert.missing_links, 1, "{cert:?}");
    assert_eq!(cert.unintended_shorts, 0, "{cert:?}");
    assert_eq!(cert.node_overlaps, 0, "{cert:?}");
    assert_eq!(cert.illegal_shared_segments, 0, "{cert:?}");
    assert_eq!(cert.dangling_stubs, 0, "{cert:?}");
    assert_eq!(cert.wire_node_hits, 0, "{cert:?}");
}

#[test]
fn twenty_five_port_three_layer_missing_links_ignore_segment_order() {
    for order in [
        TwentyFivePortSegOrder::Original,
        TwentyFivePortSegOrder::SwapFirstTwo,
        TwentyFivePortSegOrder::Reversed,
    ] {
        let (g, d) = twenty_five_port_three_layer_fixture(order);
        assert_twenty_five_port_uncertified(&verify_connectivity(&g, &d));
        assert_twenty_five_port_uncertified(&verify_routed_diagram(&d));

        let bytes = encode_sor1(&d).expect("25-port three-layer diagram must encode");
        let decoded = decode_sor1(&bytes).expect("25-port three-layer SOR1 must decode");
        assert_twenty_five_port_uncertified(&verify_connectivity(&g, &decoded));
        assert_twenty_five_port_uncertified(&verify_routed_diagram(&decoded));
    }
}

//! CLI `verify` must reject a same-layer crossing after segment reassignment.

use sub_orthoroute_core::{
    crc32c, encode_sor1, layout_and_route, verify_connectivity, NetSpec, NodeSpec, PlacedNode,
    PlacedPort, PortGraph, PortSpec, RouteMode, RouteOptions, RoutedDiagram, RoutedNet, Side,
    TilePyramid, Via, WireSegment,
};

fn stolen_crossing_bytes() -> Vec<u8> {
    let diagram = RoutedDiagram {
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
                seg_count: 2,
                port_ids: vec![1, 2],
            },
            RoutedNet {
                net_id: 1,
                kind: 0,
                layer: 0,
                seg_start: 2,
                seg_count: 2,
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
            WireSegment {
                x0: 4,
                y0: 10,
                x1: 24,
                y1: 10,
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
    };
    encode_sor1(&diagram).expect("stolen crossing must encode")
}

fn cli_bin() -> std::path::PathBuf {
    if let Ok(path) = std::env::var("CARGO_BIN_EXE_sub-orthoroute") {
        return path.into();
    }
    let mut path = std::env::current_exe().expect("current exe");
    path.pop();
    if path.ends_with("deps") {
        path.pop();
    }
    path.push("sub-orthoroute");
    path
}

#[test]
fn cli_verify_rejects_reassigned_crossing() {
    let bytes = stolen_crossing_bytes();
    let path = std::env::temp_dir().join(format!(
        "sub-orthoroute-stolen-crossing-{}.sor1",
        std::process::id()
    ));
    std::fs::write(&path, &bytes).unwrap();
    let output = std::process::Command::new(cli_bin())
        .args(["verify", path.to_str().unwrap()])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("\"certified\":false"),
        "CLI verify output: {stdout}"
    );
    assert!(
        stdout.contains("\"unintended_shorts\":"),
        "CLI verify output: {stdout}"
    );
}

fn recrc(bytes: &mut [u8]) {
    let payload_len = u64::from_le_bytes(bytes[52..60].try_into().unwrap()) as usize;
    let payload_end = 64 + payload_len;
    let pcrc = crc32c(&bytes[64..payload_end]);
    bytes[payload_end..payload_end + 4].copy_from_slice(&pcrc.to_le_bytes());
    let hc = crc32c(&bytes[0..60]);
    bytes[60..64].copy_from_slice(&hc.to_le_bytes());
}

fn empty_net_unknown_via_bytes() -> Vec<u8> {
    let diagram = RoutedDiagram {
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
    };
    let bytes = encode_sor1(&diagram).expect("empty two-node diagram must encode");
    let payload_len = u64::from_le_bytes(bytes[52..60].try_into().unwrap()) as usize;
    let unpadded = diagram.nodes.len() * 32;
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
fn cli_verify_rejects_empty_net_unknown_via() {
    let bytes = empty_net_unknown_via_bytes();
    let path = std::env::temp_dir().join(format!(
        "sub-orthoroute-empty-net-via-{}.sor1",
        std::process::id()
    ));
    std::fs::write(&path, &bytes).unwrap();
    let output = std::process::Command::new(cli_bin())
        .args(["verify", path.to_str().unwrap()])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!(output.status.code(), Some(1), "{output:?}");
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

fn stolen_owned_segment_bytes() -> Vec<u8> {
    let opts = RouteOptions {
        layer_count: 1,
        mode: RouteMode::BusRail,
        ..RouteOptions::default()
    };
    let g0 = east_pair_graph(0, 1, 1, 2, 0);
    let g1 = east_pair_graph(2, 3, 3, 4, 1);
    let d0 = layout_and_route(&g0, &opts).expect("first East-pair net must route");
    let mut d1 = layout_and_route(&g1, &opts).expect("second East-pair net must route");
    assert_eq!(d0.nets[0].seg_count, 5);
    assert_eq!(d1.nets[0].seg_count, 5);
    assert!(verify_connectivity(&g0, &d0).certified);
    assert!(verify_connectivity(&g1, &d1).certified);
    for n in &mut d1.nodes {
        n.x += 40;
    }
    for p in &mut d1.ports {
        p.x += 40;
    }
    for s in &mut d1.segments {
        s.x0 += 40;
        s.x1 += 40;
    }
    let mut stolen = d0;
    let seg_start = stolen.segments.len() as u32;
    stolen.nodes.extend(d1.nodes);
    stolen.ports.extend(d1.ports);
    stolen.segments.extend(d1.segments);
    stolen.vias.extend(d1.vias);
    let mut net1 = d1.nets[0].clone();
    net1.seg_start = seg_start;
    stolen.nets.push(net1);
    stolen.bounds_w = stolen.bounds_w.max(d1.bounds_w.saturating_add(40));
    let start1 = stolen.nets[1].seg_start as usize;
    let mut segs = stolen.segments[0..5].to_vec();
    let mut moved = stolen.segments[start1];
    moved.net_id = stolen.nets[0].net_id;
    segs.push(moved);
    segs.extend_from_slice(&stolen.segments[start1 + 1..start1 + 5]);
    stolen.segments = segs;
    stolen.nets[0].seg_start = 0;
    stolen.nets[0].seg_count = 6;
    stolen.nets[1].seg_start = 6;
    stolen.nets[1].seg_count = 4;
    encode_sor1(&stolen).expect("reassigned 6/4 coverage must encode")
}

#[test]
fn cli_verify_rejects_reassigned_owned_segment() {
    let bytes = stolen_owned_segment_bytes();
    let path = std::env::temp_dir().join(format!(
        "sub-orthoroute-stolen-owned-{}.sor1",
        std::process::id()
    ));
    std::fs::write(&path, &bytes).unwrap();
    let output = std::process::Command::new(cli_bin())
        .args(["verify", path.to_str().unwrap()])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("\"certified\":false"),
        "CLI verify output: {stdout}"
    );
    assert!(
        stdout.contains("\"missing_links\":"),
        "CLI verify output: {stdout}"
    );
}

fn concealed_layer_crossing_bytes() -> Vec<u8> {
    let mut diagram = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 2,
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
                layer: 1,
                seg_start: 0,
                seg_count: 3,
                port_ids: vec![1, 2],
            },
            RoutedNet {
                net_id: 1,
                kind: 0,
                layer: 1,
                seg_start: 3,
                seg_count: 2,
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
                layer: 1,
                flags: 0,
            },
            WireSegment {
                x0: 4,
                y0: 10,
                x1: 24,
                y1: 10,
                net_id: 0,
                layer: 1,
                flags: 0,
            },
            WireSegment {
                x0: 24,
                y0: 10,
                x1: 24,
                y1: 6,
                net_id: 0,
                layer: 1,
                flags: 0,
            },
            WireSegment {
                x0: 14,
                y0: -14,
                x1: 14,
                y1: 22,
                net_id: 1,
                layer: 1,
                flags: 0,
            },
        ],
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    };
    diagram.segments.push(WireSegment {
        x0: 14,
        y0: -14,
        x1: 14,
        y1: 22,
        net_id: 1,
        layer: 0,
        flags: 0,
    });
    encode_sor1(&diagram).expect("concealed crossing must encode")
}

#[test]
fn cli_verify_rejects_concealed_layer_crossing() {
    let bytes = concealed_layer_crossing_bytes();
    let path = std::env::temp_dir().join(format!(
        "sub-orthoroute-concealed-crossing-{}.sor1",
        std::process::id()
    ));
    std::fs::write(&path, &bytes).unwrap();
    let output = std::process::Command::new(cli_bin())
        .args(["verify", path.to_str().unwrap()])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!(output.status.code(), Some(1), "{output:?}");
    let stdout = String::from_utf8_lossy(&output.stdout);
    assert!(
        stdout.contains("\"certified\":false"),
        "CLI verify output: {stdout}"
    );
    assert!(
        stdout.contains("\"unintended_shorts\":"),
        "CLI verify output: {stdout}"
    );
}

fn layered_port_pass_bytes(net0_layer: u8, net1_layer: u8, split: bool) -> Vec<u8> {
    let mut diagram = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 2,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 32,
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
                layer: net0_layer,
                seg_start: 0,
                seg_count: if split { 4 } else { 3 },
                port_ids: vec![1, 2],
            },
            RoutedNet {
                net_id: 1,
                kind: 0,
                layer: net1_layer,
                seg_start: if split { 4 } else { 3 },
                seg_count: 1,
                port_ids: vec![3, 4],
            },
        ],
        segments: vec![
            WireSegment {
                x0: 4,
                y0: 6,
                x1: 4,
                y1: 22,
                net_id: 0,
                layer: net0_layer,
                flags: 0,
            },
            WireSegment {
                x0: 4,
                y0: 22,
                x1: if split { 14 } else { 24 },
                y1: 22,
                net_id: 0,
                layer: net0_layer,
                flags: 0,
            },
            WireSegment {
                x0: 24,
                y0: 22,
                x1: 24,
                y1: 6,
                net_id: 0,
                layer: net0_layer,
                flags: 0,
            },
            WireSegment {
                x0: 14,
                y0: -14,
                x1: 14,
                y1: 22,
                net_id: 1,
                layer: net1_layer,
                flags: 0,
            },
        ],
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    };
    if split {
        diagram.segments.insert(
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
    }
    encode_sor1(&diagram).expect("layered port pass must encode")
}

#[test]
fn cli_verify_accepts_layered_port_pass() {
    for (net0_layer, net1_layer) in [(1u8, 0u8), (0, 1)] {
        for split in [false, true] {
            let bytes = layered_port_pass_bytes(net0_layer, net1_layer, split);
            let path = std::env::temp_dir().join(format!(
                "sub-orthoroute-layered-pass-{}-{}-{}-{}.sor1",
                std::process::id(),
                net0_layer,
                net1_layer,
                u8::from(split)
            ));
            std::fs::write(&path, &bytes).unwrap();
            let output = std::process::Command::new(cli_bin())
                .args(["verify", path.to_str().unwrap()])
                .output()
                .unwrap();
            let _ = std::fs::remove_file(&path);
            assert_eq!(output.status.code(), Some(0), "{output:?}");
            let stdout = String::from_utf8_lossy(&output.stdout);
            assert!(
                stdout.contains("\"certified\":true"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"unintended_shorts\":0"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"missing_links\":0"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"dangling_stubs\":0"),
                "CLI verify output: {stdout}"
            );
        }
    }
}

fn own_net_interior_port_bytes(layer: u8, split: bool) -> Vec<u8> {
    let mut diagram = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 2,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 32,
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
        nets: vec![RoutedNet {
            net_id: 0,
            kind: 0,
            layer,
            seg_start: 0,
            seg_count: if split { 4 } else { 3 },
            port_ids: vec![1, 2, 4],
        }],
        segments: vec![
            WireSegment {
                x0: 4,
                y0: 6,
                x1: 4,
                y1: 22,
                net_id: 0,
                layer,
                flags: 0,
            },
            WireSegment {
                x0: 4,
                y0: 22,
                x1: if split { 14 } else { 24 },
                y1: 22,
                net_id: 0,
                layer,
                flags: 0,
            },
            WireSegment {
                x0: 24,
                y0: 22,
                x1: 24,
                y1: 6,
                net_id: 0,
                layer,
                flags: 0,
            },
        ],
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    };
    if split {
        diagram.segments.insert(
            2,
            WireSegment {
                x0: 14,
                y0: 22,
                x1: 24,
                y1: 22,
                net_id: 0,
                layer,
                flags: 0,
            },
        );
    }
    encode_sor1(&diagram).expect("own-net interior port must encode")
}

#[test]
fn cli_verify_accepts_own_net_interior_port() {
    for layer in [0u8, 1] {
        for split in [false, true] {
            let bytes = own_net_interior_port_bytes(layer, split);
            let path = std::env::temp_dir().join(format!(
                "sub-orthoroute-interior-port-{}-{}-{}.sor1",
                std::process::id(),
                layer,
                u8::from(split)
            ));
            std::fs::write(&path, &bytes).unwrap();
            let output = std::process::Command::new(cli_bin())
                .args(["verify", path.to_str().unwrap()])
                .output()
                .unwrap();
            let _ = std::fs::remove_file(&path);
            assert_eq!(output.status.code(), Some(0), "{output:?}");
            let stdout = String::from_utf8_lossy(&output.stdout);
            assert!(
                stdout.contains("\"certified\":true"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"unintended_shorts\":0"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"missing_links\":0"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"dangling_stubs\":0"),
                "CLI verify output: {stdout}"
            );
        }
    }
}

fn split_y22_layer_bridge_bytes(
    layer_a: u8,
    layer_b: u8,
    port_ids: Vec<u32>,
    with_via: bool,
) -> Vec<u8> {
    let mut diagram = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 2,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 32,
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
        nets: vec![RoutedNet {
            net_id: 0,
            kind: 0,
            layer: layer_a,
            seg_start: 0,
            seg_count: 4,
            port_ids,
        }],
        segments: vec![
            WireSegment {
                x0: 4,
                y0: 6,
                x1: 4,
                y1: 22,
                net_id: 0,
                layer: layer_a,
                flags: 0,
            },
            WireSegment {
                x0: 4,
                y0: 22,
                x1: 14,
                y1: 22,
                net_id: 0,
                layer: layer_a,
                flags: 0,
            },
            WireSegment {
                x0: 14,
                y0: 22,
                x1: 24,
                y1: 22,
                net_id: 0,
                layer: layer_b,
                flags: 0,
            },
            WireSegment {
                x0: 24,
                y0: 22,
                x1: 24,
                y1: 6,
                net_id: 0,
                layer: layer_b,
                flags: 0,
            },
        ],
        vias: Vec::new(),
        cells: Vec::new(),
        pyramid: TilePyramid {
            max_zoom: 0,
            tiles: Vec::new(),
        },
    };
    if with_via {
        diagram.vias.push(Via {
            x: 14,
            y: 22,
            net_id: 0,
            from_layer: 0,
            to_layer: 1,
        });
    }
    encode_sor1(&diagram).expect("split y=22 layer bridge must encode")
}

fn cli_verify_bytes(bytes: &[u8], tag: &str) -> std::process::Output {
    let path = std::env::temp_dir().join(format!(
        "sub-orthoroute-layer-bridge-{}-{tag}.sor1",
        std::process::id()
    ));
    std::fs::write(&path, bytes).unwrap();
    let output = std::process::Command::new(cli_bin())
        .args(["verify", path.to_str().unwrap()])
        .output()
        .unwrap();
    let _ = std::fs::remove_file(&path);
    output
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
fn cli_verify_rejects_split_y22_layer_bridge_without_via() {
    for (layer_a, layer_b) in [(0u8, 1u8), (1, 0)] {
        for (i, port_ids) in port_orders_124().into_iter().enumerate() {
            let bytes = split_y22_layer_bridge_bytes(layer_a, layer_b, port_ids, false);
            let output = cli_verify_bytes(&bytes, &format!("novia-{layer_a}-{layer_b}-{i}"));
            assert_eq!(output.status.code(), Some(1), "{output:?}");
            let stdout = String::from_utf8_lossy(&output.stdout);
            assert!(
                stdout.contains("\"certified\":false"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"missing_links\":1"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"unintended_shorts\":0"),
                "CLI verify output: {stdout}"
            );
        }
    }
}

#[test]
fn cli_verify_accepts_split_y22_layer_bridge_with_via() {
    for (layer_a, layer_b) in [(0u8, 1u8), (1, 0)] {
        for (i, port_ids) in port_orders_124().into_iter().enumerate() {
            let bytes = split_y22_layer_bridge_bytes(layer_a, layer_b, port_ids, true);
            let output = cli_verify_bytes(&bytes, &format!("via-{layer_a}-{layer_b}-{i}"));
            assert_eq!(output.status.code(), Some(0), "{output:?}");
            let stdout = String::from_utf8_lossy(&output.stdout);
            assert!(
                stdout.contains("\"certified\":true"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"missing_links\":0"),
                "CLI verify output: {stdout}"
            );
            assert!(
                stdout.contains("\"unintended_shorts\":0"),
                "CLI verify output: {stdout}"
            );
        }
    }
}

fn twenty_five_port_three_layer_bytes(swap_first_two: bool, reverse: bool) -> Vec<u8> {
    let mut nodes = Vec::new();
    let mut ports = Vec::new();
    let mut port_ids = Vec::new();
    for i in 0..25u32 {
        nodes.push(PlacedNode {
            id: i,
            parent_id: u32::MAX,
            x: 10 * i as i32,
            y: 22,
            w: 8,
            h: 6,
            kind: 0,
            rank_score: 0,
        });
        ports.push(PlacedPort {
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
    if swap_first_two {
        segments.swap(0, 1);
    }
    if reverse {
        segments.reverse();
    }
    let diagram = RoutedDiagram {
        flags: 0,
        route_mode: RouteMode::BusRail,
        layer_count: 3,
        tile_size_m: 1.0,
        target_aspect_ratio: 0.0,
        bounds_w: 256,
        bounds_h: 32,
        crossing_count: 0,
        nodes,
        ports,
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
    encode_sor1(&diagram).expect("25-port three-layer diagram must encode")
}

#[test]
fn cli_verify_rejects_twenty_five_port_three_layer_in_every_segment_order() {
    for (tag, swap, reverse) in [
        ("orig", false, false),
        ("swap", true, false),
        ("rev", false, true),
    ] {
        let bytes = twenty_five_port_three_layer_bytes(swap, reverse);
        let output = cli_verify_bytes(&bytes, &format!("p25-{tag}"));
        assert_eq!(output.status.code(), Some(1), "{output:?}");
        let stdout = String::from_utf8_lossy(&output.stdout);
        assert!(
            stdout.contains("\"certified\":false"),
            "CLI verify output: {stdout}"
        );
        assert!(
            stdout.contains("\"missing_links\":1"),
            "CLI verify output: {stdout}"
        );
        assert!(
            stdout.contains("\"unintended_shorts\":0"),
            "CLI verify output: {stdout}"
        );
        assert!(
            stdout.contains("\"node_overlaps\":0"),
            "CLI verify output: {stdout}"
        );
        assert!(
            stdout.contains("\"illegal_shared_segments\":0"),
            "CLI verify output: {stdout}"
        );
        assert!(
            stdout.contains("\"dangling_stubs\":0"),
            "CLI verify output: {stdout}"
        );
        assert!(
            stdout.contains("\"wire_node_hits\":0"),
            "CLI verify output: {stdout}"
        );
    }
}

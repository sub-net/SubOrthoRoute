//! CLI `verify` must reject a same-layer crossing after segment reassignment.

use sub_orthoroute_core::{
    encode_sor1, PlacedNode, PlacedPort, RouteMode, RoutedDiagram, RoutedNet, Side, TilePyramid,
    WireSegment,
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

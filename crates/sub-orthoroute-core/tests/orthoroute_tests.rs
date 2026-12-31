//! Round-trip connectivity, port-group, aspect-ratio, determinism, pyramid,
//! CDT sleeve, SOR1 wire, and 32-bit overflow adversarial tests.

use sub_orthoroute_core::{
    crc32c, decode_sor1, encode_sor1, layout_and_route, verify_connectivity, NetSpec, NodeSpec,
    PortGraph, PortSpec, RouteError, RouteMode, RouteOptions, Side, FLAG_CERTIFIED,
};

fn synth_graph(node_count: u32, permute: bool) -> PortGraph {
    let mut nodes = Vec::new();
    let mut ports = Vec::new();
    let mut nets = Vec::new();
    let mut pid = 0u32;
    for i in 0..node_count {
        nodes.push(NodeSpec {
            id: i,
            parent_id: u32::MAX,
            width: 8,
            height: 6,
            kind: (i % 3) as u16,
            depth_priority: if i < 2 { 10 } else { 1 },
        });
        ports.push(PortSpec {
            id: pid,
            node_id: i,
            side: Side::South,
            offset: 1,
            group_id: 1,
            fixed_order: !permute,
        });
        pid += 1;
        ports.push(PortSpec {
            id: pid,
            node_id: i,
            side: Side::North,
            offset: 1,
            group_id: 2,
            fixed_order: !permute,
        });
        pid += 1;
    }
    for i in 0..node_count.saturating_sub(1) {
        nets.push(NetSpec {
            id: i,
            port_ids: vec![i * 2, (i + 1) * 2 + 1],
            kind: u8::from(i % 4 == 0),
            preferred_layer: (i % 2) as u8,
        });
    }
    PortGraph { nodes, ports, nets }
}

#[test]
fn crc32c_castagnoli() {
    assert_eq!(crc32c(b"123456789"), 0xE306_9283);
}

#[test]
fn roundtrip_certified_and_deterministic_and_sor1_wire() {
    let g = synth_graph(12, true);
    let opts = RouteOptions {
        mode: RouteMode::BusRail,
        layer_count: 4,
        max_zoom: 3,
        ..RouteOptions::default()
    };
    let d1 = layout_and_route(&g, &opts).unwrap();
    let d2 = layout_and_route(&g, &opts).unwrap();
    let cert = verify_connectivity(&g, &d1);
    assert!(cert.certified, "cert failed: {cert:?}");
    assert!((d1.flags & FLAG_CERTIFIED) != 0);

    let b1 = encode_sor1(&d1).unwrap();
    let b2 = encode_sor1(&d2).unwrap();
    assert_eq!(b1, b2, "non-deterministic SOR1 bytes");

    let decoded = decode_sor1(&b1).unwrap();
    assert_eq!(decoded.nodes.len(), d1.nodes.len());
    assert_eq!(decoded.ports.len(), d1.ports.len());
    assert_eq!(decoded.segments.len(), d1.segments.len());
    assert_eq!(decoded.vias.len(), d1.vias.len());
    assert_eq!(decoded.pyramid.tiles.len(), d1.pyramid.tiles.len());

    // Check 8-byte aligned payload trailer CRC.
    let payload_len = u64::from_le_bytes(b1[52..60].try_into().unwrap()) as usize;
    assert_eq!(payload_len % 8, 0);
    assert_eq!(b1.len(), 64 + payload_len + 4);
}

#[test]
fn port_group_permutation_and_aspect_ratio_and_cdt_sleeve() {
    let g = synth_graph(16, true);
    for ar in [0.5f32, 1.0, 1.78, 2.5] {
        let opts = RouteOptions {
            target_aspect_ratio: ar,
            mode: RouteMode::ChannelGrid,
            layer_count: 4,
            ..RouteOptions::default()
        };
        let d = layout_and_route(&g, &opts).unwrap();
        let cert = verify_connectivity(&g, &d);
        assert!(cert.certified, "ar={ar} failed cert: {cert:?}");
    }

    // CDT sleeve routing runs cleanly and returns orthogonal segments.
    let small = synth_graph(5, true);
    let sleeve_opts = RouteOptions {
        mode: RouteMode::CdtSleeve,
        layer_count: 2,
        ..RouteOptions::default()
    };
    let sd = layout_and_route(&small, &sleeve_opts).unwrap();
    assert!(!sd.segments.is_empty());
    assert!(sd.segments.iter().all(|s| s.x0 == s.x1 || s.y0 == s.y1));
}

#[test]
fn adversarial_sor1_and_wasm32_overflow_guards() {
    let g = synth_graph(4, true);
    let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
    let bytes = encode_sor1(&d).unwrap();

    // Bad magic
    let mut bad = bytes.clone();
    bad[0] = b'X';
    assert_eq!(decode_sor1(&bad).unwrap_err(), RouteError::InvalidMagic);

    // Unknown header flag bit
    let mut bad = bytes.clone();
    bad[5] |= 1 << 7;
    let hc = crc32c(&bad[0..60]);
    bad[60..64].copy_from_slice(&hc.to_le_bytes());
    assert_eq!(decode_sor1(&bad).unwrap_err(), RouteError::InvalidHeader);

    // Trailer CRC mismatch
    let mut bad = bytes.clone();
    let last = bad.len() - 1;
    bad[last] ^= 0xFF;
    assert_eq!(
        decode_sor1(&bad).unwrap_err(),
        RouteError::PayloadCrcMismatch
    );

    // Crafted u64 payload_len > MAX_PAYLOAD_BYTES
    let mut bad = bytes.clone();
    bad[52..60].copy_from_slice(&((1u64 << 32) + 8).to_le_bytes());
    let hc = crc32c(&bad[0..60]);
    bad[60..64].copy_from_slice(&hc.to_le_bytes());
    assert_eq!(decode_sor1(&bad).unwrap_err(), RouteError::PayloadTooLarge);

    // node_count > MAX_NODES
    let mut bad = bytes.clone();
    bad[8..12].copy_from_slice(&(2_000_000u32).to_le_bytes());
    let hc = crc32c(&bad[0..60]);
    bad[60..64].copy_from_slice(&hc.to_le_bytes());
    assert_eq!(decode_sor1(&bad).unwrap_err(), RouteError::PayloadTooLarge);

    // layer_count == 0
    let mut bad = bytes.clone();
    bad[7] = 0;
    let hc = crc32c(&bad[0..60]);
    bad[60..64].copy_from_slice(&hc.to_le_bytes());
    assert_eq!(
        decode_sor1(&bad).unwrap_err(),
        RouteError::InvalidLayerCount
    );

    // Zero-size node rejected
    let bad_g = PortGraph {
        nodes: vec![NodeSpec {
            id: 0,
            parent_id: u32::MAX,
            width: 0,
            height: 4,
            kind: 0,
            depth_priority: 0,
        }],
        ports: Vec::new(),
        nets: Vec::new(),
    };
    assert_eq!(
        layout_and_route(&bad_g, &RouteOptions::default()).unwrap_err(),
        RouteError::ZeroSizeNode
    );
}

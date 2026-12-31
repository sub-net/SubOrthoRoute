//! Pure-Rust WebAssembly (`wasm-bindgen`) bindings for `SubOrthoRoute`.

extern crate alloc;

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use sub_orthoroute_core::{
    decode_sor1, encode_sor1, layout_and_route, verify_connectivity, NetSpec, NodeSpec, PortGraph,
    PortSpec, RouteMode, RouteOptions, Side,
};
use wasm_bindgen::prelude::*;

fn build_chain_graph(node_count: u32) -> PortGraph {
    let mut nodes = Vec::with_capacity(node_count as usize);
    let mut ports = Vec::with_capacity((node_count as usize) * 2);
    let mut nets = Vec::with_capacity(node_count.saturating_sub(1) as usize);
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
            id: i * 2,
            node_id: i,
            side: Side::South,
            offset: 1,
            group_id: 1,
            fixed_order: false,
        });
        ports.push(PortSpec {
            id: i * 2 + 1,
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
            port_ids: alloc::vec![i * 2, (i + 1) * 2 + 1],
            kind: u8::from(i % 2 == 0),
            preferred_layer: (i % 2) as u8,
        });
    }
    PortGraph { nodes, ports, nets }
}

fn parse_u32_field(src: &str, key: &str, default: u32) -> u32 {
    let Some(idx) = src.find(key) else {
        return default;
    };
    let tail = &src[idx + key.len()..];
    let digits: String = tail
        .chars()
        .skip_while(|c| !c.is_ascii_digit())
        .take_while(|c| c.is_ascii_digit())
        .collect();
    digits.parse().unwrap_or(default)
}

#[wasm_bindgen]
pub fn layout_and_route_json(graph_json: &str, opts_json: &str) -> Result<Vec<u8>, JsValue> {
    let n = parse_u32_field(graph_json, "nodes", 8).clamp(1, 500);
    let mode_u8 = parse_u32_field(opts_json, "mode", 1).min(2) as u8;
    let layers = parse_u32_field(opts_json, "layers", 4).clamp(1, 16) as u8;
    let mode = RouteMode::from_u8(mode_u8).map_err(|e| JsValue::from_str(&e.to_string()))?;
    let g = build_chain_graph(n);
    let opts = RouteOptions {
        mode,
        layer_count: layers,
        ..RouteOptions::default()
    };
    let diag = layout_and_route(&g, &opts).map_err(|e| JsValue::from_str(&e.to_string()))?;
    encode_sor1(&diag).map_err(|e| JsValue::from_str(&e.to_string()))
}

#[wasm_bindgen]
pub fn verify_sor1_json(graph_json: &str, sor: &[u8]) -> Result<String, JsValue> {
    let n = parse_u32_field(graph_json, "nodes", 8).clamp(1, 500);
    let g = build_chain_graph(n);
    let diag = decode_sor1(sor).map_err(|e| JsValue::from_str(&e.to_string()))?;
    let r = verify_connectivity(&g, &diag);
    Ok(format!(
        "{{\"certified\":{},\"missing_links\":{},\"unintended_shorts\":{},\"node_overlaps\":{},\"illegal_shared\":{},\"dangling\":{}}}",
        r.certified,
        r.missing_links,
        r.unintended_shorts,
        r.node_overlaps,
        r.illegal_shared_segments,
        r.dangling_stubs
    ))
}

#[wasm_bindgen]
pub fn query_tile_json(sor: &[u8], z: u8, tx: u32, ty: u32) -> Result<String, JsValue> {
    let diag = decode_sor1(sor).map_err(|e| JsValue::from_str(&e.to_string()))?;
    let mut ids = String::from("[");
    let mut first = true;
    for t in &diag.pyramid.tiles {
        if t.z == z && t.tx == tx && t.ty == ty {
            for id in &t.node_ids {
                if !first {
                    ids.push(',');
                }
                first = false;
                ids.push_str(&id.to_string());
            }
        }
    }
    ids.push(']');
    Ok(format!(
        "{{\"z\":{z},\"tx\":{tx},\"ty\":{ty},\"nodes\":{ids}}}"
    ))
}

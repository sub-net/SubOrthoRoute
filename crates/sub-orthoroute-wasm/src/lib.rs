//! Pure-Rust WebAssembly (`wasm-bindgen`) bindings for `SubOrthoRoute`.

extern crate alloc;

use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use sub_orthoroute_core::{
    decode_sor1, encode_sor1, layout_and_route, verify_connectivity, verify_routed_diagram,
    NetSpec, NodeSpec, PortGraph, PortSpec, RouteMode, RouteOptions, Side,
};
use wasm_bindgen::prelude::*;

#[derive(Clone, Debug)]
enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

const MAX_JSON_DEPTH: usize = 64;

struct Parser<'a> {
    s: &'a [u8],
    i: usize,
    depth: usize,
}

impl<'a> Parser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            s: src.as_bytes(),
            i: 0,
            depth: 0,
        }
    }
    fn skip(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn peek(&mut self) -> Option<u8> {
        self.skip();
        self.s.get(self.i).copied()
    }
    fn bump(&mut self) -> Option<u8> {
        let c = self.peek()?;
        self.i += 1;
        Some(c)
    }
    fn parse(&mut self) -> Result<Json, &'static str> {
        let v = self.value()?;
        self.skip();
        if self.i != self.s.len() {
            return Err("trailing json");
        }
        Ok(v)
    }
    fn value(&mut self) -> Result<Json, &'static str> {
        match self.peek() {
            Some(b'n') => {
                self.expect(b"null")?;
                Ok(Json::Null)
            }
            Some(b't') => {
                self.expect(b"true")?;
                Ok(Json::Bool(true))
            }
            Some(b'f') => {
                self.expect(b"false")?;
                Ok(Json::Bool(false))
            }
            Some(b'"') => Ok(Json::Str(self.string()?)),
            Some(b'[') => self.array(),
            Some(b'{') => self.object(),
            Some(c) if c == b'-' || c.is_ascii_digit() => self.number(),
            _ => Err("invalid json"),
        }
    }
    fn expect(&mut self, lit: &[u8]) -> Result<(), &'static str> {
        self.skip();
        if self.s.get(self.i..self.i + lit.len()) == Some(lit) {
            self.i += lit.len();
            Ok(())
        } else {
            Err("invalid json literal")
        }
    }
    fn string(&mut self) -> Result<String, &'static str> {
        if self.bump() != Some(b'"') {
            return Err("expected string");
        }
        let mut out = String::new();
        let mut start = self.i;
        while let Some(c) = self.s.get(self.i).copied() {
            match c {
                b'"' => {
                    let chunk = core::str::from_utf8(&self.s[start..self.i])
                        .map_err(|_| "invalid utf-8")?;
                    out.push_str(chunk);
                    self.i += 1;
                    return Ok(out);
                }
                b'\\' => {
                    let chunk = core::str::from_utf8(&self.s[start..self.i])
                        .map_err(|_| "invalid utf-8")?;
                    out.push_str(chunk);
                    self.i += 1;
                    let e = self.s.get(self.i).copied().ok_or("bad escape")?;
                    self.i += 1;
                    out.push(match e {
                        b'"' | b'\\' | b'/' => e as char,
                        b'n' => '\n',
                        b't' => '\t',
                        b'r' => '\r',
                        _ => return Err("bad escape"),
                    });
                    start = self.i;
                }
                _ => self.i += 1,
            }
        }
        Err("unterminated string")
    }
    fn number(&mut self) -> Result<Json, &'static str> {
        self.skip();
        let start = self.i;
        if self.s.get(self.i) == Some(&b'-') {
            self.i += 1;
        }
        match self.s.get(self.i).copied() {
            Some(b'0') => {
                self.i += 1;
                if self.s.get(self.i).is_some_and(|c| c.is_ascii_digit()) {
                    return Err("bad number");
                }
            }
            Some(c) if (b'1'..=b'9').contains(&c) => {
                self.i += 1;
                while self.s.get(self.i).is_some_and(|c| c.is_ascii_digit()) {
                    self.i += 1;
                }
            }
            _ => return Err("bad number"),
        }
        if self.s.get(self.i) == Some(&b'.') {
            self.i += 1;
            if !self.s.get(self.i).is_some_and(|c| c.is_ascii_digit()) {
                return Err("bad number");
            }
            while self.s.get(self.i).is_some_and(|c| c.is_ascii_digit()) {
                self.i += 1;
            }
        }
        if matches!(self.s.get(self.i), Some(&b'e') | Some(&b'E')) {
            self.i += 1;
            if matches!(self.s.get(self.i), Some(&b'+') | Some(&b'-')) {
                self.i += 1;
            }
            if !self.s.get(self.i).is_some_and(|c| c.is_ascii_digit()) {
                return Err("bad number");
            }
            while self.s.get(self.i).is_some_and(|c| c.is_ascii_digit()) {
                self.i += 1;
            }
        }
        let txt = core::str::from_utf8(&self.s[start..self.i]).map_err(|_| "bad number")?;
        let n: f64 = txt.parse().map_err(|_| "bad number")?;
        if !n.is_finite() {
            return Err("bad number");
        }
        Ok(Json::Num(n))
    }
    fn array(&mut self) -> Result<Json, &'static str> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err("json nesting too deep");
        }
        self.depth += 1;
        let res = (|| {
            self.bump();
            let mut items = Vec::new();
            if self.peek() == Some(b']') {
                self.i += 1;
                return Ok(Json::Arr(items));
            }
            loop {
                items.push(self.value()?);
                match self.peek() {
                    Some(b',') => {
                        self.i += 1;
                    }
                    Some(b']') => {
                        self.i += 1;
                        return Ok(Json::Arr(items));
                    }
                    _ => return Err("bad array"),
                }
            }
        })();
        self.depth -= 1;
        res
    }
    fn object(&mut self) -> Result<Json, &'static str> {
        if self.depth >= MAX_JSON_DEPTH {
            return Err("json nesting too deep");
        }
        self.depth += 1;
        let res = (|| {
            self.bump();
            let mut items = Vec::new();
            if self.peek() == Some(b'}') {
                self.i += 1;
                return Ok(Json::Obj(items));
            }
            loop {
                let key = match self.value()? {
                    Json::Str(s) => s,
                    _ => return Err("object key must be a string"),
                };
                self.skip();
                if self.s.get(self.i) != Some(&b':') {
                    return Err("expected colon");
                }
                self.i += 1;
                if items.iter().any(|(k, _)| k == &key) {
                    return Err("duplicate object key");
                }
                items.push((key, self.value()?));
                match self.peek() {
                    Some(b',') => {
                        self.i += 1;
                    }
                    Some(b'}') => {
                        self.i += 1;
                        return Ok(Json::Obj(items));
                    }
                    _ => return Err("bad object"),
                }
            }
        })();
        self.depth -= 1;
        res
    }
}

fn obj_get<'a>(v: &'a Json, key: &str) -> Option<&'a Json> {
    match v {
        Json::Obj(items) => items.iter().find(|(k, _)| k == key).map(|(_, v)| v),
        _ => None,
    }
}

fn as_u32(v: &Json) -> Option<u32> {
    match v {
        Json::Num(n) if *n >= 0.0 && *n <= u32::MAX as f64 && n.fract() == 0.0 => Some(*n as u32),
        _ => None,
    }
}

fn as_u8(v: &Json) -> Option<u8> {
    as_u32(v).and_then(|n| u8::try_from(n).ok())
}

fn as_u16(v: &Json) -> Option<u16> {
    as_u32(v).and_then(|n| u16::try_from(n).ok())
}

fn as_finite_f32(v: &Json) -> Option<f32> {
    match v {
        Json::Num(n) if n.is_finite() => {
            let f = *n as f32;
            f.is_finite().then_some(f)
        }
        _ => None,
    }
}

fn opt_u32(obj: &Json, key: &'static str, default: u32) -> Result<u32, &'static str> {
    match obj_get(obj, key) {
        None => Ok(default),
        Some(v) => as_u32(v).ok_or(key),
    }
}

fn opt_u16(obj: &Json, key: &'static str, default: u16) -> Result<u16, &'static str> {
    match obj_get(obj, key) {
        None => Ok(default),
        Some(v) => as_u16(v).ok_or(key),
    }
}

fn opt_u8(obj: &Json, key: &'static str, default: u8) -> Result<u8, &'static str> {
    match obj_get(obj, key) {
        None => Ok(default),
        Some(v) => as_u8(v).ok_or(key),
    }
}

fn opt_bool(obj: &Json, key: &'static str, default: bool) -> Result<bool, &'static str> {
    match obj_get(obj, key) {
        None => Ok(default),
        Some(Json::Bool(b)) => Ok(*b),
        Some(_) => Err(key),
    }
}

fn parse_side(v: &Json) -> Result<Side, &'static str> {
    if let Some(n) = as_u8(v) {
        return Side::from_u8(n).map_err(|_| "bad side");
    }
    match v {
        Json::Str(s) => match s.as_str() {
            "north" | "North" => Ok(Side::North),
            "east" | "East" => Ok(Side::East),
            "south" | "South" => Ok(Side::South),
            "west" | "West" => Ok(Side::West),
            _ => Err("bad side"),
        },
        _ => Err("bad side"),
    }
}

fn parse_graph(json: &Json) -> Result<PortGraph, &'static str> {
    let nodes_v = obj_get(json, "nodes").ok_or("missing nodes")?;
    let ports_v = obj_get(json, "ports").ok_or("missing ports")?;
    let nets_v = obj_get(json, "nets").ok_or("missing nets")?;
    let Json::Arr(nodes_a) = nodes_v else {
        return Err("nodes must be an array");
    };
    let Json::Arr(ports_a) = ports_v else {
        return Err("ports must be an array");
    };
    let Json::Arr(nets_a) = nets_v else {
        return Err("nets must be an array");
    };
    let mut nodes = Vec::new();
    for n in nodes_a {
        nodes.push(NodeSpec {
            id: obj_get(n, "id").and_then(as_u32).ok_or("node id")?,
            parent_id: opt_u32(n, "parent_id", u32::MAX)?,
            width: obj_get(n, "width").and_then(as_u32).ok_or("node width")?,
            height: obj_get(n, "height").and_then(as_u32).ok_or("node height")?,
            kind: opt_u16(n, "kind", 0)?,
            depth_priority: opt_u32(n, "depth_priority", 1)?,
        });
    }
    let mut ports = Vec::new();
    for p in ports_a {
        ports.push(PortSpec {
            id: obj_get(p, "id").and_then(as_u32).ok_or("port id")?,
            node_id: obj_get(p, "node_id").and_then(as_u32).ok_or("port node")?,
            side: parse_side(obj_get(p, "side").ok_or("port side")?)?,
            offset: opt_u32(p, "offset", 1)?,
            group_id: opt_u32(p, "group_id", 0)?,
            fixed_order: opt_bool(p, "fixed_order", false)?,
        });
    }
    let mut nets = Vec::new();
    for n in nets_a {
        let Json::Arr(pids) = obj_get(n, "port_ids").ok_or("port_ids")? else {
            return Err("port_ids must be an array");
        };
        let mut port_ids = Vec::new();
        for pid in pids {
            port_ids.push(as_u32(pid).ok_or("port id")?);
        }
        nets.push(NetSpec {
            id: obj_get(n, "id").and_then(as_u32).ok_or("net id")?,
            port_ids,
            kind: opt_u8(n, "kind", 0)?,
            preferred_layer: opt_u8(n, "preferred_layer", 0)?,
        });
    }
    Ok(PortGraph { nodes, ports, nets })
}

fn parse_opts(json: &Json) -> Result<RouteOptions, &'static str> {
    let mut opts = RouteOptions::default();
    if let Some(v) = obj_get(json, "mode") {
        let m = as_u8(v).ok_or("mode")?;
        opts.mode = RouteMode::from_u8(m).map_err(|_| "mode")?;
    }
    let layers = obj_get(json, "layers");
    let layer_count = obj_get(json, "layer_count");
    if layers.is_some() && layer_count.is_some() {
        return Err("specify only one of layers or layer_count");
    }
    if let Some(v) = layers.or(layer_count) {
        opts.layer_count = as_u8(v).ok_or("layers")?;
    }
    if let Some(v) = obj_get(json, "target_aspect_ratio") {
        opts.target_aspect_ratio = as_finite_f32(v).ok_or("target_aspect_ratio")?;
    }
    Ok(opts)
}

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

fn graph_from_json(graph_json: &str) -> Result<PortGraph, String> {
    let parsed = Parser::new(graph_json).parse().map_err(|e| e.to_string())?;
    if let Some(Json::Arr(_)) = obj_get(&parsed, "nodes") {
        return parse_graph(&parsed).map_err(|e| e.to_string());
    }
    if let Some(n) = obj_get(&parsed, "nodes").and_then(as_u32) {
        return Ok(build_chain_graph(n.clamp(1, 500)));
    }
    Err("graph json must contain a nodes array or a node count".to_string())
}

#[wasm_bindgen]
pub fn layout_and_route_json(graph_json: &str, opts_json: &str) -> Result<Vec<u8>, JsValue> {
    let g = graph_from_json(graph_json).map_err(|e| JsValue::from_str(&e))?;
    let opts_v = Parser::new(if opts_json.trim().is_empty() {
        "{}"
    } else {
        opts_json
    })
    .parse()
    .map_err(JsValue::from_str)?;
    let opts = parse_opts(&opts_v).map_err(JsValue::from_str)?;
    let diag = layout_and_route(&g, &opts).map_err(|e| JsValue::from_str(&e.to_string()))?;
    encode_sor1(&diag).map_err(|e| JsValue::from_str(&e.to_string()))
}

#[wasm_bindgen]
pub fn verify_sor1_json(graph_json: &str, sor: &[u8]) -> Result<String, JsValue> {
    let diag = decode_sor1(sor).map_err(|e| JsValue::from_str(&e.to_string()))?;
    let r = if graph_json.trim().is_empty() {
        verify_routed_diagram(&diag)
    } else {
        let g = graph_from_json(graph_json).map_err(|e| JsValue::from_str(&e))?;
        verify_connectivity(&g, &diag)
    };
    Ok(format!(
        "{{\"certified\":{},\"missing_links\":{},\"unintended_shorts\":{},\"node_overlaps\":{},\"illegal_shared\":{},\"dangling\":{},\"wire_node_hits\":{}}}",
        r.certified,
        r.missing_links,
        r.unintended_shorts,
        r.node_overlaps,
        r.illegal_shared_segments,
        r.dangling_stubs,
        r.wire_node_hits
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_real_graph_json() {
        let g = graph_from_json(
            r#"{"nodes":[{"id":10,"width":8,"height":6},{"id":20,"width":8,"height":6}],
                "ports":[{"id":100,"node_id":10,"side":2},{"id":200,"node_id":20,"side":0}],
                "nets":[{"id":7,"port_ids":[100,200]}]}"#,
        )
        .unwrap();
        assert_eq!(g.nodes[0].id, 10);
        assert_eq!(g.ports[0].id, 100);
        assert_eq!(g.nets[0].port_ids, vec![100, 200]);
        assert_eq!(g.nodes[0].parent_id, u32::MAX);
        assert_eq!(g.nodes[0].kind, 0);
        assert_eq!(g.nodes[0].depth_priority, 1);
        assert_eq!(g.ports[0].offset, 1);
        assert_eq!(g.ports[0].group_id, 0);
        assert!(!g.ports[0].fixed_order);
        assert_eq!(g.nets[0].kind, 0);
        assert_eq!(g.nets[0].preferred_layer, 0);
    }

    fn two_node_graph_json(extra_node: &str) -> String {
        format!(
            r#"{{"nodes":[{{"id":10,"width":8,"height":6{extra_node}}},{{"id":20,"width":8,"height":6}}],
                "ports":[{{"id":100,"node_id":10,"side":2}},{{"id":200,"node_id":20,"side":0}}],
                "nets":[{{"id":7,"port_ids":[100,200]}}]}}"#
        )
    }

    #[test]
    fn rejects_out_of_range_parent_id_and_kind() {
        assert!(graph_from_json(&two_node_graph_json(r#","parent_id":4294967296"#)).is_err());
        assert!(graph_from_json(&two_node_graph_json(r#","kind":65537"#)).is_err());
    }

    #[test]
    fn absent_optional_fields_use_defaults_and_certify() {
        let g = graph_from_json(&two_node_graph_json("")).unwrap();
        assert_eq!(g.nodes[0].parent_id, u32::MAX);
        assert_eq!(g.nodes[0].kind, 0);
        assert_eq!(g.nodes[0].depth_priority, 1);
        let d = layout_and_route(&g, &RouteOptions::default()).unwrap();
        let cert = verify_connectivity(&g, &d);
        assert!(cert.certified, "{cert:?}");
        let opts = parse_opts(&Parser::new("{}").parse().unwrap()).unwrap();
        assert_eq!(opts.target_aspect_ratio, 0.0);
    }

    #[test]
    fn rejects_invalid_optional_fields_when_present() {
        assert!(graph_from_json(&two_node_graph_json(r#","depth_priority":4294967296"#)).is_err());
        assert!(graph_from_json(
            r#"{"nodes":[{"id":10,"width":8,"height":6},{"id":20,"width":8,"height":6}],
                "ports":[{"id":100,"node_id":10,"side":2,"offset":4294967296},{"id":200,"node_id":20,"side":0}],
                "nets":[{"id":7,"port_ids":[100,200]}]}"#
        )
        .is_err());
        assert!(graph_from_json(
            r#"{"nodes":[{"id":10,"width":8,"height":6},{"id":20,"width":8,"height":6}],
                "ports":[{"id":100,"node_id":10,"side":2,"fixed_order":1},{"id":200,"node_id":20,"side":0}],
                "nets":[{"id":7,"port_ids":[100,200]}]}"#
        )
        .is_err());
        assert!(graph_from_json(
            r#"{"nodes":[{"id":10,"width":8,"height":6},{"id":20,"width":8,"height":6}],
                "ports":[{"id":100,"node_id":10,"side":2},{"id":200,"node_id":20,"side":0}],
                "nets":[{"id":7,"port_ids":[100,200],"kind":256}]}"#
        )
        .is_err());
        assert!(parse_opts(
            &Parser::new(r#"{"target_aspect_ratio":"wide"}"#)
                .parse()
                .unwrap()
        )
        .is_err());
    }

    #[test]
    fn rejects_simultaneous_layers_and_layer_count() {
        assert_eq!(
            parse_opts(
                &Parser::new(r#"{"layers":2,"layer_count":"bad"}"#)
                    .parse()
                    .unwrap()
            )
            .unwrap_err(),
            "specify only one of layers or layer_count"
        );
        assert_eq!(
            parse_opts(
                &Parser::new(r#"{"layers":2,"layer_count":256}"#)
                    .parse()
                    .unwrap()
            )
            .unwrap_err(),
            "specify only one of layers or layer_count"
        );
        assert_eq!(
            parse_opts(
                &Parser::new(r#"{"layers":2,"layer_count":4}"#)
                    .parse()
                    .unwrap()
            )
            .unwrap_err(),
            "specify only one of layers or layer_count"
        );
        let layers_only = parse_opts(&Parser::new(r#"{"layers":2}"#).parse().unwrap()).unwrap();
        assert_eq!(layers_only.layer_count, 2);
        let count_only = parse_opts(&Parser::new(r#"{"layer_count":2}"#).parse().unwrap()).unwrap();
        assert_eq!(count_only.layer_count, 2);
    }

    #[test]
    fn rejects_duplicate_object_keys() {
        assert_eq!(
            Parser::new(r#"{"layers":2,"layers":256}"#)
                .parse()
                .unwrap_err(),
            "duplicate object key"
        );
        assert_eq!(
            Parser::new(r#"{"layer_count":2,"layer_count":"bad"}"#)
                .parse()
                .unwrap_err(),
            "duplicate object key"
        );
    }

    #[test]
    fn rfc8259_numbers_are_accepted() {
        let unit = parse_opts(
            &Parser::new(r#"{"target_aspect_ratio":1e0}"#)
                .parse()
                .unwrap(),
        )
        .unwrap();
        assert_eq!(unit.target_aspect_ratio, 1.0);

        match Parser::new("1.5e+1").parse().unwrap() {
            Json::Num(n) => assert_eq!(n, 15.0),
            other => panic!("expected number, got {other:?}"),
        }
        match Parser::new("25E-1").parse().unwrap() {
            Json::Num(n) => assert_eq!(n, 2.5),
            other => panic!("expected number, got {other:?}"),
        }

        let layers = parse_opts(&Parser::new(r#"{"layers":2e0}"#).parse().unwrap()).unwrap();
        assert_eq!(layers.layer_count, 2);
    }

    #[test]
    fn malformed_json_numbers_are_rejected() {
        for src in [
            r#"{"layers":02}"#,
            r#"{"layers":-02}"#,
            r#"{"layers":2.}"#,
            r#"{"target_aspect_ratio":.5}"#,
            r#"{"target_aspect_ratio":1e}"#,
            r#"{"target_aspect_ratio":1e+}"#,
            r#"{"target_aspect_ratio":1e400}"#,
        ] {
            assert!(
                Parser::new(src).parse().is_err(),
                "parser must reject {src}"
            );
        }
    }
}

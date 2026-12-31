//! Command-line tool for `SubOrthoRoute` (`layout`, `route`, `verify`, `svg`, `tile-pyramid`, `bench`).

use std::env;
use std::fs;
use std::time::Instant;

use sub_orthoroute_core::{
    build_tile_pyramid, decode_sor1, encode_sor1, layout_and_route, parse_sor1_header,
    verify_connectivity, NetSpec, NodeSpec, PortGraph, PortSpec, RouteMode, RouteOptions, Side,
    FLAG_CERTIFIED,
};

fn usage() -> ! {
    eprintln!(
        "Usage:\n  \
         sub-orthoroute layout --nodes <N> --output <out.sor1>\n  \
         sub-orthoroute route --nodes <N> --mode <grid|bus|sleeve> --output <out.sor1>\n  \
         sub-orthoroute verify <file.sor1>\n  \
         sub-orthoroute svg <file.sor1> --output <out.svg>\n  \
         sub-orthoroute tile-pyramid <file.sor1> --max-zoom <Z>\n  \
         sub-orthoroute bench"
    );
    std::process::exit(2);
}

fn synth_graph(node_count: u32) -> PortGraph {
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
            port_ids: vec![i * 2, (i + 1) * 2 + 1],
            kind: u8::from(i % 4 == 0),
            preferred_layer: (i % 2) as u8,
        });
    }
    PortGraph { nodes, ports, nets }
}

fn parse_mode(s: &str) -> RouteMode {
    match s {
        "grid" => RouteMode::ChannelGrid,
        "bus" => RouteMode::BusRail,
        "sleeve" => RouteMode::CdtSleeve,
        _ => usage(),
    }
}

fn main() {
    let args: Vec<String> = env::args().collect();
    if args.len() < 2 {
        usage();
    }
    match args[1].as_str() {
        "layout" | "route" => {
            let mut n = 12u32;
            let mut mode = RouteMode::BusRail;
            let mut out = String::new();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--nodes" => {
                        n = args[i + 1].parse().expect("nodes");
                        i += 2;
                    }
                    "--mode" => {
                        mode = parse_mode(&args[i + 1]);
                        i += 2;
                    }
                    "--output" => {
                        out = args[i + 1].clone();
                        i += 2;
                    }
                    _ => usage(),
                }
            }
            if out.is_empty() {
                usage();
            }
            let g = synth_graph(n);
            let opts = RouteOptions {
                mode,
                ..RouteOptions::default()
            };
            let diag = layout_and_route(&g, &opts).expect("layout_and_route");
            let bytes = encode_sor1(&diag).expect("encode_sor1");
            fs::write(&out, &bytes).expect("write sor1");
            println!(
                "wrote {out} ({} B, certified={})",
                bytes.len(),
                (diag.flags & FLAG_CERTIFIED) != 0
            );
        }
        "verify" => {
            if args.len() != 3 {
                usage();
            }
            let bytes = fs::read(&args[2]).expect("read sor1");
            let hdr = parse_sor1_header(&bytes).expect("header");
            let diag = decode_sor1(&bytes).expect("decode");
            println!(
                "{{\"version\":{},\"certified\":{},\"nodes\":{},\"ports\":{},\"nets\":{},\"segments\":{},\"vias\":{},\"tiles\":{}}}",
                hdr.version,
                (diag.flags & FLAG_CERTIFIED) != 0,
                hdr.node_count,
                hdr.port_count,
                hdr.net_count,
                hdr.segment_count,
                hdr.via_count,
                hdr.tile_count
            );
        }
        "svg" => {
            let mut in_path = String::new();
            let mut out_path = String::new();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--output" => {
                        out_path = args[i + 1].clone();
                        i += 2;
                    }
                    p if in_path.is_empty() => {
                        in_path = p.to_string();
                        i += 1;
                    }
                    _ => usage(),
                }
            }
            if in_path.is_empty() || out_path.is_empty() {
                usage();
            }
            let diag = decode_sor1(&fs::read(&in_path).expect("read")).expect("decode");
            let scale = 10;
            let mut svg = format!(
                "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 {} {}\">\n",
                diag.bounds_w * scale,
                diag.bounds_h * scale
            );
            for s in &diag.segments {
                let color = if s.layer == 0 { "#0b5" } else { "#06c" };
                svg.push_str(&format!(
                    "<line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"{color}\" stroke-width=\"2\"/>\n",
                    s.x0 * scale,
                    s.y0 * scale,
                    s.x1 * scale,
                    s.y1 * scale
                ));
            }
            for n in &diag.nodes {
                svg.push_str(&format!(
                    "<rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\" fill=\"#eee\" stroke=\"#222\"/>\n",
                    n.x * scale,
                    n.y * scale,
                    (n.w as i32) * scale,
                    (n.h as i32) * scale
                ));
            }
            svg.push_str("</svg>\n");
            fs::write(&out_path, svg).expect("write svg");
            println!("wrote {out_path}");
        }
        "tile-pyramid" => {
            if args.len() < 3 {
                usage();
            }
            let mut max_zoom = 3u8;
            if args.len() >= 5 && args[3] == "--max-zoom" {
                max_zoom = args[4].parse().expect("max-zoom");
            }
            let diag = decode_sor1(&fs::read(&args[2]).expect("read")).expect("decode");
            let pyr = build_tile_pyramid(&diag, max_zoom);
            println!(
                "{{\"max_zoom\":{},\"tile_count\":{}}}",
                pyr.max_zoom,
                pyr.tiles.len()
            );
        }
        "bench" => {
            let g = synth_graph(120);
            let opts = RouteOptions {
                mode: RouteMode::BusRail,
                ..RouteOptions::default()
            };
            let t0 = Instant::now();
            let diag = layout_and_route(&g, &opts).expect("route");
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let tv = Instant::now();
            let cert = verify_connectivity(&g, &diag);
            let v_ms = tv.elapsed().as_secs_f64() * 1000.0;
            println!(
                "nodes=120 bus_rail: {ms:.2} ms | verify: {v_ms:.2} ms | certified={} segs={} vias={}",
                cert.certified,
                diag.segments.len(),
                diag.vias.len()
            );
        }
        _ => usage(),
    }
}

//! Command-line tool for `SubOrthoRoute` (`layout`, `route`, `verify`, `svg`, `tile-pyramid`, `bench`).

use std::env;
use std::ffi::OsString;
use std::fs;
use std::io::{Read, Write};
use std::path::Path;
use std::process;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use sub_orthoroute_core::{
    decode_sor1, encode_sor1, layout_and_route, parse_sor1_header, try_build_tile_pyramid,
    verify_connectivity, verify_routed_diagram, NetSpec, NodeSpec, PortGraph, PortSpec, RouteMode,
    RouteOptions, RoutedDiagram, Side, FLAG_CERTIFIED, MAX_ZOOM,
};

const MAX_CLI_NODES: u32 = 10_000;
const MAX_CLI_INPUT_BYTES: usize = 256 * 1024 * 1024;

fn read_bounded(path: &str, limit: usize) -> Result<Vec<u8>, String> {
    let mut bytes = Vec::new();
    let max_read = (limit as u64).saturating_add(1);
    fs::File::open(path)
        .and_then(|f| f.take(max_read).read_to_end(&mut bytes))
        .map_err(|e| format!("read {path}: {e}"))?;
    if bytes.len() > limit {
        return Err(format!("input too large (exceeds {limit} bytes)"));
    }
    Ok(bytes)
}

fn write_atomic(path: &str, bytes: &[u8]) -> Result<(), String> {
    let dest = Path::new(path);
    let parent = dest
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or_else(|| Path::new("."));
    let name = dest
        .file_name()
        .ok_or_else(|| format!("invalid output path: {path}"))?;
    let pid = process::id();
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    let mut tmp_path = None;
    let mut file = None;
    for attempt in 0..16u32 {
        let mut tmp_name = OsString::from(".");
        tmp_name.push(name);
        tmp_name.push(format!(".{pid}.{nanos}.{attempt}.tmp"));
        let candidate = parent.join(tmp_name);
        match fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(f) => {
                tmp_path = Some(candidate);
                file = Some(f);
                break;
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(format!("create temp file for {path}: {e}")),
        }
    }
    let tmp = tmp_path.ok_or_else(|| format!("could not create unique temp file for {path}"))?;
    let mut f = file.ok_or_else(|| format!("could not open temp file for {path}"))?;
    let io_res = f.write_all(bytes).and_then(|()| f.sync_all());
    drop(f);
    if let Err(e) = io_res.and_then(|()| fs::rename(&tmp, dest)) {
        let _ = fs::remove_file(&tmp);
        return Err(format!("write {path}: {e}"));
    }
    Ok(())
}

const SVG_SCALE: i64 = 10;
const SVG_PAD: i64 = 2;

fn svg_i32(v: i32) -> i64 {
    i64::from(v) * SVG_SCALE
}

fn svg_u32(v: u32) -> i64 {
    i64::from(v) * SVG_SCALE
}

fn diagram_to_svg(diag: &RoutedDiagram) -> String {
    let vb_w = i64::from(diag.bounds_w) * SVG_SCALE + SVG_PAD * 2;
    let vb_h = i64::from(diag.bounds_h) * SVG_SCALE + SVG_PAD * 2;
    let mut svg = format!(
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"-{SVG_PAD} -{SVG_PAD} {vb_w} {vb_h}\">\n"
    );
    for s in &diag.segments {
        let color = if s.layer == 0 { "#0b5" } else { "#06c" };
        svg.push_str(&format!(
            "<line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"{color}\" stroke-width=\"2\"/>\n",
            svg_i32(s.x0),
            svg_i32(s.y0),
            svg_i32(s.x1),
            svg_i32(s.y1)
        ));
    }
    for n in &diag.nodes {
        svg.push_str(&format!(
            "<rect x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\" fill=\"#eee\" stroke=\"#222\"/>\n",
            svg_i32(n.x),
            svg_i32(n.y),
            svg_u32(n.w),
            svg_u32(n.h)
        ));
    }
    svg.push_str("</svg>\n");
    svg
}

fn usage() -> ! {
    eprintln!(
        "Usage:\n  \
         sub-orthoroute layout --nodes <N> --output <out.sor1>\n  \
         sub-orthoroute route --nodes <N> --mode <grid|bus|sleeve> --output <out.sor1>\n  \
         sub-orthoroute verify <file.sor1>\n  \
         sub-orthoroute svg <file.sor1> --output <out.svg>\n  \
         sub-orthoroute tile-pyramid <file.sor1> --max-zoom <Z>\n  \
         sub-orthoroute bench [--json]"
    );
    process::exit(2);
}

fn need_value(args: &[String], i: usize) -> &str {
    if i + 1 >= args.len() {
        eprintln!("missing value for {}", args[i]);
        process::exit(2);
    }
    args[i + 1].as_str()
}

fn die(msg: &str) -> ! {
    eprintln!("{msg}");
    process::exit(1);
}

fn synth_graph(node_count: u32) -> PortGraph {
    if node_count == 0 || node_count > MAX_CLI_NODES {
        die("nodes must be in 1..=10000");
    }
    let count = node_count as usize;
    let mut nodes = Vec::with_capacity(count);
    let mut ports = Vec::with_capacity(count * 2);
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
                        n = need_value(&args, i)
                            .parse()
                            .unwrap_or_else(|_| die("nodes must be an integer"));
                        i += 2;
                    }
                    "--mode" => {
                        mode = parse_mode(need_value(&args, i));
                        i += 2;
                    }
                    "--output" => {
                        out = need_value(&args, i).to_string();
                        i += 2;
                    }
                    _ => usage(),
                }
            }
            if out.is_empty() {
                usage();
            }
            if n == 0 || n > MAX_CLI_NODES {
                die("nodes must be in 1..=10000");
            }
            let g = synth_graph(n);
            let opts = RouteOptions {
                mode,
                ..RouteOptions::default()
            };
            let diag = layout_and_route(&g, &opts).unwrap_or_else(|e| die(&e.to_string()));
            let bytes = encode_sor1(&diag).unwrap_or_else(|e| die(&e.to_string()));
            write_atomic(&out, &bytes).unwrap_or_else(|e| die(&e));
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
            let bytes = read_bounded(&args[2], MAX_CLI_INPUT_BYTES).unwrap_or_else(|e| die(&e));
            let hdr = parse_sor1_header(&bytes).unwrap_or_else(|e| die(&e.to_string()));
            let diag = decode_sor1(&bytes).unwrap_or_else(|e| die(&e.to_string()));
            let cert = verify_routed_diagram(&diag);
            println!(
                "{{\"version\":{},\"certified\":{},\"nodes\":{},\"ports\":{},\"nets\":{},\"segments\":{},\"vias\":{},\"tiles\":{},\"missing_links\":{},\"unintended_shorts\":{},\"node_overlaps\":{},\"illegal_shared_segments\":{},\"dangling_stubs\":{},\"wire_node_hits\":{}}}",
                hdr.version,
                cert.certified,
                hdr.node_count,
                hdr.port_count,
                hdr.net_count,
                hdr.segment_count,
                hdr.via_count,
                hdr.tile_count,
                cert.missing_links,
                cert.unintended_shorts,
                cert.node_overlaps,
                cert.illegal_shared_segments,
                cert.dangling_stubs,
                cert.wire_node_hits
            );
            if !cert.certified {
                process::exit(1);
            }
        }
        "svg" => {
            let mut in_path = String::new();
            let mut out_path = String::new();
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--output" => {
                        out_path = need_value(&args, i).to_string();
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
            let bytes = read_bounded(&in_path, MAX_CLI_INPUT_BYTES).unwrap_or_else(|e| die(&e));
            let diag = decode_sor1(&bytes).unwrap_or_else(|e| die(&e.to_string()));
            let svg = diagram_to_svg(&diag);
            write_atomic(&out_path, svg.as_bytes()).unwrap_or_else(|e| die(&e));
            println!("wrote {out_path}");
        }
        "tile-pyramid" => {
            if args.len() < 3 {
                usage();
            }
            let mut max_zoom = 3u8;
            let mut i = 3;
            while i < args.len() {
                match args[i].as_str() {
                    "--max-zoom" => {
                        max_zoom = need_value(&args, i)
                            .parse()
                            .unwrap_or_else(|_| die("max-zoom must be an integer"));
                        i += 2;
                    }
                    _ => usage(),
                }
            }
            if max_zoom > MAX_ZOOM {
                die("max_zoom must be < 64");
            }
            let bytes = read_bounded(&args[2], MAX_CLI_INPUT_BYTES).unwrap_or_else(|e| die(&e));
            let diag = decode_sor1(&bytes).unwrap_or_else(|e| die(&e.to_string()));
            let pyr =
                try_build_tile_pyramid(&diag, max_zoom).unwrap_or_else(|e| die(&e.to_string()));
            println!(
                "{{\"max_zoom\":{},\"tile_count\":{}}}",
                pyr.max_zoom,
                pyr.tiles.len()
            );
        }
        "bench" => {
            let json = args.iter().any(|a| a == "--json");
            let g = synth_graph(120);
            let opts = RouteOptions {
                mode: RouteMode::BusRail,
                ..RouteOptions::default()
            };
            let t0 = Instant::now();
            let diag = layout_and_route(&g, &opts).unwrap_or_else(|e| die(&e.to_string()));
            let ms = t0.elapsed().as_secs_f64() * 1000.0;
            let tv = Instant::now();
            let cert = verify_connectivity(&g, &diag);
            let v_ms = tv.elapsed().as_secs_f64() * 1000.0;
            if !json {
                println!(
                    "nodes=120 bus_rail: {ms:.2} ms | verify: {v_ms:.2} ms | certified={} segs={} vias={}",
                    cert.certified,
                    diag.segments.len(),
                    diag.vias.len()
                );
            }

            let bytes = encode_sor1(&diag).unwrap_or_else(|e| die(&e.to_string()));
            let td = Instant::now();
            let decoded = decode_sor1(&bytes).unwrap_or_else(|e| die(&e.to_string()));
            let decode_ms = td.elapsed().as_secs_f64() * 1000.0;

            let tc = Instant::now();
            let crc = sub_orthoroute_core::crc32c(&bytes);
            let crc_ms = tc.elapsed().as_secs_f64() * 1000.0;

            let sleeve = layout_and_route(
                &synth_graph(24),
                &RouteOptions {
                    mode: RouteMode::CdtSleeve,
                    layer_count: 2,
                    ..RouteOptions::default()
                },
            )
            .unwrap_or_else(|e| die(&e.to_string()));
            let ts = Instant::now();
            let sleeve_cert = verify_connectivity(&synth_graph(24), &sleeve);
            let sleeve_ms = ts.elapsed().as_secs_f64() * 1000.0;

            let wide = layout_and_route(
                &synth_graph(64),
                &RouteOptions {
                    mode: RouteMode::ChannelGrid,
                    target_aspect_ratio: 2.0,
                    ..RouteOptions::default()
                },
            )
            .unwrap_or_else(|e| die(&e.to_string()));
            let dense = layout_and_route(
                &synth_graph(48),
                &RouteOptions {
                    mode: RouteMode::BusRail,
                    target_aspect_ratio: 1.0,
                    ..RouteOptions::default()
                },
            )
            .unwrap_or_else(|e| die(&e.to_string()));

            if json {
                println!(
                    "{{\"nodes\":120,\"bus_rail_ms\":{ms:.2},\"verify_ms\":{v_ms:.2},\"certified\":{},\"segs\":{},\"vias\":{},\"crc_ms\":{crc_ms:.3},\"crc\":{crc},\"decode_ms\":{decode_ms:.3},\"sleeve_ms\":{sleeve_ms:.3},\"sleeve_certified\":{},\"wide_segs\":{},\"dense_segs\":{},\"decoded_nodes\":{}}}",
                    cert.certified,
                    diag.segments.len(),
                    diag.vias.len(),
                    sleeve_cert.certified,
                    wide.segments.len(),
                    dense.segments.len(),
                    decoded.nodes.len()
                );
            } else {
                println!(
                    "crc: {crc_ms:.3} ms | decode: {decode_ms:.3} ms | sleeve_verify: {sleeve_ms:.3} ms | wide_segs={} dense_segs={}",
                    wide.segments.len(),
                    dense.segments.len()
                );
            }
        }
        _ => usage(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn svg_wide_node_does_not_panic() {
        let g = PortGraph {
            nodes: vec![NodeSpec {
                id: 0,
                parent_id: u32::MAX,
                width: 220_000_000,
                height: 4,
                kind: 0,
                depth_priority: 0,
            }],
            ports: Vec::new(),
            nets: Vec::new(),
        };
        let diag = layout_and_route(&g, &RouteOptions::default()).expect("wide node layout");
        let svg = diagram_to_svg(&diag);
        assert!(
            svg.contains("width=\"2200000000\""),
            "scaled width missing from SVG: {svg}"
        );
        assert!(svg.contains("viewBox="), "{svg}");
    }
}

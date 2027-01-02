//! Panic-safe C99 FFI bindings for `SubOrthoRoute`.
//!
//! Alignment, lifetime, and slice contracts:
//! - `sor1_bytes` must be aligned to 1 and hold `len` readable bytes.
//! - Output pointers must be aligned for their pointee type and writable.
//! - `SubOrthoRouteBuf.data` from `sub_orthoroute_solve` stays valid until `sub_orthoroute_free`.
//! - `sub_orthoroute_error` returns a thread-local pointer that stays valid until the next
//!   FFI call on the same thread. Copy the string if the caller needs a longer lifetime.
//! - A failed `sub_orthoroute_solve` writes `{null, 0}` to `out_sor1`.

use std::cell::RefCell;
use std::ffi::{c_char, c_int, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;

use sub_orthoroute_core::{
    decode_sor1, encode_sor1, layout_and_route, parse_sor1_header, verify_routed_diagram, NetSpec,
    NodeSpec, PortGraph, PortSpec, RouteError, RouteMode, RouteOptions, Side,
};

pub const SUB_ORTHOROUTE_OK: c_int = 0;
pub const SUB_ORTHOROUTE_ERR_NULL: c_int = 1;
pub const SUB_ORTHOROUTE_ERR_INVALID: c_int = 2;
pub const SUB_ORTHOROUTE_ERR_FORMAT: c_int = 3;
pub const SUB_ORTHOROUTE_ERR_PANIC: c_int = 4;

thread_local! {
    static LAST_CODE: RefCell<c_int> = const { RefCell::new(0) };
    static LAST_MSG: RefCell<CString> = RefCell::new(CString::new("").unwrap());
}

#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SubOrthoRouteBuf {
    pub data: *mut u8,
    pub len: usize,
}

fn set_err(code: c_int, msg: &str) -> c_int {
    LAST_CODE.with(|c| *c.borrow_mut() = code);
    LAST_MSG.with(|m| {
        *m.borrow_mut() = CString::new(msg).unwrap_or_else(|_| CString::new("error").unwrap());
    });
    code
}

fn clear_err() -> c_int {
    set_err(SUB_ORTHOROUTE_OK, "")
}

fn map_err(e: RouteError) -> c_int {
    match e {
        RouteError::InvalidMagic
        | RouteError::UnsupportedVersion
        | RouteError::InvalidHeader
        | RouteError::HeaderCrcMismatch
        | RouteError::PayloadCrcMismatch
        | RouteError::TruncatedInput
        | RouteError::TrailingBytes
        | RouteError::PayloadTooLarge
        | RouteError::AllocationLimit
        | RouteError::InvalidGeometry
        | RouteError::InvalidMaxZoom => set_err(SUB_ORTHOROUTE_ERR_FORMAT, &e.to_string()),
        _ => set_err(SUB_ORTHOROUTE_ERR_INVALID, &e.to_string()),
    }
}

fn build_synthetic_chain(node_count: u32) -> PortGraph {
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
            depth_priority: if i == 0 { 10 } else { 1 },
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
            kind: u8::from(i % 2 == 0),
            preferred_layer: (i % 2) as u8,
        });
    }
    PortGraph { nodes, ports, nets }
}

fn byte_ranges_overlap(a: *const u8, a_len: usize, b: *const u8, b_len: usize) -> bool {
    if a_len == 0 || b_len == 0 {
        return false;
    }
    let a0 = a as usize;
    let b0 = b as usize;
    let a1 = a0.saturating_add(a_len);
    let b1 = b0.saturating_add(b_len);
    a0 < b1 && b0 < a1
}

fn clear_out(out_sor1: *mut SubOrthoRouteBuf) {
    if !out_sor1.is_null() && out_sor1.is_aligned() {
        unsafe {
            *out_sor1 = SubOrthoRouteBuf {
                data: ptr::null_mut(),
                len: 0,
            };
        }
    }
}

/// Lay out, route, certify, and serialize a synthetic `node_count`-node netlist into `SOR1`.
///
/// # Safety
/// `out_sor1` must be a valid writable pointer aligned for `SubOrthoRouteBuf`.
/// On success the caller owns `out_sor1.data` and must release it with `sub_orthoroute_free`.
/// On failure this function writes `{null, 0}` to `out_sor1`.
#[no_mangle]
pub unsafe extern "C" fn sub_orthoroute_solve(
    node_count: u32,
    route_mode: u8,
    layer_count: u8,
    target_aspect_ratio: f32,
    out_sor1: *mut SubOrthoRouteBuf,
) -> c_int {
    if out_sor1.is_null() {
        return set_err(SUB_ORTHOROUTE_ERR_NULL, "null out_sor1");
    }
    if !out_sor1.is_aligned() {
        return set_err(SUB_ORTHOROUTE_ERR_INVALID, "unaligned out_sor1");
    }
    match catch_unwind(AssertUnwindSafe(|| {
        clear_out(out_sor1);
        if node_count == 0 || node_count > 10_000 {
            return Err((
                SUB_ORTHOROUTE_ERR_INVALID,
                "node_count out of range".to_string(),
            ));
        }
        let mode = RouteMode::from_u8(route_mode).map_err(|e| (map_err(e), String::new()))?;
        let opts = RouteOptions {
            mode,
            layer_count,
            target_aspect_ratio,
            ..RouteOptions::default()
        };
        let graph = build_synthetic_chain(node_count);
        let diagram = layout_and_route(&graph, &opts).map_err(|e| (map_err(e), String::new()))?;
        let bytes = encode_sor1(&diagram).map_err(|e| (map_err(e), String::new()))?;
        let boxed = bytes.into_boxed_slice();
        let len = boxed.len();
        let data = Box::into_raw(boxed) as *mut u8;
        *out_sor1 = SubOrthoRouteBuf { data, len };
        Ok::<(), (c_int, String)>(())
    })) {
        Ok(Ok(())) => clear_err(),
        Ok(Err((code, msg))) => {
            let _ = catch_unwind(AssertUnwindSafe(|| clear_out(out_sor1)));
            if msg.is_empty() {
                code
            } else {
                set_err(code, &msg)
            }
        }
        Err(_) => {
            let _ = catch_unwind(AssertUnwindSafe(|| clear_out(out_sor1)));
            set_err(SUB_ORTHOROUTE_ERR_PANIC, "panic in sub_orthoroute_solve")
        }
    }
}

/// Decode `SOR1`, recompute connectivity, and write `1` when the certificate holds.
///
/// # Safety
/// `sor1_bytes` must hold `len` readable bytes. `out_certified` must be writable and aligned.
#[no_mangle]
pub unsafe extern "C" fn sub_orthoroute_verify(
    sor1_bytes: *const u8,
    len: usize,
    out_certified: *mut u8,
) -> c_int {
    if sor1_bytes.is_null() || out_certified.is_null() {
        return set_err(SUB_ORTHOROUTE_ERR_NULL, "null pointer");
    }
    if !out_certified.is_aligned() {
        return set_err(SUB_ORTHOROUTE_ERR_INVALID, "unaligned out_certified");
    }
    if len > isize::MAX as usize {
        return set_err(
            SUB_ORTHOROUTE_ERR_INVALID,
            "input length exceeds isize::MAX",
        );
    }
    if byte_ranges_overlap(sor1_bytes, len, out_certified, core::mem::size_of::<u8>()) {
        return set_err(SUB_ORTHOROUTE_ERR_INVALID, "overlapping buffers");
    }
    match catch_unwind(AssertUnwindSafe(|| {
        *out_certified = 0;
        let bytes = slice::from_raw_parts(sor1_bytes, len);
        let diag = decode_sor1(bytes)?;
        let cert = verify_routed_diagram(&diag);
        *out_certified = u8::from(cert.certified);
        Ok::<(), RouteError>(())
    })) {
        Ok(Ok(())) => clear_err(),
        Ok(Err(e)) => map_err(e),
        Err(_) => set_err(SUB_ORTHOROUTE_ERR_PANIC, "panic in sub_orthoroute_verify"),
    }
}

/// Decode `SOR1` header and return node and segment counts.
///
/// # Safety
/// `sor1_bytes` must hold `len` readable bytes. Output pointers must be writable and aligned.
#[no_mangle]
pub unsafe extern "C" fn sub_orthoroute_decode_sor1(
    sor1_bytes: *const u8,
    len: usize,
    out_nodes: *mut u32,
    out_segments: *mut u32,
) -> c_int {
    if sor1_bytes.is_null() || out_nodes.is_null() || out_segments.is_null() {
        return set_err(SUB_ORTHOROUTE_ERR_NULL, "null pointer");
    }
    if !out_nodes.is_aligned() || !out_segments.is_aligned() {
        return set_err(SUB_ORTHOROUTE_ERR_INVALID, "unaligned output pointer");
    }
    if len > isize::MAX as usize {
        return set_err(
            SUB_ORTHOROUTE_ERR_INVALID,
            "input length exceeds isize::MAX",
        );
    }
    let u32_size = core::mem::size_of::<u32>();
    if byte_ranges_overlap(sor1_bytes, len, out_nodes.cast(), u32_size)
        || byte_ranges_overlap(sor1_bytes, len, out_segments.cast(), u32_size)
        || byte_ranges_overlap(out_nodes.cast(), u32_size, out_segments.cast(), u32_size)
    {
        return set_err(SUB_ORTHOROUTE_ERR_INVALID, "overlapping buffers");
    }
    match catch_unwind(AssertUnwindSafe(|| {
        let bytes = slice::from_raw_parts(sor1_bytes, len);
        let hdr = parse_sor1_header(bytes)?;
        *out_nodes = hdr.node_count;
        *out_segments = hdr.segment_count;
        Ok::<(), RouteError>(())
    })) {
        Ok(Ok(())) => clear_err(),
        Ok(Err(e)) => map_err(e),
        Err(_) => set_err(
            SUB_ORTHOROUTE_ERR_PANIC,
            "panic in sub_orthoroute_decode_sor1",
        ),
    }
}

/// Free a boxed slice buffer returned by this library (`capacity == len`).
///
/// # Safety
/// `buf` must be empty or returned by `sub_orthoroute_solve` and freed at most once.
/// A non-null pointer with `len == 0` is treated as an empty boxed slice and released.
#[no_mangle]
pub unsafe extern "C" fn sub_orthoroute_free(buf: SubOrthoRouteBuf) {
    if !buf.data.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| {
            drop(Box::from_raw(ptr::slice_from_raw_parts_mut(
                buf.data, buf.len,
            )));
        }));
    }
}

/// Return the last status code on this thread.
#[no_mangle]
pub extern "C" fn sub_orthoroute_error_code() -> c_int {
    LAST_CODE.with(|c| *c.borrow())
}

/// Return a NUL-terminated error message for the last call on this thread.
///
/// The pointer stays valid until the next FFI call on this thread.
#[no_mangle]
pub extern "C" fn sub_orthoroute_error() -> *const c_char {
    LAST_MSG.with(|m| m.borrow().as_ptr())
}

#[cfg(test)]
mod tests {
    use super::*;
    use sub_orthoroute_core::{
        crc32c, layout_and_route, verify_connectivity, NetSpec, NodeSpec, PlacedNode, PlacedPort,
        PortGraph, PortSpec, RoutedNet, TilePyramid, Via, WireSegment,
    };

    #[test]
    fn failed_solve_clears_out_buf() {
        let mut buf = SubOrthoRouteBuf {
            data: std::ptr::dangling_mut::<u8>(),
            len: 9,
        };
        let rc = unsafe { sub_orthoroute_solve(0, 1, 4, 1.0, &mut buf) };
        assert_ne!(rc, SUB_ORTHOROUTE_OK);
        assert!(buf.data.is_null());
        assert_eq!(buf.len, 0);
    }

    #[test]
    fn verify_recomputes_certificate() {
        let mut buf = SubOrthoRouteBuf {
            data: ptr::null_mut(),
            len: 0,
        };
        let rc = unsafe { sub_orthoroute_solve(8, 1, 4, 1.5, &mut buf) };
        assert_eq!(rc, SUB_ORTHOROUTE_OK, "{}", unsafe {
            std::ffi::CStr::from_ptr(sub_orthoroute_error()).to_string_lossy()
        });
        let mut certified = 0u8;
        let rc = unsafe { sub_orthoroute_verify(buf.data, buf.len, &mut certified) };
        assert_eq!(rc, SUB_ORTHOROUTE_OK);
        unsafe { sub_orthoroute_free(buf) };
        assert_eq!(certified, 1);
    }

    fn stolen_crossing_bytes() -> Vec<u8> {
        let diagram = sub_orthoroute_core::RoutedDiagram {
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

    #[test]
    fn ffi_verify_rejects_reassigned_crossing() {
        let bytes = stolen_crossing_bytes();
        let mut certified = 1u8;
        let rc = unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
        assert_eq!(rc, SUB_ORTHOROUTE_OK);
        assert_eq!(certified, 0);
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
        let diagram = sub_orthoroute_core::RoutedDiagram {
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
    fn ffi_verify_rejects_empty_net_unknown_via() {
        let bytes = empty_net_unknown_via_bytes();
        let mut certified = 1u8;
        let _rc = unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
        assert_eq!(certified, 0);
    }

    fn east_pair_graph(
        node_a: u32,
        node_b: u32,
        port_a: u32,
        port_b: u32,
        net_id: u32,
    ) -> PortGraph {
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
    fn ffi_verify_rejects_reassigned_owned_segment() {
        let bytes = stolen_owned_segment_bytes();
        let mut certified = 1u8;
        let rc = unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
        assert_eq!(rc, SUB_ORTHOROUTE_OK);
        assert_eq!(certified, 0);
    }

    fn concealed_layer_crossing_bytes() -> Vec<u8> {
        let mut diagram = sub_orthoroute_core::RoutedDiagram {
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
    fn ffi_verify_rejects_concealed_layer_crossing() {
        let bytes = concealed_layer_crossing_bytes();
        let mut certified = 1u8;
        let rc = unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
        assert_eq!(rc, SUB_ORTHOROUTE_OK);
        assert_eq!(certified, 0);
    }

    fn layered_port_pass_bytes(net0_layer: u8, net1_layer: u8, split: bool) -> Vec<u8> {
        let mut diagram = sub_orthoroute_core::RoutedDiagram {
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
    fn ffi_verify_accepts_layered_port_pass() {
        for (net0_layer, net1_layer) in [(1u8, 0u8), (0, 1)] {
            for split in [false, true] {
                let bytes = layered_port_pass_bytes(net0_layer, net1_layer, split);
                let mut certified = 0u8;
                let rc =
                    unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
                assert_eq!(rc, SUB_ORTHOROUTE_OK);
                assert_eq!(certified, 1);
            }
        }
    }

    fn own_net_interior_port_bytes(layer: u8, split: bool) -> Vec<u8> {
        let mut diagram = sub_orthoroute_core::RoutedDiagram {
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
    fn ffi_verify_accepts_own_net_interior_port() {
        for layer in [0u8, 1] {
            for split in [false, true] {
                let bytes = own_net_interior_port_bytes(layer, split);
                let mut certified = 0u8;
                let rc =
                    unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
                assert_eq!(rc, SUB_ORTHOROUTE_OK);
                assert_eq!(certified, 1);
            }
        }
    }

    fn split_y22_layer_bridge_bytes(
        layer_a: u8,
        layer_b: u8,
        port_ids: Vec<u32>,
        with_via: bool,
    ) -> Vec<u8> {
        let mut diagram = sub_orthoroute_core::RoutedDiagram {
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
    fn ffi_verify_rejects_split_y22_layer_bridge_without_via() {
        for (layer_a, layer_b) in [(0u8, 1u8), (1, 0)] {
            for port_ids in port_orders_124() {
                let bytes = split_y22_layer_bridge_bytes(layer_a, layer_b, port_ids, false);
                let mut certified = 1u8;
                let rc =
                    unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
                assert_eq!(rc, SUB_ORTHOROUTE_OK);
                assert_eq!(certified, 0);
            }
        }
    }

    #[test]
    fn ffi_verify_accepts_split_y22_layer_bridge_with_via() {
        for (layer_a, layer_b) in [(0u8, 1u8), (1, 0)] {
            for port_ids in port_orders_124() {
                let bytes = split_y22_layer_bridge_bytes(layer_a, layer_b, port_ids, true);
                let mut certified = 0u8;
                let rc =
                    unsafe { sub_orthoroute_verify(bytes.as_ptr(), bytes.len(), &mut certified) };
                assert_eq!(rc, SUB_ORTHOROUTE_OK);
                assert_eq!(certified, 1);
            }
        }
    }
}

//! Panic-safe C99 FFI bindings for `SubOrthoRoute`.

use std::cell::RefCell;
use std::ffi::{c_char, c_int, CString};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::ptr;
use std::slice;

use sub_orthoroute_core::{
    decode_sor1, encode_sor1, layout_and_route, parse_sor1_header, NetSpec, NodeSpec, PortGraph,
    PortSpec, RouteError, RouteMode, RouteOptions, Side, FLAG_CERTIFIED,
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
        | RouteError::AllocationLimit => set_err(SUB_ORTHOROUTE_ERR_FORMAT, &e.to_string()),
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

/// Lay out, route, certify, and serialize a synthetic `node_count`-node netlist into `SOR1`.
///
/// # Safety
/// `out_sor1` must be a valid writable pointer. Caller must release with `sub_orthoroute_free`.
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
    if node_count == 0 || node_count > 10_000 {
        return set_err(SUB_ORTHOROUTE_ERR_INVALID, "node_count out of range");
    }
    match catch_unwind(AssertUnwindSafe(|| {
        let mode = RouteMode::from_u8(route_mode)?;
        let opts = RouteOptions {
            mode,
            layer_count,
            target_aspect_ratio,
            ..RouteOptions::default()
        };
        let graph = build_synthetic_chain(node_count);
        let diagram = layout_and_route(&graph, &opts)?;
        let bytes = encode_sor1(&diagram)?;
        let boxed = bytes.into_boxed_slice();
        let len = boxed.len();
        let data = Box::into_raw(boxed) as *mut u8;
        *out_sor1 = SubOrthoRouteBuf { data, len };
        Ok::<(), RouteError>(())
    })) {
        Ok(Ok(())) => clear_err(),
        Ok(Err(e)) => map_err(e),
        Err(_) => set_err(SUB_ORTHOROUTE_ERR_PANIC, "panic in sub_orthoroute_solve"),
    }
}

/// Verify an `SOR1` container and report its `FLAG_CERTIFIED` bit.
///
/// # Safety
/// `sor1_bytes` must hold `len` readable bytes, and `out_certified` must be writable.
#[no_mangle]
pub unsafe extern "C" fn sub_orthoroute_verify(
    sor1_bytes: *const u8,
    len: usize,
    out_certified: *mut u8,
) -> c_int {
    if sor1_bytes.is_null() || out_certified.is_null() {
        return set_err(SUB_ORTHOROUTE_ERR_NULL, "null pointer");
    }
    match catch_unwind(AssertUnwindSafe(|| {
        let bytes = slice::from_raw_parts(sor1_bytes, len);
        let diag = decode_sor1(bytes)?;
        *out_certified = u8::from((diag.flags & FLAG_CERTIFIED) != 0);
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
/// `sor1_bytes` must hold `len` readable bytes, and output pointers must be writable.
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
#[no_mangle]
pub unsafe extern "C" fn sub_orthoroute_free(buf: SubOrthoRouteBuf) {
    if !buf.data.is_null() && buf.len > 0 {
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
#[no_mangle]
pub extern "C" fn sub_orthoroute_error() -> *const c_char {
    LAST_MSG.with(|m| m.borrow().as_ptr())
}

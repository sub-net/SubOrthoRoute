#![no_std]
#![cfg_attr(not(feature = "simd"), forbid(unsafe_code))]
#![cfg_attr(feature = "simd", deny(unsafe_op_in_unsafe_fn))]

extern crate alloc;

#[cfg(feature = "std")]
extern crate std;

pub mod cdt;
pub mod crc32c;
pub mod layout;
pub mod pyramid;
pub mod router;
pub mod simd;

pub use crc32c::crc32c_scalar;
pub mod sor1;
pub mod verify;

use alloc::vec::Vec;

pub use crc32c::crc32c;
pub use pyramid::{build_tile_pyramid, try_build_tile_pyramid};
pub use router::layout_and_route;
pub use simd::simd_backend_name;
pub use sor1::{decode_sor1, encode_sor1, parse_sor1_header, Sor1Header};
pub use verify::{reconstruct_graph, verify_connectivity, verify_routed_diagram};

/// Inclusive-exclusive node box `[x, x+w) x [y, y+h)` in i64 to avoid overflow.
#[inline]
pub(crate) fn node_box(n: &PlacedNode) -> (i64, i64, i64, i64) {
    let x0 = n.x as i64;
    let y0 = n.y as i64;
    (x0, y0, x0 + n.w as i64, y0 + n.h as i64)
}

/// True when an orthogonal wire crosses the open interior of `n`.
///
/// A width-1 or height-1 node has no integer point strictly inside the box, but a
/// wire that spans the open interval still crosses the interior. Boundary-only
/// contact, including a stub that ends on a port, is not a hit.
#[inline]
pub(crate) fn wire_hits_node_interior(n: &PlacedNode, x0: i32, y0: i32, x1: i32, y1: i32) -> bool {
    let (nx0, ny0, nx1, ny1) = node_box(n);
    if x0 == x1 {
        let x = x0 as i64;
        if x <= nx0 || x >= nx1 {
            return false;
        }
        let lo = y0.min(y1) as i64;
        let hi = y0.max(y1) as i64;
        lo < ny1 && hi > ny0
    } else if y0 == y1 {
        let y = y0 as i64;
        if y <= ny0 || y >= ny1 {
            return false;
        }
        let lo = x0.min(x1) as i64;
        let hi = x0.max(x1) as i64;
        lo < nx1 && hi > nx0
    } else {
        true
    }
}

/// Sorted starts and prefix maxima bound the candidates on either axis.
/// Storage is proportional to node count, independent of coordinate range.
struct Obstacles<'a> {
    x: Vec<(i64, i64, &'a PlacedNode)>,
    y: Vec<(i64, i64, &'a PlacedNode)>,
}

impl<'a> Obstacles<'a> {
    fn new(nodes: impl Iterator<Item = &'a PlacedNode>) -> Self {
        let mut x = Vec::new();
        let mut y = Vec::new();
        for n in nodes {
            let (left, top, right, bottom) = node_box(n);
            x.push((left, right, n));
            y.push((top, bottom, n));
        }
        for axis in [&mut x, &mut y] {
            axis.sort_unstable_by_key(|e| e.0);
            let mut end = i64::MIN;
            for e in axis {
                end = end.max(e.1);
                e.1 = end;
            }
        }
        Self { x, y }
    }

    fn hits(
        &self,
        x0: i32,
        y0: i32,
        x1: i32,
        y1: i32,
    ) -> impl Iterator<Item = &'a PlacedNode> + '_ {
        let mut candidates = &self.x[..];
        if x0 == x1 || y0 == y1 {
            for (axis, a, b) in [(&self.x, x0, x1), (&self.y, y0, y1)] {
                let end = axis.partition_point(|e| e.0 < i64::from(a.max(b)));
                let start = axis[..end].partition_point(|e| e.1 <= i64::from(a.min(b)));
                if end - start < candidates.len() {
                    candidates = &axis[start..end];
                    if candidates.is_empty() {
                        break;
                    }
                }
            }
        }
        candidates
            .iter()
            .map(|e| e.2)
            .filter(move |n| wire_hits_node_interior(n, x0, y0, x1, y1))
    }
}

/// Wire format magic bytes for `SOR1`.
pub const SOR1_MAGIC: [u8; 4] = *b"SOR1";
/// Supported `SOR1` format version.
pub const SOR1_VERSION: u8 = 1;
/// Fixed header size of `SOR1` in bytes.
pub const SOR1_HEADER_LEN: usize = 64;
/// Encoded port record size. Version 1 stores the port `id` in the first 4 bytes.
pub const SOR1_PORT_STRIDE: usize = 32;

/// `SOR1` header flags.
pub const FLAG_ORIGIN_BOTTOM_LEFT: u8 = 1 << 0;
pub const FLAG_CERTIFIED: u8 = 1 << 1;
pub const FLAG_HAS_TILE_PYRAMID: u8 = 1 << 2;
pub const FLAG_HAS_SLEEVES: u8 = 1 << 3;
pub const KNOWN_HEADER_FLAGS: u8 =
    FLAG_ORIGIN_BOTTOM_LEFT | FLAG_CERTIFIED | FLAG_HAS_TILE_PYRAMID | FLAG_HAS_SLEEVES;

/// Allocation-bomb caps enforced by `SOR1` encoding and decoding.
pub const MAX_NODES: usize = 1_048_576;
pub const MAX_PORTS: usize = 4_194_304;
pub const MAX_NETS: usize = 4_194_304;
pub const MAX_SEGMENTS: usize = 16_777_216;
pub const MAX_VIAS: usize = 16_777_216;
pub const MAX_TILES: usize = 1_048_576;
pub const MAX_TILE_ITEMS: usize = 16_777_216;
pub const MAX_PAYLOAD_BYTES: usize = 1_073_741_824;
/// Highest legal `max_zoom`. `1u64 << z` is defined only for `z < 64`.
pub const MAX_ZOOM: u8 = 63;

/// Errors returned by `sub-orthoroute-core`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RouteError {
    InvalidMagic,
    UnsupportedVersion,
    InvalidHeader,
    HeaderCrcMismatch,
    PayloadCrcMismatch,
    TruncatedInput,
    TrailingBytes,
    PayloadTooLarge,
    AllocationLimit,
    InvalidRouteMode,
    InvalidLayerCount,
    InvalidScale,
    InvalidGraph,
    DuplicateId,
    MissingPort,
    ZeroSizeNode,
    NonFiniteValue,
    RoutingFailed,
    InvalidMaxZoom,
    InvalidGeometry,
}

impl core::fmt::Display for RouteError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let msg = match self {
            Self::InvalidMagic => "invalid SOR1 magic bytes",
            Self::UnsupportedVersion => "unsupported SOR1 version",
            Self::InvalidHeader => "invalid SOR1 header field or unknown flags",
            Self::HeaderCrcMismatch => "SOR1 header CRC32C mismatch",
            Self::PayloadCrcMismatch => "SOR1 payload CRC32C mismatch",
            Self::TruncatedInput => "truncated SOR1 input",
            Self::TrailingBytes => "unexpected trailing bytes after SOR1 trailer",
            Self::PayloadTooLarge => "SOR1 payload exceeds MAX_PAYLOAD_BYTES",
            Self::AllocationLimit => "SOR1 offset or length overflows usize",
            Self::InvalidRouteMode => "invalid route mode (expected 0..=2)",
            Self::InvalidLayerCount => "invalid layer count (expected 1..=16)",
            Self::InvalidScale => "tile_size_m must be finite and > 0",
            Self::InvalidGraph => "invalid input port graph",
            Self::DuplicateId => "duplicate node, port, or net ID",
            Self::MissingPort => "net references unknown port",
            Self::ZeroSizeNode => "node width and height must be positive",
            Self::NonFiniteValue => "non-finite floating-point value",
            Self::RoutingFailed => "router failed to complete orthogonal connection",
            Self::InvalidMaxZoom => "max_zoom must be < 64",
            Self::InvalidGeometry => "decoded geometry is not orthogonal or is out of range",
        };
        f.write_str(msg)
    }
}

/// Port attachment side on a node box.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
#[repr(u8)]
pub enum Side {
    North = 0,
    East = 1,
    South = 2,
    West = 3,
}

impl Side {
    pub const fn from_u8(v: u8) -> Result<Self, RouteError> {
        match v {
            0 => Ok(Self::North),
            1 => Ok(Self::East),
            2 => Ok(Self::South),
            3 => Ok(Self::West),
            _ => Err(RouteError::InvalidGraph),
        }
    }

    pub const fn normal(self) -> (i32, i32) {
        match self {
            Self::North => (0, -1),
            Self::East => (1, 0),
            Self::South => (0, 1),
            Self::West => (-1, 0),
        }
    }
}

/// Multi-layer routing strategy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum RouteMode {
    ChannelGrid = 0,
    BusRail = 1,
    CdtSleeve = 2,
}

impl RouteMode {
    pub const fn from_u8(v: u8) -> Result<Self, RouteError> {
        match v {
            0 => Ok(Self::ChannelGrid),
            1 => Ok(Self::BusRail),
            2 => Ok(Self::CdtSleeve),
            _ => Err(RouteError::InvalidRouteMode),
        }
    }
}

/// Input node specification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NodeSpec {
    pub id: u32,
    pub parent_id: u32, // u32::MAX means root-level
    pub width: u32,
    pub height: u32,
    pub kind: u16,
    pub depth_priority: u32,
}

/// Input port specification.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PortSpec {
    pub id: u32,
    pub node_id: u32,
    pub side: Side,
    pub offset: u32,
    pub group_id: u32,
    pub fixed_order: bool,
}

/// Input net connecting two or more ports.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NetSpec {
    pub id: u32,
    pub port_ids: Vec<u32>,
    pub kind: u8, // 0 = signal, 1 = bus/rail
    pub preferred_layer: u8,
}

/// Input hierarchical port-constrained graph.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct PortGraph {
    pub nodes: Vec<NodeSpec>,
    pub ports: Vec<PortSpec>,
    pub nets: Vec<NetSpec>,
}

/// Layout and routing options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RouteOptions {
    pub mode: RouteMode,
    pub layer_count: u8,
    pub tile_size_m: f32,
    pub target_aspect_ratio: f32,
    pub origin_bottom_left: bool,
    pub barycenter_passes: usize,
    pub channel_pitch: u32,
    pub max_zoom: u8,
    pub permute_port_groups: bool,
    pub c_step: i64,
    pub c_bend: i64,
    pub c_cross: i64,
    pub c_via: i64,
}

impl Default for RouteOptions {
    fn default() -> Self {
        Self {
            mode: RouteMode::BusRail,
            layer_count: 4,
            tile_size_m: 1.0,
            target_aspect_ratio: 0.0,
            origin_bottom_left: false,
            barycenter_passes: 14,
            channel_pitch: 2,
            max_zoom: 3,
            permute_port_groups: true,
            c_step: 1,
            c_bend: 4,
            c_cross: 20,
            c_via: 12,
        }
    }
}

/// Placed node output record (matches `SOR1` 32-byte node layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlacedNode {
    pub id: u32,
    pub parent_id: u32,
    pub x: i32,
    pub y: i32,
    pub w: u32,
    pub h: u32,
    pub kind: u16,
    pub rank_score: u32,
}

/// Placed port output record (matches `SOR1` 32-byte port layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlacedPort {
    pub id: u32,
    pub node_id: u32,
    pub group_id: u32,
    pub side: Side,
    pub flags: u8, // bit0 = fixed_order
    pub offset: u32,
    pub x: i32,
    pub y: i32,
}

/// Net output directory record (matches `SOR1` 16-byte net layout).
///
/// `port_ids` is the expected membership list. `SOR1` stores it immediately
/// after the net directory (Section 3b) so decode/verify can check
/// connectivity without inferring members from leftover wires.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RoutedNet {
    pub net_id: u32,
    pub kind: u8,
    pub layer: u8,
    pub seg_start: u32,
    pub seg_count: u32,
    pub port_ids: Vec<u32>,
}

/// Orthogonal wire/bus segment (matches `SOR1` 24-byte segment layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WireSegment {
    pub x0: i32,
    pub y0: i32,
    pub x1: i32,
    pub y1: i32,
    pub net_id: u32,
    pub layer: u8,
    pub flags: u8, // bit0 = bus, bit1 = sleeve_ortho
}

/// Explicit layer-transition via (matches `SOR1` 16-byte via layout).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Via {
    pub x: i32,
    pub y: i32,
    pub net_id: u32,
    pub from_layer: u8,
    pub to_layer: u8,
}

/// Rendered tile-center chain cell for grid-oriented hosts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BeltCell {
    pub x: i32,
    pub y: i32,
    pub incoming: Option<Side>,
    pub outgoing: Option<Side>,
    pub layer: u8,
    pub is_via: bool,
    pub net_id: u32,
}

/// One semantic-zoom quadtree tile record (matches `SOR1` 24-byte tile header).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TileRecord {
    pub z: u8,
    pub flags: u8,
    pub tx: u32,
    pub ty: u32,
    pub node_ids: Vec<u32>,
}

/// Semantic-zoom tile pyramid.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct TilePyramid {
    pub max_zoom: u8,
    pub tiles: Vec<TileRecord>,
}

/// Round-trip geometric connectivity certificate report.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CertificateReport {
    pub certified: bool,
    pub missing_links: usize,
    pub unintended_shorts: usize,
    pub node_overlaps: usize,
    pub illegal_shared_segments: usize,
    pub dangling_stubs: usize,
    pub wire_node_hits: usize,
}

/// Complete routed diagram and optional tile pyramid.
#[derive(Clone, Debug, PartialEq)]
pub struct RoutedDiagram {
    pub flags: u8,
    pub route_mode: RouteMode,
    pub layer_count: u8,
    pub tile_size_m: f32,
    pub target_aspect_ratio: f32,
    pub bounds_w: i32,
    pub bounds_h: i32,
    pub crossing_count: u32,
    pub nodes: Vec<PlacedNode>,
    pub ports: Vec<PlacedPort>,
    pub nets: Vec<RoutedNet>,
    pub segments: Vec<WireSegment>,
    pub vias: Vec<Via>,
    pub cells: Vec<BeltCell>,
    pub pyramid: TilePyramid,
}

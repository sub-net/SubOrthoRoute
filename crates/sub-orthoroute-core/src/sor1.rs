//! Little-endian `SOR1` binary container with exact 64-byte header, 8-byte aligned
//! sequential sections, CRC-32C trailer, and overflow-safe 32-bit (`wasm32`) bounds checks.

use alloc::collections::BTreeSet;
use alloc::vec;
use alloc::vec::Vec;

use crate::crc32c::crc32c;
use crate::{
    PlacedNode, PlacedPort, RouteError, RouteMode, RoutedDiagram, RoutedNet, Side, TilePyramid,
    TileRecord, Via, WireSegment, KNOWN_HEADER_FLAGS, MAX_NETS, MAX_NODES, MAX_PAYLOAD_BYTES,
    MAX_PORTS, MAX_SEGMENTS, MAX_TILES, MAX_TILE_ITEMS, MAX_VIAS, MAX_ZOOM, SOR1_HEADER_LEN,
    SOR1_MAGIC, SOR1_PORT_STRIDE, SOR1_VERSION,
};

/// Parsed 64-byte `SOR1` header.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sor1Header {
    pub version: u8,
    pub flags: u8,
    pub route_mode: RouteMode,
    pub layer_count: u8,
    pub node_count: u32,
    pub port_count: u32,
    pub net_count: u32,
    pub segment_count: u32,
    pub crossing_count: u32,
    pub via_count: u32,
    pub tile_count: u32,
    pub tile_size_m: f32,
    pub target_aspect_ratio: f32,
    pub layout_bounds_w: i32,
    pub layout_bounds_h: i32,
    pub payload_len: u64,
    pub header_crc32c: u32,
}

#[inline]
fn r_u16(b: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}
#[inline]
fn r_u32(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
#[inline]
fn r_i32(b: &[u8], off: usize) -> i32 {
    i32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
#[inline]
fn r_u64(b: &[u8], off: usize) -> u64 {
    u64::from_le_bytes([
        b[off],
        b[off + 1],
        b[off + 2],
        b[off + 3],
        b[off + 4],
        b[off + 5],
        b[off + 6],
        b[off + 7],
    ])
}
#[inline]
fn r_f32(b: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

/// Parse and validate the 64-byte `SOR1` header without allocating.
pub fn parse_sor1_header(bytes: &[u8]) -> Result<Sor1Header, RouteError> {
    if bytes.len() < SOR1_HEADER_LEN {
        return Err(RouteError::TruncatedInput);
    }
    if bytes[0..4] != SOR1_MAGIC {
        return Err(RouteError::InvalidMagic);
    }
    let stored_hcrc = r_u32(bytes, 60);
    if crc32c(&bytes[0..60]) != stored_hcrc {
        return Err(RouteError::HeaderCrcMismatch);
    }
    let version = bytes[4];
    if version != SOR1_VERSION {
        return Err(RouteError::UnsupportedVersion);
    }
    let flags = bytes[5];
    if (flags & !KNOWN_HEADER_FLAGS) != 0 {
        return Err(RouteError::InvalidHeader);
    }
    let route_mode = RouteMode::from_u8(bytes[6])?;
    let layer_count = bytes[7];
    if layer_count == 0 || layer_count > 16 {
        return Err(RouteError::InvalidLayerCount);
    }
    let node_count = r_u32(bytes, 8);
    let port_count = r_u32(bytes, 12);
    let net_count = r_u32(bytes, 16);
    let segment_count = r_u32(bytes, 20);
    let crossing_count = r_u32(bytes, 24);
    let via_count = r_u32(bytes, 28);
    let tile_count = r_u32(bytes, 32);
    if node_count as usize > MAX_NODES
        || port_count as usize > MAX_PORTS
        || net_count as usize > MAX_NETS
        || segment_count as usize > MAX_SEGMENTS
        || via_count as usize > MAX_VIAS
        || tile_count as usize > MAX_TILES
    {
        return Err(RouteError::PayloadTooLarge);
    }
    let tile_size_m = r_f32(bytes, 36);
    let target_aspect_ratio = r_f32(bytes, 40);
    if !tile_size_m.is_finite() || tile_size_m <= 0.0 {
        return Err(RouteError::InvalidScale);
    }
    if !target_aspect_ratio.is_finite() || target_aspect_ratio < 0.0 {
        return Err(RouteError::InvalidHeader);
    }
    let layout_bounds_w = r_i32(bytes, 44);
    let layout_bounds_h = r_i32(bytes, 48);
    let payload_len = r_u64(bytes, 52);
    if payload_len > MAX_PAYLOAD_BYTES as u64 {
        return Err(RouteError::PayloadTooLarge);
    }

    Ok(Sor1Header {
        version,
        flags,
        route_mode,
        layer_count,
        node_count,
        port_count,
        net_count,
        segment_count,
        crossing_count,
        via_count,
        tile_count,
        tile_size_m,
        target_aspect_ratio,
        layout_bounds_w,
        layout_bounds_h,
        payload_len,
        header_crc32c: stored_hcrc,
    })
}

fn pad8(payload: &mut Vec<u8>) {
    let pad = (8 - (payload.len() % 8)) % 8;
    if pad > 0 {
        payload.resize(payload.len() + pad, 0);
    }
}

/// Encode a `RoutedDiagram` into deterministic little-endian `SOR1` bytes.
pub fn encode_sor1(d: &RoutedDiagram) -> Result<Vec<u8>, RouteError> {
    if (d.flags & !KNOWN_HEADER_FLAGS) != 0 {
        return Err(RouteError::InvalidHeader);
    }
    if d.layer_count == 0 || d.layer_count > 16 {
        return Err(RouteError::InvalidLayerCount);
    }
    if !d.tile_size_m.is_finite() || d.tile_size_m <= 0.0 {
        return Err(RouteError::InvalidScale);
    }
    if !d.target_aspect_ratio.is_finite() || d.target_aspect_ratio < 0.0 {
        return Err(RouteError::InvalidHeader);
    }
    if d.pyramid.max_zoom > MAX_ZOOM {
        return Err(RouteError::InvalidMaxZoom);
    }
    if d.nodes.len() > MAX_NODES
        || d.ports.len() > MAX_PORTS
        || d.nets.len() > MAX_NETS
        || d.segments.len() > MAX_SEGMENTS
        || d.vias.len() > MAX_VIAS
        || d.pyramid.tiles.len() > MAX_TILES
    {
        return Err(RouteError::PayloadTooLarge);
    }
    if !crate::verify::placed_hierarchy_is_valid(&d.nodes) {
        return Err(RouteError::InvalidGraph);
    }
    let mut node_ids = BTreeSet::new();
    for n in &d.nodes {
        if n.w == 0 || n.h == 0 {
            return Err(RouteError::ZeroSizeNode);
        }
        node_ids.insert(n.id);
    }
    let mut port_ids = BTreeSet::new();
    for p in &d.ports {
        if !port_ids.insert(p.id) {
            return Err(RouteError::DuplicateId);
        }
        if !node_ids.contains(&p.node_id) {
            return Err(RouteError::InvalidGraph);
        }
    }

    let mut payload = Vec::new();

    // 1. Nodes (32 bytes each)
    for n in &d.nodes {
        payload.extend_from_slice(&n.id.to_le_bytes());
        payload.extend_from_slice(&n.parent_id.to_le_bytes());
        payload.extend_from_slice(&n.x.to_le_bytes());
        payload.extend_from_slice(&n.y.to_le_bytes());
        payload.extend_from_slice(&n.w.to_le_bytes());
        payload.extend_from_slice(&n.h.to_le_bytes());
        payload.extend_from_slice(&n.kind.to_le_bytes());
        payload.extend_from_slice(&0u16.to_le_bytes());
        payload.extend_from_slice(&n.rank_score.to_le_bytes());
    }

    // 2. Ports (32 bytes each, including the stable port id)
    for p in &d.ports {
        payload.extend_from_slice(&p.id.to_le_bytes());
        payload.extend_from_slice(&p.node_id.to_le_bytes());
        payload.extend_from_slice(&p.group_id.to_le_bytes());
        payload.extend_from_slice(&p.offset.to_le_bytes());
        payload.extend_from_slice(&p.x.to_le_bytes());
        payload.extend_from_slice(&p.y.to_le_bytes());
        payload.push(p.side as u8);
        payload.push(p.flags);
        payload.extend_from_slice(&0u16.to_le_bytes());
        payload.extend_from_slice(&0u32.to_le_bytes());
    }

    // 3. Nets (16 bytes each)
    let mut net_ids = BTreeSet::new();
    for net in &d.nets {
        if !net_ids.insert(net.net_id) {
            return Err(RouteError::DuplicateId);
        }
        if net.port_ids.len() < 2 {
            return Err(RouteError::InvalidGraph);
        }
        if net.layer >= d.layer_count {
            return Err(RouteError::InvalidLayerCount);
        }
        let end = net
            .seg_start
            .checked_add(net.seg_count)
            .ok_or(RouteError::AllocationLimit)?;
        if end as usize > d.segments.len() {
            return Err(RouteError::InvalidGeometry);
        }
        payload.extend_from_slice(&net.net_id.to_le_bytes());
        payload.push(net.kind);
        payload.push(net.layer);
        payload.extend_from_slice(&0u16.to_le_bytes());
        payload.extend_from_slice(&net.seg_start.to_le_bytes());
        payload.extend_from_slice(&net.seg_count.to_le_bytes());
    }

    // 3b. Expected net-to-port memberships (u32 count + u32 ids per net).
    let mut membership_words = 0usize;
    for net in &d.nets {
        membership_words = membership_words
            .checked_add(1)
            .and_then(|v| v.checked_add(net.port_ids.len()))
            .ok_or(RouteError::AllocationLimit)?;
        if membership_words > MAX_PORTS {
            return Err(RouteError::PayloadTooLarge);
        }
        payload.extend_from_slice(&(net.port_ids.len() as u32).to_le_bytes());
        let mut seen = BTreeSet::new();
        for &pid in &net.port_ids {
            if !port_ids.contains(&pid) {
                return Err(RouteError::MissingPort);
            }
            if !seen.insert(pid) {
                return Err(RouteError::DuplicateId);
            }
            payload.extend_from_slice(&pid.to_le_bytes());
        }
    }

    // 4. Segments (24 bytes each)
    for s in &d.segments {
        if s.x0 != s.x1 && s.y0 != s.y1 {
            return Err(RouteError::InvalidGeometry);
        }
        if s.layer >= d.layer_count {
            return Err(RouteError::InvalidLayerCount);
        }
        payload.extend_from_slice(&s.x0.to_le_bytes());
        payload.extend_from_slice(&s.y0.to_le_bytes());
        payload.extend_from_slice(&s.x1.to_le_bytes());
        payload.extend_from_slice(&s.y1.to_le_bytes());
        payload.extend_from_slice(&s.net_id.to_le_bytes());
        payload.push(s.layer);
        payload.push(s.flags);
        payload.extend_from_slice(&0u16.to_le_bytes());
    }

    // 5. Vias (16 bytes each)
    for v in &d.vias {
        if v.from_layer >= d.layer_count || v.to_layer >= d.layer_count {
            return Err(RouteError::InvalidLayerCount);
        }
        payload.extend_from_slice(&v.x.to_le_bytes());
        payload.extend_from_slice(&v.y.to_le_bytes());
        payload.extend_from_slice(&v.net_id.to_le_bytes());
        payload.push(v.from_layer);
        payload.push(v.to_layer);
        payload.extend_from_slice(&0u16.to_le_bytes());
    }

    // 6. Tiles (24 bytes each + u32 item list + 0..7 pad bytes to 8-byte alignment)
    let mut item_offset = 0u32;
    let mut item_sum = 0usize;
    for t in &d.pyramid.tiles {
        if t.z > MAX_ZOOM {
            return Err(RouteError::InvalidMaxZoom);
        }
        let item_count = t.node_ids.len() as u32;
        item_sum = item_sum
            .checked_add(t.node_ids.len())
            .ok_or(RouteError::AllocationLimit)?;
        if item_sum > MAX_TILE_ITEMS {
            return Err(RouteError::PayloadTooLarge);
        }
        payload.push(t.z);
        payload.push(t.flags);
        payload.extend_from_slice(&0u16.to_le_bytes());
        payload.extend_from_slice(&t.tx.to_le_bytes());
        payload.extend_from_slice(&t.ty.to_le_bytes());
        payload.extend_from_slice(&item_offset.to_le_bytes());
        payload.extend_from_slice(&item_count.to_le_bytes());
        payload.extend_from_slice(&0u32.to_le_bytes());
        item_offset = item_offset
            .checked_add(item_count)
            .ok_or(RouteError::PayloadTooLarge)?;
    }
    for t in &d.pyramid.tiles {
        for &nid in &t.node_ids {
            payload.extend_from_slice(&nid.to_le_bytes());
        }
    }
    pad8(&mut payload);

    if payload.len() > MAX_PAYLOAD_BYTES {
        return Err(RouteError::PayloadTooLarge);
    }
    let payload_crc = crc32c(&payload);

    let mut out = vec![0u8; SOR1_HEADER_LEN];
    out[0..4].copy_from_slice(&SOR1_MAGIC);
    out[4] = SOR1_VERSION;
    out[5] = d.flags;
    out[6] = d.route_mode as u8;
    out[7] = d.layer_count;
    out[8..12].copy_from_slice(&(d.nodes.len() as u32).to_le_bytes());
    out[12..16].copy_from_slice(&(d.ports.len() as u32).to_le_bytes());
    out[16..20].copy_from_slice(&(d.nets.len() as u32).to_le_bytes());
    out[20..24].copy_from_slice(&(d.segments.len() as u32).to_le_bytes());
    out[24..28].copy_from_slice(&d.crossing_count.to_le_bytes());
    out[28..32].copy_from_slice(&(d.vias.len() as u32).to_le_bytes());
    out[32..36].copy_from_slice(&(d.pyramid.tiles.len() as u32).to_le_bytes());
    out[36..40].copy_from_slice(&d.tile_size_m.to_le_bytes());
    out[40..44].copy_from_slice(&d.target_aspect_ratio.to_le_bytes());
    out[44..48].copy_from_slice(&d.bounds_w.to_le_bytes());
    out[48..52].copy_from_slice(&d.bounds_h.to_le_bytes());
    out[52..60].copy_from_slice(&(payload.len() as u64).to_le_bytes());
    let hcrc = crc32c(&out[0..60]);
    out[60..64].copy_from_slice(&hcrc.to_le_bytes());
    out.extend_from_slice(&payload);
    out.extend_from_slice(&payload_crc.to_le_bytes());
    Ok(out)
}

/// Decode and validate a complete `SOR1` container with 32-bit overflow safety.
pub fn decode_sor1(bytes: &[u8]) -> Result<RoutedDiagram, RouteError> {
    let hdr = parse_sor1_header(bytes)?;
    let payload_len = usize::try_from(hdr.payload_len).map_err(|_| RouteError::AllocationLimit)?;
    let payload_end = SOR1_HEADER_LEN
        .checked_add(payload_len)
        .ok_or(RouteError::AllocationLimit)?;
    let total_expected = payload_end
        .checked_add(4)
        .ok_or(RouteError::AllocationLimit)?;
    if bytes.len() < total_expected {
        return Err(RouteError::TruncatedInput);
    }
    if bytes.len() > total_expected {
        return Err(RouteError::TrailingBytes);
    }
    let payload = &bytes[SOR1_HEADER_LEN..payload_end];
    let stored_pcrc = r_u32(bytes, payload_end);
    if crc32c(payload) != stored_pcrc {
        return Err(RouteError::PayloadCrcMismatch);
    }

    let mut pos = 0usize;
    let take = |pos: &mut usize, count: usize, stride: usize| -> Result<usize, RouteError> {
        let sz = count
            .checked_mul(stride)
            .ok_or(RouteError::AllocationLimit)?;
        let end = pos.checked_add(sz).ok_or(RouteError::AllocationLimit)?;
        if end > payload.len() {
            return Err(RouteError::TruncatedInput);
        }
        let start = *pos;
        *pos = end;
        Ok(start)
    };

    let n_start = take(&mut pos, hdr.node_count as usize, 32)?;
    let mut nodes = Vec::with_capacity(hdr.node_count as usize);
    let mut node_ids = BTreeSet::new();
    for i in 0..hdr.node_count as usize {
        let o = n_start + i * 32;
        let w = r_u32(payload, o + 16);
        let h = r_u32(payload, o + 20);
        if w == 0 || h == 0 {
            return Err(RouteError::ZeroSizeNode);
        }
        let id = r_u32(payload, o);
        if !node_ids.insert(id) {
            return Err(RouteError::DuplicateId);
        }
        if id == u32::MAX {
            return Err(RouteError::InvalidGraph);
        }
        nodes.push(PlacedNode {
            id,
            parent_id: r_u32(payload, o + 4),
            x: r_i32(payload, o + 8),
            y: r_i32(payload, o + 12),
            w,
            h,
            kind: r_u16(payload, o + 24),
            rank_score: r_u32(payload, o + 28),
        });
    }
    if !crate::verify::placed_hierarchy_is_valid(&nodes) {
        return Err(RouteError::InvalidGraph);
    }

    let p_start = take(&mut pos, hdr.port_count as usize, SOR1_PORT_STRIDE)?;
    let mut ports = Vec::with_capacity(hdr.port_count as usize);
    let mut port_ids = BTreeSet::new();
    for i in 0..hdr.port_count as usize {
        let o = p_start + i * SOR1_PORT_STRIDE;
        let id = r_u32(payload, o);
        if !port_ids.insert(id) {
            return Err(RouteError::DuplicateId);
        }
        let node_id = r_u32(payload, o + 4);
        if !node_ids.contains(&node_id) {
            return Err(RouteError::InvalidGraph);
        }
        ports.push(PlacedPort {
            id,
            node_id,
            group_id: r_u32(payload, o + 8),
            offset: r_u32(payload, o + 12),
            x: r_i32(payload, o + 16),
            y: r_i32(payload, o + 20),
            side: Side::from_u8(payload[o + 24])?,
            flags: payload[o + 25],
        });
    }

    let net_start = take(&mut pos, hdr.net_count as usize, 16)?;
    let mut nets = Vec::with_capacity(hdr.net_count as usize);
    let mut net_ids = BTreeSet::new();
    for i in 0..hdr.net_count as usize {
        let o = net_start + i * 16;
        let net_id = r_u32(payload, o);
        if !net_ids.insert(net_id) {
            return Err(RouteError::DuplicateId);
        }
        let layer = payload[o + 5];
        if layer >= hdr.layer_count {
            return Err(RouteError::InvalidLayerCount);
        }
        let seg_start = r_u32(payload, o + 8);
        let seg_count = r_u32(payload, o + 12);
        let end = seg_start
            .checked_add(seg_count)
            .ok_or(RouteError::AllocationLimit)?;
        if end > hdr.segment_count {
            return Err(RouteError::InvalidGeometry);
        }
        nets.push(RoutedNet {
            net_id,
            kind: payload[o + 4],
            layer,
            seg_start,
            seg_count,
            port_ids: Vec::new(),
        });
    }

    let mut membership_words = 0usize;
    for net in &mut nets {
        if pos.checked_add(4).ok_or(RouteError::AllocationLimit)? > payload.len() {
            return Err(RouteError::TruncatedInput);
        }
        let count = r_u32(payload, pos) as usize;
        pos += 4;
        if count < 2 {
            return Err(RouteError::InvalidGeometry);
        }
        membership_words = membership_words
            .checked_add(1)
            .and_then(|v| v.checked_add(count))
            .ok_or(RouteError::AllocationLimit)?;
        if membership_words > MAX_PORTS {
            return Err(RouteError::PayloadTooLarge);
        }
        let bytes = count.checked_mul(4).ok_or(RouteError::AllocationLimit)?;
        let end = pos.checked_add(bytes).ok_or(RouteError::AllocationLimit)?;
        if end > payload.len() {
            return Err(RouteError::TruncatedInput);
        }
        let mut ids = Vec::with_capacity(count);
        let mut seen = BTreeSet::new();
        for i in 0..count {
            let pid = r_u32(payload, pos + i * 4);
            if !port_ids.contains(&pid) {
                return Err(RouteError::MissingPort);
            }
            if !seen.insert(pid) {
                return Err(RouteError::DuplicateId);
            }
            ids.push(pid);
        }
        pos = end;
        net.port_ids = ids;
    }

    let s_start = take(&mut pos, hdr.segment_count as usize, 24)?;
    let mut segments = Vec::with_capacity(hdr.segment_count as usize);
    for i in 0..hdr.segment_count as usize {
        let o = s_start + i * 24;
        let layer = payload[o + 20];
        if layer >= hdr.layer_count {
            return Err(RouteError::InvalidLayerCount);
        }
        let x0 = r_i32(payload, o);
        let y0 = r_i32(payload, o + 4);
        let x1 = r_i32(payload, o + 8);
        let y1 = r_i32(payload, o + 12);
        if x0 != x1 && y0 != y1 {
            return Err(RouteError::InvalidGeometry);
        }
        let net_id = r_u32(payload, o + 16);
        if !net_ids.is_empty() && !net_ids.contains(&net_id) {
            return Err(RouteError::InvalidGeometry);
        }
        segments.push(WireSegment {
            x0,
            y0,
            x1,
            y1,
            net_id,
            layer,
            flags: payload[o + 21],
        });
    }

    let mut covered = vec![false; segments.len()];
    for net in &nets {
        let start = net.seg_start as usize;
        let end = start + net.seg_count as usize;
        for (i, seg) in segments[start..end].iter().enumerate() {
            if covered[start + i] {
                return Err(RouteError::InvalidGeometry);
            }
            covered[start + i] = true;
            if seg.net_id != net.net_id {
                return Err(RouteError::InvalidGeometry);
            }
        }
    }
    if covered.iter().any(|&c| !c) {
        return Err(RouteError::InvalidGeometry);
    }

    let v_start = take(&mut pos, hdr.via_count as usize, 16)?;
    let mut vias = Vec::with_capacity(hdr.via_count as usize);
    for i in 0..hdr.via_count as usize {
        let o = v_start + i * 16;
        let from_layer = payload[o + 12];
        let to_layer = payload[o + 13];
        if from_layer >= hdr.layer_count || to_layer >= hdr.layer_count {
            return Err(RouteError::InvalidLayerCount);
        }
        vias.push(Via {
            x: r_i32(payload, o),
            y: r_i32(payload, o + 4),
            net_id: r_u32(payload, o + 8),
            from_layer,
            to_layer,
        });
    }

    let t_start = take(&mut pos, hdr.tile_count as usize, 24)?;
    let mut tile_metas: Vec<(u8, u8, u32, u32, usize, usize)> =
        Vec::with_capacity(hdr.tile_count as usize);
    let mut expect_off = 0usize;
    let mut item_sum = 0usize;
    for i in 0..hdr.tile_count as usize {
        let o = t_start + i * 24;
        let z = payload[o];
        if z > MAX_ZOOM {
            return Err(RouteError::InvalidMaxZoom);
        }
        let flags = payload[o + 1];
        let tx = r_u32(payload, o + 4);
        let ty = r_u32(payload, o + 8);
        let item_off = r_u32(payload, o + 12) as usize;
        let item_cnt = r_u32(payload, o + 16) as usize;
        if item_off != expect_off {
            return Err(RouteError::InvalidGeometry);
        }
        item_sum = item_sum
            .checked_add(item_cnt)
            .ok_or(RouteError::AllocationLimit)?;
        if item_sum > MAX_TILE_ITEMS {
            return Err(RouteError::PayloadTooLarge);
        }
        expect_off = item_sum;
        tile_metas.push((z, flags, tx, ty, item_off, item_cnt));
    }

    let items_start = take(&mut pos, item_sum, 4)?;
    let mut tiles = Vec::with_capacity(hdr.tile_count as usize);
    let mut max_zoom = 0u8;
    for (z, flags, tx, ty, item_off, item_cnt) in tile_metas {
        max_zoom = max_zoom.max(z);
        let mut node_ids_t = Vec::with_capacity(item_cnt);
        for k in 0..item_cnt {
            let nid = r_u32(payload, items_start + (item_off + k) * 4);
            if !node_ids.contains(&nid) {
                return Err(RouteError::InvalidGeometry);
            }
            node_ids_t.push(nid);
        }
        tiles.push(TileRecord {
            z,
            flags,
            tx,
            ty,
            node_ids: node_ids_t,
        });
    }

    let remain = payload.len().saturating_sub(pos);
    if remain >= 8 {
        return Err(RouteError::TrailingBytes);
    }
    if payload[pos..].iter().any(|&b| b != 0) {
        return Err(RouteError::TrailingBytes);
    }

    Ok(RoutedDiagram {
        flags: hdr.flags,
        route_mode: hdr.route_mode,
        layer_count: hdr.layer_count,
        tile_size_m: hdr.tile_size_m,
        target_aspect_ratio: hdr.target_aspect_ratio,
        bounds_w: hdr.layout_bounds_w,
        bounds_h: hdr.layout_bounds_h,
        crossing_count: hdr.crossing_count,
        nodes,
        ports,
        nets,
        segments,
        vias,
        cells: Vec::new(),
        pyramid: TilePyramid { max_zoom, tiles },
    })
}

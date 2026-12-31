//! Portable SIMD primitives with zero-`unsafe` scalar fallbacks.
//!
//! When `--features simd` is disabled, this module compiles under
//! `#![forbid(unsafe_code)]` with scalar implementations.
//! When `--features simd` is enabled:
//! - `x86_64` + `std`: runtime dispatch across AVX-512, GFNI, AVX2, SSE4.2, SSE4.1, SSE2
//! - `x86_64` + `no_std`: compile-time `target_feature`, gated on `sse2` so
//!   soft-float `x86_64-unknown-none` still builds
//! - `aarch64`: runtime NEON with `std`, compile-time NEON otherwise
//! - `wasm32`: `simd128` when that feature is enabled
//!
//! Every kernel stays bit-exact with the scalar reference.

#![allow(dead_code)]
#![allow(unused_unsafe)]

use crate::crc32c::{crc32c_scalar, TABLE};

/// Human-readable name of the active SIMD backend.
#[inline]
pub fn simd_backend_name() -> &'static str {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
    {
        if has_avx512() {
            "avx512"
        } else if has_avx2() {
            "avx2"
        } else if has_sse42() {
            "sse4.2"
        } else if has_sse41() {
            "sse4.1"
        } else {
            "sse2"
        }
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "aarch64",
        any(feature = "std", target_feature = "neon")
    ))]
    {
        #[cfg(feature = "std")]
        if !std::arch::is_aarch64_feature_detected!("neon") {
            return "scalar";
        }
        "neon"
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        "wasm-simd128"
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(
            feature = "simd",
            target_arch = "aarch64",
            any(feature = "std", target_feature = "neon")
        ),
        all(feature = "simd", target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        "scalar"
    }
}

#[inline]
fn has_sse2() -> bool {
    cfg!(all(
        feature = "simd",
        target_arch = "x86_64",
        target_feature = "sse2"
    ))
}

#[inline]
fn has_sse41() -> bool {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse4.1"))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(target_feature = "sse4.1"),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("sse4.1")
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse4.1"),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(target_feature = "sse4.1"),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
}

#[inline]
fn has_sse42() -> bool {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse4.2"))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(target_feature = "sse4.2"),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("sse4.2")
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse4.2"),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(target_feature = "sse4.2"),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
}

#[inline]
fn has_pclmul() -> bool {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "pclmulqdq"))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(target_feature = "pclmulqdq"),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("pclmulqdq")
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "pclmulqdq"),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(target_feature = "pclmulqdq"),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
}

#[inline]
fn has_avx2() -> bool {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "avx2"))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(target_feature = "avx2"),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("avx2")
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "avx2"),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(target_feature = "avx2"),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
}

#[inline]
fn has_avx512() -> bool {
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        target_feature = "avx512f",
        target_feature = "avx512bw",
        target_feature = "avx512vl"
    ))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(all(
            target_feature = "avx512f",
            target_feature = "avx512bw",
            target_feature = "avx512vl"
        )),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("avx512f")
            && std::is_x86_feature_detected!("avx512bw")
            && std::is_x86_feature_detected!("avx512vl")
    }
    #[cfg(not(any(
        all(
            feature = "simd",
            target_arch = "x86_64",
            target_feature = "avx512f",
            target_feature = "avx512bw",
            target_feature = "avx512vl"
        ),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(all(
                target_feature = "avx512f",
                target_feature = "avx512bw",
                target_feature = "avx512vl"
            )),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
}

#[inline]
fn has_gfni() -> bool {
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        target_feature = "gfni",
        target_feature = "sse4.1"
    ))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(all(target_feature = "gfni", target_feature = "sse4.1")),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("gfni") && std::is_x86_feature_detected!("sse4.1")
    }
    #[cfg(not(any(
        all(
            feature = "simd",
            target_arch = "x86_64",
            target_feature = "gfni",
            target_feature = "sse4.1"
        ),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(all(target_feature = "gfni", target_feature = "sse4.1")),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
}

fn assert_aabb_lens(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) {
    assert_eq!(xs.len(), ys.len(), "AABB slice lengths must match");
    assert_eq!(xs.len(), xe.len(), "AABB slice lengths must match");
    assert_eq!(xs.len(), ye.len(), "AABB slice lengths must match");
}

/// CRC-32C with architecture dispatch. Bit-exact with [`crc32c_scalar`].
pub fn crc32c(data: &[u8]) -> u32 {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
    {
        if data.len() >= 64 && has_pclmul() && has_sse42() {
            // SAFETY: `has_pclmul` and `has_sse42` prove the ISA. The kernel reads
            // only `data` bytes, uses unaligned loads, and does not alias `data`.
            return unsafe { x86::crc32c_pclmul(data) };
        }
        if has_sse42() {
            // SAFETY: SSE4.2 CRC32 is available. Loads stay inside `data`.
            return unsafe { x86::crc32c_sse42(data) };
        }
        if has_gfni() && has_sse2() && has_sse41() {
            // SAFETY: GFNI, SSE2, and SSE4.1 are available. The kernel reads only `data`.
            return unsafe { x86::crc32c_gfni(data) };
        }
        crc32c_scalar(data)
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "aarch64",
        any(feature = "std", target_feature = "neon")
    ))]
    {
        neon::crc32c_neon(data)
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        wasm::crc32c_simd128(data)
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(
            feature = "simd",
            target_arch = "aarch64",
            any(feature = "std", target_feature = "neon")
        ),
        all(feature = "simd", target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        crc32c_scalar(data)
    }
}

/// Count pairwise AABB overlaps. Boxes are inclusive-exclusive `[x, xe) x [y, ye)`.
pub fn count_aabb_overlaps(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
    assert_aabb_lens(xs, ys, xe, ye);
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
    {
        if has_avx512() {
            // SAFETY: AVX-512F is available. Equal lengths were asserted above.
            return unsafe { x86::count_aabb_avx512(xs, ys, xe, ye) };
        }
        if has_avx2() {
            // SAFETY: AVX2 is available. Equal lengths were asserted above.
            return unsafe { x86::count_aabb_avx2(xs, ys, xe, ye) };
        }
        // SSE4.1 and SSE4.2 share the SSE2 signed i32 comparison kernel.
        // SAFETY: SSE2 is a compile-time requirement and lengths are equal.
        unsafe { x86::count_aabb_sse2(xs, ys, xe, ye) }
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "aarch64",
        any(feature = "std", target_feature = "neon")
    ))]
    {
        #[cfg(feature = "std")]
        if !std::arch::is_aarch64_feature_detected!("neon") {
            return count_aabb_overlaps_scalar(xs, ys, xe, ye);
        }
        // SAFETY: NEON is available and lengths are equal.
        unsafe { neon::count_aabb_neon(xs, ys, xe, ye) }
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        // SAFETY: simd128 is a compile-time target feature. Equal lengths were asserted.
        unsafe { wasm::count_aabb_simd128(xs, ys, xe, ye) }
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(
            feature = "simd",
            target_arch = "aarch64",
            any(feature = "std", target_feature = "neon")
        ),
        all(feature = "simd", target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        count_aabb_overlaps_scalar(xs, ys, xe, ye)
    }
}

/// Count illegal collinear overlaps among non-bus segments of different nets.
pub fn count_illegal_interval_overlaps(list: &[(i32, i32, u32, u8)]) -> usize {
    if list.len() > 512 {
        return interval_sweep(list);
    }
    if list.len() < 16 {
        return count_illegal_interval_overlaps_scalar(list);
    }
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
    {
        if has_avx512() {
            // SAFETY: all three required AVX-512 features are available.
            return unsafe { x86::count_intervals_avx512(list) };
        }
        if has_avx2() {
            // SAFETY: AVX2 is available. The kernel reads only `list` items.
            return unsafe { x86::count_intervals_avx2(list) };
        }
        // SAFETY: SSE2 is a compile-time requirement, also covering SSE4.x.
        unsafe { x86::count_intervals_sse2(list) }
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "aarch64",
        any(feature = "std", target_feature = "neon")
    ))]
    {
        #[cfg(feature = "std")]
        if !std::arch::is_aarch64_feature_detected!("neon") {
            return count_illegal_interval_overlaps_scalar(list);
        }
        // SAFETY: NEON is available.
        unsafe { neon::count_intervals_neon(list) }
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        // SAFETY: simd128 is enabled at compile time. The kernel reads only `list`.
        unsafe { wasm::count_intervals_simd128(list) }
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(
            feature = "simd",
            target_arch = "aarch64",
            any(feature = "std", target_feature = "neon")
        ),
        all(feature = "simd", target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        count_illegal_interval_overlaps_scalar(list)
    }
}

/// Count open overlaps in a long line in O(n log n). At each start all
/// previous starts except already closed intervals overlap it. Subtract
/// within-net counts using the same sweep. Use u64 before subtraction on wasm32.
fn interval_sweep(list: &[(i32, i32, u32, u8)]) -> usize {
    fn pairs(sorted: &[(i32, i32, u32)], ends: &mut alloc::vec::Vec<i32>) -> u64 {
        ends.clear();
        ends.extend(sorted.iter().map(|s| s.1));
        ends.sort_unstable();
        let mut closed = 0;
        let mut count = 0;
        for (i, &(lo, _, _)) in sorted.iter().enumerate() {
            while ends[closed] <= lo {
                closed += 1;
            }
            count += (i - closed) as u64;
        }
        count
    }
    let mut spans: alloc::vec::Vec<_> = list
        .iter()
        .filter_map(|&(a, b, id, f)| (f & 1 == 0 && a < b).then_some((a, b, id)))
        .collect();
    spans.sort_unstable_by_key(|s| s.0);
    let mut ends = alloc::vec::Vec::with_capacity(spans.len());
    let mut count = pairs(&spans, &mut ends);
    spans.sort_unstable_by_key(|s| (s.2, s.0));
    for group in spans.chunk_by(|a, b| a.2 == b.2) {
        if group.len() > 1 {
            count -= pairs(group, &mut ends);
        }
    }
    count as usize
}

/// Pack once per line, discarding buses and empty/reversed intervals. For
/// nonempty intervals two strict comparisons suffice. Filter same-net lanes
/// before the horizontal reduction, including all 32 bits of the net id.
#[inline(always)]
fn interval_blocks<const N: usize>(
    list: &[(i32, i32, u32, u8)],
    block: impl Fn(i32, i32, i32, &[i32; N], &[i32; N], &[i32; N]) -> u32,
) -> usize {
    let mut packed = alloc::vec![0i32; 3 * list.len()];
    let (lo, rest) = packed.split_at_mut(list.len());
    let (hi, net) = rest.split_at_mut(list.len());
    let mut n = 0;
    for &(a, b, id, f) in list {
        if f & 1 == 0 && a < b {
            lo[n] = a;
            hi[n] = b;
            net[n] = id as i32;
            n += 1;
        }
    }
    let mut count = 0;
    for i in 0..n {
        let mut j = i + 1;
        while j + N <= n {
            count += block(
                lo[i],
                hi[i],
                net[i],
                lo[j..j + N].try_into().unwrap(),
                hi[j..j + N].try_into().unwrap(),
                net[j..j + N].try_into().unwrap(),
            ) as usize;
            j += N;
        }
        for k in j..n {
            count += usize::from((lo[i] < hi[k]) & (hi[i] > lo[k]) & (net[i] != net[k]));
        }
    }
    count
}

pub fn count_aabb_overlaps_scalar(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
    assert_aabb_lens(xs, ys, xe, ye);
    let n = xs.len();
    let mut overlaps = 0usize;
    for i in 0..n {
        for j in (i + 1)..n {
            if xs[i] < xe[j] && xe[i] > xs[j] && ys[i] < ye[j] && ye[i] > ys[j] {
                overlaps += 1;
            }
        }
    }
    overlaps
}

pub fn count_illegal_interval_overlaps_scalar(list: &[(i32, i32, u32, u8)]) -> usize {
    let mut illegal = 0usize;
    for i in 0..list.len() {
        let (a0, a1, na, fa) = list[i];
        if (fa & 1) != 0 {
            continue;
        }
        for &(b0, b1, nb, fb) in &list[i + 1..] {
            if (fb & 1) != 0 || na == nb {
                continue;
            }
            if a0.max(b0) < a1.min(b1) {
                illegal += 1;
            }
        }
    }
    illegal
}

fn crc32c_table_byte(crc: u32, b: u8) -> u32 {
    let idx = ((crc ^ (b as u32)) & 0xFF) as usize;
    TABLE[idx] ^ (crc >> 8)
}

fn crc32c_zero_byte(crc: u32) -> u32 {
    crc32c_table_byte(crc, 0)
}

fn gf2_mat_identity() -> [u32; 32] {
    let mut m = [0u32; 32];
    let mut i = 0usize;
    while i < 32 {
        m[i] = 1u32 << i;
        i += 1;
    }
    m
}

fn gf2_mat_apply(cols: &[u32; 32], mut v: u32) -> u32 {
    let mut out = 0u32;
    let mut i = 0usize;
    while i < 32 {
        if (v & 1) != 0 {
            out ^= cols[i];
        }
        v >>= 1;
        i += 1;
    }
    out
}

fn gf2_mat_mul(a: &[u32; 32], b: &[u32; 32]) -> [u32; 32] {
    let mut out = [0u32; 32];
    let mut i = 0usize;
    while i < 32 {
        out[i] = gf2_mat_apply(a, b[i]);
        i += 1;
    }
    out
}

/// Shift a CRC-32C register across `nbytes` zero bytes.
///
/// Uses GF(2) matrix exponentiation so the length stays a full `u64` and never
/// truncates to `u32` on slices of 16 GiB or more.
fn crc32c_shift_zero_bytes(crc: u32, mut nbytes: u64) -> u32 {
    if nbytes == 0 {
        return crc;
    }
    let mut op = [0u32; 32];
    let mut i = 0usize;
    while i < 32 {
        op[i] = crc32c_zero_byte(1u32 << i);
        i += 1;
    }
    let mut acc = gf2_mat_identity();
    while nbytes != 0 {
        if (nbytes & 1) != 0 {
            acc = gf2_mat_mul(&op, &acc);
        }
        op = gf2_mat_mul(&op, &op);
        nbytes >>= 1;
    }
    gf2_mat_apply(&acc, crc)
}

#[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
mod x86 {
    use super::*;
    use core::arch::x86_64::*;

    #[target_feature(enable = "sse4.2")]
    pub unsafe fn crc32c_sse42(data: &[u8]) -> u32 {
        let mut crc = !0u32;
        let mut i = 0usize;
        while i < data.len() && !(data.as_ptr() as usize + i).is_multiple_of(8) {
            // SAFETY: `i < data.len()`, so the byte load is in-bounds.
            crc = unsafe { _mm_crc32_u8(crc, *data.get_unchecked(i)) };
            i += 1;
        }
        while i + 8 <= data.len() {
            // SAFETY: `i + 8 <= data.len()`. `read_unaligned` does not require alignment.
            let v = unsafe { data.as_ptr().add(i).cast::<u64>().read_unaligned() };
            crc = unsafe { _mm_crc32_u64(crc as u64, v) as u32 };
            i += 8;
        }
        while i < data.len() {
            // SAFETY: tail index is in-bounds.
            crc = unsafe { _mm_crc32_u8(crc, *data.get_unchecked(i)) };
            i += 1;
        }
        !crc
    }

    fn bitrev32(mut x: u32) -> u32 {
        let mut y = 0u32;
        for _ in 0..32 {
            y = (y << 1) | (x & 1);
            x >>= 1;
        }
        y
    }

    fn crc_shift_bytes(crc: u32, nbytes: u64) -> u32 {
        crc32c_shift_zero_bytes(crc, nbytes)
    }

    fn reduce_poly32(mut x: u64) -> u32 {
        const PREF: u64 = 0x1_1EDC_6F41;
        for i in (32..64).rev() {
            if (x >> i) & 1 != 0 {
                x ^= PREF << (i - 32);
            }
        }
        x as u32
    }

    #[target_feature(enable = "pclmulqdq", enable = "sse2")]
    unsafe fn clmul32(a: u32, b: u32) -> u64 {
        let r = unsafe {
            _mm_clmulepi64_si128(_mm_cvtsi32_si128(a as i32), _mm_cvtsi32_si128(b as i32), 0)
        };
        unsafe { _mm_cvtsi128_si64(r) as u64 }
    }

    #[target_feature(enable = "pclmulqdq", enable = "sse2")]
    unsafe fn crc_shift_pclmul(crc: u32, nbytes: u64) -> u32 {
        if nbytes == 0 {
            return crc;
        }
        let multiplier = crc_shift_bytes(0x8000_0000, nbytes);
        let prod = unsafe { clmul32(bitrev32(crc), bitrev32(multiplier)) };
        bitrev32(reduce_poly32(prod))
    }

    #[target_feature(enable = "sse4.2", enable = "pclmulqdq")]
    pub unsafe fn crc32c_pclmul(data: &[u8]) -> u32 {
        if data.len() < 64 {
            // SAFETY: caller proved SSE4.2.
            return unsafe { crc32c_sse42(data) };
        }
        let n8 = data.len() / 8;
        let per = n8 / 4;
        if per == 0 {
            return unsafe { crc32c_sse42(data) };
        }
        let mut lanes = [0u32; 4];
        lanes[0] = !0u32;
        for (s, lane) in lanes.iter_mut().enumerate() {
            let start = s * per * 8;
            for i in 0..per {
                let off = start + i * 8;
                // SAFETY: 8-byte window is in-bounds.
                let v = unsafe { data.as_ptr().add(off).cast::<u64>().read_unaligned() };
                *lane = unsafe { _mm_crc32_u64(*lane as u64, v) as u32 };
            }
        }
        let span = (per * 8) as u64;
        let mut crc = lanes[0];
        for &lane in lanes.iter().skip(1) {
            // SAFETY: PCLMUL is enabled. The combine uses the SIMD product.
            crc = unsafe { crc_shift_pclmul(crc, span) } ^ lane;
        }
        let mut i = 4 * per * 8;
        while i < data.len() {
            // SAFETY: tail index is in-bounds.
            crc = unsafe { _mm_crc32_u8(crc, *data.get_unchecked(i)) };
            i += 1;
        }
        !crc
    }

    // CRC-32C table is linear over GF(2). Each output byte is an 8x8 affine map
    // of the input byte. Rows are stored in GFNI order so dest.bit[j] uses A.byte[7-j].
    const GFNI_ROWS: [[u8; 8]; 4] = [
        [0x6a, 0xba, 0xd2, 0xe6, 0xfc, 0x7e, 0x3f, 0x1f],
        [0x35, 0x1a, 0x82, 0xce, 0xe8, 0x74, 0xb5, 0xd5],
        [0xac, 0xd9, 0xe3, 0xfe, 0x7f, 0xb0, 0xd7, 0x6b],
        [0x8f, 0x47, 0x23, 0x11, 0x08, 0x04, 0x8d, 0x46],
    ];

    fn pack_rows(rows: [u8; 8]) -> i64 {
        let mut v = 0u64;
        for (i, r) in rows.iter().enumerate() {
            v |= (*r as u64) << (8 * i);
        }
        v as i64
    }

    #[target_feature(enable = "gfni", enable = "sse2", enable = "sse4.1")]
    unsafe fn gfni_table_lookup(idx: u8) -> u32 {
        let x = unsafe { _mm_set1_epi8(idx as i8) };
        let mut out = 0u32;
        for (b, rows) in GFNI_ROWS.iter().enumerate() {
            let mat = unsafe { _mm_set1_epi64x(pack_rows(*rows)) };
            let mixed = unsafe { _mm_gf2p8affine_epi64_epi8(x, mat, 0) };
            // `_mm_storeu_si128` needs SSE2 only. Avoid `_mm_extract_epi8` (SSE4.1).
            let mut bytes = [0u8; 16];
            unsafe { _mm_storeu_si128(bytes.as_mut_ptr().cast(), mixed) };
            out |= (bytes[0] as u32) << (8 * b);
        }
        out
    }

    #[target_feature(enable = "gfni", enable = "sse2", enable = "sse4.1")]
    pub unsafe fn crc32c_gfni(data: &[u8]) -> u32 {
        let mut crc = !0u32;
        for &b in data {
            let idx = ((crc ^ (b as u32)) & 0xFF) as u8;
            // SAFETY: GFNI is enabled. The lookup is the CRC-32C table map.
            let t = unsafe { gfni_table_lookup(idx) };
            crc = t ^ (crc >> 8);
        }
        !crc
    }

    #[target_feature(enable = "sse2")]
    pub unsafe fn count_aabb_sse2(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        let n = xs.len();
        let mut overlaps = 0usize;
        for i in 0..n {
            let mut j = i + 1;
            let ax = unsafe { _mm_set1_epi32(xs[i]) };
            let ay = unsafe { _mm_set1_epi32(ys[i]) };
            let axe = unsafe { _mm_set1_epi32(xe[i]) };
            let aye = unsafe { _mm_set1_epi32(ye[i]) };
            while j + 4 <= n {
                // SAFETY: `j + 4 <= n` and all slices have length `n`.
                let bx = unsafe { _mm_loadu_si128(xs.as_ptr().add(j).cast()) };
                let by = unsafe { _mm_loadu_si128(ys.as_ptr().add(j).cast()) };
                let bxe = unsafe { _mm_loadu_si128(xe.as_ptr().add(j).cast()) };
                let bye = unsafe { _mm_loadu_si128(ye.as_ptr().add(j).cast()) };
                let c0 = unsafe { _mm_cmpgt_epi32(bxe, ax) };
                let c1 = unsafe { _mm_cmpgt_epi32(axe, bx) };
                let c2 = unsafe { _mm_cmpgt_epi32(bye, ay) };
                let c3 = unsafe { _mm_cmpgt_epi32(aye, by) };
                let m = unsafe { _mm_and_si128(_mm_and_si128(c0, c1), _mm_and_si128(c2, c3)) };
                overlaps += unsafe { _mm_movemask_ps(_mm_castsi128_ps(m)) }.count_ones() as usize;
                j += 4;
            }
            while j < n {
                if xs[i] < xe[j] && xe[i] > xs[j] && ys[i] < ye[j] && ye[i] > ys[j] {
                    overlaps += 1;
                }
                j += 1;
            }
        }
        overlaps
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn count_aabb_avx2(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        let n = xs.len();
        let mut overlaps = 0usize;
        for i in 0..n {
            let mut j = i + 1;
            let ax = unsafe { _mm256_set1_epi32(xs[i]) };
            let ay = unsafe { _mm256_set1_epi32(ys[i]) };
            let axe = unsafe { _mm256_set1_epi32(xe[i]) };
            let aye = unsafe { _mm256_set1_epi32(ye[i]) };
            while j + 8 <= n {
                // SAFETY: `j + 8 <= n` and all slices have length `n`.
                let bx = unsafe { _mm256_loadu_si256(xs.as_ptr().add(j).cast()) };
                let by = unsafe { _mm256_loadu_si256(ys.as_ptr().add(j).cast()) };
                let bxe = unsafe { _mm256_loadu_si256(xe.as_ptr().add(j).cast()) };
                let bye = unsafe { _mm256_loadu_si256(ye.as_ptr().add(j).cast()) };
                let c0 = unsafe { _mm256_cmpgt_epi32(bxe, ax) };
                let c1 = unsafe { _mm256_cmpgt_epi32(axe, bx) };
                let c2 = unsafe { _mm256_cmpgt_epi32(bye, ay) };
                let c3 = unsafe { _mm256_cmpgt_epi32(aye, by) };
                let m =
                    unsafe { _mm256_and_si256(_mm256_and_si256(c0, c1), _mm256_and_si256(c2, c3)) };
                overlaps +=
                    unsafe { _mm256_movemask_ps(_mm256_castsi256_ps(m)) }.count_ones() as usize;
                j += 8;
            }
            while j < n {
                if xs[i] < xe[j] && xe[i] > xs[j] && ys[i] < ye[j] && ye[i] > ys[j] {
                    overlaps += 1;
                }
                j += 1;
            }
        }
        overlaps
    }

    #[target_feature(enable = "avx512f", enable = "avx512bw", enable = "avx512vl")]
    pub unsafe fn count_aabb_avx512(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        let n = xs.len();
        let mut overlaps = 0usize;
        for i in 0..n {
            let mut j = i + 1;
            let ax = unsafe { _mm512_set1_epi32(xs[i]) };
            let ay = unsafe { _mm512_set1_epi32(ys[i]) };
            let axe = unsafe { _mm512_set1_epi32(xe[i]) };
            let aye = unsafe { _mm512_set1_epi32(ye[i]) };
            while j + 16 <= n {
                // SAFETY: `j + 16 <= n` and all slices have length `n`.
                let bx = unsafe { _mm512_loadu_si512(xs.as_ptr().add(j).cast()) };
                let by = unsafe { _mm512_loadu_si512(ys.as_ptr().add(j).cast()) };
                let bxe = unsafe { _mm512_loadu_si512(xe.as_ptr().add(j).cast()) };
                let bye = unsafe { _mm512_loadu_si512(ye.as_ptr().add(j).cast()) };
                let m0 = unsafe { _mm512_cmpgt_epi32_mask(bxe, ax) };
                let m1 = unsafe { _mm512_cmpgt_epi32_mask(axe, bx) };
                let m2 = unsafe { _mm512_cmpgt_epi32_mask(bye, ay) };
                let m3 = unsafe { _mm512_cmpgt_epi32_mask(aye, by) };
                overlaps += (m0 & m1 & m2 & m3).count_ones() as usize;
                j += 16;
            }
            while j < n {
                if xs[i] < xe[j] && xe[i] > xs[j] && ys[i] < ye[j] && ye[i] > ys[j] {
                    overlaps += 1;
                }
                j += 1;
            }
        }
        overlaps
    }

    #[target_feature(enable = "sse2")]
    pub unsafe fn count_intervals_sse2(list: &[(i32, i32, u32, u8)]) -> usize {
        interval_blocks::<4>(list, |a, b, id, lo, hi, net| {
            // SAFETY: the three arrays hold a full block. Loads are unaligned.
            unsafe {
                let load = |p: &[i32; 4]| _mm_loadu_si128(p.as_ptr().cast());
                let left = _mm_cmpgt_epi32(load(hi), _mm_set1_epi32(a));
                let right = _mm_cmpgt_epi32(_mm_set1_epi32(b), load(lo));
                let same = _mm_cmpeq_epi32(load(net), _mm_set1_epi32(id));
                let hits = _mm_andnot_si128(same, _mm_and_si128(left, right));
                _mm_movemask_ps(_mm_castsi128_ps(hits)).count_ones()
            }
        })
    }
    #[target_feature(enable = "avx2")]
    pub unsafe fn count_intervals_avx2(list: &[(i32, i32, u32, u8)]) -> usize {
        interval_blocks::<8>(list, |a, b, id, lo, hi, net| {
            // SAFETY: the three arrays hold a full block. Loads are unaligned.
            unsafe {
                let load = |p: &[i32; 8]| _mm256_loadu_si256(p.as_ptr().cast());
                let left = _mm256_cmpgt_epi32(load(hi), _mm256_set1_epi32(a));
                let right = _mm256_cmpgt_epi32(_mm256_set1_epi32(b), load(lo));
                let same = _mm256_cmpeq_epi32(load(net), _mm256_set1_epi32(id));
                let hits = _mm256_andnot_si256(same, _mm256_and_si256(left, right));
                _mm256_movemask_ps(_mm256_castsi256_ps(hits)).count_ones()
            }
        })
    }
    #[target_feature(enable = "avx512f,avx512bw,avx512vl")]
    pub unsafe fn count_intervals_avx512(list: &[(i32, i32, u32, u8)]) -> usize {
        interval_blocks::<16>(list, |a, b, id, lo, hi, net| {
            // SAFETY: the three arrays hold a full block. Loads are unaligned.
            unsafe {
                let load = |p: &[i32; 16]| _mm512_loadu_si512(p.as_ptr().cast());
                let left = _mm512_cmpgt_epi32_mask(load(hi), _mm512_set1_epi32(a));
                let right = _mm512_cmpgt_epi32_mask(_mm512_set1_epi32(b), load(lo));
                let same = _mm512_cmpeq_epi32_mask(load(net), _mm512_set1_epi32(id));
                (left & right & !same).count_ones()
            }
        })
    }
}

#[cfg(all(
    feature = "simd",
    target_arch = "aarch64",
    any(feature = "std", target_feature = "neon")
))]
mod neon {
    use super::*;
    use core::arch::aarch64::*;

    pub fn crc32c_neon(data: &[u8]) -> u32 {
        crc32c_scalar(data)
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn count_aabb_neon(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        let n = xs.len();
        let mut overlaps = 0usize;
        for i in 0..n {
            let mut j = i + 1;
            let ax = unsafe { vdupq_n_s32(xs[i]) };
            let ay = unsafe { vdupq_n_s32(ys[i]) };
            let axe = unsafe { vdupq_n_s32(xe[i]) };
            let aye = unsafe { vdupq_n_s32(ye[i]) };
            while j + 4 <= n {
                // SAFETY: `j + 4 <= n` and slices share length `n`.
                let bx = unsafe { vld1q_s32(xs.as_ptr().add(j)) };
                let by = unsafe { vld1q_s32(ys.as_ptr().add(j)) };
                let bxe = unsafe { vld1q_s32(xe.as_ptr().add(j)) };
                let bye = unsafe { vld1q_s32(ye.as_ptr().add(j)) };
                let m = unsafe {
                    vandq_u32(
                        vandq_u32(vcgtq_s32(bxe, ax), vcgtq_s32(axe, bx)),
                        vandq_u32(vcgtq_s32(bye, ay), vcgtq_s32(aye, by)),
                    )
                };
                overlaps += unsafe { vaddvq_u32(vshrq_n_u32::<31>(m)) } as usize;
                j += 4;
            }
            while j < n {
                if xs[i] < xe[j] && xe[i] > xs[j] && ys[i] < ye[j] && ye[i] > ys[j] {
                    overlaps += 1;
                }
                j += 1;
            }
        }
        overlaps
    }

    #[target_feature(enable = "neon")]
    pub unsafe fn count_intervals_neon(list: &[(i32, i32, u32, u8)]) -> usize {
        interval_blocks::<4>(list, |a, b, id, lo, hi, net| {
            // SAFETY: the three arrays hold a full block. Loads are unaligned.
            unsafe {
                let left = vcgtq_s32(vld1q_s32(hi.as_ptr()), vdupq_n_s32(a));
                let right = vcgtq_s32(vdupq_n_s32(b), vld1q_s32(lo.as_ptr()));
                let same = vceqq_s32(vld1q_s32(net.as_ptr()), vdupq_n_s32(id));
                vaddvq_u32(vshrq_n_u32::<31>(vbicq_u32(vandq_u32(left, right), same)))
            }
        })
    }
}

#[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
mod wasm {
    use super::*;
    use core::arch::wasm32::*;

    pub fn crc32c_simd128(data: &[u8]) -> u32 {
        crc32c_scalar(data)
    }

    pub unsafe fn count_aabb_simd128(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        let n = xs.len();
        let mut overlaps = 0usize;
        for i in 0..n {
            let mut j = i + 1;
            let ax = i32x4_splat(xs[i]);
            let ay = i32x4_splat(ys[i]);
            let axe = i32x4_splat(xe[i]);
            let aye = i32x4_splat(ye[i]);
            while j + 4 <= n {
                // SAFETY: `j + 4 <= n`. Unaligned wasm loads are allowed.
                let bx = unsafe { v128_load(xs.as_ptr().add(j).cast()) };
                let by = unsafe { v128_load(ys.as_ptr().add(j).cast()) };
                let bxe = unsafe { v128_load(xe.as_ptr().add(j).cast()) };
                let bye = unsafe { v128_load(ye.as_ptr().add(j).cast()) };
                let m = v128_and(
                    v128_and(i32x4_gt(bxe, ax), i32x4_gt(axe, bx)),
                    v128_and(i32x4_gt(bye, ay), i32x4_gt(aye, by)),
                );
                overlaps += i32x4_bitmask(m).count_ones() as usize;
                j += 4;
            }
            while j < n {
                if xs[i] < xe[j] && xe[i] > xs[j] && ys[i] < ye[j] && ye[i] > ys[j] {
                    overlaps += 1;
                }
                j += 1;
            }
        }
        overlaps
    }

    #[target_feature(enable = "simd128")]
    pub unsafe fn count_intervals_simd128(list: &[(i32, i32, u32, u8)]) -> usize {
        interval_blocks::<4>(list, |a, b, id, lo, hi, net| {
            // SAFETY: the three arrays hold a full block. Loads are unaligned.
            unsafe {
                let load = |p: &[i32; 4]| v128_load(p.as_ptr().cast());
                let left = i32x4_gt(load(hi), i32x4_splat(a));
                let right = i32x4_gt(i32x4_splat(b), load(lo));
                let same = i32x4_eq(load(net), i32x4_splat(id));
                i32x4_bitmask(v128_andnot(v128_and(left, right), same)).count_ones()
            }
        })
    }
}

#[cfg(all(
    test,
    feature = "simd",
    target_arch = "x86_64",
    target_feature = "sse2"
))]
mod x86_parity {
    use super::*;

    #[test]
    fn forced_gfni_crc() {
        if has_gfni() && has_sse41() {
            let bytes: alloc::vec::Vec<_> = (0..=255).cycle().take(769).collect();
            for len in [0, 1, 7, 31, 64, 255, 768] {
                let input = &bytes[1..=len];
                // SAFETY: both required extensions were checked above.
                assert_eq!(unsafe { x86::crc32c_gfni(input) }, crc32c_scalar(input));
            }
        }
    }

    #[test]
    fn every_available_vector_width_matches_scalar() {
        let intervals: alloc::vec::Vec<_> = (0..79)
            .map(|i| {
                let lo = i % 17 - 8;
                (
                    lo,
                    lo + (i % 13) - 1,
                    u32::MAX - (i % 4) as u32,
                    u8::from(i % 7 == 0),
                )
            })
            .collect();
        let xs: alloc::vec::Vec<_> = intervals.iter().map(|s| s.0).collect();
        let xe: alloc::vec::Vec<_> = intervals.iter().map(|s| s.1).collect();
        let mut ys = xs.clone();
        let mut ye = xe.clone();
        ys.reverse();
        ye.reverse();
        let boxes = count_aabb_overlaps_scalar(&xs, &ys, &xe, &ye);
        let lines = count_illegal_interval_overlaps_scalar(&intervals);
        // SAFETY: all arrays have equal lengths. SSE2 is a build requirement,
        // and each wider kernel runs only after its feature check.
        unsafe {
            assert_eq!(x86::count_aabb_sse2(&xs, &ys, &xe, &ye), boxes);
            assert_eq!(x86::count_intervals_sse2(&intervals), lines);
            if has_avx2() {
                assert_eq!(x86::count_aabb_avx2(&xs, &ys, &xe, &ye), boxes);
                assert_eq!(x86::count_intervals_avx2(&intervals), lines);
            }
            if has_avx512() {
                assert_eq!(x86::count_aabb_avx512(&xs, &ys, &xe, &ye), boxes);
                assert_eq!(x86::count_intervals_avx512(&intervals), lines);
            }
        }
    }
}

#[cfg(test)]
mod crc_shift_u64_tests {
    use super::*;

    const CRC32C_POLY_REV: u32 = 0x82F6_3B78;

    fn naive_shift_zero_bytes(mut crc: u32, nbytes: u64) -> u32 {
        for _ in 0..nbytes {
            crc = crc32c_zero_byte(crc);
        }
        crc
    }

    fn crc32c_zero_bit(crc: u32) -> u32 {
        if (crc & 1) != 0 {
            (crc >> 1) ^ CRC32C_POLY_REV
        } else {
            crc >> 1
        }
    }

    /// Independent bit-length shift via GF(2) matrix powers of one zero bit.
    fn poly_shift_zero_bits(crc: u32, mut bits: u64) -> u32 {
        if bits == 0 {
            return crc;
        }
        let mut op = [0u32; 32];
        let mut i = 0usize;
        while i < 32 {
            op[i] = crc32c_zero_bit(1u32 << i);
            i += 1;
        }
        let mut acc = gf2_mat_identity();
        while bits != 0 {
            if (bits & 1) != 0 {
                acc = gf2_mat_mul(&op, &acc);
            }
            op = gf2_mat_mul(&op, &op);
            bits >>= 1;
        }
        gf2_mat_apply(&acc, crc)
    }

    #[test]
    fn crc32c_shift_matches_naive_and_poly_for_short_lengths() {
        let seeds = [0u32, 1, 0x8000_0000, 0xE306_9283, !0u32];
        for &seed in &seeds {
            for nbytes in 0u64..48 {
                let got = crc32c_shift_zero_bytes(seed, nbytes);
                assert_eq!(got, naive_shift_zero_bytes(seed, nbytes), "naive {nbytes}");
                assert_eq!(got, poly_shift_zero_bits(seed, nbytes * 8), "poly {nbytes}");
            }
        }
    }

    #[test]
    fn crc32c_shift_keeps_u64_length_past_u32_max() {
        let nbytes = u64::from(u32::MAX) + 1;
        let bits = nbytes * 8;
        assert!(bits > u64::from(u32::MAX));
        let seed = 0x8000_0000;
        let got = crc32c_shift_zero_bytes(seed, nbytes);
        let expect = poly_shift_zero_bits(seed, bits);
        assert_eq!(got, expect);
        // A truncated u32 length of 0 would leave the seed unchanged.
        assert_ne!(got, seed);
        assert_ne!(got, crc32c_shift_zero_bytes(seed, 0));
        // Truncation of nbytes to u32 would also match a shift of 0 here.
        assert_eq!(nbytes as u32, 0);
    }
}

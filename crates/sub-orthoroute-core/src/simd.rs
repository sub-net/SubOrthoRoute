//! Portable SIMD primitives with zero-`unsafe` scalar fallbacks.
//!
//! When `--features simd` is disabled, this module compiles under
//! `#![forbid(unsafe_code)]` with scalar implementations.
//! When `--features simd` is enabled:
//! - `x86_64` + `std`: runtime dispatch across AVX-512, GFNI, AVX2, SSE4.2, SSE4.1, SSE2
//! - `x86_64` + `no_std`: compile-time `target_feature`, gated on `sse2` so
//!   soft-float `x86_64-unknown-none` still builds
//! - `aarch64`: NEON when `target_feature = "neon"`
//! - `wasm32`: `simd128` when that feature is enabled
//!
//! Every kernel stays bit-exact with the scalar reference.

#![allow(dead_code)]
#![allow(unused_unsafe)]

#[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
use alloc::vec::Vec;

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
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        "neon"
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        "wasm-simd128"
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(feature = "simd", target_arch = "aarch64", target_feature = "neon"),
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
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        neon::crc32c_neon(data)
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        wasm::crc32c_simd128(data)
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(feature = "simd", target_arch = "aarch64", target_feature = "neon"),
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
        if has_sse41() {
            // SAFETY: SSE4.1 is available. Equal lengths were asserted above.
            return unsafe { x86::count_aabb_sse41(xs, ys, xe, ye) };
        }
        count_aabb_overlaps_scalar(xs, ys, xe, ye)
    }
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: NEON is a compile-time target feature. Equal lengths were asserted.
        unsafe { neon::count_aabb_neon(xs, ys, xe, ye) }
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        // SAFETY: simd128 is a compile-time target feature. Equal lengths were asserted.
        unsafe { wasm::count_aabb_simd128(xs, ys, xe, ye) }
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(feature = "simd", target_arch = "aarch64", target_feature = "neon"),
        all(feature = "simd", target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        count_aabb_overlaps_scalar(xs, ys, xe, ye)
    }
}

/// Count illegal collinear overlaps among non-bus segments of different nets.
pub fn count_illegal_interval_overlaps(list: &[(i32, i32, u32, u8)]) -> usize {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
    {
        if has_avx2() {
            // SAFETY: AVX2 is available. The kernel reads only `list` items.
            return unsafe { x86::count_intervals_avx2(list) };
        }
        if has_sse2() {
            // SAFETY: SSE2 is available. The kernel reads only `list` items.
            return unsafe { x86::count_intervals_sse2(list) };
        }
        count_illegal_interval_overlaps_scalar(list)
    }
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: NEON is enabled at compile time. The kernel reads only `list`.
        unsafe { neon::count_intervals_neon(list) }
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        // SAFETY: simd128 is enabled at compile time. The kernel reads only `list`.
        unsafe { wasm::count_intervals_simd128(list) }
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"),
        all(feature = "simd", target_arch = "aarch64", target_feature = "neon"),
        all(feature = "simd", target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        count_illegal_interval_overlaps_scalar(list)
    }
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

    unsafe fn load4_i32(p: *const i32) -> __m128i {
        // SAFETY: caller guarantees 4 readable i32 values. Unaligned load is allowed.
        unsafe { _mm_loadu_si128(p.cast()) }
    }

    #[target_feature(enable = "sse4.1")]
    pub unsafe fn count_aabb_sse41(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        count_aabb_overlaps_scalar(xs, ys, xe, ye)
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

    fn interval_soa(list: &[(i32, i32, u32, u8)]) -> (Vec<i32>, Vec<i32>, Vec<u32>, Vec<u8>) {
        let mut lo = Vec::with_capacity(list.len());
        let mut hi = Vec::with_capacity(list.len());
        let mut net = Vec::with_capacity(list.len());
        let mut flags = Vec::with_capacity(list.len());
        for &(a, b, n, f) in list {
            lo.push(a);
            hi.push(b);
            net.push(n);
            flags.push(f);
        }
        (lo, hi, net, flags)
    }

    #[target_feature(enable = "sse2")]
    unsafe fn max_epi32_sse2(a: __m128i, b: __m128i) -> __m128i {
        let gt = unsafe { _mm_cmpgt_epi32(a, b) };
        unsafe { _mm_or_si128(_mm_and_si128(gt, a), _mm_andnot_si128(gt, b)) }
    }

    #[target_feature(enable = "sse2")]
    unsafe fn min_epi32_sse2(a: __m128i, b: __m128i) -> __m128i {
        let gt = unsafe { _mm_cmpgt_epi32(a, b) };
        unsafe { _mm_or_si128(_mm_and_si128(gt, b), _mm_andnot_si128(gt, a)) }
    }

    #[target_feature(enable = "sse2")]
    pub unsafe fn count_intervals_sse2(list: &[(i32, i32, u32, u8)]) -> usize {
        let (lo, hi, net, flags) = interval_soa(list);
        let n = list.len();
        let mut illegal = 0usize;
        for i in 0..n {
            if (flags[i] & 1) != 0 {
                continue;
            }
            let mut j = i + 1;
            let a0 = unsafe { _mm_set1_epi32(lo[i]) };
            let a1 = unsafe { _mm_set1_epi32(hi[i]) };
            while j + 4 <= n {
                // SAFETY: 4-wide window is in-bounds.
                let b0 = unsafe { load4_i32(lo.as_ptr().add(j)) };
                let b1 = unsafe { load4_i32(hi.as_ptr().add(j)) };
                let max_lo = unsafe { max_epi32_sse2(a0, b0) };
                let min_hi = unsafe { min_epi32_sse2(a1, b1) };
                let overlap = unsafe { _mm_cmpgt_epi32(min_hi, max_lo) };
                let bits = unsafe { _mm_movemask_ps(_mm_castsi128_ps(overlap)) } as u32;
                for k in 0..4 {
                    if (bits & (1 << k)) != 0 && (flags[j + k] & 1) == 0 && net[i] != net[j + k] {
                        illegal += 1;
                    }
                }
                j += 4;
            }
            while j < n {
                if (flags[j] & 1) == 0 && net[i] != net[j] && lo[i].max(lo[j]) < hi[i].min(hi[j]) {
                    illegal += 1;
                }
                j += 1;
            }
        }
        illegal
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn count_intervals_avx2(list: &[(i32, i32, u32, u8)]) -> usize {
        let (lo, hi, net, flags) = interval_soa(list);
        let n = list.len();
        let mut illegal = 0usize;
        for i in 0..n {
            if (flags[i] & 1) != 0 {
                continue;
            }
            let mut j = i + 1;
            let a0 = unsafe { _mm256_set1_epi32(lo[i]) };
            let a1 = unsafe { _mm256_set1_epi32(hi[i]) };
            while j + 8 <= n {
                // SAFETY: 8-wide window is in-bounds.
                let b0 = unsafe { _mm256_loadu_si256(lo.as_ptr().add(j).cast()) };
                let b1 = unsafe { _mm256_loadu_si256(hi.as_ptr().add(j).cast()) };
                let max_lo = unsafe { _mm256_max_epi32(a0, b0) };
                let min_hi = unsafe { _mm256_min_epi32(a1, b1) };
                let overlap = unsafe { _mm256_cmpgt_epi32(min_hi, max_lo) };
                let bits = unsafe { _mm256_movemask_ps(_mm256_castsi256_ps(overlap)) } as u32;
                for k in 0..8 {
                    if (bits & (1 << k)) != 0 && (flags[j + k] & 1) == 0 && net[i] != net[j + k] {
                        illegal += 1;
                    }
                }
                j += 8;
            }
            while j < n {
                if (flags[j] & 1) == 0 && net[i] != net[j] && lo[i].max(lo[j]) < hi[i].min(hi[j]) {
                    illegal += 1;
                }
                j += 1;
            }
        }
        illegal
    }
}

#[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
mod neon {
    use super::*;
    use core::arch::aarch64::*;

    pub fn crc32c_neon(data: &[u8]) -> u32 {
        crc32c_scalar(data)
    }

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
                let mut lanes = [0u32; 4];
                // SAFETY: `lanes` holds 4 u32 values.
                unsafe { vst1q_u32(lanes.as_mut_ptr(), m) };
                overlaps += lanes.iter().filter(|&&v| v != 0).count();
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

    pub unsafe fn count_intervals_neon(list: &[(i32, i32, u32, u8)]) -> usize {
        let n = list.len();
        let mut illegal = 0usize;
        for i in 0..n {
            let (a0, a1, na, fa) = list[i];
            if (fa & 1) != 0 {
                continue;
            }
            let mut j = i + 1;
            let va0 = unsafe { vdupq_n_s32(a0) };
            let va1 = unsafe { vdupq_n_s32(a1) };
            while j + 4 <= n {
                let b0 = [list[j].0, list[j + 1].0, list[j + 2].0, list[j + 3].0];
                let b1 = [list[j].1, list[j + 1].1, list[j + 2].1, list[j + 3].1];
                let vb0 = unsafe { vld1q_s32(b0.as_ptr()) };
                let vb1 = unsafe { vld1q_s32(b1.as_ptr()) };
                let max_lo = unsafe { vmaxq_s32(va0, vb0) };
                let min_hi = unsafe { vminq_s32(va1, vb1) };
                let overlap = unsafe { vcgtq_s32(min_hi, max_lo) };
                let mut lanes = [0u32; 4];
                unsafe { vst1q_u32(lanes.as_mut_ptr(), overlap) };
                for k in 0..4 {
                    let (_, _, nb, fb) = list[j + k];
                    if lanes[k] != 0 && (fb & 1) == 0 && na != nb {
                        illegal += 1;
                    }
                }
                j += 4;
            }
            while j < n {
                let (b0, b1, nb, fb) = list[j];
                if (fb & 1) == 0 && na != nb && a0.max(b0) < a1.min(b1) {
                    illegal += 1;
                }
                j += 1;
            }
        }
        illegal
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
                overlaps += (u32x4_extract_lane::<0>(m) != 0) as usize
                    + (u32x4_extract_lane::<1>(m) != 0) as usize
                    + (u32x4_extract_lane::<2>(m) != 0) as usize
                    + (u32x4_extract_lane::<3>(m) != 0) as usize;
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

    pub unsafe fn count_intervals_simd128(list: &[(i32, i32, u32, u8)]) -> usize {
        let n = list.len();
        let mut illegal = 0usize;
        for i in 0..n {
            let (a0, a1, na, fa) = list[i];
            if (fa & 1) != 0 {
                continue;
            }
            let mut j = i + 1;
            let va0 = i32x4_splat(a0);
            let va1 = i32x4_splat(a1);
            while j + 4 <= n {
                let b0 = i32x4(list[j].0, list[j + 1].0, list[j + 2].0, list[j + 3].0);
                let b1 = i32x4(list[j].1, list[j + 1].1, list[j + 2].1, list[j + 3].1);
                let max_lo = i32x4_max(va0, b0);
                let min_hi = i32x4_min(va1, b1);
                let overlap = i32x4_gt(min_hi, max_lo);
                for k in 0..4 {
                    let hit = match k {
                        0 => u32x4_extract_lane::<0>(overlap) != 0,
                        1 => u32x4_extract_lane::<1>(overlap) != 0,
                        2 => u32x4_extract_lane::<2>(overlap) != 0,
                        _ => u32x4_extract_lane::<3>(overlap) != 0,
                    };
                    let (_, _, nb, fb) = list[j + k];
                    if hit && (fb & 1) == 0 && na != nb {
                        illegal += 1;
                    }
                }
                j += 4;
            }
            while j < n {
                let (b0, b1, nb, fb) = list[j];
                if (fb & 1) == 0 && na != nb && a0.max(b0) < a1.min(b1) {
                    illegal += 1;
                }
                j += 1;
            }
        }
        illegal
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

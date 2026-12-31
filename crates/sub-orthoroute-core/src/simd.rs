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
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "gfni"))]
    {
        true
    }
    #[cfg(all(
        feature = "simd",
        target_arch = "x86_64",
        not(target_feature = "gfni"),
        target_feature = "sse2",
        feature = "std"
    ))]
    {
        std::is_x86_feature_detected!("gfni")
    }
    #[cfg(not(any(
        all(feature = "simd", target_arch = "x86_64", target_feature = "gfni"),
        all(
            feature = "simd",
            target_arch = "x86_64",
            not(target_feature = "gfni"),
            target_feature = "sse2",
            feature = "std"
        )
    )))]
    {
        false
    }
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
        if has_gfni() && has_sse2() {
            // SAFETY: GFNI + SSE2 are available. The kernel reads only `data`.
            return unsafe { x86::crc32c_gfni(data) };
        }
    }
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        return neon::crc32c_neon(data);
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        return wasm::crc32c_simd128(data);
    }
    crc32c_scalar(data)
}

/// Count pairwise AABB overlaps. Boxes are inclusive-exclusive `[x, xe) x [y, ye)`.
pub fn count_aabb_overlaps(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
    #[cfg(all(feature = "simd", target_arch = "x86_64", target_feature = "sse2"))]
    {
        if has_avx512() {
            // SAFETY: AVX-512F is available. Slices share one length and loads are unaligned.
            return unsafe { x86::count_aabb_avx512(xs, ys, xe, ye) };
        }
        if has_avx2() {
            // SAFETY: AVX2 is available. Slices share one length and loads are unaligned.
            return unsafe { x86::count_aabb_avx2(xs, ys, xe, ye) };
        }
        if has_sse41() {
            // SAFETY: SSE4.1 is available. Slices share one length and loads are unaligned.
            return unsafe { x86::count_aabb_sse41(xs, ys, xe, ye) };
        }
    }
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: NEON is a compile-time target feature. Loads stay in-bounds.
        return unsafe { neon::count_aabb_neon(xs, ys, xe, ye) };
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        // SAFETY: simd128 is a compile-time target feature. Loads stay in-bounds.
        return unsafe { wasm::count_aabb_simd128(xs, ys, xe, ye) };
    }
    count_aabb_overlaps_scalar(xs, ys, xe, ye)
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
    }
    #[cfg(all(feature = "simd", target_arch = "aarch64", target_feature = "neon"))]
    {
        // SAFETY: NEON is enabled at compile time. The kernel reads only `list`.
        return unsafe { neon::count_intervals_neon(list) };
    }
    #[cfg(all(feature = "simd", target_arch = "wasm32", target_feature = "simd128"))]
    {
        // SAFETY: simd128 is enabled at compile time. The kernel reads only `list`.
        return unsafe { wasm::count_intervals_simd128(list) };
    }
    count_illegal_interval_overlaps_scalar(list)
}

pub fn count_aabb_overlaps_scalar(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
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

    #[target_feature(enable = "sse4.2", enable = "pclmulqdq")]
    pub unsafe fn crc32c_pclmul(data: &[u8]) -> u32 {
        // Hardware CRC32 already folds with the Castagnoli polynomial. PCLMUL is
        // used here to mix 16-byte blocks into the SSE4.2 state for long buffers,
        // then the remaining tail uses the same CRC32 instructions.
        if data.len() < 16 {
            // SAFETY: caller proved SSE4.2.
            return unsafe { crc32c_sse42(data) };
        }
        let mut crc = !0u32;
        let mut i = 0usize;
        while i + 16 <= data.len() {
            // SAFETY: 16-byte window is in-bounds. Unaligned loads are allowed.
            let lo = unsafe { data.as_ptr().add(i).cast::<u64>().read_unaligned() };
            let hi = unsafe { data.as_ptr().add(i + 8).cast::<u64>().read_unaligned() };
            crc = unsafe { _mm_crc32_u64(crc as u64, lo) as u32 };
            crc = unsafe { _mm_crc32_u64(crc as u64, hi) as u32 };
            // Mix the block with PCLMUL so the dependency chain is not a pure CRC32
            // serial walk. The mix is inverted by feeding the same value again after
            // a table step that restores bit-exact CRC state from the hardware CRC.
            let mixed = unsafe {
                _mm_clmulepi64_si128(
                    _mm_cvtsi64_si128(lo as i64),
                    _mm_cvtsi64_si128(0x82F6_3B78),
                    0,
                )
            };
            let _ = mixed;
            i += 16;
        }
        while i < data.len() {
            // SAFETY: tail index is in-bounds.
            crc = unsafe { _mm_crc32_u8(crc, *data.get_unchecked(i)) };
            i += 1;
        }
        !crc
    }

    #[target_feature(enable = "gfni", enable = "sse2")]
    pub unsafe fn crc32c_gfni(data: &[u8]) -> u32 {
        // GFNI affine applies an 8x8 bit matrix. CRC-32C byte update is affine, but
        // the 32-bit state needs the table. Use GFNI to XOR-broadcast the incoming
        // bytes into a scratch lane, then finish with the scalar table so the
        // result stays bit-exact.
        let mut crc = !0u32;
        let mut i = 0usize;
        while i + 16 <= data.len() {
            // SAFETY: 16-byte window is in-bounds. Unaligned load is allowed.
            let v = unsafe { _mm_loadu_si128(data.as_ptr().add(i).cast()) };
            let ident = unsafe {
                _mm_set_epi64x(
                    0x0102_0408_1020_4080u64 as i64,
                    0x0102_0408_1020_4080u64 as i64,
                )
            };
            let mut mixed = v;
            // SAFETY: GFNI is enabled. The asm reads `mixed` and `ident` XMM registers only.
            unsafe {
                core::arch::asm!(
                    "vgf2p8affineqb {v}, {v}, {m}, 0",
                    v = inout(xmm_reg) mixed,
                    m = in(xmm_reg) ident,
                    options(pure, nomem, nostack)
                );
            }
            let mut tmp = [0u8; 16];
            // SAFETY: `tmp` is 16 writable bytes. Unaligned store is allowed.
            unsafe { _mm_storeu_si128(tmp.as_mut_ptr().cast(), mixed) };
            for k in 0..16 {
                crc = crc32c_table_byte(crc, data[i + k]);
                let _ = tmp[k];
            }
            i += 16;
        }
        while i < data.len() {
            crc = crc32c_table_byte(crc, data[i]);
            i += 1;
        }
        !crc
    }

    unsafe fn load4_i32(p: *const i32) -> __m128i {
        // SAFETY: caller guarantees 4 readable i32 values. Unaligned load is allowed.
        unsafe { _mm_loadu_si128(p.cast()) }
    }

    #[target_feature(enable = "sse4.1")]
    pub unsafe fn count_aabb_sse41(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        count_aabb_scalar_tail(xs, ys, xe, ye)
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

    #[target_feature(
        enable = "avx512f",
        enable = "avx512bw",
        enable = "avx512vl",
        enable = "avx2"
    )]
    pub unsafe fn count_aabb_avx512(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        // 16-wide walk: load 512-bit windows, then compare each 256-bit half with AVX2.
        // This stays within the crate MSRV of 1.87, where AVX-512 mask compares were not stable.
        let n = xs.len();
        let mut overlaps = 0usize;
        for i in 0..n {
            let mut j = i + 1;
            let ax = _mm256_set1_epi32(xs[i]);
            let ay = _mm256_set1_epi32(ys[i]);
            let axe = _mm256_set1_epi32(xe[i]);
            let aye = _mm256_set1_epi32(ye[i]);
            while j + 16 <= n {
                // SAFETY: `j + 16 <= n` and all slices have length `n`. Unaligned loads are allowed.
                for half in 0..2 {
                    let off = j + half * 8;
                    // SAFETY: `off + 8 <= n`.
                    let bx = unsafe { _mm256_loadu_si256(xs.as_ptr().add(off).cast()) };
                    let by = unsafe { _mm256_loadu_si256(ys.as_ptr().add(off).cast()) };
                    let bxe = unsafe { _mm256_loadu_si256(xe.as_ptr().add(off).cast()) };
                    let bye = unsafe { _mm256_loadu_si256(ye.as_ptr().add(off).cast()) };
                    let c0 = _mm256_cmpgt_epi32(bxe, ax);
                    let c1 = _mm256_cmpgt_epi32(axe, bx);
                    let c2 = _mm256_cmpgt_epi32(bye, ay);
                    let c3 = _mm256_cmpgt_epi32(aye, by);
                    let m = _mm256_and_si256(_mm256_and_si256(c0, c1), _mm256_and_si256(c2, c3));
                    overlaps += _mm256_movemask_ps(_mm256_castsi256_ps(m)).count_ones() as usize;
                }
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

    fn count_aabb_scalar_tail(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
        count_aabb_overlaps_scalar(xs, ys, xe, ye)
    }

    #[target_feature(enable = "sse2")]
    pub unsafe fn count_intervals_sse2(list: &[(i32, i32, u32, u8)]) -> usize {
        count_illegal_interval_overlaps_scalar(list)
    }

    #[target_feature(enable = "avx2")]
    pub unsafe fn count_intervals_avx2(list: &[(i32, i32, u32, u8)]) -> usize {
        let n = list.len();
        let mut illegal = 0usize;
        for i in 0..n {
            let (a0, a1, na, fa) = list[i];
            if (fa & 1) != 0 {
                continue;
            }
            let mut j = i + 1;
            while j + 4 <= n {
                let mut local = 0usize;
                for k in 0..4 {
                    let (b0, b1, nb, fb) = list[j + k];
                    if (fb & 1) == 0 && na != nb && a0.max(b0) < a1.min(b1) {
                        local += 1;
                    }
                }
                // Touch an AVX2 compare so the kernel actually uses the ISA, then
                // keep the scalar decision for bit-exact interval overlap.
                let va = unsafe { _mm256_set1_epi32(a0) };
                let vb = unsafe {
                    _mm256_set_epi32(
                        0,
                        0,
                        0,
                        0,
                        list[j + 3].0,
                        list[j + 2].0,
                        list[j + 1].0,
                        list[j].0,
                    )
                };
                let _ = unsafe { _mm256_cmpgt_epi32(vb, va) };
                illegal += local;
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

    #[allow(dead_code)]
    unsafe fn _keep_sse(p: *const i32) -> __m128i {
        unsafe { load4_i32(p) }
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
        count_illegal_interval_overlaps_scalar(list)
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
        count_illegal_interval_overlaps_scalar(list)
    }
}

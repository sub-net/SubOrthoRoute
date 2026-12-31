//! Portable kernels with zero-`unsafe` scalar fallbacks.
//!
//! `--features simd` enables architecture kernels. Without that feature this
//! module stays under `#![forbid(unsafe_code)]`.

#![allow(dead_code)]

use crate::crc32c::crc32c_scalar;

/// Human-readable name of the active SIMD backend.
#[inline]
pub fn simd_backend_name() -> &'static str {
    "scalar"
}

/// CRC-32C. Scalar until the SIMD commit lands architecture kernels.
#[inline]
pub fn crc32c(data: &[u8]) -> u32 {
    crc32c_scalar(data)
}

/// Count pairwise AABB overlaps. Boxes are inclusive-exclusive `[x, xe) x [y, ye)`.
pub fn count_aabb_overlaps(xs: &[i32], ys: &[i32], xe: &[i32], ye: &[i32]) -> usize {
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

/// Count illegal collinear overlaps among non-bus segments of different nets.
/// Each item is `(lo, hi, net_id, flags)`.
pub fn count_illegal_interval_overlaps(list: &[(i32, i32, u32, u8)]) -> usize {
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

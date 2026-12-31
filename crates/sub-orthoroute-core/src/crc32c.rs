//! Pure `#![no_std]` CRC-32C (Castagnoli, polynomial `0x82F6_3B78`).

use crate::simd;

const POLY_REV: u32 = 0x82F6_3B78;

const fn make_table() -> [u32; 256] {
    let mut table = [0u32; 256];
    let mut i = 0usize;
    while i < 256 {
        let mut crc = i as u32;
        let mut j = 0;
        while j < 8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ POLY_REV;
            } else {
                crc >>= 1;
            }
            j += 1;
        }
        table[i] = crc;
        i += 1;
    }
    table
}

pub(crate) const TABLE: [u32; 256] = make_table();

/// Scalar CRC-32C reference. Always available and free of `unsafe`.
#[inline]
pub fn crc32c_scalar(data: &[u8]) -> u32 {
    let mut crc = !0u32;
    for &b in data {
        let idx = ((crc ^ (b as u32)) & 0xFF) as usize;
        crc = TABLE[idx] ^ (crc >> 8);
    }
    !crc
}

/// Compute CRC-32C (Castagnoli) over `data`.
///
/// With `--features simd`, this dispatches to the best available kernel and
/// stays bit-exact with [`crc32c_scalar`].
pub fn crc32c(data: &[u8]) -> u32 {
    simd::crc32c(data)
}

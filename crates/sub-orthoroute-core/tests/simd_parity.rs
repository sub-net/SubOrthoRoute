//! Scalar vs SIMD parity for CRC, AABB overlap, and interval overlap.

use sub_orthoroute_core::crc32c;
use sub_orthoroute_core::crc32c::crc32c_scalar;
use sub_orthoroute_core::simd::{
    count_aabb_overlaps, count_aabb_overlaps_scalar, count_illegal_interval_overlaps,
    count_illegal_interval_overlaps_scalar, simd_backend_name,
};

#[test]
fn crc32c_parity_across_sizes_and_unaligned_tails() {
    let mut buf = vec![0u8; 2048];
    for (i, b) in buf.iter_mut().enumerate() {
        *b = (i as u8).wrapping_mul(31).wrapping_add(7);
    }
    for len in [
        0usize, 1, 2, 3, 7, 8, 9, 15, 16, 17, 31, 63, 64, 65, 127, 128, 255, 1024, 2048,
    ] {
        for off in 0..8 {
            if off + len > buf.len() {
                continue;
            }
            let slice = &buf[off..off + len];
            assert_eq!(
                crc32c(slice),
                crc32c_scalar(slice),
                "crc mismatch len={len} off={off} backend={}",
                simd_backend_name()
            );
        }
    }
    assert_eq!(crc32c(b"123456789"), 0xE306_9283);
}

#[test]
fn aabb_overlap_parity() {
    for n in [0usize, 1, 2, 3, 7, 8, 9, 15, 16, 17, 31, 32, 33] {
        let mut xs = Vec::new();
        let mut ys = Vec::new();
        let mut xe = Vec::new();
        let mut ye = Vec::new();
        for i in 0..n {
            let x = (i as i32) * 3 - 4;
            let y = (i as i32) * 2 - 3;
            xs.push(x);
            ys.push(y);
            xe.push(x + 4);
            ye.push(y + 3);
        }
        assert_eq!(
            count_aabb_overlaps(&xs, &ys, &xe, &ye),
            count_aabb_overlaps_scalar(&xs, &ys, &xe, &ye),
            "aabb mismatch n={n}"
        );
    }
}

#[test]
fn interval_overlap_parity() {
    for n in [0usize, 1, 2, 5, 8, 9, 16, 17] {
        let mut list = Vec::new();
        for i in 0..n {
            let lo = (i as i32) * 2;
            list.push((lo, lo + 3, i as u32, u8::from(i % 5 == 0)));
        }
        assert_eq!(
            count_illegal_interval_overlaps(&list),
            count_illegal_interval_overlaps_scalar(&list),
            "interval mismatch n={n}"
        );
    }
}

#[test]
fn interval_masks_and_sweep_preserve_strict_endpoints_and_net_ids() {
    let list: Vec<_> = (0..1025)
        .map(|i| {
            let a = i % 31 - 15;
            let (lo, hi) = match i % 11 {
                0 => (i32::MIN, i32::MAX),
                1 => (a, a),
                2 => (a + 1, a),
                _ => (a, a + i % 13),
            };
            (
                lo,
                hi,
                [u32::MAX, 0, 1, 0x8000_0000][i as usize % 4],
                (i % 9 == 0) as u8,
            )
        })
        .collect();
    for n in [15, 16, 31, 33, 64, 129, 512, 513, 1025] {
        assert_eq!(
            count_illegal_interval_overlaps(&list[..n]),
            count_illegal_interval_overlaps_scalar(&list[..n]),
            "n={n}"
        );
    }
}

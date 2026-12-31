//! Stage 4: deterministic semantic-zoom quadtree tile pyramid with greedy non-overlapping
//! label assignment from highest node rank downward.

use alloc::collections::BTreeMap;
use alloc::vec::Vec;

use crate::{RouteError, RoutedDiagram, TilePyramid, TileRecord, MAX_ZOOM};

/// Build a semantic-zoom quadtree tile pyramid (`tile_dim = 256` virtual units per level).
///
/// `max_zoom` must be `< 64` so `1u64 << z` is defined.
pub fn build_tile_pyramid(diagram: &RoutedDiagram, max_zoom: u8) -> TilePyramid {
    try_build_tile_pyramid(diagram, max_zoom).unwrap_or(TilePyramid {
        max_zoom: max_zoom.min(MAX_ZOOM),
        tiles: Vec::new(),
    })
}

/// Fallible pyramid builder used by layout, CLI, and tests.
pub fn try_build_tile_pyramid(
    diagram: &RoutedDiagram,
    max_zoom: u8,
) -> Result<TilePyramid, RouteError> {
    if max_zoom > MAX_ZOOM {
        return Err(RouteError::InvalidMaxZoom);
    }

    let mut ranked: Vec<usize> = (0..diagram.nodes.len()).collect();
    ranked.sort_by(|&a, &b| {
        diagram.nodes[b]
            .rank_score
            .cmp(&diagram.nodes[a].rank_score)
            .then_with(|| diagram.nodes[a].id.cmp(&diagram.nodes[b].id))
    });

    let span = diagram.bounds_w.max(diagram.bounds_h).max(256) as u64;
    let mut tiles: Vec<TileRecord> = Vec::new();

    for z in 0..=max_zoom {
        let grid = 1u64 << z;
        let tile_world = span.div_ceil(grid).max(1);
        let mut by_tile: BTreeMap<(u32, u32), Vec<u32>> = BTreeMap::new();
        let mut placed_labels: Vec<(i64, i64, i64, i64)> = Vec::new();
        let label_pad = ((256u64 >> z.min(6)).max(8)) as i64;

        for &idx in &ranked {
            let n = &diagram.nodes[idx];
            let lx0 = n.x as i64;
            let ly0 = n.y as i64;
            let lx1 = lx0 + (n.w as i64).max(label_pad);
            let ly1 = ly0 + (n.h as i64).max(label_pad / 2);
            let overlaps = placed_labels
                .iter()
                .any(|&(ax0, ay0, ax1, ay1)| lx0 < ax1 && lx1 > ax0 && ly0 < ay1 && ly1 > ay0);
            if overlaps {
                continue;
            }
            placed_labels.push((lx0, ly0, lx1, ly1));
            let tx = ((n.x.max(0) as u64) / tile_world).min(grid - 1) as u32;
            let ty = ((n.y.max(0) as u64) / tile_world).min(grid - 1) as u32;
            by_tile.entry((tx, ty)).or_default().push(n.id);
        }

        for ((tx, ty), node_ids) in by_tile {
            tiles.push(TileRecord {
                z,
                flags: 0,
                tx,
                ty,
                node_ids,
            });
        }
    }

    Ok(TilePyramid { max_zoom, tiles })
}

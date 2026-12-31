# SubOrthoRoute

Deterministic `#![no_std]` + `alloc` library for hierarchical port-constrained orthogonal graph layout, multi-layer bus/channel routing, CDT sleeve fallback, semantic-zoom tile pyramids, and round-trip connectivity verification.

Without `--features simd`, `sub-orthoroute-core` sets `#![forbid(unsafe_code)]`. With `--features simd`, architecture kernels may use `unsafe` under `#![deny(unsafe_op_in_unsafe_fn)]`.

## Crates

| Crate | Purpose |
| --- | --- |
| `sub-orthoroute-core` | `#![no_std]` + `alloc` layout, routing, CDT sleeve fallback, tile pyramids, round-trip certifier, and `SOR1` wire format. Features: `std`, `simd`. |
| `sub-orthoroute-cli` | `sub-orthoroute` CLI (`layout`, `route`, `verify`, `svg`, `tile-pyramid`, `bench`). Default features enable `simd`. |
| `sub-orthoroute-ffi` | Panic-safe C99 FFI (`libsub_orthoroute.so.0`, `sub_orthoroute.h`, `sub-orthoroute.pc`). |
| `sub-orthoroute-wasm` | `wasm-bindgen` bindings for `wasm32-unknown-unknown`. `layout_and_route_json` parses a real node/port/net graph. |

## `SOR1` ports

Each port record is 32 bytes and stores the stable port `id` in the first field. Decode keeps those IDs. After the net records, `SOR1` stores each net's expected port membership list. Certification runs on the decoded geometry and those memberships.

## License

Source-available under `MITNC-1.1` (`SPDX-License-Identifier: LicenseRef-MITNC-1.1`, not OSI open source). See [LICENSE](LICENSE).

## Quick Verification

```bash
cargo check --locked --no-default-features -p sub-orthoroute-core
cargo test --locked --workspace
```

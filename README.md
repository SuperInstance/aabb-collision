# aabb-collision

Axis-aligned bounding box (AABB) overlap tests in 2D and 3D, with a genuine
sweep-and-prune broad phase. Zero dependencies, MIT-licensed, Rust 2024 edition.

## What it does

| item | what it is |
|---|---|
| `AABB` | 2D box `[min, max]`: `intersects`, `overlap`, `contains`, `contains_point`, `merged`, `center`, `half_extents`, `area`, `try_new`, `try_from_center`, `normalized`, `is_valid` |
| `AABB3` | the same surface in 3D, plus `volume` |
| `CollisionDetector` | broad phase over many tagged boxes: `insert`, `find_collisions` (sweep-and-prune, `O(n log n + k)`), `find_collisions_naive` (reference `O(n^2)`), `find_collisions_distinct_ids`, `clear`, `len`, `is_empty` |
| `Error` | `Inverted { axis }` / `NonFinite { axis }` from the validating constructors |

## Quick start

```rust
use aabb_collision::{AABB, CollisionDetector};

let player = AABB::new([0.0, 0.0], [2.0, 2.0]);
let obstacle = AABB::new([1.5, 1.5], [3.0, 3.0]);

assert!(player.intersects(&obstacle));
assert_eq!(player.overlap(&obstacle).unwrap().area(), 0.25);

let mut detector = CollisionDetector::new();
detector.insert(0, player);
detector.insert(1, obstacle);
assert_eq!(detector.find_collisions(), vec![(0, 1)]);
```

## Conventions and limits (honest)

* **Touching counts as intersecting.** Comparisons are inclusive (`<=` / `>=`), so boxes
  that share only a face, edge or corner intersect; `overlap` returns `Some` with a
  zero-area box in that case.
* **f64 coordinates, exact comparisons.** No epsilon or tolerance is applied anywhere.
* **NaN is inert.** Comparisons against `NaN` are false, so a box with a `NaN`
  coordinate never intersects or contains. `try_new` / `try_from_center` reject
  non-finite coordinates and inverted boxes (`min > max`).
* **Unchecked constructors never fail.** `AABB::new`, `AABB::from_center` and their
  3D counterparts keep the 0.1.0 behaviour: they accept inverted boxes and non-finite
  coordinates. Use `normalized()` or the `try_*` constructors when input is untrusted.
* **Duplicate ids.** `find_collisions` keeps the 0.1.0 behaviour of reporting
  `(id, id)` for two overlapping entries that carry the same id; use
  `find_collisions_distinct_ids` to drop those pairs.
* No spatial index (BVH, grid) beyond the sweep; no SIMD; not `no_std` (uses `Vec`,
  `std::fmt`, `std::error::Error`).

## Proof-of-work examples

```text
cargo run --example demo                 # deterministic 2D/3D scenarios + validation + broad phase
cargo run --release --example sweep_bench # sweep vs naive: equal pair sets + timing (seeded)
cargo test                                # 6 unit + 11 integration + 36 doctests
```

Measured on the development machine (see `RESULTS.md` for the golden output and
digests): with SplitMix64 seeded boxes over a 2000 x 2000 area, sweep-and-prune
returns the **identical** pair set to brute force at N = 500 / 2000 / 8000 and is
4.0x / 8.8x / 13.4x faster (medians of 5 runs).

## API stability

0.2.0 is additive over 0.1.0: all original constructors and methods keep their
signatures and behaviour; `Error`, the `try_*` constructors, `normalized`, `is_valid`,
`find_collisions_naive`, `find_collisions_distinct_ids`, `len`, `is_empty` and the 3D
helpers are new. The sweep-and-prune implementation replaces the O(n^2) loop inside
`find_collisions` with the same pair set.

## License

MIT

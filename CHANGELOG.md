# Changelog

All notable changes to `aabb-collision` are recorded here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/) and the crate uses
semantic versioning. Evidence labels: [proved] [measured] [design] [inferred] [unverified].

## [0.2.0] - 2026-12-30

### Fixed
- **Sweep-and-prune was documented but not implemented.** 0.1.0 described
  `CollisionDetector` as "sweep-and-prune" while `find_collisions` was an O(n^2) double
  loop. `find_collisions` now sorts by `min[0]` and sweeps an active list, returning the
  identical pair set; the old loop is kept as `find_collisions_naive` for comparison and
  is cross-checked against the sweep on seeded scenes. [proved by tests]

### Added
- `Error` (`Inverted { axis }`, `NonFinite { axis }`) and validating constructors
  `AABB::try_new`, `AABB::try_from_center`, `AABB3::try_new`, `AABB3::try_from_center`.
- `AABB::normalized`, `AABB::is_valid`, `AABB3::normalized`, `AABB3::is_valid`.
- Full 3D parity: `AABB3::from_center`, `center`, `half_extents`, `contains_point`,
  `contains`, `overlap`, `merged`.
- `CollisionDetector::find_collisions_naive`, `find_collisions_distinct_ids`, `len`,
  `is_empty`.
- Expanded rustdoc (crate-level conventions and complexity; 36 doctests) and README.
- Proof-of-work examples: `examples/demo.rs` (deterministic scenarios with assertions)
  and `examples/sweep_bench.rs` (seeded SplitMix64 boxes; equality check + timing);
  `RESULTS.md` records the golden output and digests.
- Integration test suite `tests/geometry.rs` (11 tests): boundary semantics, validation,
  NaN inertness, duplicate ids, sweep == naive on seeded scenes.
- Metadata: description, `documentation`, `readme`, `repository`, keywords, categories.

### Changed
- Docs now state the exact conventions: inclusive touching, f64 comparisons with no
  tolerance, NaN inert, unchecked constructors accept inverted/non-finite input.
- `Cargo.toml` description is no longer the placeholder "Rust crate".

### Known limits
- No spatial index beyond sweep-and-prune; no SIMD; no `no_std` (uses `Vec`, `std`).
- `AABB::new` and `AABB::from_center` still accept inverted boxes (0.1.0 behaviour kept).

## [0.1.0] - 2026-06-11

Initial release: 2D `AABB`, 3D `AABB3`, `CollisionDetector` (O(n^2) loop).

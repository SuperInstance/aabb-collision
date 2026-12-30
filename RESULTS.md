# RESULTS — aabb-collision 0.2.0 proof of work

Date: 2026-12-30 UTC. Machine: WSL2 x86_64 dev box, rustc/cargo 1.99.1, edition 2024.
Evidence labels: [proved] read in code/test, [measured] observed run, [design], [inferred], [unverified].

## Gates

```text
cargo test            -> 6 unit + 11 integration (tests/geometry.rs) + 36 doctests, 0 failed
cargo test --release  -> same, 0 failed
cargo clippy --all-targets -- -D warnings -> clean
cargo fmt --check     -> clean
cargo run --example demo            -> OK
cargo run --release --example sweep_bench -> OK
cargo package --allow-dirty --no-verify   -> ok (see package size in OFIX-STATUS)
```

The 0.1.0 baseline had 3 unit tests, 0 doctests, no examples and 0 README
[measured; 0.1.0 tarball].

## Golden output: `examples/demo`

98 lines; sha256 `98b22ad4493a0494f2e56818f9e5526597e4e573ca821a2a6bd6d872f17ebd39`.
Every printed value is asserted in the example before printing [proved].
Key lines:

```text
golden table (2D)
scenario         intersects  overlap area  contains
overlapping      true        1.0           false
touching-edge    true        0.0           false
touching-corner  true        0.0           false
disjoint         false       -             false
nested           true        1.0           true
identical        true        4.0           true

golden table (3D)
scenario         intersects  overlap volume
overlapping      true        1.0
touching-corner  true        0.0
disjoint         false       -

[validation]
  inverted.is_valid()  = false
  normalized           = min [  1.0,   0.0]  max [  2.0,   1.0]
  try_new inverted     = Err(Inverted { axis: 0 })
  try_new NaN          = Err(NonFinite { axis: 0 })
  try_new infinity     = Err(NonFinite { axis: 0 })

[broad phase] 5 boxes
  sweep-and-prune = [(0, 1), (0, 2), (1, 2), (3, 4)]
  brute force     = [(0, 1), (0, 2), (1, 2), (3, 4)]
  identical       = true

[broad phase] duplicate id 7
  sweep-and-prune = [(7, 7)]
  distinct ids    = []
```

## Sweep-and-prune vs brute force: `examples/sweep_bench` (release)

Seeded SplitMix64 boxes: centres in [-1000, 1000]^2, half extents in [1, 40],
base seed `0x5EEDAABB00000001`, 5 runs per scene, medians. Total wall 0.512 s
[measured].

| N | pairs | sweep == naive | digest | sweep median | naive median | speedup |
|---:|---:|---|---|---:|---:|---:|
| 500 | 216 | true | `0xFB72D039E24E1A33` | 0.043 ms | 0.171 ms | 4.01x |
| 2000 | 3374 | true | `0x3126E415BFE53F2C` | 0.428 ms | 3.764 ms | 8.79x |
| 8000 | 52640 | true | `0x75F77BE414A09850` | 5.578 ms | 74.473 ms | 13.35x |

Full bench output sha256 `cca69aefd6dd37a3e6c03380e685cdce68e89fa23320db967614490827361566`.
A second run on the same machine gave 3.46x / 8.62x / 13.44x with the same pair
counts and digests [measured] — the pair sets and digests are deterministic; the
timings are not (single box, no clock pinning).

## Correctness argument

- Sweep sorts indices by `min[0]` with `total_cmp` and tie-breaks by index, then tests a
  box against active boxes whose `max[0] >= current.min[0]` (pruning) and
  `intersects` on both axes; equal pair set to naive is proven by the property test
  over 7 seeded scenes (N = 0, 1, 2, 10, 100, 500, 300) and by the bench's per-N
  equality check [proved by test].
- Units: 2D area, 3D volume, as `f64`.

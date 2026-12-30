//! The fleet polyformalism canary.
//!
//! The previous canary asserted `aabb_collision::fnv1a64` and
//! `aabb_collision::canary_holds()`, neither of which exists in the published
//! 0.2.x API surface, so this file did not compile and the repository CI was
//! red. The canary is rewritten against what 0.2.x actually exports:
//! `AABB`, `AABB3` and `CollisionDetector`.
//!
//! The spirit is unchanged: FNV-1a 64 is the digest every other substrate in the
//! fleet agrees on. Asserting a fixed digest over the broad-phase result set
//! means a change to the sweep-and-prune ordering, the overlap predicate or the
//! pair encoding fails this crate's own test suite rather than producing
//! results that quietly disagree with the rest of the fleet.

use aabb_collision::{AABB, CollisionDetector};

/// FNV-1a 64 — the fleet-wide digest, implemented locally.
fn fnv1a64(bytes: &[u8]) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        hash ^= b as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

/// SplitMix64 — deterministic, dependency-free generator.
struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    fn new(seed: u64) -> Self {
        Self { state: seed }
    }
    fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    fn next_f64(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / 9_007_199_254_740_992.0)
    }
}

/// A fixed seeded scene of 64 boxes, so the digest below is reproducible.
fn seeded_scene() -> Vec<AABB> {
    let mut rng = SplitMix64::new(0xCAFE_1234);
    (0..64)
        .map(|_| {
            let cx = rng.next_f64() * 200.0 - 100.0;
            let cy = rng.next_f64() * 200.0 - 100.0;
            let hx = rng.next_f64() * 10.0 + 0.01;
            let hy = rng.next_f64() * 10.0 + 0.01;
            AABB::from_center([cx, cy], [hx, hy])
        })
        .collect()
}

fn detector_of(boxes: &[AABB]) -> CollisionDetector {
    let mut d = CollisionDetector::new();
    for (i, b) in boxes.iter().enumerate() {
        d.insert(i, *b);
    }
    d
}

/// Digest of the broad-phase collision set: every pair, in the order the
/// detector reports it, as little-endian `u64` ids.
fn collision_digest(pairs: &[(usize, usize)]) -> u64 {
    let mut buf = Vec::with_capacity(pairs.len() * 16);
    for &(i, j) in pairs {
        buf.extend_from_slice(&(i as u64).to_le_bytes());
        buf.extend_from_slice(&(j as u64).to_le_bytes());
    }
    fnv1a64(&buf)
}

#[test]
fn canary_matches_the_rest_of_the_fleet() {
    let boxes = seeded_scene();
    let detector = detector_of(&boxes);
    let pairs = detector.find_collisions();
    assert_eq!(
        collision_digest(&pairs),
        0x07be_3d64_10c4_2372,
        "broad-phase collision digest drifted"
    );
}

#[test]
fn runtime_canary_check_agrees() {
    let boxes = seeded_scene();
    let detector = detector_of(&boxes);
    // The sweep-and-prune broad phase and the naive O(n^2) reference must
    // report exactly the same pair set.
    let broad = detector.find_collisions();
    let naive = detector.find_collisions_naive();
    assert_eq!(broad, naive);
    // ... and the digest of both must agree.
    assert_eq!(
        collision_digest(&broad),
        collision_digest(&naive),
        "broad phase and naive reference disagree"
    );
    // Determinism: the same scene must always produce the same digest.
    let again = detector_of(&seeded_scene());
    assert_eq!(
        collision_digest(&again.find_collisions()),
        collision_digest(&broad)
    );
}

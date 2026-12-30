//! Integration tests for aabb-collision 0.2.0.
//!
//! Covers the 2D/3D boundary conventions, validation constructors and the
//! equality property between sweep-and-prune and the naive O(n^2) reference.

use aabb_collision::{AABB, AABB3, CollisionDetector, Error};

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

fn random_boxes(n: usize, seed: u64) -> Vec<AABB> {
    let mut rng = SplitMix64::new(seed);
    let mut boxes = Vec::with_capacity(n);
    for _ in 0..n {
        let cx = rng.next_f64() * 200.0 - 100.0;
        let cy = rng.next_f64() * 200.0 - 100.0;
        let hx = rng.next_f64() * 10.0 + 0.01;
        let hy = rng.next_f64() * 10.0 + 0.01;
        boxes.push(AABB::from_center([cx, cy], [hx, hy]));
    }
    boxes
}

fn detector_of(boxes: &[AABB]) -> CollisionDetector {
    let mut d = CollisionDetector::new();
    for (i, b) in boxes.iter().enumerate() {
        d.insert(i, *b);
    }
    d
}

#[test]
fn sweep_and_prune_matches_naive_on_seeded_scenes() {
    for (seed, n) in [
        (0x1u64, 0usize),
        (0x2, 1),
        (0x3, 2),
        (0x4, 10),
        (0x5, 100),
        (0x6, 500),
        (0xDEAD_BEEF, 300),
    ] {
        let boxes = random_boxes(n, seed);
        let d = detector_of(&boxes);
        let sweep = d.find_collisions();
        let naive = d.find_collisions_naive();
        assert_eq!(sweep, naive, "seed {seed:#x} n {n}");
        // Sorted and deduplicated for distinct ids.
        let mut sorted = sweep.clone();
        sorted.sort();
        assert_eq!(sorted, sweep);
    }
}

#[test]
fn empty_and_single_box_have_no_pairs() {
    let d = detector_of(&[]);
    assert!(d.is_empty());
    assert_eq!(d.len(), 0);
    assert!(d.find_collisions().is_empty());

    let d = detector_of(&[AABB::new([0.0, 0.0], [1.0, 1.0])]);
    assert_eq!(d.len(), 1);
    assert!(d.find_collisions().is_empty());
}

#[test]
fn touching_boxes_intersect_and_overlap_is_zero_area() {
    let a = AABB::new([0.0, 0.0], [1.0, 1.0]);
    let edge = AABB::new([1.0, 0.0], [2.0, 1.0]);
    assert!(a.intersects(&edge));
    let ov = a.overlap(&edge).expect("touching boxes overlap");
    assert_eq!(ov.area(), 0.0);

    let corner = AABB::new([1.0, 1.0], [2.0, 2.0]);
    assert!(a.intersects(&corner));
    assert_eq!(a.overlap(&corner).unwrap().area(), 0.0);
}

#[test]
fn disjoint_nested_and_identical() {
    let a = AABB::new([0.0, 0.0], [4.0, 4.0]);
    let inside = AABB::new([1.0, 1.0], [2.0, 2.0]);
    let outside = AABB::new([5.0, 5.0], [6.0, 6.0]);

    assert!(a.contains(&inside));
    assert!(!a.contains(&outside));
    assert!(!a.intersects(&outside));
    assert!(a.overlap(&outside).is_none());
    assert_eq!(a.merged(&inside), a);

    let same = a;
    assert!(a.intersects(&same));
    assert!(a.contains(&same));
    assert_eq!(a.overlap(&same), Some(a));
    assert_eq!(a.merged(&same), a);
}

#[test]
fn contains_point_is_inclusive_on_the_boundary() {
    let a = AABB::new([0.0, 0.0], [1.0, 1.0]);
    assert!(a.contains_point([0.0, 0.0]));
    assert!(a.contains_point([1.0, 1.0]));
    assert!(a.contains_point([0.0, 1.0]));
    assert!(!a.contains_point([1.0001, 0.5]));
    assert!(!a.contains_point([-0.0001, 0.5]));
}

#[test]
fn center_half_extents_area_and_from_center_roundtrip() {
    let a = AABB::new([0.0, 0.0], [2.0, 4.0]);
    assert_eq!(a.center(), [1.0, 2.0]);
    assert_eq!(a.half_extents(), [1.0, 2.0]);
    assert_eq!(a.area(), 8.0);
    let b = AABB::from_center([1.0, 2.0], [1.0, 2.0]);
    assert_eq!(a, b);
}

#[test]
fn try_new_rejects_inverted_and_non_finite() {
    assert_eq!(
        AABB::try_new([0.0, 0.0], [1.0, 1.0]).unwrap(),
        AABB::new([0.0, 0.0], [1.0, 1.0])
    );
    assert_eq!(
        AABB::try_new([2.0, 0.0], [1.0, 1.0]),
        Err(Error::Inverted { axis: 0 })
    );
    assert_eq!(
        AABB::try_new([0.0, 3.0], [1.0, 1.0]),
        Err(Error::Inverted { axis: 1 })
    );
    assert_eq!(
        AABB::try_new([f64::NAN, 0.0], [1.0, 1.0]),
        Err(Error::NonFinite { axis: 0 })
    );
    assert_eq!(
        AABB::try_new([0.0, 0.0], [f64::INFINITY, 1.0]),
        Err(Error::NonFinite { axis: 0 })
    );
    assert_eq!(
        AABB::try_from_center([0.0, 0.0], [1.0, -1.0]),
        Err(Error::Inverted { axis: 1 })
    );
}

#[test]
fn normalized_and_is_valid() {
    let inverted = AABB::new([2.0, 0.0], [1.0, 1.0]);
    assert!(!inverted.is_valid());
    assert_eq!(inverted.normalized(), AABB::new([1.0, 0.0], [2.0, 1.0]));
    assert!(inverted.normalized().is_valid());
    assert!(!AABB::new([f64::NAN, 0.0], [1.0, 1.0]).is_valid());
}

#[test]
fn nan_is_inert() {
    let nan = AABB::new([f64::NAN, 0.0], [1.0, 1.0]);
    let good = AABB::new([0.0, 0.0], [1.0, 1.0]);
    assert!(!nan.intersects(&good));
    assert!(!good.intersects(&nan));
    assert!(!nan.contains_point([0.5, 0.5]));
}

#[test]
fn aabb3_api_and_boundaries() {
    let a = AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    let b = AABB3::new([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]);
    assert!(a.intersects(&b));
    assert_eq!(a.volume(), 1.0);
    assert_eq!(a.center(), [0.5, 0.5, 0.5]);
    assert_eq!(a.half_extents(), [0.5, 0.5, 0.5]);
    assert_eq!(AABB3::from_center([0.5, 0.5, 0.5], [0.5, 0.5, 0.5]), a);
    assert_eq!(a.overlap(&b).unwrap().volume(), 0.0);
    assert!(a.contains_point([1.0, 1.0, 1.0]));
    assert!(!a.contains_point([1.0, 1.0, 1.0001]));
    let inner = AABB3::new([0.25, 0.25, 0.25], [0.75, 0.75, 0.75]);
    assert!(a.contains(&inner));
    assert_eq!(a.merged(&inner), a);
    let inverted = AABB3::new([2.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    assert!(!inverted.is_valid());
    assert_eq!(
        inverted.normalized(),
        AABB3::new([1.0, 0.0, 0.0], [2.0, 1.0, 1.0])
    );
    assert_eq!(
        AABB3::try_new([0.0, 0.0, 1.0], [1.0, 1.0, 0.5]),
        Err(Error::Inverted { axis: 2 })
    );
    assert_eq!(
        AABB3::try_new([0.0, 0.0, 0.0], [1.0, f64::NAN, 1.0]),
        Err(Error::NonFinite { axis: 1 })
    );
}

#[test]
fn duplicate_ids_and_clear() {
    let mut d = CollisionDetector::new();
    d.insert(7, AABB::new([0.0, 0.0], [2.0, 2.0]));
    d.insert(7, AABB::new([1.0, 1.0], [3.0, 3.0]));
    // Overlapping entries with the same id keep the 0.1.0 behaviour of a (7, 7) pair.
    assert_eq!(d.find_collisions(), vec![(7, 7)]);
    assert!(d.find_collisions_distinct_ids().is_empty());

    d.clear();
    assert!(d.is_empty());
    assert!(d.find_collisions().is_empty());
}

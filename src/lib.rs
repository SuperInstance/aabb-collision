//! Axis-aligned bounding box (AABB) overlap tests in 2D and 3D, with a
//! sweep-and-prune broad phase.
//!
//! `aabb-collision` is a small, dependency-free geometry crate:
//!
//! * [`AABB`] — a 2D axis-aligned box with overlap, containment and merge queries.
//! * [`AABB3`] — the 3D counterpart.
//! * [`CollisionDetector`] — a broad phase over many boxes.
//!   [`CollisionDetector::find_collisions`] runs a genuine sweep-and-prune
//!   algorithm and returns the same pair set as the reference brute-force
//!   method [`CollisionDetector::find_collisions_naive`].
//!
//! # Quick start
//!
//! ```rust
//! use aabb_collision::{AABB, CollisionDetector};
//!
//! let player = AABB::new([0.0, 0.0], [2.0, 2.0]);
//! let obstacle = AABB::new([1.5, 1.5], [3.0, 3.0]);
//!
//! assert!(player.intersects(&obstacle));
//! assert_eq!(player.overlap(&obstacle).unwrap().area(), 0.25);
//!
//! let mut detector = CollisionDetector::new();
//! detector.insert(0, player);
//! detector.insert(1, obstacle);
//! assert_eq!(detector.find_collisions(), vec![(0, 1)]);
//! ```
//!
//! # Conventions
//!
//! * **Touching counts as intersecting.** [`AABB::intersects`] uses inclusive
//!   comparisons (`<=` / `>=`), so two boxes that share only a face, an edge
//!   or a corner intersect. [`AABB::overlap`] therefore returns
//!   `Some` with a zero-area box when the boxes merely touch.
//! * **Coordinates are `f64`.** Every comparison is an exact `f64`
//!   comparison; no epsilon or tolerance is applied anywhere.
//! * **NaN is inert.** Any comparison against `NaN` is false, so a box with a
//!   `NaN` coordinate never intersects anything and never contains a point.
//!   [`AABB::try_new`] rejects non-finite coordinates; the unchecked
//!   [`AABB::new`] keeps its 0.1.0 behaviour and accepts them.
//! * **The unchecked constructors never fail.** `new`, `from_center` and
//!   their 3D counterparts accept inverted boxes and non-finite coordinates,
//!   exactly as in 0.1.0. Use `try_new` / `try_from_center` when the input
//!   is not known to be well formed.
//!
//! # Complexity
//!
//! [`CollisionDetector::find_collisions`] sorts the boxes by their minimum
//! x coordinate and sweeps once, keeping a list of boxes whose maximum x is
//! still large enough to reach the current box. It is `O(n log n)` for the
//! sort plus the number of overlapping candidate tests, which is typically
//! close to linear for sparse scenes. The reference method
//! [`CollisionDetector::find_collisions_naive`] is a plain `O(n^2)` double
//! loop and is kept for comparison and testing.

use std::fmt;

/// Errors returned by the validating constructors.
///
/// The unchecked constructors ([`AABB::new`], [`AABB::from_center`],
/// [`AABB3::new`], [`AABB3::from_center`]) never fail; these errors come
/// from the `try_*` variants only.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The box is inverted on `axis`: `min[axis] > max[axis]`.
    Inverted {
        /// Index of the offending axis (`0`, `1` or `2`).
        axis: usize,
    },
    /// A coordinate on `axis` is `NaN` or infinite.
    NonFinite {
        /// Index of the offending axis (`0`, `1` or `2`).
        axis: usize,
    },
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Inverted { axis } => {
                write!(f, "axis {axis} is inverted: min > max")
            }
            Error::NonFinite { axis } => {
                write!(
                    f,
                    "axis {axis} has a non-finite coordinate (NaN or infinity)"
                )
            }
        }
    }
}

impl std::error::Error for Error {}

/// A 2D axis-aligned bounding box.
///
/// The box is the closed region `[min[0], max[0]] x [min[1], max[1]]`.
/// Both corner fields are public, so a box can also be built with a struct
/// literal; use [`AABB::try_new`] when the values need validating.
///
/// # Example
///
/// ```rust
/// use aabb_collision::AABB;
///
/// let a = AABB::new([0.0, 0.0], [2.0, 2.0]);
/// let b = AABB::new([1.0, 1.0], [3.0, 3.0]);
///
/// assert!(a.intersects(&b));
/// assert_eq!(a.overlap(&b).unwrap().min, [1.0, 1.0]);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AABB {
    /// Minimum corner (inclusive).
    pub min: [f64; 2],
    /// Maximum corner (inclusive).
    pub max: [f64; 2],
}

impl AABB {
    /// Create a box from its two corners.
    ///
    /// This is the 0.1.0 constructor and it is deliberately unchecked: the
    /// corners are stored exactly as given, so inverted boxes (where
    /// `min[axis] > max[axis]`) and non-finite coordinates are accepted.
    /// Use [`AABB::try_new`] to reject them.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let box_ = AABB::new([0.0, 0.0], [1.0, 1.0]);
    /// assert_eq!(box_.min, [0.0, 0.0]);
    /// ```
    pub fn new(min: [f64; 2], max: [f64; 2]) -> Self {
        Self { min, max }
    }

    /// Create a box from its two corners, rejecting invalid input.
    ///
    /// The box is rejected when a coordinate is `NaN` or infinite
    /// ([`Error::NonFinite`]) or when a corner is inverted on some axis
    /// ([`Error::Inverted`]).
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB, Error};
    ///
    /// assert!(AABB::try_new([0.0, 0.0], [1.0, 1.0]).is_ok());
    /// assert_eq!(
    ///     AABB::try_new([2.0, 0.0], [1.0, 1.0]),
    ///     Err(Error::Inverted { axis: 0 })
    /// );
    /// ```
    pub fn try_new(min: [f64; 2], max: [f64; 2]) -> Result<Self, Error> {
        for axis in 0..2 {
            if !min[axis].is_finite() || !max[axis].is_finite() {
                return Err(Error::NonFinite { axis });
            }
            if min[axis] > max[axis] {
                return Err(Error::Inverted { axis });
            }
        }
        Ok(Self { min, max })
    }

    /// Create a box from its centre and half extents.
    ///
    /// Unchecked, like [`AABB::new`]: a negative half extent produces an
    /// inverted box rather than an error. Use [`AABB::try_from_center`] to
    /// reject that.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let box_ = AABB::from_center([1.0, 1.0], [0.5, 0.5]);
    /// assert_eq!(box_.min, [0.5, 0.5]);
    /// assert_eq!(box_.max, [1.5, 1.5]);
    /// ```
    pub fn from_center(center: [f64; 2], half_extents: [f64; 2]) -> Self {
        Self {
            min: [center[0] - half_extents[0], center[1] - half_extents[1]],
            max: [center[0] + half_extents[0], center[1] + half_extents[1]],
        }
    }

    /// Create a box from its centre and half extents, rejecting invalid input.
    ///
    /// A negative half extent is reported as [`Error::Inverted`] on that axis
    /// and a non-finite value as [`Error::NonFinite`].
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB, Error};
    ///
    /// assert!(AABB::try_from_center([0.0, 0.0], [1.0, 1.0]).is_ok());
    /// assert_eq!(
    ///     AABB::try_from_center([0.0, 0.0], [-1.0, 1.0]),
    ///     Err(Error::Inverted { axis: 0 })
    /// );
    /// ```
    pub fn try_from_center(center: [f64; 2], half_extents: [f64; 2]) -> Result<Self, Error> {
        for axis in 0..2 {
            if !center[axis].is_finite() || !half_extents[axis].is_finite() {
                return Err(Error::NonFinite { axis });
            }
            if half_extents[axis] < 0.0 {
                return Err(Error::Inverted { axis });
            }
        }
        Self::try_new(
            [center[0] - half_extents[0], center[1] - half_extents[1]],
            [center[0] + half_extents[0], center[1] + half_extents[1]],
        )
    }

    /// Centre of the box.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// assert_eq!(AABB::new([0.0, 0.0], [2.0, 4.0]).center(), [1.0, 2.0]);
    /// ```
    pub fn center(&self) -> [f64; 2] {
        [
            (self.min[0] + self.max[0]) / 2.0,
            (self.min[1] + self.max[1]) / 2.0,
        ]
    }

    /// Half extents of the box, i.e. half its side lengths.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// assert_eq!(AABB::new([0.0, 0.0], [2.0, 4.0]).half_extents(), [1.0, 2.0]);
    /// ```
    pub fn half_extents(&self) -> [f64; 2] {
        [
            (self.max[0] - self.min[0]) / 2.0,
            (self.max[1] - self.min[1]) / 2.0,
        ]
    }

    /// Return the box with its corners sorted, so that
    /// `min[axis] <= max[axis]` on every axis.
    ///
    /// `NaN` coordinates are left where they are: a comparison with `NaN` is
    /// false, so no swapping happens on that axis. A normalized box with a
    /// `NaN` coordinate is still not [`AABB::is_valid`].
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let inverted = AABB::new([2.0, 0.0], [1.0, 1.0]);
    /// let fixed = inverted.normalized();
    /// assert_eq!(fixed.min, [1.0, 0.0]);
    /// assert_eq!(fixed.max, [2.0, 1.0]);
    /// ```
    pub fn normalized(&self) -> AABB {
        let mut min = self.min;
        let mut max = self.max;
        for axis in 0..2 {
            if min[axis] > max[axis] {
                std::mem::swap(&mut min[axis], &mut max[axis]);
            }
        }
        AABB { min, max }
    }

    /// Whether the box is well formed: finite on every axis and
    /// `min[axis] <= max[axis]`.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// assert!(AABB::new([0.0, 0.0], [1.0, 1.0]).is_valid());
    /// assert!(!AABB::new([2.0, 0.0], [1.0, 1.0]).is_valid());
    /// assert!(!AABB::new([f64::NAN, 0.0], [1.0, 1.0]).is_valid());
    /// ```
    pub fn is_valid(&self) -> bool {
        (0..2).all(|axis| {
            self.min[axis].is_finite()
                && self.max[axis].is_finite()
                && self.min[axis] <= self.max[axis]
        })
    }

    /// Whether the two boxes overlap.
    ///
    /// Touching counts as overlapping: the comparison is inclusive on both
    /// sides, so boxes that share a face, an edge or a corner intersect.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let a = AABB::new([0.0, 0.0], [1.0, 1.0]);
    /// let touching = AABB::new([1.0, 0.0], [2.0, 1.0]);
    /// assert!(a.intersects(&touching));
    /// ```
    pub fn intersects(&self, other: &AABB) -> bool {
        self.min[0] <= other.max[0]
            && self.max[0] >= other.min[0]
            && self.min[1] <= other.max[1]
            && self.max[1] >= other.min[1]
    }

    /// Whether the point lies inside the box (boundary included).
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let box_ = AABB::new([0.0, 0.0], [1.0, 1.0]);
    /// assert!(box_.contains_point([0.5, 0.5]));
    /// assert!(box_.contains_point([0.0, 0.0]));
    /// assert!(!box_.contains_point([1.5, 0.5]));
    /// ```
    pub fn contains_point(&self, p: [f64; 2]) -> bool {
        p[0] >= self.min[0] && p[0] <= self.max[0] && p[1] >= self.min[1] && p[1] <= self.max[1]
    }

    /// Whether `other` lies entirely inside this box (boundary included).
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let outer = AABB::new([0.0, 0.0], [4.0, 4.0]);
    /// let inner = AABB::new([1.0, 1.0], [2.0, 2.0]);
    /// assert!(outer.contains(&inner));
    /// assert!(!inner.contains(&outer));
    /// ```
    pub fn contains(&self, other: &AABB) -> bool {
        self.min[0] <= other.min[0]
            && self.max[0] >= other.max[0]
            && self.min[1] <= other.min[1]
            && self.max[1] >= other.max[1]
    }

    /// Compute the overlapping region, if any.
    ///
    /// Returns `None` when the boxes are disjoint. When the boxes only
    /// touch, the overlap is a degenerate box with zero area, and `Some`
    /// is returned — the same convention as [`AABB::intersects`].
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let a = AABB::new([0.0, 0.0], [2.0, 2.0]);
    /// let b = AABB::new([1.0, 1.0], [3.0, 3.0]);
    /// let overlap = a.overlap(&b).unwrap();
    /// assert_eq!(overlap.min, [1.0, 1.0]);
    /// assert_eq!(overlap.max, [2.0, 2.0]);
    ///
    /// let far = AABB::new([10.0, 10.0], [11.0, 11.0]);
    /// assert!(a.overlap(&far).is_none());
    /// ```
    pub fn overlap(&self, other: &AABB) -> Option<AABB> {
        if !self.intersects(other) {
            return None;
        }
        Some(AABB {
            min: [self.min[0].max(other.min[0]), self.min[1].max(other.min[1])],
            max: [self.max[0].min(other.max[0]), self.max[1].min(other.max[1])],
        })
    }

    /// Smallest box containing both boxes.
    ///
    /// The result is not normalized: if an input box is inverted, the merged
    /// box inherits that inversion.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// let a = AABB::new([0.0, 0.0], [1.0, 1.0]);
    /// let b = AABB::new([3.0, 2.0], [4.0, 5.0]);
    /// let merged = a.merged(&b);
    /// assert_eq!(merged.min, [0.0, 0.0]);
    /// assert_eq!(merged.max, [4.0, 5.0]);
    /// ```
    pub fn merged(&self, other: &AABB) -> AABB {
        AABB {
            min: [self.min[0].min(other.min[0]), self.min[1].min(other.min[1])],
            max: [self.max[0].max(other.max[0]), self.max[1].max(other.max[1])],
        }
    }

    /// Area of the box.
    ///
    /// An inverted box has a negative area, and a degenerate box (touching
    /// overlap) has an area of zero.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB;
    ///
    /// assert_eq!(AABB::new([0.0, 0.0], [2.0, 3.0]).area(), 6.0);
    /// assert_eq!(AABB::new([1.0, 0.0], [1.0, 2.0]).area(), 0.0);
    /// ```
    pub fn area(&self) -> f64 {
        (self.max[0] - self.min[0]) * (self.max[1] - self.min[1])
    }
}

/// Broad-phase collision checker over a set of identified boxes.
///
/// Boxes are inserted with an identifier; the detector reports which
/// identifiers overlap. Inserting the same identifier twice is allowed —
/// see [`CollisionDetector::find_collisions`] for how that is reported.
///
/// # Example
///
/// ```rust
/// use aabb_collision::{AABB, CollisionDetector};
///
/// let mut detector = CollisionDetector::new();
/// detector.insert(0, AABB::new([0.0, 0.0], [2.0, 2.0]));
/// detector.insert(1, AABB::new([1.0, 1.0], [3.0, 3.0]));
/// detector.insert(2, AABB::new([10.0, 10.0], [11.0, 11.0]));
///
/// assert_eq!(detector.find_collisions(), vec![(0, 1)]);
/// ```
#[derive(Debug, Clone)]
pub struct CollisionDetector {
    boxes: Vec<(usize, AABB)>,
}

impl CollisionDetector {
    /// Create an empty detector.
    pub fn new() -> Self {
        Self { boxes: Vec::new() }
    }

    /// Insert a box under an identifier.
    ///
    /// The same identifier may be inserted more than once; each insertion is
    /// a separate entry.
    pub fn insert(&mut self, id: usize, aabb: AABB) {
        self.boxes.push((id, aabb));
    }

    /// Remove every inserted box.
    pub fn clear(&mut self) {
        self.boxes.clear();
    }

    /// Number of inserted boxes.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB, CollisionDetector};
    ///
    /// let mut detector = CollisionDetector::new();
    /// assert_eq!(detector.len(), 0);
    /// detector.insert(7, AABB::new([0.0, 0.0], [1.0, 1.0]));
    /// assert_eq!(detector.len(), 1);
    /// ```
    pub fn len(&self) -> usize {
        self.boxes.len()
    }

    /// Whether no box has been inserted.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::CollisionDetector;
    ///
    /// assert!(CollisionDetector::new().is_empty());
    /// ```
    pub fn is_empty(&self) -> bool {
        self.boxes.is_empty()
    }

    /// Find all pairs of overlapping boxes with a sweep-and-prune broad phase.
    ///
    /// The boxes are sorted by their minimum x coordinate and swept once.
    /// A box leaves the active list as soon as its maximum x is smaller than
    /// the current minimum x, because it can then not overlap the current box
    /// nor any later one.
    ///
    /// The result is sorted and deduplicated. Every reported pair is a pair of
    /// *inserted entries*; the identifiers in a pair are ordered so that the
    /// smaller one comes first. If two entries carry the **same** identifier
    /// and overlap, the pair `(id, id)` is reported — this is the 0.1.0
    /// behaviour, unchanged. Use
    /// [`CollisionDetector::find_collisions_distinct_ids`] to get only pairs
    /// with two different identifiers.
    ///
    /// The set of reported pairs is identical to
    /// [`CollisionDetector::find_collisions_naive`].
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB, CollisionDetector};
    ///
    /// let mut detector = CollisionDetector::new();
    /// detector.insert(0, AABB::new([0.0, 0.0], [2.0, 2.0]));
    /// detector.insert(1, AABB::new([1.0, 1.0], [3.0, 3.0]));
    /// detector.insert(2, AABB::new([10.0, 10.0], [11.0, 11.0]));
    ///
    /// assert_eq!(detector.find_collisions(), vec![(0, 1)]);
    /// ```
    pub fn find_collisions(&self) -> Vec<(usize, usize)> {
        let mut pairs = Vec::new();

        // Sort by minimum x. The index breaks ties so that the order stays
        // deterministic even for equal (or NaN) minimum x values.
        let mut order: Vec<usize> = (0..self.boxes.len()).collect();
        order.sort_by(|&a, &b| {
            self.boxes[a].1.min[0]
                .total_cmp(&self.boxes[b].1.min[0])
                .then(a.cmp(&b))
        });

        let mut active: Vec<usize> = Vec::new();
        for &current in &order {
            let current_min_x = self.boxes[current].1.min[0];
            // Prune the entries that cannot reach this box nor any later one.
            // The comparison is strict so that touching boxes stay active.
            active.retain(|&other| self.boxes[other].1.max[0] >= current_min_x);

            for &other in &active {
                if self.boxes[other].1.intersects(&self.boxes[current].1) {
                    pairs.push(normalized_pair(self.boxes[other].0, self.boxes[current].0));
                }
            }
            active.push(current);
        }

        pairs.sort_unstable();
        pairs.dedup();
        pairs
    }

    /// Find all pairs of overlapping boxes with a brute-force double loop.
    ///
    /// This is the reference implementation the sweep-and-prune method is
    /// checked against: it tests every pair of inserted boxes, so it costs
    /// `O(n^2)`. The returned pairs are the same set as
    /// [`CollisionDetector::find_collisions`].
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB, CollisionDetector};
    ///
    /// let mut detector = CollisionDetector::new();
    /// detector.insert(0, AABB::new([0.0, 0.0], [2.0, 2.0]));
    /// detector.insert(1, AABB::new([1.0, 1.0], [3.0, 3.0]));
    ///
    /// assert_eq!(detector.find_collisions_naive(), vec![(0, 1)]);
    /// ```
    pub fn find_collisions_naive(&self) -> Vec<(usize, usize)> {
        let mut pairs = Vec::new();
        for i in 0..self.boxes.len() {
            for j in (i + 1)..self.boxes.len() {
                if self.boxes[i].1.intersects(&self.boxes[j].1) {
                    pairs.push(normalized_pair(self.boxes[i].0, self.boxes[j].0));
                }
            }
        }
        pairs.sort_unstable();
        pairs.dedup();
        pairs
    }

    /// Like [`CollisionDetector::find_collisions`], but only pairs with two
    /// different identifiers are reported.
    ///
    /// Entries that share an identifier are dropped, so every reported pair
    /// satisfies `a < b`.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB, CollisionDetector};
    ///
    /// let mut detector = CollisionDetector::new();
    /// detector.insert(4, AABB::new([0.0, 0.0], [2.0, 2.0]));
    /// detector.insert(4, AABB::new([1.0, 1.0], [3.0, 3.0]));
    ///
    /// assert_eq!(detector.find_collisions(), vec![(4, 4)]);
    /// assert!(detector.find_collisions_distinct_ids().is_empty());
    /// ```
    pub fn find_collisions_distinct_ids(&self) -> Vec<(usize, usize)> {
        self.find_collisions()
            .into_iter()
            .filter(|(a, b)| a < b)
            .collect()
    }
}

impl Default for CollisionDetector {
    fn default() -> Self {
        Self::new()
    }
}

/// Order two identifiers so that the smaller one comes first.
///
/// Equal identifiers stay equal, which keeps the 0.1.0 behaviour of
/// reporting `(id, id)` for two overlapping entries with the same id.
fn normalized_pair(a: usize, b: usize) -> (usize, usize) {
    if a < b { (a, b) } else { (b, a) }
}

/// A 3D axis-aligned bounding box.
///
/// The 3D counterpart of [`AABB`], with the same conventions: touching
/// counts as intersecting, comparisons are exact `f64` comparisons and
/// `NaN` is inert.
///
/// # Example
///
/// ```rust
/// use aabb_collision::AABB3;
///
/// let a = AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
/// let b = AABB3::new([0.5, 0.5, 0.5], [2.0, 2.0, 2.0]);
///
/// assert!(a.intersects(&b));
/// assert_eq!(a.volume(), 1.0);
/// ```
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AABB3 {
    /// Minimum corner (inclusive).
    pub min: [f64; 3],
    /// Maximum corner (inclusive).
    pub max: [f64; 3],
}

impl AABB3 {
    /// Create a box from its two corners.
    ///
    /// Unchecked, like [`AABB::new`]: inverted boxes and non-finite
    /// coordinates are accepted.
    pub fn new(min: [f64; 3], max: [f64; 3]) -> Self {
        Self { min, max }
    }

    /// Create a box from its two corners, rejecting invalid input.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB3, Error};
    ///
    /// assert!(AABB3::try_new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]).is_ok());
    /// assert_eq!(
    ///     AABB3::try_new([0.0, 0.0, 1.0], [1.0, 1.0, 0.5]),
    ///     Err(Error::Inverted { axis: 2 })
    /// );
    /// ```
    pub fn try_new(min: [f64; 3], max: [f64; 3]) -> Result<Self, Error> {
        for axis in 0..3 {
            if !min[axis].is_finite() || !max[axis].is_finite() {
                return Err(Error::NonFinite { axis });
            }
            if min[axis] > max[axis] {
                return Err(Error::Inverted { axis });
            }
        }
        Ok(Self { min, max })
    }

    /// Create a box from its centre and half extents.
    ///
    /// Unchecked, like [`AABB::from_center`]: a negative half extent
    /// produces an inverted box rather than an error.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let box_ = AABB3::from_center([0.0, 0.0, 0.0], [1.0, 2.0, 3.0]);
    /// assert_eq!(box_.min, [-1.0, -2.0, -3.0]);
    /// assert_eq!(box_.max, [1.0, 2.0, 3.0]);
    /// ```
    pub fn from_center(center: [f64; 3], half_extents: [f64; 3]) -> Self {
        Self {
            min: [
                center[0] - half_extents[0],
                center[1] - half_extents[1],
                center[2] - half_extents[2],
            ],
            max: [
                center[0] + half_extents[0],
                center[1] + half_extents[1],
                center[2] + half_extents[2],
            ],
        }
    }

    /// Create a box from its centre and half extents, rejecting invalid input.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::{AABB3, Error};
    ///
    /// assert!(AABB3::try_from_center([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]).is_ok());
    /// assert_eq!(
    ///     AABB3::try_from_center([0.0, 0.0, 0.0], [1.0, -1.0, 1.0]),
    ///     Err(Error::Inverted { axis: 1 })
    /// );
    /// ```
    pub fn try_from_center(center: [f64; 3], half_extents: [f64; 3]) -> Result<Self, Error> {
        for axis in 0..3 {
            if !center[axis].is_finite() || !half_extents[axis].is_finite() {
                return Err(Error::NonFinite { axis });
            }
            if half_extents[axis] < 0.0 {
                return Err(Error::Inverted { axis });
            }
        }
        Self::try_new(
            [
                center[0] - half_extents[0],
                center[1] - half_extents[1],
                center[2] - half_extents[2],
            ],
            [
                center[0] + half_extents[0],
                center[1] + half_extents[1],
                center[2] + half_extents[2],
            ],
        )
    }

    /// Centre of the box.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// assert_eq!(AABB3::new([0.0, 0.0, 0.0], [2.0, 4.0, 6.0]).center(), [1.0, 2.0, 3.0]);
    /// ```
    pub fn center(&self) -> [f64; 3] {
        [
            (self.min[0] + self.max[0]) / 2.0,
            (self.min[1] + self.max[1]) / 2.0,
            (self.min[2] + self.max[2]) / 2.0,
        ]
    }

    /// Half extents of the box, i.e. half its side lengths.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// assert_eq!(AABB3::new([0.0, 0.0, 0.0], [2.0, 4.0, 6.0]).half_extents(), [1.0, 2.0, 3.0]);
    /// ```
    pub fn half_extents(&self) -> [f64; 3] {
        [
            (self.max[0] - self.min[0]) / 2.0,
            (self.max[1] - self.min[1]) / 2.0,
            (self.max[2] - self.min[2]) / 2.0,
        ]
    }

    /// Return the box with its corners sorted, so that
    /// `min[axis] <= max[axis]` on every axis.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let fixed = AABB3::new([0.0, 5.0, 0.0], [1.0, 2.0, 1.0]).normalized();
    /// assert_eq!(fixed.min, [0.0, 2.0, 0.0]);
    /// assert_eq!(fixed.max, [1.0, 5.0, 1.0]);
    /// ```
    pub fn normalized(&self) -> AABB3 {
        let mut min = self.min;
        let mut max = self.max;
        for axis in 0..3 {
            if min[axis] > max[axis] {
                std::mem::swap(&mut min[axis], &mut max[axis]);
            }
        }
        AABB3 { min, max }
    }

    /// Whether the box is well formed: finite on every axis and
    /// `min[axis] <= max[axis]`.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// assert!(AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]).is_valid());
    /// assert!(!AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, f64::INFINITY]).is_valid());
    /// ```
    pub fn is_valid(&self) -> bool {
        (0..3).all(|axis| {
            self.min[axis].is_finite()
                && self.max[axis].is_finite()
                && self.min[axis] <= self.max[axis]
        })
    }

    /// Whether the two boxes overlap.
    ///
    /// Touching counts as overlapping (inclusive comparisons).
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let a = AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    /// let touching = AABB3::new([1.0, 0.0, 0.0], [2.0, 1.0, 1.0]);
    /// assert!(a.intersects(&touching));
    /// ```
    pub fn intersects(&self, other: &AABB3) -> bool {
        self.min[0] <= other.max[0]
            && self.max[0] >= other.min[0]
            && self.min[1] <= other.max[1]
            && self.max[1] >= other.min[1]
            && self.min[2] <= other.max[2]
            && self.max[2] >= other.min[2]
    }

    /// Whether the point lies inside the box (boundary included).
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let box_ = AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    /// assert!(box_.contains_point([0.5, 0.5, 0.5]));
    /// assert!(!box_.contains_point([0.5, 0.5, 1.5]));
    /// ```
    pub fn contains_point(&self, p: [f64; 3]) -> bool {
        p[0] >= self.min[0]
            && p[0] <= self.max[0]
            && p[1] >= self.min[1]
            && p[1] <= self.max[1]
            && p[2] >= self.min[2]
            && p[2] <= self.max[2]
    }

    /// Whether `other` lies entirely inside this box (boundary included).
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let outer = AABB3::new([0.0, 0.0, 0.0], [4.0, 4.0, 4.0]);
    /// let inner = AABB3::new([1.0, 1.0, 1.0], [2.0, 2.0, 2.0]);
    /// assert!(outer.contains(&inner));
    /// assert!(!inner.contains(&outer));
    /// ```
    pub fn contains(&self, other: &AABB3) -> bool {
        self.min[0] <= other.min[0]
            && self.max[0] >= other.max[0]
            && self.min[1] <= other.min[1]
            && self.max[1] >= other.max[1]
            && self.min[2] <= other.min[2]
            && self.max[2] >= other.max[2]
    }

    /// Compute the overlapping region, if any.
    ///
    /// Returns `None` when the boxes are disjoint; a touching pair gives a
    /// degenerate box with zero volume.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let a = AABB3::new([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]);
    /// let b = AABB3::new([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]);
    /// let overlap = a.overlap(&b).unwrap();
    /// assert_eq!(overlap.min, [1.0, 1.0, 1.0]);
    /// assert_eq!(overlap.volume(), 1.0);
    /// ```
    pub fn overlap(&self, other: &AABB3) -> Option<AABB3> {
        if !self.intersects(other) {
            return None;
        }
        Some(AABB3 {
            min: [
                self.min[0].max(other.min[0]),
                self.min[1].max(other.min[1]),
                self.min[2].max(other.min[2]),
            ],
            max: [
                self.max[0].min(other.max[0]),
                self.max[1].min(other.max[1]),
                self.max[2].min(other.max[2]),
            ],
        })
    }

    /// Smallest box containing both boxes.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// let a = AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]);
    /// let b = AABB3::new([2.0, 2.0, 2.0], [3.0, 3.0, 3.0]);
    /// let merged = a.merged(&b);
    /// assert_eq!(merged.min, [0.0, 0.0, 0.0]);
    /// assert_eq!(merged.max, [3.0, 3.0, 3.0]);
    /// ```
    pub fn merged(&self, other: &AABB3) -> AABB3 {
        AABB3 {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }

    /// Volume of the box.
    ///
    /// # Example
    ///
    /// ```rust
    /// use aabb_collision::AABB3;
    ///
    /// assert_eq!(AABB3::new([0.0, 0.0, 0.0], [2.0, 3.0, 4.0]).volume(), 24.0);
    /// ```
    pub fn volume(&self) -> f64 {
        (self.max[0] - self.min[0]) * (self.max[1] - self.min[1]) * (self.max[2] - self.min[2])
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_overlap() {
        let a = AABB::new([0.0, 0.0], [2.0, 2.0]);
        let b = AABB::new([1.0, 1.0], [3.0, 3.0]);
        assert!(a.intersects(&b));
        let overlap = a.overlap(&b).unwrap();
        assert_eq!(overlap.min, [1.0, 1.0]);
        assert_eq!(overlap.max, [2.0, 2.0]);
    }

    #[test]
    fn test_no_overlap() {
        let a = AABB::new([0.0, 0.0], [1.0, 1.0]);
        let b = AABB::new([2.0, 2.0], [3.0, 3.0]);
        assert!(!a.intersects(&b));
    }

    #[test]
    fn test_collision_detector() {
        let mut det = CollisionDetector::new();
        det.insert(0, AABB::new([0.0, 0.0], [2.0, 2.0]));
        det.insert(1, AABB::new([1.0, 1.0], [3.0, 3.0]));
        det.insert(2, AABB::new([10.0, 10.0], [11.0, 11.0]));
        let pairs = det.find_collisions();
        assert_eq!(pairs, vec![(0, 1)]);
    }

    #[test]
    fn touching_boxes_intersect() {
        let a = AABB::new([0.0, 0.0], [1.0, 1.0]);
        let b = AABB::new([1.0, 0.0], [2.0, 1.0]);
        assert!(a.intersects(&b));
        assert_eq!(a.overlap(&b).unwrap().area(), 0.0);
    }

    #[test]
    fn try_new_rejects_inverted_and_non_finite() {
        assert_eq!(
            AABB::try_new([1.0, 0.0], [0.0, 1.0]),
            Err(Error::Inverted { axis: 0 })
        );
        assert_eq!(
            AABB::try_new([0.0, 0.0], [f64::NAN, 1.0]),
            Err(Error::NonFinite { axis: 0 })
        );
        assert_eq!(
            AABB::try_new([0.0, 0.0], [f64::INFINITY, 1.0]),
            Err(Error::NonFinite { axis: 0 })
        );
        assert!(AABB::try_new([0.0, 0.0], [1.0, 1.0]).is_ok());
    }

    #[test]
    fn normalized_sorts_corners() {
        let box_ = AABB::new([2.0, -1.0], [1.0, 3.0]).normalized();
        assert_eq!(box_.min, [1.0, -1.0]);
        assert_eq!(box_.max, [2.0, 3.0]);
        assert!(box_.is_valid());
    }
}

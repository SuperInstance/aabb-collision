//! Deterministic demonstration of the `aabb-collision` API.
//!
//! Every value printed here is asserted before it is printed, so the example
//! fails loudly if the crate's behaviour ever changes. The tables are golden
//! output: the same values are reproduced in `RESULTS.md`.
//!
//! Run with:
//!
//! ``@text
//! cargo run --example demo
//! ```

use aabb_collision::{AABB, AABB3, CollisionDetector, Error};

fn fmt2(v: [f64; 2]) -> String {
    format!("[{:>5.1}, {:>5.1}]", v[0], v[1])
}

fn fmt3(v: [f64; 3]) -> String {
    format!("[{:>5.1}, {:>5.1}, {:>5.1}]", v[0], v[1], v[2])
}

fn fmt_opt(v: Option<f64>) -> String {
    match v {
        Some(value) => format!("{value:.1}"),
        None => "-".to_string(),
    }
}

struct Scenario2 {
    name: &'static str,
    a: AABB,
    b: AABB,
    intersects: bool,
    area: Option<f64>,
    contains: bool,
}

struct Scenario3 {
    name: &'static str,
    a: AABB3,
    b: AABB3,
    intersects: bool,
    volume: Option<f64>,
}

fn main() {
    println!("aabb-collision 0.2.0 - deterministic demo");
    println!("========================================");
    println!();

    // ---------------------------------------------------------------
    // 2D scenarios
    // ---------------------------------------------------------------
    let scenarios2 = [
        Scenario2 {
            name: "overlapping",
            a: AABB::new([0.0, 0.0], [2.0, 2.0]),
            b: AABB::new([1.0, 1.0], [3.0, 3.0]),
            intersects: true,
            area: Some(1.0),
            contains: false,
        },
        Scenario2 {
            name: "touching-edge",
            a: AABB::new([0.0, 0.0], [1.0, 1.0]),
            b: AABB::new([1.0, 0.0], [2.0, 1.0]),
            intersects: true,
            area: Some(0.0),
            contains: false,
        },
        Scenario2 {
            name: "touching-corner",
            a: AABB::new([0.0, 0.0], [1.0, 1.0]),
            b: AABB::new([1.0, 1.0], [2.0, 2.0]),
            intersects: true,
            area: Some(0.0),
            contains: false,
        },
        Scenario2 {
            name: "disjoint",
            a: AABB::new([0.0, 0.0], [1.0, 1.0]),
            b: AABB::new([2.0, 2.0], [3.0, 3.0]),
            intersects: false,
            area: None,
            contains: false,
        },
        Scenario2 {
            name: "nested",
            a: AABB::new([0.0, 0.0], [4.0, 4.0]),
            b: AABB::new([1.0, 1.0], [2.0, 2.0]),
            intersects: true,
            area: Some(1.0),
            contains: true,
        },
        Scenario2 {
            name: "identical",
            a: AABB::new([0.0, 0.0], [2.0, 2.0]),
            b: AABB::new([0.0, 0.0], [2.0, 2.0]),
            intersects: true,
            area: Some(4.0),
            contains: true,
        },
    ];

    println!("[2D] scenarios");
    for s in &scenarios2 {
        let intersects = s.a.intersects(&s.b);
        let area = s.a.overlap(&s.b).map(|o| o.area());
        let contains = s.a.contains(&s.b);
        assert_eq!(intersects, s.intersects, "{}", s.name);
        assert_eq!(area, s.area, "{}", s.name);
        assert_eq!(contains, s.contains, "{}", s.name);

        println!("  {}", s.name);
        println!(
            "    a          = min {}  max {}",
            fmt2(s.a.min),
            fmt2(s.a.max)
        );
        println!(
            "    b          = min {}  max {}",
            fmt2(s.b.min),
            fmt2(s.b.max)
        );
        println!("    intersects = {}", intersects);
        println!(
            "    overlap    = {}",
            match s.a.overlap(&s.b) {
                Some(o) => format!("min {}  max {}", fmt2(o.min), fmt2(o.max)),
                None => "none".to_string(),
            }
        );
        println!("    area       = {}", fmt_opt(area));
        println!("    a contains b = {}", contains);
    }
    println!();

    println!("golden table (2D)");
    println!(
        "{:<16} {:<11} {:<13} {:<9}",
        "scenario", "intersects", "overlap area", "contains"
    );
    for s in &scenarios2 {
        println!(
            "{:<16} {:<11} {:<13} {:<9}",
            s.name,
            s.intersects,
            fmt_opt(s.area),
            s.contains
        );
    }
    println!();

    // ---------------------------------------------------------------
    // 3D scenarios
    // ---------------------------------------------------------------
    let scenarios3 = [
        Scenario3 {
            name: "overlapping",
            a: AABB3::new([0.0, 0.0, 0.0], [2.0, 2.0, 2.0]),
            b: AABB3::new([1.0, 1.0, 1.0], [3.0, 3.0, 3.0]),
            intersects: true,
            volume: Some(1.0),
        },
        Scenario3 {
            name: "touching-corner",
            a: AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            b: AABB3::new([1.0, 1.0, 1.0], [2.0, 2.0, 2.0]),
            intersects: true,
            volume: Some(0.0),
        },
        Scenario3 {
            name: "disjoint",
            a: AABB3::new([0.0, 0.0, 0.0], [1.0, 1.0, 1.0]),
            b: AABB3::new([2.0, 2.0, 2.0], [3.0, 3.0, 3.0]),
            intersects: false,
            volume: None,
        },
    ];

    println!("[3D] scenarios");
    for s in &scenarios3 {
        let intersects = s.a.intersects(&s.b);
        let volume = s.a.overlap(&s.b).map(|o| o.volume());
        assert_eq!(intersects, s.intersects, "{}", s.name);
        assert_eq!(volume, s.volume, "{}", s.name);

        println!("  {}", s.name);
        println!(
            "    a          = min {}  max {}",
            fmt3(s.a.min),
            fmt3(s.a.max)
        );
        println!(
            "    b          = min {}  max {}",
            fmt3(s.b.min),
            fmt3(s.b.max)
        );
        println!("    intersects = {}", intersects);
        println!(
            "    overlap    = {}",
            match s.a.overlap(&s.b) {
                Some(o) => format!("min {}  max {}", fmt3(o.min), fmt3(o.max)),
                None => "none".to_string(),
            }
        );
        println!("    volume     = {}", fmt_opt(volume));
    }
    println!();

    println!("golden table (3D)");
    println!(
        "{:<16} {:<11} {:<13}",
        "scenario", "intersects", "overlap volume"
    );
    for s in &scenarios3 {
        println!(
            "{:<16} {:<11} {:<13}",
            s.name,
            s.intersects,
            fmt_opt(s.volume)
        );
    }
    println!();

    // ---------------------------------------------------------------
    // Validation and normalization
    // ---------------------------------------------------------------
    println!("[validation]");
    let inverted = AABB::new([2.0, 0.0], [1.0, 1.0]);
    let normalized = inverted.normalized();
    assert_eq!(normalized.min, [1.0, 0.0]);
    assert_eq!(normalized.max, [2.0, 1.0]);
    assert!(!inverted.is_valid());
    assert!(normalized.is_valid());

    let err_inverted = AABB::try_new([2.0, 0.0], [1.0, 1.0]);
    assert_eq!(err_inverted, Err(Error::Inverted { axis: 0 }));
    let err_nan = AABB::try_new([0.0, 0.0], [f64::NAN, 1.0]);
    assert_eq!(err_nan, Err(Error::NonFinite { axis: 0 }));
    let err_inf = AABB::try_new([0.0, 0.0], [f64::INFINITY, 1.0]);
    assert_eq!(err_inf, Err(Error::NonFinite { axis: 0 }));

    println!(
        "  inverted box         = min {}  max {}",
        fmt2(inverted.min),
        fmt2(inverted.max)
    );
    println!("  inverted.is_valid()  = {}", inverted.is_valid());
    println!(
        "  normalized           = min {}  max {}",
        fmt2(normalized.min),
        fmt2(normalized.max)
    );
    println!("  try_new inverted     = {:?}", err_inverted);
    println!("  try_new NaN          = {:?}", err_nan);
    println!("  try_new infinity     = {:?}", err_inf);
    println!();

    // ---------------------------------------------------------------
    // Broad phase
    // ---------------------------------------------------------------
    let mut detector = CollisionDetector::new();
    detector.insert(0, AABB::new([0.0, 0.0], [2.0, 2.0]));
    detector.insert(1, AABB::new([1.0, 1.0], [3.0, 3.0]));
    detector.insert(2, AABB::new([1.5, 1.5], [3.5, 3.5]));
    detector.insert(3, AABB::new([10.0, 10.0], [12.0, 12.0]));
    detector.insert(4, AABB::new([11.0, 11.0], [13.0, 13.0]));

    let sweep = detector.find_collisions();
    let naive = detector.find_collisions_naive();
    assert_eq!(sweep, naive);
    assert_eq!(sweep, vec![(0, 1), (0, 2), (1, 2), (3, 4)]);

    println!("[broad phase] 5 boxes");
    println!("  sweep-and-prune = {:?}", sweep);
    println!("  brute force     = {:?}", naive);
    println!("  identical       = {}", sweep == naive);
    println!();

    // Duplicate identifiers: 0.1.0 reports (id, id) for two overlapping
    // entries that carry the same id.
    let mut duplicated = CollisionDetector::new();
    duplicated.insert(7, AABB::new([0.0, 0.0], [2.0, 2.0]));
    duplicated.insert(7, AABB::new([1.0, 1.0], [3.0, 3.0]));
    assert_eq!(duplicated.find_collisions(), vec![(7, 7)]);
    assert!(duplicated.find_collisions_distinct_ids().is_empty());

    println!("[broad phase] duplicate id 7");
    println!("  sweep-and-prune = {:?}", duplicated.find_collisions());
    println!(
        "  distinct ids    = {:?}",
        duplicated.find_collisions_distinct_ids()
    );
}

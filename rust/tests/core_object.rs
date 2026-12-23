//! Replay the ChObj identity sequence of core-object.sh: identifiers
//! relative to the first record, default names, tags, copies and the time
//! stamp of Update. Integers and exact binary fractions: exact comparison.
use chrono_rs::physics::object::ObjectInfo;
use chrono_rs::physics::update_flags::UpdateFlags;

fn code(o: &ObjectInfo) -> f64 {
    match o.name() {
        n if n == format!("_obj_{}", o.identifier()) => 1.,
        "arm" => 2.,
        "" => 3.,
        _ => 0.,
    }
}

#[test]
fn identity_sequence_matches_cpp() {
    let rows: Vec<Vec<f64>> = include_str!("core-object.csv")
        .lines()
        .map(|l| l.split(',').map(|x| x.parse().unwrap()).collect())
        .collect();
    assert_eq!(rows.len(), 8);
    // This binary has a single test, so no other thread takes an
    // identifier and they are consecutive, as in the C++ program.
    let mut a = ObjectInfo::new();
    let mut b = ObjectInfo::new();
    let base = f64::from(a.identifier());
    let emit = |step: f64, record: f64, o: &ObjectInfo| {
        vec![
            step,
            record,
            f64::from(o.identifier()) - base,
            code(o),
            f64::from(o.tag()),
            o.time(),
        ]
    };
    let mut actual = vec![emit(0., 0., &a)];
    actual.push(emit(1., 1., &b));
    a.set_tag(7);
    assert!(a.set_name("arm"));
    assert_eq!(a.update(2.5, UpdateFlags::DYNAMICS), Some(false));
    actual.push(emit(2., 0., &a));
    let c = a.duplicate();
    actual.push(emit(3., 2., &c));
    actual.push(emit(3., 0., &a));
    assert_eq!(a.update(3., UpdateFlags::NONE), Some(false));
    actual.push(emit(4., 0., &a));
    assert!(b.set_name(""));
    b.set_tag(-5);
    assert!(b.set_time(-1.25));
    actual.push(emit(5., 1., &b));
    assert_eq!(b.update(0.5, UpdateFlags::UPDATE_ALL), Some(true));
    actual.push(emit(5., 1., &b));
    assert_eq!(actual, rows);

    // Rejected input keeps the record.
    let mut o = c;
    let before = (o.identifier(), o.tag(), o.name().to_owned(), o.time());
    assert!(!o.set_time(f64::INFINITY));
    assert_eq!(o.update(f64::NAN, UpdateFlags::VISUAL_ASSETS), None);
    assert!(!o.set_name(&"n".repeat(chrono_rs::physics::object::MAX_NAME + 1)));
    assert_eq!(
        before,
        (o.identifier(), o.tag(), o.name().to_owned(), o.time())
    );
}

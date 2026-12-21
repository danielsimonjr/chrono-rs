use chrono_rs::chrono_archive::CastingMap;
use std::rc::Rc;

#[test]
fn class_views_preserve_ownership_and_follow_cpp_registrations() {
    let map = CastingMap::default();
    let mut entries = map.entries();
    let data = Rc::new(42);
    let mut checks = 0;
    for line in include_str!("core-casting.csv").lines() {
        let [from, to, kind]: [&str; 3] = line.split(',').collect::<Vec<_>>().try_into().unwrap();
        match kind {
            "0" => {
                assert_eq!(entries.next(), Some((from, to)));
                assert_eq!(map.path(from, to).unwrap(), [from, to]);
            }
            "1" => {
                assert!(Rc::ptr_eq(
                    &map.convert(from, to, data.clone()).unwrap(),
                    &data
                ));
                assert!(std::ptr::eq(map.convert(from, to, &*data).unwrap(), &*data));
                checks += 1;
            }
            _ => panic!("unexpected casting record"),
        }
    }
    assert_eq!(entries.next(), None);
    assert_eq!(checks, 15);
    assert_eq!(
        map.path("ChSolverPSOR", "ChSolver").unwrap(),
        [
            "ChSolverPSOR",
            "ChIterativeSolverVI",
            "ChSolverVI",
            "ChSolver"
        ]
    );
    assert_eq!(map.path("ChBody", "ChBody").unwrap(), ["ChBody"]);
    assert!(Rc::ptr_eq(
        &map.convert("ChBody", "ChSolver", data.clone()).unwrap_err(),
        &data
    ));
    assert_eq!(Rc::strong_count(&data), 1);
}

#[test]
fn derived_registration_is_local_checked_and_direct_first() {
    let mut a = CastingMap::default();
    let before = a.entries().count();
    a.register("Example", "ChBodyEasyMesh").unwrap();
    a.register("Example", "ChBodyEasyMesh").unwrap();
    assert_eq!(a.path("Example", "ChBodyFrame").unwrap().len(), 5);
    assert!(CastingMap::default()
        .path("Example", "ChBodyFrame")
        .is_none());
    assert!(a.register("ChBody", "Example").is_none());
    assert!(a.register("ChBody", "ChBody").is_none());
    assert!(a.register("ChBody", "bad\0tag").is_none());
    assert!(a.register(&"x".repeat(129), "ChBody").is_none());
    assert_eq!(a.entries().count(), before + 1);
    a.register("Example", "ChBodyFrame").unwrap();
    assert_eq!(a.path("Example", "ChBodyFrame").unwrap().len(), 2);
}

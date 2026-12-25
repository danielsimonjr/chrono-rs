//! ChSystem::RemoveBody at the start, the middle and the end of the body list, and ChSystem::AddBody afterwards,
//! replayed against `core-remove-index.csv` (src/tests/rust/core-remove-index.sh). Columns: change, position in
//! ChAssembly::GetBodies, mass (the identity of the body, kg), ChBody::GetIndex and GetNumBodies. Integers: every
//! value must match exactly.
use chrono_rs::{math::Vec3, physics::System};

const TABLE: &str = include_str!("core-remove-index.csv");

#[test]
fn body_list_positions_follow_the_compiled_removals() {
    let rows: Vec<[usize; 5]> = TABLE
        .lines()
        .map(|l| {
            let v: Vec<usize> = l.split(',').map(|x| x.parse().unwrap()).collect();
            v.try_into().unwrap()
        })
        .collect();
    assert_eq!(rows.len(), 27);
    let mut sys = System::new(Vec3::ZERO);
    for m in 1..=6 {
        assert_eq!(
            sys.add_body(chrono_rs::physics::Body::new(m as f64, Vec3::ZERO).unwrap()),
            m - 1
        );
    }
    for change in 0..=5 {
        match change {
            // The first, the middle one of the five left and the last body of the list.
            1 => assert!(sys.remove_body(sys.body_list()[0])),
            2 => assert!(sys.remove_body(sys.body_list()[2])),
            3 => assert!(sys.remove_body(*sys.body_list().last().unwrap())),
            4 | 5 => {
                let mass = change as f64 + 3.;
                let id = sys.add_body(chrono_rs::physics::Body::new(mass, Vec3::ZERO).unwrap());
                // The index of a new body is not used before: 6, then 7.
                assert_eq!(id, change + 2);
            }
            _ => {}
        }
        let list = sys.body_list();
        let expected: Vec<_> = rows.iter().filter(|r| r[0] == change).collect();
        assert_eq!(list.len(), expected.len(), "change {change}");
        for (position, &[_, cpp_position, mass, cpp_index, count]) in
            expected.into_iter().enumerate()
        {
            assert_eq!(cpp_position, position);
            let id = list[position];
            assert_eq!(sys.body(id).unwrap().mass(), mass as f64, "change {change}");
            assert_eq!(sys.body_counts().total(), count);
            if mass <= 6 {
                // A body added before the removals keeps its index in both programs.
                assert_eq!(id, cpp_index, "change {change}");
            } else {
                // ChSystem::AddBody gives the list size (ChSystem.cpp:179): 3, then 4, the index of the body of
                // mass 5 (mass 7 gets 3, mass 8 gets 4). Here the index stays unique.
                assert_eq!(cpp_index, mass - 4);
                assert_eq!(id, mass - 1);
            }
        }
    }
    // A removed body is not in the list and cannot be removed again.
    assert!(!sys.remove_body(0));
    assert!(!sys.body_list().contains(&0));
    // ChSystem::RemoveAllBodies takes the rest, also after single removals.
    assert!(sys.remove_all_bodies());
    assert!(sys.body_list().is_empty());
}

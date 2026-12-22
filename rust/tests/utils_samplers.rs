//! utils::ChGridSampler and utils::ChHCPSampler from src/tests/rust/utils-samplers.sh.
//! The points are compared exactly, in sampler order.
use chrono_rs::math::Vec3;
use chrono_rs::sampling::{grid, hcp, Axis, Volume};

#[test]
fn grid_and_hcp_points_equal_chrono() {
    let rows: Vec<Vec<f64>> = include_str!("utils-samplers.csv")
        .lines()
        .map(|l| l.split(',').map(|s| s.parse().unwrap()).collect())
        .collect();
    let mut cases = 0;
    let mut points = 0;
    for input in rows.iter().filter(|r| r[0] == 0.) {
        let id = input[1];
        let center = Vec3::new(input[4], input[5], input[6]);
        let (a, b, c) = (input[7], input[8], input[9]);
        let cylinder = |axis| Volume::Cylinder {
            axis,
            radius: a,
            half_height: b,
        };
        let volume = match input[3] as u8 {
            0 => Volume::Box(Vec3::new(a, b, c)),
            1 => Volume::Sphere(a),
            2 => cylinder(Axis::X),
            3 => cylinder(Axis::Y),
            _ => cylinder(Axis::Z),
        };
        let ours = if input[2] == 0. {
            grid(center, volume, Vec3::new(input[10], input[11], input[12]))
        } else {
            hcp(center, volume, input[10])
        }
        .unwrap();
        let count = rows.iter().find(|r| r[0] == 1. && r[1] == id).unwrap()[2] as usize;
        let expected: Vec<Vec3> = rows
            .iter()
            .filter(|r| r[0] == 2. && r[1] == id)
            .map(|r| Vec3::new(r[3], r[4], r[5]))
            .collect();
        assert_eq!(expected.len(), count);
        assert_eq!(ours.len(), count, "case {id}");
        for (i, (p, q)) in ours.iter().zip(&expected).enumerate() {
            assert!(
                p.x == q.x && p.y == q.y && p.z == q.z,
                "case {id} point {i}: {p:?} {q:?}"
            );
        }
        cases += 1;
        points += count;
    }
    assert_eq!(cases, 18);
    assert!(points > 1000);
}

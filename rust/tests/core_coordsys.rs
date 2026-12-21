//! ChCoordsys raw coefficients, planar projection and mixed order from core-coordsys.sh.
use chrono_rs::math::{Coordsys, Frame, Quat, Vec3, Wrench};

fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

#[test]
fn chrono_coordinate_operations() {
    let rows = include_str!("core-coordsys.csv").lines();
    assert_eq!(rows.clone().count(), 8);
    for (case, row) in rows.enumerate() {
        let data: Vec<f64> = row.split(',').map(|x| x.parse().unwrap()).collect();
        assert_eq!(data.len(), 125);
        let v = |i: usize| Vec3::new(data[i], data[i + 1], data[i + 2]);
        let a = Coordsys::from_components(data[..7].try_into().unwrap());
        let b = Coordsys::from_components(data[7..14].try_into().unwrap());
        let point = v(14);
        let wrench = Wrench {
            force: v(17),
            torque: v(20),
        };
        let frame = Frame::from_angle_axis(point, data[26], v(23)).unwrap();
        assert_eq!(a.components(), data[..7]);
        assert_eq!(Coordsys::from(b.to_frame().unwrap()), b);
        let flat = a.force_2d();
        let mut out = flat.components().to_vec();
        out.extend(xyz(flat * point));
        out.extend(
            Coordsys::from_angle_axis(a.position, data[26], v(23))
                .unwrap()
                .components(),
        );
        for value in [
            a * point,
            a.inverse_transform_point(point),
            a.transform_direction(point),
            a.inverse_transform_direction(point),
        ] {
            out.extend(xyz(value));
        }
        for w in [
            a.transform_wrench(wrench),
            a.inverse_transform_wrench(wrench),
        ] {
            out.extend(xyz(w.force));
            out.extend(xyz(w.torque));
        }
        for c in [
            a * b,
            a.then(b),
            a.inverse_transform_coordsys(b),
            point * a,
            b.rotation * a,
        ] {
            out.extend(c.components());
        }
        out.extend((a * b.rotation).components());
        out.extend(
            [
                a == b,
                a.equals_within(b, 0.25),
                a.all_less_equal(b),
                b.all_less_equal(a),
            ]
            .map(|x| f64::from(u8::from(x))),
        );
        out.extend((frame * a).components());
        out.extend(Coordsys::from(b.transform_frame(frame).unwrap()).components());
        assert_eq!(out.len(), data.len() - 27);
        for (j, (&x, &expected)) in out.iter().zip(&data[27..]).enumerate() {
            assert!(
                (x - expected).abs() < 1e-13,
                "case {case}, output {j}: {x} vs {expected}"
            );
        }
    }
}

#[test]
fn planar_projection_does_not_normalize() {
    assert_eq!(Coordsys::default(), Coordsys::IDENTITY);
    assert_eq!(Coordsys::NULL.components(), [0.; 7]);
    assert_eq!(Coordsys::NULL * Vec3::X, -Vec3::X);
    let c = Coordsys::new(Vec3::Z, Quat::new(0.5, 0.5, 0.5, 0.5));
    let flat = c.force_2d();
    assert_eq!(flat.components(), [0., 0., 0., 0.5, 0., 0., 0.5]);
    assert_eq!(flat * Vec3::X, Vec3::new(-0.5, 0.5, 0.));
    assert!(flat.to_frame().is_none());
    assert!(flat.transform_frame(Frame::IDENTITY).is_none());
    assert!(Coordsys::from_angle_axis(Vec3::ZERO, 1., Vec3::ZERO).is_none());
    assert!(!c.equals_within(c, 0.));
}

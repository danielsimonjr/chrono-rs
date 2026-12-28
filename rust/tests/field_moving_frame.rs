//! ChLinkFieldFrame on a tetrahedron in ChSystemNSC with a rotating body,
//! a fixed body and a rotating body with coupled heat conduction. Compare SI
//! states at 1e-10, temperatures at 1e-9 K and reactions at 1e-7 N or N m
//! (implicit Euler's 1e-10 momentum residual divided by the 1 ms step).
#[path = "common/csv.rs"]
mod csv;
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        fe_model::FieldModel,
        frame_system::{FrameBody, LinkedField},
        heat::{ThermalMaterial, ThermoelasticMaterial},
        model::{DeformationModel, Error},
        stress::{Elastic, StressMaterial},
        thermal_model::{ThermalModel, ThermoDeformationModel},
    },
    math::{Coordsys, Frame, Quat, Vec3},
};

const POINTS: [Vec3; 4] = [Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO];
const FORCE: Vec3 = Vec3::new(0., 1200., 500.);

fn stress() -> StressMaterial {
    StressMaterial::StVenant(Elastic::new(2e6, 0.25, 1000.).unwrap())
}
fn mechanics() -> DeformationModel {
    let mut model = DeformationModel::new(stress()).unwrap();
    for p in POINTS {
        model.add_node(p).unwrap();
    }
    let id = model.add_tetrahedron([0, 1, 2, 3]).unwrap();
    model.set_quadrature_order(id, Some(2)).unwrap();
    for n in [0, 1, 3] {
        model.set_fixed(n, true).unwrap();
    }
    model.set_load(2, FORCE).unwrap();
    model
}
fn coupled() -> ThermoDeformationModel {
    let mut material =
        ThermoelasticMaterial::new(stress(), ThermalMaterial::linear(40., 50., 1000.).unwrap());
    material.set_density(1000.).unwrap();
    material.set_expansion(2e-4).unwrap();
    material.set_rest_temperature(300.).unwrap();
    let mut model = ThermoDeformationModel::new(&material).unwrap();
    for p in POINTS {
        model.add_node(p, 300.).unwrap();
    }
    let id = model.add_tetrahedron([0, 1, 2, 3]).unwrap();
    model.set_quadrature_order(id, Some(2)).unwrap();
    for n in [0, 1, 3] {
        model.set_temperature_fixed(n, true).unwrap();
        model.set_fixed(n, true).unwrap();
    }
    model.set_load(2, FORCE).unwrap();
    model.set_temperature(2, 305.).unwrap();
    model.set_heat_load(2, 2000.).unwrap();
    model
}
fn body(fixed: bool) -> FrameBody {
    FrameBody {
        pose: Frame::new(
            Vec3::new(0.5, -0.1, 1.2),
            Quat::from_axis_angle(Vec3::Z, 0.25),
        ),
        velocity: if fixed {
            Vec3::ZERO
        } else {
            Vec3::new(0.05, 0., -0.02)
        },
        spin: if fixed { Vec3::ZERO } else { Vec3::Z * 0.6 },
        mass: 2.,
        inertia: Vec3::new(0.4, 0.5, 0.6),
        fixed,
        force: Vec3::ZERO,
        torque: Vec3::ZERO,
    }
}
fn system<M: FieldModel>(model: M, fixed: bool) -> LinkedField<M> {
    let mut system = LinkedField::new(model);
    let b = body(fixed);
    system.add_body(b).unwrap();
    let local = Coordsys::new(
        b.pose
            .rotation
            .conjugate()
            .rotate(Vec3::Z - b.pose.position),
        Quat::from_axis_angle(Vec3::X, 0.3),
    );
    system.attach(2, 0, Some(local)).unwrap();
    system
}
fn xyz(v: Vec3) -> [f64; 3] {
    [v.x, v.y, v.z]
}
fn check<M: FieldModel>(s: &LinkedField<M>, model: &DeformationModel, temp: f64, row: &[f64]) {
    let b = s.bodies()[0];
    let q = b.pose.rotation;
    let link = &s.links()[0];
    let mut actual = vec![model.time()];
    for v in [model.positions()[2], model.velocities()[2], b.pose.position] {
        actual.extend(xyz(v));
    }
    actual.extend([q.w, q.x, q.y, q.z]);
    for v in [
        b.velocity,
        b.spin,
        link.attach_position(),
        link.frame_node_abs(b.pose).unwrap().position,
        s.violation(0).unwrap(),
        link.reaction_on_node(),
        link.reaction_on_body(),
        s.reaction_moment(0).unwrap(),
    ] {
        actual.extend(xyz(v));
    }
    actual.push(temp);
    assert_eq!(row.len(), 42);
    assert_eq!(actual.len(), row.len() - 3);
    for (col, (&a, &b)) in actual.iter().zip(&row[2..]).enumerate() {
        let tol = match col + 2 {
            31..=39 => 1e-7,
            40 => 1e-9,
            _ => 1e-10,
        };
        assert!(
            (a - b).abs() <= tol,
            "case {} step {} column {}: {} != {}",
            row[0],
            row[1],
            col + 2,
            a,
            b
        );
    }
}

#[test]
fn moving_frame_matches_compiled_system() {
    let settings = ImplicitSettings {
        max_iterations: 16,
        accept_terminated: false,
        ..Default::default()
    };
    let rows = csv::rows(include_str!("field-moving-frame.csv"));
    assert_eq!(rows.len(), 39);
    for id in [0, 1] {
        let mut s = system(mechanics(), id == 1);
        for step in 0..=12 {
            let iterations = if step == 0 {
                0
            } else {
                s.step_euler_implicit(0.001, settings).unwrap().iterations
            };
            let row = &rows[13 * id + step];
            assert_eq!(row[41], iterations as f64);
            assert_eq!(&row[..2], &[id as f64, step as f64]);
            check(&s, s.model(), 0., row);
            if id == 0 && step == 1 {
                assert!(s.reaction_moment(0).unwrap().norm() > 100.);
                assert!(s.bodies()[0].velocity.y > 0.1);
                assert!(s.bodies()[0].spin.z < 0.4);
            }
        }
    }
    let mut s = system(coupled(), false);
    for step in 0..=12 {
        let iterations = if step == 0 {
            0
        } else {
            s.step_euler_implicit(0.001, settings).unwrap().iterations
        };
        let row = &rows[26 + step];
        assert_eq!(row[41], iterations as f64);
        assert_eq!(&row[..2], &[2., step as f64]);
        check(
            &s,
            s.model().mechanics(),
            s.model().heat().temperatures()[2],
            row,
        );
    }
}

#[test]
fn invalid_link_and_failed_solve_preserve_state() {
    let mut s = LinkedField::new(mechanics());
    let mut invalid = body(false);
    invalid.pose.rotation = Quat::ZERO;
    assert!(s.add_body(invalid).is_err());
    assert_eq!(s.add_body(body(true)), Ok(0));
    assert!(s.attach(0, 0, None).is_err()); // Both endpoints fixed
    assert!(s.attach(2, 1, None).is_err());
    assert!(s.attach(4, 0, None).is_err());
    assert!(s.attach(2, 0, Some(Coordsys::NULL)).is_err());
    assert!(s.links().is_empty());
    assert_eq!(s.attach(2, 0, None), Ok(0));
    assert!(s.attach(2, 0, None).is_err());
    assert_eq!(s.links().len(), 1);
    let mut heat = ThermalModel::new(ThermalMaterial::linear(40., 50., 1000.).unwrap());
    heat.add_node(Vec3::ZERO, 300.).unwrap();
    let mut t = LinkedField::new(heat);
    t.add_body(body(false)).unwrap();
    assert!(t.attach(0, 0, None).is_err());
    assert!(t.links().is_empty());

    let mut s = system(mechanics(), false);
    s.step_euler_implicit(0.001, ImplicitSettings::default())
        .unwrap();
    let before = s.clone();
    let settings = ImplicitSettings {
        max_iterations: 1,
        accept_terminated: false,
        ..Default::default()
    };
    assert_eq!(
        s.step_euler_implicit(0.001, settings),
        Err(Error::NotConverged)
    );
    assert_eq!(s.bodies(), before.bodies());
    assert_eq!(s.model().positions(), before.model().positions());
    assert_eq!(s.model().time(), before.model().time());
    assert_eq!(
        s.links()[0].reaction_on_node(),
        before.links()[0].reaction_on_node()
    );
}

#[test]
fn mixed_offsets_and_body_loads() {
    // The fixed support has no free node columns. Put its moving mass
    // second so the first (fixed) body must not consume velocity columns.
    let mut model = mechanics();
    model.set_fixed(2, true).unwrap();
    let mut s = LinkedField::new(model);
    s.add_body(body(true)).unwrap();
    let mut moving = body(false);
    moving.pose = Frame::new(Vec3::Z, Quat::IDENTITY);
    moving.spin = Vec3::ZERO;
    moving.velocity = Vec3::ZERO;
    s.add_body(moving).unwrap();
    s.attach(2, 1, None).unwrap();
    s.set_body_load(1, 2. * Vec3::X, 4. * Vec3::X).unwrap();
    assert!(s
        .set_body_load(1, Vec3::ZERO, Vec3::new(0., 0., f64::NAN))
        .is_err());
    s.step_euler_implicit(0.001, ImplicitSettings::default())
        .unwrap();
    assert_eq!(s.bodies()[0], body(true));
    assert!(s.bodies()[1].velocity.norm() < 1e-12);
    assert!((s.bodies()[1].spin.x - 0.01).abs() < 1e-12);
    let link = &s.links()[0];
    let at = link.frame_node_abs(s.bodies()[1].pose).unwrap();
    assert!((at.rotation.rotate(link.reaction_on_body()) + 2. * Vec3::X).norm() < 1e-9);
    assert!(s.violation(0).unwrap().norm() < 1e-12);
}

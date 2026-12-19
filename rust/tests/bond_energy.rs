//! Bond energy under damage and reference-volume normalization.
use chrono_rs::{
    math::Vec3,
    peridynamics::{Contact, Error, Implicit, Material, Node, Normalization, Obstacle, System},
    physics::Nsc,
};

const DT: f64 = 0.125;
const MATERIAL: Material = Material {
    young: 4.,
    density: 1.,
    damping: 0.,
    max_stretch: 0.125,
};

fn node(x: f64, speed: f64) -> Node {
    Node {
        position: x * Vec3::X,
        velocity: speed * Vec3::X,
        volume: 1.,
        fixed: x == 0.,
        boundary: false,
    }
}

fn close(actual: f64, expected: f64) {
    assert!((actual - expected).abs() < 1e-10, "{actual} vs {expected}");
}

#[test]
fn reference_volume_avoids_energy_creation_in_a_compressed_survivor() {
    let nodes = vec![node(-1., -2.), node(0., 0.), node(1., -6.)];
    let initial = System::new(nodes, MATERIAL, 1., Vec3::ZERO).unwrap();
    let mut intact = initial.clone();
    intact.set_normalization(Normalization::Intact).unwrap();
    assert_eq!(intact, initial);
    let mut reference = initial;
    reference
        .set_normalization(Normalization::Reference)
        .unwrap();

    for model in [&mut intact, &mut reference] {
        assert_eq!(model.step(DT, &[]), Ok(0));
        // End volumes of 2 and center volume of 3 give both bonds k=20.
        // Left extension +1/4 triggers fracture. Right extension is -3/4.
        assert_eq!(model.response().breaks.len(), 1);
        close(
            model.energy().unwrap().elastic,
            0.5 * 20. * (0.25 * 0.25 + 0.75 * 0.75),
        );
        close(model.response().forces[0].x, 5.);
        close(model.response().forces[2].x, 15.);
        // Cancel both velocities in the breaking step including the
        // outgoing bond's final explicit force. No positions change.
        let loads = [11. * Vec3::X, Vec3::ZERO, 33. * Vec3::X];
        assert_eq!(model.step(DT, &loads), Ok(1));
        close(model.nodes()[0].position.x, -1.25);
        close(model.nodes()[2].position.x, 0.25);
        close(model.energy().unwrap().translation, 0.);
    }
    // Updating the center's family volume raises the surviving stiffness
    // to 24, creating more energy than the lost bond released.
    close(intact.energy().unwrap().total, 6.75);
    close(reference.energy().unwrap().total, 5.625);
    for (model, force) in [(&mut intact, 18.), (&mut reference, 15.)] {
        close(model.response().forces[2].x, force);
        assert_eq!(model.step(DT, &[]), Ok(0));
        close(model.nodes()[2].velocity.x, force * DT);
    }
}

#[test]
fn implicit_compression_uses_the_same_family_for_energy_and_solver() {
    for (normalization, k) in [
        (Normalization::Reference, 24.),
        (Normalization::Intact, 48.),
    ] {
        let nodes = vec![node(0., 0.), node(1., 2.75)];
        let options = Implicit {
            break_stretch: 0.6,
            tolerance: 1e-12,
            max_iterations: 100,
        };
        let mut model = System::new_implicit(nodes, MATERIAL, 1., Vec3::ZERO, options).unwrap();
        model.set_normalization(normalization).unwrap();
        for _ in 0..2 {
            assert_eq!(model.step(DT, &[]), Ok(0));
            close(model.energy().unwrap().elastic, 0.);
        }
        assert!(model.bonds()[0].fractured && !model.bonds()[0].broken);
        close(model.nodes()[1].position.x, 1.5);
        // A free velocity of -8 closes the gap. The implicit spring applies
        // a compressive impulse based on the end-of-step extension.
        model.step(DT, &[Vec3::ZERO, -80. * Vec3::X]).unwrap();
        let speed = (-8. - DT * k * 0.5) / (1. + k * DT * DT);
        let extension = 0.5 + DT * speed;
        close(model.nodes()[1].velocity.x, speed);
        close(model.response().forces[1].x, -k * extension);
        let energy = model.energy().unwrap();
        close(energy.elastic, 0.5 * k * extension * extension);
        close(energy.total, energy.elastic + 0.5 * speed * speed);
        let before = model.clone();
        assert_eq!(
            model.set_normalization(Normalization::Intact),
            Err(Error::InvalidInput)
        );
        assert_eq!(model, before);
    }
}

#[test]
fn kinetic_and_gravitational_energy_include_moving_obstacles() {
    let particle = Node {
        position: 2. * Vec3::Z,
        velocity: 3. * Vec3::X,
        volume: 2.,
        ..node(1., 0.)
    };
    let mut model = System::new(vec![particle], MATERIAL, 1., -4. * Vec3::Z).unwrap();
    model
        .set_contact(
            Contact {
                radius: 0.25,
                material: Nsc::default(),
            },
            &[true],
        )
        .unwrap();
    model
        .set_obstacles(vec![Obstacle::Sphere {
            position: 5. * Vec3::Z,
            velocity: -2. * Vec3::Y,
            spin: 2. * Vec3::Y,
            radius: 0.5,
            mass: 3.,
        }])
        .unwrap();
    for time in [0., DT] {
        if time > 0. {
            model.step(DT, &[]).unwrap();
        }
        let energy = model.energy().unwrap();
        let vz = -4. * time;
        close(
            energy.translation,
            0.5 * (2. * (9. + vz * vz) + 3. * (4. + vz * vz)),
        );
        close(energy.rotation, 0.5 * (0.4 * 3. * 0.5 * 0.5) * 4.);
        close(
            energy.potential,
            4. * (2. * (2. + time * vz) + 3. * (5. + time * vz)),
        );
        close(energy.elastic, 0.);
        close(
            energy.total,
            energy.translation + energy.rotation + energy.potential,
        );
    }
}

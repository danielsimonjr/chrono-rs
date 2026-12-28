//! Compare the TET4 mesh adapters and coupled field solve with Chrono.
//! The SI bounds are 1e-9 K, 1e-7 W/m², 1e-10 m and 1e-8 m/s. The
//! split mesh solve uses CG on each block and a mechanical force tolerance.
//! ChFEModelThermoDeformation checks the thermal and momentum residuals together.
#[path = "common/csv.rs"]
mod csv;
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        heat::{ThermalMaterial, ThermoelasticMaterial},
        stress::{Elastic, StressMaterial},
        thermal_model::{ThermalModel, ThermoDeformationModel},
    },
    math::Vec3,
    mesh_io::MeshData,
    thermal::ThermalMesh,
    thermoelastic::{Loads, Material, State},
};

const POS: [Vec3; 4] = [Vec3::X, Vec3::Y, Vec3::Z, Vec3::ZERO];
const T: [f64; 4] = [300., 300., 305., 300.];
const CELL: [usize; 4] = [0, 1, 2, 3];
const DT: f64 = 0.001;
const FORCE: Vec3 = Vec3::new(0., 1200., 500.);
fn scalar() -> ThermalMesh {
    let mut mesh = ThermalMesh::default();
    for i in CELL {
        mesh.add_node(POS[i], T[i], i != 2).unwrap();
    }
    mesh.add_tetra(CELL, 40., 1000., 50.).unwrap();
    mesh.set_power(2, 2000.).unwrap();
    mesh
}
fn coupled() -> ThermoDeformationModel {
    let mut material = ThermoelasticMaterial::new(
        StressMaterial::StVenant(Elastic::new(2e6, 0.25, 1000.).unwrap()),
        ThermalMaterial::linear(40., 50., 1000.).unwrap(),
    );
    material.set_rest_temperature(300.).unwrap();
    material.set_expansion(2e-4).unwrap();
    let mut model = ThermoDeformationModel::new(&material).unwrap();
    for i in CELL {
        model.add_node(POS[i], T[i]).unwrap();
        model.set_temperature_fixed(i, i != 2).unwrap();
        model.set_fixed(i, i != 2).unwrap();
    }
    model.add_tetrahedron(CELL).unwrap();
    model.set_quadrature_order(0, Some(2)).unwrap();
    model.set_heat_load(2, 2000.).unwrap();
    model.set_load(2, FORCE).unwrap();
    model
}
fn close(x: f64, y: f64, abs: f64) {
    assert!((x - y).abs() <= abs, "{x} != {y}, bound {abs}");
}
fn vector(x: Vec3, y: &[f64], abs: f64) {
    for (a, &b) in [x.x, x.y, x.z].into_iter().zip(y) {
        close(a, b, abs);
    }
}
#[test]
fn consistent_and_lumped_meshes_match_their_own_compiled_elements() {
    let mesh = MeshData {
        points: POS.to_vec(),
        tetrahedra: vec![CELL],
        ..Default::default()
    };
    let mat = Material {
        density: 1000.,
        young: 2e6,
        poisson: 0.25,
        conductivity: 40.,
        specific_heat: 50.,
        reference_temperature: 300.,
        expansion: 2e-4,
    };
    let mut split = State {
        temperature: T.to_vec(),
        displacement: vec![Vec3::ZERO; 4],
        velocity: vec![Vec3::ZERO; 4],
    };
    let mut field = coupled();
    let mut heat = scalar();
    let mut lumped = scalar();
    let settings = ImplicitSettings {
        max_iterations: 16,
        accept_terminated: false,
        ..Default::default()
    };
    let rows = csv::rows(include_str!("field-thermal-shared.csv"));
    assert_eq!(rows.len(), 12);
    for (step, r) in rows.iter().enumerate() {
        assert_eq!(r.len(), 13);
        assert_eq!(r[0], (step + 1) as f64);
        field.step_euler_implicit(DT, settings).unwrap();
        close(field.time(), r[1], 1e-14);
        let loads = Loads {
            fixed: &[true, true, false, true],
            prescribed: &[Some(300.), Some(300.), None, Some(300.)],
            heat: &[0., 0., 2000., 0.],
            forces: &[Vec3::ZERO, Vec3::ZERO, FORCE, Vec3::ZERO],
        };
        let next = mat.step(&mesh, &split, loads, DT, 1e-8, 16).unwrap();
        split = next.state;
        heat.step_implicit(DT, 16, 1e-10).unwrap();
        lumped.step_direct(DT).unwrap();
        for t in [
            field.heat().temperatures()[2],
            split.temperature[2],
            heat.temperature(2).unwrap(),
        ] {
            close(t, r[2], 1e-9);
        }
        close(lumped.temperature(2).unwrap(), r[12], 1e-9);
        assert!((r[2] - r[12]).abs() > 1e-4);
        for q in [
            field.heat_flux_points(0).unwrap().unwrap()[0],
            next.flux[0],
            heat.heat_flux_samples(0).unwrap()[0],
        ] {
            vector(q, &r[3..6], 1e-7);
        }
        for p in [
            field.mechanics().positions()[2],
            POS[2] + split.displacement[2],
        ] {
            vector(p, &r[6..9], 1e-10);
        }
        for v in [field.mechanics().velocities()[2], split.velocity[2]] {
            vector(v, &r[9..12], 1e-8);
        }
    }
}

#[test]
fn nonlinear_conductivity_reaches_both_implicit_interfaces() {
    let table = [(295., 5.), (301., 40.), (320., 72.)];
    let mut heat = scalar();
    heat.set_conductivity_curve(0, Some(&table)).unwrap();
    let mut field =
        ThermalModel::new(ThermalMaterial::nonlinear(&table, &[(300., 50.)], 1000.).unwrap());
    for i in CELL {
        field.add_node(POS[i], T[i]).unwrap();
        field.set_fixed(i, i != 2).unwrap();
    }
    field.add_tetrahedron(CELL).unwrap();
    field.set_quadrature_order(0, Some(2)).unwrap();
    field.set_load(2, 2000.).unwrap();
    let settings = ImplicitSettings {
        max_iterations: 40,
        state_tolerance: 1e-8,
        accept_terminated: false,
        ..Default::default()
    };
    for _ in 0..5 {
        heat.step_implicit(0.1, 40, 1e-8).unwrap();
        field.step_euler_implicit(0.1, settings).unwrap();
        close(heat.temperature(2).unwrap(), field.temperatures()[2], 1e-9);
        for (q, p) in heat
            .heat_flux_samples(0)
            .unwrap()
            .into_iter()
            .zip(field.heat_flux_points(0).unwrap().unwrap())
        {
            assert!((q - p).norm() < 1e-7);
        }
    }
}

#[test]
fn consistent_capacity_is_specific_heat_times_the_displacement_mass() {
    use chrono_rs::field::{
        conduction::heat_krm,
        deformation::{krm_expanded, Expansion, FieldElement},
    };
    let shape = FieldElement::Tetrahedron4(POS);
    let thermal = ThermalMaterial::linear(40., 50., 1000.).unwrap();
    let capacity = heat_krm(&shape, &thermal, &T, 0., 1., Some(2)).unwrap();
    let conductivity = heat_krm(&shape, &thermal, &T, 1., 0., Some(2)).unwrap();
    let mass = krm_expanded(
        &shape,
        coupled().mechanics().material(),
        &POS,
        &[Vec3::ZERO; 4],
        Some(Expansion {
            temperatures: &T,
            coefficient: 2e-4,
            rest: 300.,
        }),
        [0., 0., 1.],
        Some(2),
    )
    .unwrap();
    for i in CELL {
        for j in CELL {
            let c = capacity[4 * i + j];
            close(c, 50_000. / if i == j { 60. } else { 120. }, 1e-12);
            for axis in 0..3 {
                close(c, 50. * mass[12 * (3 * i + axis) + 3 * j + axis], 1e-11);
            }
        }
    }
    close(conductivity[4 * 2 + 2], 40. / 6., 1e-13);
}

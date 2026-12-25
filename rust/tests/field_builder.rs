//! Replays field-builder.csv: ChBuilderVolumeBox and ChBuilderVolumeBoxTetra
//! on a rotated box, added to a ChFEModelThermal, the face search of
//! ChSurfaceOfModel and eight EULER_IMPLICIT steps with heat loads on the
//! builder faces, through `chrono_rs::field::builder` and
//! `chrono_rs::field::thermal_model`.
//!
//! Tolerances, declared before the comparison:
//! - node positions: 1e-15 m (the box is 0.6 m; the rotation rounds at
//!   about one unit in the last place);
//! - connectivity, side lists and face node lists: exact;
//! - temperatures: 1e-11 of the largest change from 300 K, as in
//!   field_faces.rs.
//!
//! AddFacesFromNodeSet and AddFacesFromBoundary visit the element map of
//! the class in no fixed order, so their faces are compared as sets.
//! AddFacesFromBoundary keys each face by its first node only
//! (ChSurfaceOfModel.cpp:84); the replay checks the compiled selection with
//! `compiled_quirks` and the complete boundary of the default. The face
//! loads repeat the compiled ChLoad scatter (`compiled_quirks`): z high
//! faces of the first layer touch the fixed nodes at x low, so the class
//! shifts their heat onto the wrong rows (see field_faces.rs).
use chrono_rs::{
    constrained_hht::ImplicitSettings,
    field::{
        builder::{
            face_nodes, faces_from_boundary, faces_from_node_set, Cells, Face, ModelSurface,
            VolumeBox, MAX_SURFACE_FACES,
        },
        heat::{HeatLoad, ThermalMaterial},
        model::NewtonReport,
        thermal_model::{ElementLoad, ThermalModel},
    },
    math::{Frame, Quat, Vec3},
};

const POSITION: f64 = 1e-15;
const TEMPERATURE: f64 = 1e-11;

fn rows(kind: f64, cells: f64) -> Vec<Vec<f64>> {
    include_str!("field-builder.csv")
        .lines()
        .map(|l| {
            l.split(',')
                .map(|v| v.parse().unwrap())
                .collect::<Vec<f64>>()
        })
        .filter(|r| r[0] == kind && r[1] == cells)
        .collect()
}

fn indices(row: &[f64]) -> Vec<usize> {
    row.iter().map(|&v| v as usize).collect()
}

fn as_set(model: &ThermalModel, faces: &[Face]) -> Vec<Vec<usize>> {
    let mut out: Vec<Vec<usize>> = faces
        .iter()
        .map(|&f| face_nodes(model, f).unwrap())
        .collect();
    out.sort();
    out
}

#[test]
fn builder_replay() {
    let frame = Frame::new(
        Vec3::new(0.1, -0.2, 0.3),
        Quat::from_axis_angle(Vec3::new(1., 2., 2.).normalized(), 0.4),
    );
    let mut worst = (0f64, 0f64);
    for (c, cells) in [Cells::Hexahedra, Cells::Tetrahedra]
        .into_iter()
        .enumerate()
    {
        let c = c as f64;
        let b = VolumeBox::new(cells, frame, [3, 2, 2], [0.6, 0.3, 0.2]).unwrap();
        let nodes = rows(1., c);
        assert_eq!(nodes.len(), b.nodes.len());
        for r in &nodes {
            let p = b.nodes[r[2] as usize];
            let e = (p - Vec3::new(r[3], r[4], r[5])).norm();
            worst.0 = worst.0.max(e);
            assert!(e <= POSITION, "cells {c} node {}: {e:e}", r[2]);
        }
        let elements = rows(2., c);
        assert_eq!(elements.len(), b.elements.len());
        for r in &elements {
            assert_eq!(
                b.elements[r[2] as usize],
                indices(&r[3..]),
                "cells {c} element {}",
                r[2]
            );
        }
        let mut m = ThermalModel::new(ThermalMaterial::linear(45., 480., 7800.).unwrap());
        assert_eq!(b.add_to(&mut m).unwrap(), (0, 0));
        let sides = rows(3., c);
        let listed: Vec<(usize, Vec<usize>)> = b
            .faces
            .iter()
            .enumerate()
            .flat_map(|(s, list)| list.iter().map(move |&f| (s, f)))
            .map(|(s, f)| (s, face_nodes(&m, f).unwrap()))
            .collect();
        assert_eq!(listed.len(), sides.len());
        for ((s, n), r) in listed.iter().zip(&sides) {
            assert_eq!(
                (*s, n.clone()),
                (r[2] as usize, indices(&r[3..])),
                "cells {c}"
            );
        }
        let far: Vec<usize> = (0..b.nodes.len()).filter(|n| n / 9 == 3).collect();
        let mut expected: Vec<Vec<usize>> = rows(4., c).iter().map(|r| indices(&r[2..])).collect();
        expected.sort();
        assert_eq!(as_set(&m, &faces_from_node_set(&m, &far)), expected);
        let mut expected: Vec<Vec<usize>> = rows(5., c).iter().map(|r| indices(&r[2..])).collect();
        expected.sort();
        assert_eq!(as_set(&m, &faces_from_boundary(&m, true)), expected);
        let mut all: Vec<Face> = b.faces.iter().flatten().copied().collect();
        all.sort();
        assert_eq!(faces_from_boundary(&m, false), all);

        // ChSurfaceOfModel: Getmodel, Setmodel, AddFace twice and GetFaces.
        let row = &rows(7., c)[0];
        let mut surface = ModelSurface::new(None);
        let face = Face {
            element: 0,
            face: 2,
        };
        assert_eq!(f64::from(u8::from(surface.model().is_none())), row[2]);
        assert!(surface.add_face(face).is_err());
        assert!(surface.add_faces_from_node_set(&far).is_err());
        assert!(surface.add_faces_from_boundary(true).is_err());
        assert!(surface.faces().is_empty());
        surface.set_model(Some(&m));
        assert_eq!(
            f64::from(u8::from(
                surface.model().is_some_and(|x| std::ptr::eq(x, &m))
            )),
            row[3]
        );
        surface.add_face(face).unwrap();
        surface.add_face(face).unwrap();
        assert_eq!(surface.faces().len() as f64, row[4]);
        surface.add_faces_from_node_set(&far).unwrap();
        assert_eq!(surface.faces().len() as f64, row[5]);
        for r in rows(8., c) {
            let nodes = face_nodes(&m, surface.faces()[r[2] as usize]).unwrap();
            assert_eq!(nodes, indices(&r[3..]));
        }
        assert_eq!(surface.faces()[2..], faces_from_node_set(&m, &far));
        // A face or an element that the model lacks leaves the list as it was.
        let before = surface.faces().to_vec();
        for (element, face) in [(b.elements.len(), 0), (0, 6)] {
            assert!(surface.add_face(Face { element, face }).is_err());
        }
        assert_eq!(surface.faces(), before);
        surface.add_faces_from_boundary(false).unwrap();
        assert_eq!(surface.faces()[before.len()..], all);
        let list = surface.faces().to_vec();
        let mut compiled = ModelSurface::new(Some(&m));
        compiled.add_faces_from_boundary(true).unwrap();
        assert_eq!(compiled.faces(), faces_from_boundary(&m, true));
        assert_ne!(compiled.faces(), all);
        surface.set_model(None);
        assert_eq!(surface.faces(), list);
        let again = ModelSurface::with_faces(Some(&m), &list).unwrap();
        assert_eq!(again.faces(), list);
        let long = vec![face; MAX_SURFACE_FACES + 1];
        assert!(ModelSurface::with_faces(Some(&m), &long).is_err());
        surface.set_model(Some(&m));
        while surface.faces().len() < MAX_SURFACE_FACES {
            surface.add_face(face).unwrap();
        }
        assert!(surface.add_face(face).is_err());
        assert!(surface.add_faces_from_boundary(false).is_err());
        assert_eq!(surface.faces().len(), MAX_SURFACE_FACES);

        // The loaded model on the builder faces.
        for n in 0..b.nodes.len() {
            m.set_temperature(n, 300.).unwrap();
        }
        for n in 0..9 {
            m.set_temperature(n, 320.).unwrap();
            m.set_fixed(n, true).unwrap();
        }
        let face = |f: Face, load| ElementLoad::Face {
            element: f.element,
            face: f.face,
            load,
            order: 2,
            compiled_quirks: true,
        };
        for &f in &b.faces[1] {
            m.add_element_load(face(f, HeatLoad::Flux(1500.))).unwrap();
        }
        for &f in &b.faces[5] {
            m.add_element_load(face(
                f,
                HeatLoad::Convection {
                    coefficient: 25.,
                    fluid: 280.,
                },
            ))
            .unwrap();
        }
        let steps = rows(6., c);
        assert_eq!(steps.len(), 9);
        let scale = steps
            .iter()
            .flat_map(|r| r[6..].iter().map(|t| (t - 300.).abs()))
            .fold(f64::MIN_POSITIVE, f64::max);
        let settings = ImplicitSettings {
            max_iterations: 10,
            state_tolerance: 1e-6,
            ..ImplicitSettings::default()
        };
        for r in &steps {
            if r[2] > 0. {
                let report = m.step_euler_implicit(20., settings).unwrap();
                assert_eq!(
                    report,
                    NewtonReport {
                        iterations: r[4] as usize,
                        converged: r[5] == 1.
                    }
                );
            }
            assert!((m.time() - r[3]).abs() < 1e-12);
            for (t, e) in m.temperatures().iter().zip(&r[6..]) {
                let err = (t - e).abs() / scale;
                worst.1 = worst.1.max(err);
                assert!(err <= TEMPERATURE, "cells {c} step {}: {t} vs {e}", r[2]);
            }
        }
    }
    println!(
        "field-builder: largest error {:e} m in positions, {:e} of the largest change in temperatures",
        worst.0, worst.1
    );
}

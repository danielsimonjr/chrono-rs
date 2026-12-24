//! Replay the complete linearized demo_FEA_electrostatics.cpp mesh.
//! Regenerate the reference with src/tests/rust/field-electrostatics.sh.
use chrono_rs::{field::electrostatics, math::Vec3, mesh_io::MeshData};

fn near(value: f64, expected: f64, tolerance: f64) {
    assert!(
        (value - expected).abs() <= tolerance,
        "{value} vs {expected} (tolerance {tolerance})"
    );
}

#[test]
fn abaqus_electrodes_match_chrono_poisson_elements() {
    // The Unix C++ loader drops an NSET ID if its token ends in CR.
    // The reference uses LF so every listed ID participates on all hosts.
    let input = include_str!("../../data/fea/electrostatics.INP");
    let lf = input.replace("\r\n", "\n");
    let mesh = MeshData::abaqus(&lf.replace('\n', "\r\n")).unwrap();
    let normalized = MeshData::abaqus(&lf).unwrap();
    assert_eq!(mesh.sets, normalized.sets);
    assert_eq!(mesh.sets["IMPV1"].len(), 669);
    assert_eq!(mesh.sets["IMPV2"].len(), 148);
    let solution =
        electrostatics(&mesh, 1., &[("IMPV1", 0.), ("IMPV2", 21.)], 1e-12, 5000).unwrap();

    let mut rows = include_str!("field-electrostatics.csv")
        .lines()
        .map(|line| {
            line.split(',')
                .map(|v| v.parse::<f64>().unwrap())
                .collect::<Vec<_>>()
        });
    let totals = rows.next().unwrap();
    let n = mesh.points.len();
    let cells = mesh.tetrahedra.len();
    assert_eq!((n, cells), (4572, 23745));
    assert_eq!(&totals[..2], &[n as f64, cells as f64]);
    assert_eq!(solution.values.len(), n);
    assert_eq!(solution.reactions.len(), n);
    assert_eq!(solution.electric_field.len(), cells);
    let low = solution.charges["IMPV1"];
    let high = solution.charges["IMPV2"];
    near(low, totals[2], 1e-10);
    near(high, totals[3], 1e-10);
    near(solution.energy, totals[4], 1e-9);
    near(low + high, 0., 1e-10);
    near(solution.energy, 10.5 * high, 1e-9);
    assert_eq!(
        solution.values.iter().copied().reduce(f64::min),
        Some(totals[5])
    );
    assert_eq!(
        solution.values.iter().copied().reduce(f64::max),
        Some(totals[6])
    );

    let mut electrode = vec![0.; n];
    for (id, name) in [(1., "IMPV1"), (2., "IMPV2")] {
        for &i in &mesh.sets[name] {
            electrode[i] = id;
        }
    }
    for (i, label) in electrode.into_iter().enumerate() {
        let row = rows.next().unwrap();
        assert_eq!(row[0], label);
        near(solution.values[i], row[1], 1e-10);
        near(solution.reactions[i], row[2], 1e-11);
    }
    for (i, nodes) in mesh.tetrahedra.iter().enumerate() {
        let row = rows.next().unwrap();
        assert_eq!(row[..4], nodes.map(|id| id as f64));
        if i % 257 == 0 {
            let e = solution.electric_field[i];
            near(e.x, row[4], 1e-8);
            near(e.y, row[5], 1e-8);
            near(e.z, row[6], 1e-8);
        }
    }
    assert!(rows.next().is_none());
}

#[test]
fn multiple_electrodes_preserve_voltage_differences_and_charge_signs() {
    // Three arms of unit conductance meet at the free node at the origin.
    let mesh = MeshData {
        points: vec![Vec3::ZERO, Vec3::X, Vec3::Y, Vec3::Z],
        tetrahedra: vec![[0, 1, 2, 3]],
        sets: [
            ("X".into(), vec![1]),
            ("Y".into(), vec![2]),
            ("Z".into(), vec![3]),
        ]
        .into(),
        ..Default::default()
    };
    for offset in [0., 1e12] {
        let electrodes = [("Y", offset - 1.), ("X", offset + 3.), ("Z", offset + 1.)];
        let result = electrostatics(&mesh, 6., &electrodes, 1e-12, 10).unwrap();
        assert_eq!(
            result.values,
            [offset + 1., offset + 3., offset - 1., offset + 1.]
        );
        assert_eq!(result.electric_field, [Vec3::new(-2., 2., 0.)]);
        assert_eq!(result.charges["X"], 2.);
        assert_eq!(result.charges["Y"], -2.);
        assert_eq!(result.charges["Z"], 0.);
        assert_eq!(result.energy, 4.);
    }
}

#[test]
fn quadratic_capacitor_and_invalid_electrodes() {
    let mut mesh = MeshData::abaqus_quadratic(include_str!("../web/quadratic.inp")).unwrap();
    let electrodes = [("TOP", 3.), ("BASE", 0.)];
    let result = electrostatics(&mesh, 2., &electrodes, 1e-12, 100).unwrap();
    near(result.energy, 9., 1e-10);
    near(result.charges["TOP"], 6., 1e-10);
    near(result.charges["BASE"], -6., 1e-10);
    for e in result.electric_field {
        near((e + 3. * Vec3::Z).norm(), 0., 1e-10);
    }
    mesh.sets
        .insert("OVERLAP".into(), vec![mesh.sets["TOP"][0]]);
    mesh.sets.insert("EMPTY".into(), vec![]);
    mesh.sets.insert("OUT".into(), vec![mesh.points.len()]);
    for name in ["TOP", "OVERLAP", "EMPTY", "OUT", "MISSING"] {
        assert!(electrostatics(&mesh, 1., &[("TOP", 0.), (name, 1.)], 1e-9, 100).is_err());
    }
    assert!(electrostatics(&mesh, 1., &[], 1e-9, 100).is_err());
    assert!(electrostatics(&mesh, 1., &[("BASE", f64::INFINITY)], 1e-9, 100).is_err());
    assert!(electrostatics(&mesh, 0., &electrodes, 1e-9, 100).is_err());
    assert!(electrostatics(&mesh, 1., &electrodes, 1., 100).is_err());
    assert!(electrostatics(&mesh, 1., &electrodes, 1e-9, 0).is_err());
}

#[test]
fn independent_conductors_use_local_voltage_references() {
    // The second tetrahedron is a star with three unit conductances.
    // Its free center is at 1/3 V regardless of the first cell's potential.
    let input = "*Node\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n\
        5,3,0,0\n6,4,0,0\n7,3,1,0\n8,3,0,1\n\
        *Element,type=DC3D4\n1,1,2,3,4\n2,5,6,7,8\n\
        *Nset,nset=HIGH\n1,2,3,4\n*Nset,nset=ONE\n6\n*Nset,nset=GROUND\n7,8";
    let mesh = MeshData::abaqus(input).unwrap();
    for electrodes in [
        [("HIGH", 1e16), ("ONE", 1.), ("GROUND", 0.)],
        [("GROUND", 0.), ("ONE", 1.), ("HIGH", 1e16)],
    ] {
        let result = electrostatics(&mesh, 6., &electrodes, 1e-12, 10).unwrap();
        near(result.values[4], 1. / 3., 1e-14);
        near(result.energy, 1. / 3., 1e-14);
        near(result.charges["ONE"], 2. / 3., 1e-14);
        near(result.charges["GROUND"], -2. / 3., 1e-14);
        assert_eq!(result.charges["HIGH"], 0.);
        assert_eq!(result.electric_field[0], Vec3::ZERO);
    }
    assert!(electrostatics(&mesh, 6., &[("ONE", 1.)], 1e-12, 10).is_err());
    assert!(MeshData::abaqus(&input.replace("ONE", "O\0NE")).is_err());
}

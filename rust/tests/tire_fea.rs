//! Replay `tire-fea.csv` of `src/tests/rust/tire-fea.sh`: the meshes, mass
//! properties, pressure loads and internal forces of the deformable FEA tires.
//!
//! Tolerances, declared before the comparison:
//! - geometry (positions, slopes, rotations, velocities, element lengths,
//!   layer data): 1e-12 absolute; the values are closed-form spline and
//!   trigonometric expressions of order one;
//! - masses and inertia: 1e-12 relative to the largest value of the row
//!   group; the mass matrices are Gauss sums of a few hundred terms;
//! - pressure loads: 1e-11 relative to the largest load of the tire;
//! - internal forces: 1e-11 relative to the largest force of the tire. The
//!   moduli reach 1.8e11 Pa and the forces cancel over seven orders of
//!   magnitude; the largest measured difference is 3.1e-13 (tire 0).
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::tire_fea::{
    analysis,
    links::{self, ContactSettings, ContactSurface, ContactSurfaceType, TireOptions},
    NodeKind, Region, Shell, TireMesh, TireNode, TireSpec, WheelFrame,
};
use std::collections::BTreeMap;

const GEOMETRY: f64 = 1e-12;
const MASS: f64 = 1e-12;
const PRESSURE: f64 = 1e-11;
const FORCE: f64 = 1e-11;
const PRESSURE_PA: f64 = 150e3;

type Table = BTreeMap<(usize, usize), Vec<(usize, Vec<f64>)>>;

fn table() -> Table {
    read_table(include_str!("tire-fea.csv"))
}

fn read_table(csv: &str) -> Table {
    let mut t = Table::new();
    for line in csv.lines() {
        let v: Vec<f64> = line.split(',').map(|x| x.parse().unwrap()).collect();
        t.entry((v[0] as usize, v[1] as usize))
            .or_default()
            .push((v[2] as usize, v[3..].to_vec()));
    }
    t
}

fn spec(id: usize) -> TireSpec {
    let ancf4 = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_ANCF4Tire.json");
    let ancf8 = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_ANCF8Tire.json");
    let reissner = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
    match id {
        0 => {
            let mut s = TireSpec::from_ancf_json(ancf4).unwrap();
            s.set_divisions(6, 2, 4, 6).unwrap();
            s
        }
        1 => {
            let mut s = TireSpec::from_json(ancf8).unwrap();
            assert_eq!(s.shell, Shell::Ancf8);
            s.set_divisions(4, 1, 1, 2).unwrap();
            s
        }
        2 => {
            let mut s = TireSpec::ancf_toroidal();
            s.set_toroidal(0.3, 0.15, 0.012, 6, 4).unwrap();
            s
        }
        3 => {
            let mut s = TireSpec::from_reissner_json(reissner).unwrap();
            s.set_divisions(6, 2, 4, 2).unwrap();
            s.lugs.as_mut().unwrap().copies = 2;
            s
        }
        4 => {
            let mut s = TireSpec::reissner_toroidal();
            s.set_toroidal(0.3, 0.15, 0.012, 6, 4).unwrap();
            s
        }
        5 => TireSpec::hmmwv_ancf(false),
        6 => TireSpec::hmmwv_ancf(true),
        7 => TireSpec::hmmwv_ancf4_lumped(40, 1, 2, 2),
        8 => TireSpec::hmmwv_reissner(),
        9 => TireSpec::hmmwv_ancf4_lumped(5, 1, 1, 2),
        _ => unreachable!(),
    }
}

fn v3(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn frame(t: &Table, id: usize) -> WheelFrame {
    let f = &t[&(id, 11)][0].1;
    WheelFrame {
        position: v3(&f[0..3]),
        rotation: Quat::new(f[3], f[4], f[5], f[6]),
        velocity: v3(&f[7..10]),
        angular_velocity: v3(&f[10..13]),
    }
}

fn close(a: f64, b: f64, tol: f64, what: &str) -> f64 {
    let e = (a - b).abs();
    assert!(
        e <= tol,
        "{what}: {a} vs {b} (error {e:e}, tolerance {tol:e})"
    );
    e
}

/// Node values in the order of records 1 (`rates` false) and 10.
fn node_values(n: &TireNode, rates: bool) -> Vec<f64> {
    let mut out = Vec::new();
    let mut push = |v: Vec3| out.extend([v.x, v.y, v.z]);
    push(n.position);
    match n.kind {
        NodeKind::Frame => {
            let q = n.rotation;
            out.extend([q.w, q.x, q.y, q.z]);
            push3(&mut out, n.velocity);
            if rates {
                push3(&mut out, n.angular_velocity);
            }
            return out;
        }
        NodeKind::Slope => push(n.slope),
        NodeKind::SlopeCurvature => {
            push(n.slope);
            push(n.curvature);
        }
        NodeKind::Point => {}
    }
    push(n.velocity);
    if rates {
        match n.kind {
            NodeKind::Slope => push(n.slope_velocity),
            NodeKind::SlopeCurvature => {
                push(n.slope_velocity);
                push(n.curvature_velocity);
            }
            _ => {}
        }
    }
    out
}

fn push3(out: &mut Vec<f64>, v: Vec3) {
    out.extend([v.x, v.y, v.z]);
}

fn state_from(mesh: &TireMesh, rows: &[(usize, Vec<f64>)]) -> Vec<TireNode> {
    let mut state = mesh.nodes.clone();
    for (i, r) in rows {
        let n = &mut state[*i];
        n.position = v3(&r[0..3]);
        match n.kind {
            NodeKind::Frame => {
                n.rotation = Quat::new(r[3], r[4], r[5], r[6]);
                n.velocity = v3(&r[7..10]);
                n.angular_velocity = v3(&r[10..13]);
            }
            NodeKind::Slope => {
                n.slope = v3(&r[3..6]);
                n.velocity = v3(&r[6..9]);
                n.slope_velocity = v3(&r[9..12]);
            }
            NodeKind::SlopeCurvature => {
                n.slope = v3(&r[3..6]);
                n.curvature = v3(&r[6..9]);
                n.velocity = v3(&r[9..12]);
                n.slope_velocity = v3(&r[12..15]);
                n.curvature_velocity = v3(&r[15..18]);
            }
            NodeKind::Point => n.velocity = v3(&r[3..6]),
        }
    }
    state
}

fn compare_forces(
    mesh: &TireMesh,
    computed: &[f64],
    rows: &[(usize, Vec<f64>)],
    relative: f64,
    what: &str,
) -> f64 {
    let (offsets, _) = mesh.offsets();
    let scale = rows
        .iter()
        .flat_map(|(_, r)| r.iter())
        .fold(0f64, |m, v| m.max(v.abs()));
    assert!(scale > 0., "{what}: an all-zero reference proves nothing");
    let mut worst = 0f64;
    for (i, r) in rows {
        for (c, v) in r.iter().enumerate() {
            let e = close(computed[offsets[*i] + c], *v, relative * scale, what);
            worst = worst.max(e / scale);
        }
    }
    worst
}

#[test]
fn reissner_diagonals_preserve_the_two_sides_of_pi_over_four() {
    // The equator has unit radius. The binary64 angle lies just below π/4.
    let mut spec = TireSpec::reissner_toroidal();
    spec.set_toroidal(0.75, 0.25, 0.012, 8, 4).unwrap();
    let cosine = std::f64::consts::FRAC_1_SQRT_2;
    let sine = cosine.next_down();
    for quirks in [false, true] {
        let mesh = spec.build(&WheelFrame::default(), quirks).unwrap();
        assert_eq!(mesh.nodes[7].position, Vec3::new(cosine, 0., sine));
        assert_eq!(mesh.nodes[3].position.y, 0.25 * sine);
        assert_eq!(mesh.nodes[1].position.y, -0.25 * sine);
    }
}

#[test]
fn tire_meshes_masses_and_loads_match_cpp() {
    let t = table();
    let mut report = Vec::new();
    for id in 0..10 {
        let s = spec(id);
        let mesh = s.build(&frame(&t, id), true).unwrap();
        let full = matches!(id, 5..=8);
        let summary = &t[&(id, 0)][0].1;
        assert_eq!(mesh.nodes.len(), summary[0] as usize, "tire {id} nodes");
        let shells = mesh
            .elements
            .iter()
            .filter(|e| e.region != Region::Lug)
            .count();
        assert_eq!(
            mesh.elements.len(),
            summary[1] as usize,
            "tire {id} elements"
        );
        assert_eq!(mesh.rim_nodes.len(), summary[2] as usize, "tire {id} rim");
        assert_eq!(
            mesh.lug_links.len(),
            summary[3] as usize,
            "tire {id} lug links"
        );
        for (k, want) in [s.tire_radius, s.rim_radius, s.width, s.default_pressure]
            .iter()
            .enumerate()
        {
            assert_eq!(*want, summary[4 + k], "tire {id} summary {k}");
        }
        let mut geometry = 0f64;
        for (i, r) in &t[&(id, 1)] {
            let got = node_values(&mesh.nodes[*i], false);
            assert_eq!(got.len(), r.len(), "tire {id} node {i} size");
            for (a, b) in got.iter().zip(r) {
                geometry = geometry.max(close(*a, *b, GEOMETRY, &format!("tire {id} node {i}")));
            }
        }
        if !full {
            for (i, r) in &t[&(id, 2)] {
                let e = &mesh.elements[*i];
                let n = e.nodes.len();
                let ids: Vec<usize> = r[..n].iter().map(|v| *v as usize).collect();
                assert_eq!(e.nodes, ids, "tire {id} element {i} nodes");
                if e.region == Region::Lug {
                    assert_eq!(r.len(), n);
                    continue;
                }
                for k in 0..2 {
                    geometry = geometry.max(close(e.lengths[k], r[n + k], GEOMETRY, "length"));
                }
                assert_eq!(e.layers.len(), r[n + 2] as usize);
                for (k, l) in e.layers.iter().enumerate() {
                    let row = &r[n + 3 + 3 * k..n + 6 + 3 * k];
                    close(l.thickness, row[0], GEOMETRY, "layer thickness");
                    close(
                        l.angle_deg * (std::f64::consts::PI / 180.),
                        row[1],
                        GEOMETRY,
                        "angle",
                    );
                    let density = match &s.materials[l.material] {
                        chrono_rs::tire_fea::LayerMaterial::Ancf(m) => m.density(),
                        chrono_rs::tire_fea::LayerMaterial::Reissner(m) => m.density(),
                    };
                    assert_eq!(density, row[2], "tire {id} element {i} layer {k} density");
                }
            }
            let rim: Vec<usize> = t[&(id, 3)].iter().map(|(_, r)| r[0] as usize).collect();
            assert_eq!(mesh.rim_nodes, rim, "tire {id} rim nodes");
            if let Some(links) = t.get(&(id, 4)) {
                for (k, (_, r)) in links.iter().enumerate() {
                    let (node, tri) = mesh.lug_links[k];
                    let want = [r[1], r[2], r[3]].map(|v| v as usize);
                    assert_eq!(node, r[0] as usize, "tire {id} lug link {k} node");
                    assert_eq!(tri, want, "tire {id} lug link {k} triangle");
                }
            }
        }
        // Mass properties as compiled.
        let mp = analysis::mass_properties(&mesh, true).unwrap();
        let m = &t[&(id, 5)][0].1;
        let scale = m.iter().fold(1e-300f64, |a, v| a.max(v.abs()));
        let mut got = vec![mp.mass, mp.com.x, mp.com.y, mp.com.z];
        got.extend(mp.inertia.iter().flatten());
        let mut mass_error = 0f64;
        for (k, (a, b)) in got.iter().zip(m).enumerate() {
            mass_error =
                mass_error.max(close(*a, *b, MASS * scale, &format!("tire {id} mass {k}")) / scale);
        }
        let node_scale = t[&(id, 6)]
            .iter()
            .fold(1e-300f64, |a, (_, r)| a.max(r[0].abs()));
        for (i, r) in &t[&(id, 6)] {
            close(
                mp.node_masses[*i],
                r[0],
                MASS * node_scale,
                &format!("tire {id} node mass {i}"),
            );
        }
        if let Some(rows) = t.get(&(id, 9)) {
            let scale = rows.iter().fold(1e-300f64, |a, (_, r)| a.max(r[0].abs()));
            for (i, r) in rows {
                if *i < shells {
                    close(mp.element_masses[*i], r[0], MASS * scale, "element mass");
                }
            }
        }
        // Pressure loads.
        let q = analysis::pressure_forces(&mesh, &mesh.nodes, PRESSURE_PA).unwrap();
        let pressure_error = compare_forces(&mesh, &q, &t[&(id, 7)], PRESSURE, "pressure");
        // Internal forces at the perturbed state. The full-size tires perturb
        // their first 100 nodes and list the forces of the first 150 and the
        // last 50 nodes; the other nodes keep the state of the built mesh.
        let state = state_from(&mesh, &t[&(id, 10)]);
        assert_eq!(
            t[&(id, 10)].len(),
            if full { 100 } else { mesh.nodes.len() }
        );
        let f = analysis::internal_forces(&mesh, &state, true).unwrap();
        let force_error = compare_forces(&mesh, &f, &t[&(id, 8)], FORCE, "internal force");
        report.push(format!(
            "tire {id}: geometry {geometry:.1e}, mass {mass_error:.1e}, pressure {pressure_error:.1e}, force {force_error:.1e}"
        ));
    }
    println!("{}", report.join("\n"));
}

/// Tire 10: the full-size `ReissnerTire` file, 20 lug copies and 400 lug
/// links, each with the triangle of the compiled `AttachNodeToShell`.
#[test]
fn full_size_lug_links_match_cpp() {
    let t = table();
    let text = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
    let s = TireSpec::from_reissner_json(text).unwrap();
    let mesh = s.build(&frame(&t, 10), true).unwrap();
    let summary = &t[&(10, 0)][0].1;
    let counts = [
        mesh.nodes.len(),
        mesh.elements.len(),
        mesh.rim_nodes.len(),
        mesh.lug_links.len(),
    ];
    for (k, n) in counts.iter().enumerate() {
        assert_eq!(*n, summary[k] as usize, "tire 10 summary {k}");
    }
    let links = &t[&(10, 4)];
    assert_eq!(links.len(), 400);
    for (k, (_, r)) in links.iter().enumerate() {
        let (node, tri) = mesh.lug_links[k];
        assert_eq!(node, r[0] as usize, "tire 10 lug link {k} node");
        assert_eq!(
            tri,
            [r[1], r[2], r[3]].map(|v| v as usize),
            "tire 10 lug link {k} triangle"
        );
    }
}

/// Violations reach 0.03 and forces 500 N after the motion.
const LINK_FORCE: f64 = 1e-10;

/// The values of a record of tire-fea-links.csv in index order.
fn link_rows(id: usize, record: usize) -> Vec<Vec<f64>> {
    let prefix = format!("{id},{record},");
    include_str!("tire-fea-links.csv")
        .lines()
        .filter_map(|l| l.strip_prefix(&prefix))
        .map(|l| l.split(',').skip(1).map(|x| x.parse().unwrap()).collect())
        .collect()
}

fn faces(rows: Vec<Vec<f64>>) -> Vec<[usize; 3]> {
    rows.iter()
        .map(|r| [r[0], r[1], r[2]].map(|x| x as usize))
        .collect()
}

/// Rotations up to their sign.
fn same_rotation(a: Quat, b: &[f64]) {
    let sign = if a.w * b[0] + a.x * b[1] + a.y * b[2] + a.z * b[3] < 0. {
        -1.
    } else {
        1.
    };
    for (x, y) in [a.w, a.x, a.y, a.z].into_iter().zip(b) {
        close(sign * x, *y, GEOMETRY, "rotation");
    }
}

#[test]
fn initialized_tires_match_cpp() {
    let t = table();
    let mut worst = [0_f64; 2];
    for id in 0..5 {
        let s = spec(id);
        let wheel = frame(&t, id);
        let cloud = s
            .assemble(&wheel, 0.1, &TireOptions::default(), true)
            .unwrap();
        let summary = &link_rows(id, 0)[0];
        assert_eq!(summary[..3], [1.; 3], "the C++ defaults enable all three");
        assert_eq!(cloud.pressure, Some(summary[3]));
        let c = s.contact.unwrap();
        let material = [c.friction, c.restitution, c.stiffness, c.damping].map(Option::unwrap);
        assert_eq!(
            material.map(|x| x as f32),
            [8, 9, 12, 13].map(|i| summary[i] as f32)
        );
        assert_eq!(cloud.contact, Some(ContactSurface::Nodes(summary[17])));
        assert_eq!(cloud.mesh.nodes.len() as f64, summary[16]);
        assert_eq!(cloud.mesh.surface_faces(), faces(link_rows(id, 1)));

        let surface = ContactSettings {
            surface: ContactSurfaceType::TriangleMesh,
            size: 0.004,
            family: 13,
        };
        let options = TireOptions {
            contact: Some(surface),
            ..TireOptions::default()
        };
        let skin = s.assemble(&wheel, 0.1, &options, true).unwrap();
        let want = faces(link_rows(id, 2));
        assert_eq!(skin.contact, Some(ContactSurface::Faces(want, 0.004)));

        let rows = link_rows(id, 3);
        assert_eq!(cloud.rim.len(), rows.len());
        for (c, r) in cloud.rim.iter().zip(&rows) {
            assert_eq!((c.node as f64, c.fixed), (r[0], id >= 3));
            for (a, b) in [c.point.x, c.point.y, c.point.z].into_iter().zip(&r[1..]) {
                close(a, *b, GEOMETRY, "link point");
            }
            // The position link of an ANCF node has the axes of the wheel.
            let rotation = if c.fixed { &r[4..8] } else { &r[8..12] };
            same_rotation(c.rotation, rotation);
            assert!(cloud.mesh.rim_violation(c, &wheel).unwrap()[0].norm() < GEOMETRY);
        }

        let mut moved = cloud.mesh.clone();
        moved.nodes = state_from(&cloud.mesh, &t[&(id, 10)]);
        for (c, r) in cloud.rim.iter().zip(link_rows(id, 4)) {
            let [gap, turn] = moved.rim_violation(c, &wheel).unwrap();
            let found = [gap.x, gap.y, gap.z, turn.x, turn.y, turn.z];
            assert_eq!(r.len(), if c.fixed { 6 } else { 5 });
            for (a, b) in found.iter().zip(&r) {
                worst[0] = worst[0].max(close(*a, *b, GEOMETRY, "violation"));
            }
        }

        let reactions: Vec<_> = link_rows(id, 6)
            .iter()
            .map(|r| [v3(&r[..3]), v3(&r[3..])])
            .collect();
        let total = links::rim_force(&cloud.rim, &reactions, &wheel, 0.1).unwrap();
        let want = &link_rows(id, 5)[0];
        // The historical fixture reports the moment about the spindle.
        let spindle = total.moment + (total.point - wheel.position).cross(total.force);
        let found = [total.point, total.force, spindle];
        for (a, b) in found.iter().flat_map(|v| [v.x, v.y, v.z]).zip(want) {
            worst[1] = worst[1].max(close(a, *b, LINK_FORCE, "tire force"));
        }
        assert!(links::rim_force(&cloud.rim, &reactions[1..], &wheel, 0.).is_none());
    }
    eprintln!("violation {:e}, force {:e}", worst[0], worst[1]);
}

#[test]
fn moving_mounts_match_cpp() {
    let original = table();
    let rows = read_table(include_str!("tire-fea-mounts.csv"));
    assert_eq!(rows.values().map(Vec::len).sum::<usize>(), 1658);
    for id in 0..5 {
        let s = spec(id);
        let frame = frame(&original, id);
        let mut worst = 0f64;
        for (record, offset) in [(7, 0.1), (8, -0.1), (9, 0.)] {
            let assembly = s
                .assemble(&frame, offset, &TireOptions::default(), false)
                .unwrap();
            let mesh = &assembly.mesh;
            assert_eq!(mesh.nodes.len(), rows[&(id, record)].len());
            for (i, r) in &rows[&(id, record)] {
                let node = &mesh.nodes[*i];
                let rate = if node.kind == NodeKind::Frame {
                    node.angular_velocity
                } else {
                    node.slope_velocity
                };
                for (got, want) in [
                    (node.position, v3(&r[..3])),
                    (node.velocity, v3(&r[3..6])),
                    (rate, v3(&r[6..9])),
                ] {
                    worst = worst.max((got - want).norm());
                }
                let rigid =
                    frame.velocity + frame.angular_velocity.cross(node.position - frame.position);
                assert!(
                    (node.velocity - rigid).norm() < GEOMETRY,
                    "tire {id} node {i}"
                );
            }
            assert!(
                worst < GEOMETRY,
                "tire {id}, offset {offset}, error {worst:e}"
            );
            for c in &assembly.rim {
                for error in mesh.rim_violation(c, &frame).unwrap() {
                    assert!(error.norm() < GEOMETRY);
                }
            }
            if record == 7 {
                let anchors = &rows[&(id, 3)];
                assert_eq!(anchors.len(), assembly.rim.len());
                for (c, (k, row)) in assembly.rim.iter().zip(anchors) {
                    assert_eq!(c.node, row[0] as usize);
                    assert!((c.point - v3(&row[1..4])).norm() < GEOMETRY, "rim {k}");
                }
                // ChMesh's compiled lumping omits the Reissner and lug masses.
                let mp = analysis::wheel_mass_properties(mesh, &frame, offset, true).unwrap();
                let mut values = vec![mp.mass, mp.com.x, mp.com.y, mp.com.z];
                values.extend(mp.inertia.into_iter().flatten());
                let expected = &rows[&(id, 10)][0].1;
                assert_eq!(values.len(), expected.len());
                for (got, want) in values.iter().zip(expected) {
                    close(*got, *want, MASS * mp.mass.max(1.), "wheel mass properties");
                }
                // The anchors and application point move together, preserving the moment.
                let old = &link_rows(id, 5)[0];
                let now = &rows[&(id, 5)][0].1;
                let dx = frame.direction(Vec3::Y * offset);
                assert!((v3(&old[6..]) - v3(&now[6..])).norm() < LINK_FORCE);
                assert!((v3(&now[3..6]) - v3(&old[3..6])).norm() < LINK_FORCE);
                assert!((v3(&now[..3]) - frame.position - dx).norm() < GEOMETRY);
                // Re-express the fixed-link reactions in the port's node frames. In
                // particular, profile Reissner frames rotate with the wheel in Rust.
                let reactions: Vec<_> = link_rows(id, 6)
                    .iter()
                    .zip(&assembly.rim)
                    .zip(anchors)
                    .map(|((r, c), (_, a))| {
                        let pair = [v3(&r[..3]), v3(&r[3..])];
                        if !c.fixed {
                            return pair;
                        }
                        let q = Quat::new(a[4], a[5], a[6], a[7]);
                        pair.map(|v| c.rotation.rotate_back(q.rotate(v)))
                    })
                    .collect();
                let total = links::rim_force(&assembly.rim, &reactions, &frame, offset).unwrap();
                assert!((total.force - v3(&now[3..6])).norm() < LINK_FORCE);
                assert!((total.moment - v3(&now[6..])).norm() < LINK_FORCE);
            }
        }
        eprintln!("mount {id} max node state error {worst:e}");
    }
}

#[test]
fn toroidal_rigid_transport() {
    let original = table();
    for id in [2, 4] {
        let s = spec(id);
        let combined = frame(&original, id);
        for (translation, spin) in [(0., 0.), (1., 0.), (0., 1.), (0., -1.), (1., 1.)] {
            let frame = WheelFrame {
                velocity: translation * combined.velocity,
                angular_velocity: spin * combined.angular_velocity,
                ..combined
            };
            let mesh = s.build(&frame, false).unwrap();
            assert_eq!(mesh.nodes.len(), 30);
            for node in &mesh.nodes {
                let rigid =
                    frame.velocity + frame.angular_velocity.cross(node.position - frame.position);
                assert!((node.velocity - rigid).norm() < GEOMETRY);
                let rate_error = if node.kind == NodeKind::Frame {
                    node.rotation.rotate(node.angular_velocity) - frame.angular_velocity
                } else {
                    node.slope_velocity - frame.angular_velocity.cross(node.slope)
                };
                assert!(rate_error.norm() < GEOMETRY);
            }
        }
    }
}

#[test]
fn template_names_and_added_inertia() {
    // ChANCFTire::GetTemplateName, ChReissnerTire::GetTemplateName (the toroidal
    // classes inherit them) and ChDeformableTire::GetAddedMass and
    // GetAddedInertia, which are zero: the mesh nodes carry the tire mass.
    let names = [
        "ANCFTire",
        "ANCFTire",
        "ANCFTire",
        "ReissnerTire",
        "ReissnerTire",
    ];
    for (id, name) in names.iter().enumerate() {
        let s = spec(id);
        assert_eq!(s.template_name(), *name, "tire {id}");
        assert_eq!(s.added_mass(), 0.);
        assert_eq!(s.added_inertia(), Vec3::ZERO);
    }
}

#[test]
fn tire_switches_and_offset() {
    let s = spec(0);
    let wheel = WheelFrame::default();
    let none = TireOptions {
        pressure: None,
        contact: None,
        rim: false,
    };
    let bare = s.assemble(&wheel, 0., &none, false).unwrap();
    assert_eq!((bare.pressure, &bare.contact), (None, &None));
    assert!(bare.rim.is_empty());
    assert_eq!(bare.mesh, s.build(&wheel, false).unwrap());
    // Before #406, the mesh was centered on the spindle regardless of the offset.
    let shifted = s.assemble(&wheel, 0.1, &none, false).unwrap();
    let compiled = s.assemble(&wheel, 0.1, &none, true).unwrap();
    for ((a, b), c) in shifted
        .mesh
        .nodes
        .iter()
        .zip(&bare.mesh.nodes)
        .zip(&compiled.mesh.nodes)
    {
        assert!((a.position - b.position - 0.1 * Vec3::Y).norm() < GEOMETRY);
        assert_eq!(b.position, c.position);
    }
    let pressure = |p| TireOptions {
        pressure: Some(p),
        ..none
    };
    let own = s.assemble(&wheel, 0., &pressure(150e3), false).unwrap();
    assert_eq!(own.pressure, Some(150e3));
    assert!(s.assemble(&wheel, 0., &pressure(f64::NAN), false).is_err());
    assert!(s.assemble(&wheel, f64::NAN, &none, false).is_err());
    for (size, family) in [(-1., 0), (f64::NAN, 0), (0.01, 15), (0.01, 16)] {
        let contact = ContactSettings {
            size,
            family,
            ..ContactSettings::default()
        };
        let options = TireOptions {
            contact: Some(contact),
            ..none
        };
        assert!(s.assemble(&wheel, 0., &options, false).is_err());
    }
    let mut plain = TireSpec::ancf_toroidal();
    assert_eq!(
        (plain.alpha, TireSpec::reissner_toroidal().alpha),
        (0.15, 0.015)
    );
    assert!(bare.mesh.rim_connections(&wheel).unwrap().len() == bare.mesh.rim_nodes.len());
    assert_eq!(plain.contact, Some(TireSpec::default_contact()));
    plain.contact = None;
    assert!(plain
        .assemble(&wheel, 0., &TireOptions::default(), false)
        .is_err());
}

#[test]
fn hmmwv_contact_material() {
    use chrono_rs::physics::contact_material::ContactMaterialSmc;
    // The HMMWV classes use the same constants as the ANCF4 JSON file.
    // The Reissner JSON tire (id 3) has different stiffnesses from its preset.
    for (id, reference) in [
        (0, 0),
        (1, 1),
        (2, 2),
        (3, 3),
        (4, 4),
        (5, 0),
        (6, 0),
        (7, 2),
        (8, 0),
    ] {
        let m = spec(id).contact_material().unwrap();
        let values = [
            m.friction.sliding_friction,
            m.friction.restitution,
            m.young_modulus,
            m.poisson_ratio,
            m.kn,
            m.gn,
            m.kt,
            m.gt,
        ];
        assert_eq!(
            values.map(f64::from),
            link_rows(reference, 0)[0][8..16],
            "tire {id}"
        );
    }
    let mut tire = TireSpec::hmmwv_ancf4_lumped(5, 1, 1, 2);
    assert_eq!(tire.contact_material(), Some(ContactMaterialSmc::default()));
    let mut m = TireSpec::hmmwv_ancf(false).contact_material().unwrap();
    assert_eq!(TireSpec::hmmwv_reissner().contact_material(), Some(m));
    m.friction.sliding_friction = 0.25;
    m.adhesion_mult_dmt = 4.;
    assert!(tire.set_contact_material(m));
    assert!(!tire.set_contact_material(ContactMaterialSmc { gt: f32::NAN, ..m }));
    let assembly = tire
        .assemble(&WheelFrame::default(), 0., &TireOptions::default(), false)
        .unwrap();
    assert_eq!(assembly.contact_material, Some(m));
    assert_eq!(tire.contact.unwrap().stiffness, Some(2e6));
    tire.contact.as_mut().unwrap().friction = Some(0.5);
    assert_eq!(
        tire.contact_material().unwrap().friction.sliding_friction,
        0.5
    );
}

#[test]
fn tire_visual_shapes() {
    use chrono_rs::{assets::record::FeaShape, render::fea::DataType};
    use std::sync::Arc;
    let mut tire = spec(9);
    let mut mesh = tire.build(&WheelFrame::default(), false).unwrap();
    assert_eq!(tire.add_visualization_assets(&mut mesh, false), Some(0));
    assert!(mesh.visual_shapes.is_empty());
    assert_eq!(tire.add_visualization_assets(&mut mesh, true), Some(1));
    let default = &mesh.visual_shapes[0];
    assert_eq!(default.data, DataType::SpeedNorm);
    assert_eq!(default.range, [0., 5.]);
    assert_eq!(default.shell_resolution, 3);
    assert!(default.smooth_faces && !default.wireframe);
    mesh.remove_visualization_assets();
    let custom = Arc::new(FeaShape {
        wireframe: true,
        ..Default::default()
    });
    assert_eq!(tire.add_visual_shape_fea(custom.clone()), Some(0));
    assert_eq!(tire.add_visual_shape_fea(Arc::default()), Some(1));
    for _ in 0..2 {
        assert_eq!(tire.add_visualization_assets(&mut mesh, true), Some(2));
        assert!(Arc::ptr_eq(&custom, &mesh.visual_shapes[0]));
        assert!(!mesh.visual_shapes[1].wireframe);
        mesh.remove_visualization_assets();
        assert!(mesh.visual_shapes.is_empty());
    }
}

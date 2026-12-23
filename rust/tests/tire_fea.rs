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
//! - internal forces: 1e-9 relative to the largest force of the tire. The
//!   moduli reach 1.8e11 Pa, so the forces cancel over seven orders of
//!   magnitude, and the EAS parameters of the ANCF shells come out of a
//!   Newton iteration that stops at a residual of 1e-5.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::tire_fea::{
    analysis, NodeKind, Region, Shell, TireMesh, TireNode, TireSpec, WheelFrame,
};
use std::collections::BTreeMap;

const GEOMETRY: f64 = 1e-12;
const MASS: f64 = 1e-12;
const PRESSURE: f64 = 1e-11;
const FORCE: f64 = 1e-9;
const PRESSURE_PA: f64 = 150e3;

type Table = BTreeMap<(usize, usize), Vec<(usize, Vec<f64>)>>;

fn table() -> Table {
    let mut t = Table::new();
    for line in include_str!("tire-fea.csv").lines() {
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
fn tire_meshes_masses_and_loads_match_cpp() {
    let t = table();
    let mut report = Vec::new();
    let mut ties = 0;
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
                    if tri != want {
                        // A lug point in the mirror plane of two triangles
                        // that share an edge fits both equally (tire 3, link
                        // 10: 0.028 m from both, the fits differ by 8e-15);
                        // rounding decides. Accept the other triangle only
                        // when it shares an edge with the reference triangle,
                        // both fits are equal and no triangle fits better.
                        let p = mesh.nodes[node].position;
                        let shared: Vec<usize> =
                            tri.iter().copied().filter(|n| want.contains(n)).collect();
                        assert_eq!(
                            shared.len(),
                            2,
                            "tire {id} lug link {k}: {tri:?} vs {want:?}"
                        );
                        let ours = mesh.attachment_fit(tri, p).unwrap();
                        let theirs = mesh.attachment_fit(want, p).unwrap();
                        close(
                            ours,
                            theirs,
                            GEOMETRY,
                            &format!("tire {id} lug link {k} fit"),
                        );
                        let best = mesh
                            .elements
                            .iter()
                            .filter(|e| e.region != Region::Lug)
                            .flat_map(|e| {
                                let [a, b, c, d] = [0, 1, 2, 3].map(|q| e.nodes[q]);
                                [[a, b, c], [c, d, a]]
                            })
                            .filter_map(|t| mesh.attachment_fit(t, p))
                            .fold(f64::INFINITY, f64::min);
                        close(
                            ours,
                            best,
                            GEOMETRY,
                            &format!("tire {id} lug link {k} best fit"),
                        );
                        ties += 1;
                    }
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
    println!(
        "{}\nlug links decided by rounding: {ties} of 40",
        report.join("\n")
    );
    // One lug node of tire 3 is such a tie; any other tie means that the
    // triangle search changed.
    assert!(
        ties <= 1,
        "{ties} lug links differ from the compiled triangles"
    );
}

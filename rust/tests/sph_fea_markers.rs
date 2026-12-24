//! Replays sph-fea-markers.csv, the FEA-marker kernels of SphBceManager.cu compiled on the host
//! with the 64-bit Real (src/tests/rust/sph-fea-markers.sh): CalcNodeDir1D_D and CalcNodeDir2D_D
//! with CombineNodeDirections, UpdateSegmentNormals1D_D, UpdateMeshMarker1DState_D and
//! UpdateMeshMarker2DState_D (and their Unsorted twins), CalcFeaMesh1DBceAcceleration_D and
//! CalcFeaMesh2DBceAcceleration_D, SetMeshForceMap and CalcMeshForces_D (explicit and implicit),
//! on a bent cable with the node directions NONE, AVERAGE and EXACT (cases 0 to 2), a shell fan
//! (case 3) and two shell triangles with 600 markers each (case 4: node forces of more than one
//! block of 256 contributions), three steps each.
//!
//! Tolerance, declared before the comparison: zero, every value bit for bit, and the offsets and
//! contributions exactly. The kernels use only addition, subtraction, multiplication, division
//! and square roots, which IEEE 754 rounds the same way natively and in Wasm, and the port keeps
//! their operation order and the tree order of the block sum (a sequential sum of the node
//! forces of case 4 differs in the last bits and fails).
use chrono_rs::{
    math::Vec3,
    mbs_yaml::fsi::NodeDirections,
    sph::fea::{self, ForceMap, MeshMarker, NodeStates},
};
use std::collections::BTreeMap;

#[path = "common/sph_replay.rs"]
mod replay;
use replay::{rows, vec3, Replay};

const TOLERANCE: f64 = 0.;
static REPLAY: Replay = Replay::new(TOLERANCE);

#[derive(Default)]
struct Case {
    head: Vec<f64>,
    elements: Vec<Vec<usize>>,
    normals: Vec<Vec3>,
    markers: Vec<MeshMarker>,
    offsets: Vec<u32>,
    contributions: Vec<u32>,
    // Rows of each step by tag.
    steps: BTreeMap<(usize, i32), Vec<Vec<f64>>>,
}

fn cases() -> BTreeMap<usize, Case> {
    let mut out: BTreeMap<usize, Case> = BTreeMap::new();
    for r in rows(include_str!("sph-fea-markers.csv")) {
        let c = out.entry(r[1] as usize).or_default();
        match r[0] as i32 {
            1 => c.head = r,
            2 => c
                .elements
                .push(r[3..].iter().map(|&x| x as usize).collect()),
            3 => c.normals.push(vec3(&r[3..6])),
            4 => c.markers.push(MeshMarker {
                element: r[3] as usize,
                coords: vec3(&r[4..7]),
            }),
            10 => c.offsets.push(r[3] as u32),
            11 => c.contributions.push(r[3] as u32),
            tag => c.steps.entry((r[2] as usize, tag)).or_default().push(r),
        }
    }
    out
}

fn close3(a: Vec3, e: &[f64], what: &str) {
    REPLAY.close(a.x, e[0], what);
    REPLAY.close(a.y, e[1], what);
    REPLAY.close(a.z, e[2], what);
}

fn replay<const N: usize>(id: usize, c: &Case) -> usize {
    let mode = [
        NodeDirections::None,
        NodeDirections::Average,
        NodeDirections::Exact,
    ][c.head[3] as usize];
    let (nn, steps, mass) = (c.head[4] as usize, c.head[7] as usize, c.head[8]);
    let elements: Vec<[usize; N]> = c
        .elements
        .iter()
        .map(|e| std::array::from_fn(|k| e[k]))
        .collect();
    assert_eq!(c.markers.len(), c.head[6] as usize);
    let map = ForceMap::<N>::new(nn, &elements, &c.markers).unwrap();
    assert_eq!(map.offsets(), &c.offsets[..], "case {id} offsets");
    assert_eq!(
        map.contributions(),
        &c.contributions[..],
        "case {id} contributions"
    );
    let coords: Vec<Vec3> = c.markers.iter().map(|m| m.coords).collect();
    let mut normals = c.normals.clone();
    let mut checked = 0;
    for s in 0..steps {
        let at = |tag: i32| &c.steps[&(s, tag)];
        let nodes = at(5);
        checked += nodes.len();
        let pos: Vec<Vec3> = nodes.iter().map(|r| vec3(&r[4..7])).collect();
        let vel: Vec<Vec3> = nodes.iter().map(|r| vec3(&r[7..10])).collect();
        let acc: Vec<Vec3> = nodes.iter().map(|r| vec3(&r[10..13])).collect();
        let exact: Vec<Vec3> = nodes.iter().map(|r| vec3(&r[13..16])).collect();
        // Case 0 replaces the normal of segment 2 by its direction before step 1, as the generator.
        if id == 0 && s == 1 {
            normals[2] = (pos[3] - pos[2]) * (1. / (pos[3] - pos[2]).norm());
        }
        let dirs = if N == 2 {
            let seg: Vec<[usize; 2]> = elements.iter().map(|e| [e[0], e[1]]).collect();
            fea::node_directions_1d(&pos, &seg).unwrap()
        } else {
            let tri: Vec<[usize; 3]> = elements.iter().map(|e| [e[0], e[1], e[2 % N]]).collect();
            fea::node_directions_2d(&pos, &tri).unwrap()
        };
        for (r, d) in at(6).iter().zip(&dirs) {
            close3(*d, &r[4..7], &format!("case {id} step {s} direction"));
            checked += 1;
        }
        let states = if N == 2 {
            let seg: Vec<[usize; 2]> = elements.iter().map(|e| [e[0], e[1]]).collect();
            assert!(fea::update_segment_normals(&pos, &seg, &mut normals));
            for (r, n) in at(7).iter().zip(&normals) {
                close3(*n, &r[4..7], &format!("case {id} step {s} normal"));
                checked += 1;
            }
            let given = fea::cable_directions(mode, &pos, &seg, &exact).unwrap();
            let nodes = NodeStates {
                positions: &pos,
                velocities: &vel,
                directions: given.as_deref(),
            };
            fea::cable_marker_states(nodes, &seg, &normals, &c.markers).unwrap()
        } else {
            let tri: Vec<[usize; 3]> = elements.iter().map(|e| [e[0], e[1], e[2 % N]]).collect();
            let nodes = NodeStates {
                positions: &pos,
                velocities: &vel,
                directions: Some(&dirs),
            };
            fea::shell_marker_states(nodes, &tri, &c.markers).unwrap()
        };
        for (r, (p, v)) in at(8).iter().zip(&states) {
            let what = format!("case {id} step {s} marker {}", r[3]);
            close3(*p, &r[4..7], &what);
            close3(*v, &r[7..10], &what);
            checked += 1;
        }
        let a = fea::marker_accelerations::<N>(&acc, &elements, &c.markers).unwrap();
        for (r, x) in at(9).iter().zip(&a) {
            close3(
                *x,
                &r[4..7],
                &format!("case {id} step {s} acceleration {}", r[3]),
            );
            checked += 1;
        }
        let der: Vec<Vec3> = at(12).iter().map(|r| vec3(&r[4..7])).collect();
        checked += der.len();
        let explicit = map.node_forces(&der, &coords, mass, false).unwrap();
        let implicit = map.node_forces(&der, &coords, mass, true).unwrap();
        for r in at(13) {
            let f = if r[4] == 0. { &explicit } else { &implicit };
            close3(
                f[r[3] as usize],
                &r[5..8],
                &format!("case {id} step {s} force {} {}", r[3], r[4]),
            );
            checked += 1;
        }
    }
    checked
}

#[test]
fn fea_markers_replay_the_compiled_kernels() {
    let all = cases();
    let mut checked = 0;
    for (&id, c) in &all {
        checked += if c.head[2] == 1. {
            replay::<2>(id, c)
        } else {
            replay::<3>(id, c)
        };
        checked += 1
            + c.elements.len()
            + c.normals.len()
            + c.markers.len()
            + c.offsets.len()
            + c.contributions.len();
    }
    let total = rows(include_str!("sph-fea-markers.csv")).len();
    assert_eq!(checked, total, "rows left unchecked");
    println!(
        "sph-fea-markers: {checked} rows, largest relative error {:e}",
        REPLAY.largest()
    );
}

/// The fallback of get_projected_axes is reached: at step 1 of case 0 the reference normal of
/// segment 2 lies along its segment, and the updated normal is the Y axis of get_orthogonal_axes
/// (Z = X x world X normalized for a segment near world Y, Y = Z x X), which the replay then matches.
#[test]
fn the_fallback_axes_are_exercised() {
    let all = cases();
    let n = vec3(&all[&0].steps[&(1, 7)][2][4..7]);
    let p: Vec<Vec3> = all[&0].steps[&(1, 5)]
        .iter()
        .map(|r| vec3(&r[4..7]))
        .collect();
    let x = (p[3] - p[2]) * (1. / (p[3] - p[2]).norm());
    // The segment lies within 0.9 of world Y, so the helper axis is world X.
    assert!(x.y.abs() > 0.9);
    let z = x.cross(Vec3::X);
    let z = z * (1. / z.norm());
    assert!((n - z.cross(x)).norm() < 1e-15, "{n:?}");
}

/// Rejections: indices out of range, mismatched lengths and degenerate elements return None and
/// leave the normals unchanged.
#[test]
fn invalid_meshes_are_rejected() {
    let pos = [Vec3::ZERO, Vec3::X, Vec3::new(1., 1., 0.)];
    let vel = [Vec3::ZERO; 3];
    let m = [MeshMarker {
        element: 0,
        coords: Vec3::new(0.5, 0., 0.),
    }];
    let nodes = NodeStates {
        positions: &pos,
        velocities: &vel,
        directions: None,
    };
    assert!(fea::cable_marker_states(nodes, &[[0, 3]], &[Vec3::Y], &m).is_none());
    assert!(fea::cable_marker_states(nodes, &[[0, 1]], &[], &m).is_none());
    let far = [MeshMarker { element: 1, ..m[0] }];
    assert!(fea::cable_marker_states(nodes, &[[0, 1]], &[Vec3::Y], &far).is_none());
    assert!(fea::shell_marker_states(nodes, &[[0, 1, 1]], &m).is_none());
    let short = NodeStates {
        velocities: &vel[..2],
        ..nodes
    };
    assert!(fea::shell_marker_states(short, &[[0, 1, 2]], &m).is_none());
    assert!(fea::marker_accelerations::<3>(&vel, &[[0, 1, 5]], &m).is_none());
    let mut normals = [Vec3::Y];
    assert!(!fea::update_segment_normals(&pos, &[[1, 1]], &mut normals));
    assert_eq!(normals, [Vec3::Y]);
    let nan = [Vec3::new(f64::NAN, 0., 0.), Vec3::X, Vec3::Y];
    assert!(fea::node_directions_2d(&nan, &[[0, 1, 2]]).is_none());
    assert!(fea::cable_directions(NodeDirections::Exact, &pos, &[[0, 1]], &[Vec3::X]).is_none());
}

//! The FEA-marker kernels of SphBceManager.cu ([crate::sph::fea]) for one step of a cable or
//! shell mesh. The caller writes the input block with `mesh_values` and reads the result block
//! with `output_buffer`.

use super::{geometry::DATA, sph::publish};
use crate::math::Vec3;
use crate::mbs_yaml::fsi::NodeDirections;
use crate::sph::fea::{self, ForceMap, MeshMarker, NodeStates, MAX_ITEMS};

fn v3(a: &[f64]) -> Vec3 {
    Vec3::new(a[0], a[1], a[2])
}

fn flat(v: &[Vec3]) -> impl Iterator<Item = f64> + '_ {
    v.iter().flat_map(|x| [x.x, x.y, x.z])
}

fn index(x: f64) -> Option<usize> {
    (x >= 0. && x.fract() == 0. && x < MAX_ITEMS as f64).then_some(x as usize)
}

fn run<const N: usize>(
    mode: NodeDirections,
    nn: usize,
    ne: usize,
    nm: usize,
    v: &[f64],
) -> Option<Vec<f64>> {
    let cable = N == 2;
    let normals_len = if cable { 3 * ne } else { 0 };
    let size = 1 + N * ne + normals_len + 4 * nm + 12 * nn + 3 * nm;
    if v.len() != size {
        return None;
    }
    let mass = v[0];
    let mut at = 1;
    let mut elements = Vec::with_capacity(ne);
    for e in 0..ne {
        let mut nodes = [0; N];
        for (k, n) in nodes.iter_mut().enumerate() {
            *n = index(v[at + N * e + k])?;
        }
        elements.push(nodes);
    }
    at += N * ne;
    let mut normals: Vec<Vec3> = (0..normals_len / 3).map(|e| v3(&v[at + 3 * e..])).collect();
    at += normals_len;
    let mut markers = Vec::with_capacity(nm);
    for m in 0..nm {
        let r = &v[at + 4 * m..at + 4 * m + 4];
        markers.push(MeshMarker {
            element: index(r[0])?,
            coords: v3(&r[1..]),
        });
    }
    at += 4 * nm;
    let node = |k: usize| -> Vec<Vec3> { (0..nn).map(|i| v3(&v[at + 12 * i + k..])).collect() };
    let (pos, vel, acc, exact) = (node(0), node(3), node(6), node(9));
    at += 12 * nn;
    let derivatives: Vec<Vec3> = (0..nm).map(|m| v3(&v[at + 3 * m..])).collect();
    let coords: Vec<Vec3> = markers.iter().map(|m| m.coords).collect();

    let (dirs, states) = if cable {
        let segments: Vec<[usize; 2]> = elements.iter().map(|e| [e[0], e[1]]).collect();
        // Only AVERAGE needs the averages: a node without one (opposite segments) rejects that mode.
        let dirs = match (fea::node_directions_1d(&pos, &segments), mode) {
            (Some(dirs), _) => dirs,
            (None, NodeDirections::Average) => return None,
            (None, _) => vec![Vec3::ZERO; nn],
        };
        let used = match mode {
            NodeDirections::None => None,
            NodeDirections::Average => Some(&dirs[..]),
            NodeDirections::Exact => Some(&exact[..]),
        };
        if !fea::update_segment_normals(&pos, &segments, &mut normals) {
            return None;
        }
        let nodes = NodeStates {
            positions: &pos,
            velocities: &vel,
            directions: used,
        };
        let states = fea::cable_marker_states(nodes, &segments, &normals, &markers)?;
        (dirs, states)
    } else {
        let triangles: Vec<[usize; 3]> = elements.iter().map(|e| [e[0], e[1], e[2 % N]]).collect();
        let dirs = fea::node_directions_2d(&pos, &triangles)?;
        let nodes = NodeStates {
            positions: &pos,
            velocities: &vel,
            directions: None,
        };
        (dirs, fea::shell_marker_states(nodes, &triangles, &markers)?)
    };
    let accelerations = fea::marker_accelerations::<N>(&acc, &elements, &markers)?;
    let map = ForceMap::<N>::new(nn, &elements, &markers)?;
    let explicit = map.node_forces(&derivatives, &coords, mass, false)?;
    let implicit = map.node_forces(&derivatives, &coords, mass, true)?;
    let size = 3 * dirs.len()
        + 3 * normals.len()
        + 9 * nm
        + 6 * nn
        + map.offsets().len()
        + map.contributions().len();
    let mut out = Vec::new();
    out.try_reserve_exact(size).ok()?;
    out.extend(flat(&dirs));
    out.extend(flat(&normals));
    out.extend(
        states
            .iter()
            .flat_map(|(p, v)| [p.x, p.y, p.z, v.x, v.y, v.z]),
    );
    out.extend(flat(&accelerations));
    out.extend(flat(&explicit));
    out.extend(flat(&implicit));
    out.extend(map.offsets().iter().map(|&x| f64::from(x)));
    out.extend(map.contributions().iter().map(|&x| f64::from(x)));
    Some(out)
}

/// One step of the FEA markers of a cable (`nodes_per_element` 2) or shell (3) mesh with `nn`
/// nodes, `ne` elements and `nm` markers (each at most `fea::MAX_ITEMS`), node directions `mode`
/// (0 NONE, 1 AVERAGE, 2 EXACT; the shell kernels use none). Input block: the marker mass (kg),
/// the element node indices, for a cable the segment reference normals (3 per segment), the
/// markers (element, three coordinates), the nodes (position m, velocity m/s, acceleration m/s²,
/// EXACT direction), the marker rates `derivVelRhoD` (m/s², 3 each). Result: the node directions
/// of `CalcNodeDirections1D`/`2D` (zeros when a node has none and the mode is not AVERAGE), for a cable the updated normals, the marker positions and
/// velocities (6 each), the marker accelerations, the node forces of an explicit step and of the
/// implicit step (N), the node offsets and contributions of `SetMeshForceMap`. Returns the number
/// of result values, or 0 for rejected input.
#[no_mangle]
pub extern "C" fn sph_fea_markers(
    nodes_per_element: u32,
    mode: u32,
    nn: usize,
    ne: usize,
    nm: usize,
) -> usize {
    let mode = match mode {
        0 => NodeDirections::None,
        1 => NodeDirections::Average,
        2 => NodeDirections::Exact,
        _ => return 0,
    };
    if nn > MAX_ITEMS || ne > MAX_ITEMS || nm > MAX_ITEMS {
        return 0;
    }
    let out = DATA.with_borrow(|v| match nodes_per_element {
        2 => run::<2>(mode, nn, ne, nm, v),
        3 => run::<3>(mode, nn, ne, nm, v),
        _ => None,
    });
    out.map_or(0, publish)
}

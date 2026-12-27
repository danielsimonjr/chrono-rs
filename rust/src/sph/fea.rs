//! The BCE markers of FEA meshes in the SPH step of Chrono::FSI (SphBceManager.cu): cable
//! segments (1-D meshes, two nodes per element) and shell triangles (2-D meshes, three nodes per
//! element) carry markers whose element coordinates were set by `CreateFeaMesh1DBce` and
//! `CreateFeaMesh2DBce` ([crate::bce::cable], [crate::bce::shell]). Each step the device kernels
//!
//! - combine element directions into node directions (`CalcNodeDir1D_D`, `CalcNodeDir2D_D` and
//!   `CombineNodeDirections`): the normalized sum of the unit segment directions of a cable node,
//!   the average of the unnormalized triangle normals of a shell node (`NODAL_DIR_METHOD` 1);
//! - carry the segment reference normals over to the current segments (`UpdateSegmentNormals1D_D`);
//! - place the markers and give them the interpolated node velocities
//!   (`UpdateMeshMarker1DState_D`, `UpdateMeshMarker2DState_D` and their `Unsorted` twins of the
//!   initial state, which differ only in the array that they write);
//! - give the markers the interpolated node accelerations (`CalcFeaMesh1DBceAcceleration_D`,
//!   `CalcFeaMesh2DBceAcceleration_D`);
//! - spread the marker forces onto the nodes with the same weights (`CalcMeshForces_D` with the
//!   map of `SetMeshForceMap`), summed in the order of the device: one block of 256 threads per
//!   node, each thread summing every 256th contribution, then a tree over the threads.
//!
//! Positions in m, velocities in m/s, accelerations in m/s², forces in N. Every function checks
//! its indices and values and returns `None` without writing for invalid input. The arithmetic
//! follows the device code (SphCustomMath.cuh) operation by operation: a vector divided by a
//! length divides each component, where the host generators of [crate::bce] multiply by the
//! reciprocal.
use crate::math::Vec3;
use crate::mbs_yaml::fsi::NodeDirections;

/// Threads per block of `CalcMeshForces_D` (`block_size` of `CalcFeaMesh1DForces` and
/// `CalcFeaMesh2DForces`); the node forces are summed in its tree order.
pub const BLOCK_SIZE: usize = 256;

/// Largest number of nodes, elements or markers that one call accepts.
pub const MAX_ITEMS: usize = if cfg!(target_arch = "wasm32") {
    1 << 17
} else {
    1 << 24
};

fn dot(a: Vec3, b: Vec3) -> f64 {
    a.x * b.x + a.y * b.y + a.z * b.z
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

fn div(v: Vec3, s: f64) -> Vec3 {
    Vec3::new(v.x / s, v.y / s, v.z / s)
}

/// `get_normalized`: `v * (1 / sqrt(v . v))`; None for a zero or non-finite vector (the device
/// returns NaN).
pub(super) fn normalized(v: Vec3) -> Option<Vec3> {
    let inv = 1. / dot(v, v).sqrt();
    let u = v * inv;
    u.is_finite().then_some(u)
}

/// `get_orthogonal_axes` of SphCustomMath.cuh.
fn orthogonal_axes(x: Vec3) -> Option<(Vec3, Vec3)> {
    let tmp = if x.y > 0.9 || x.y < -0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    let z = normalized(cross(x, tmp))?;
    Some((cross(z, x), z))
}

/// `get_projected_axes` of SphCustomMath.cuh: Y along the part of `n` normal to the unit vector
/// `x` (divided by its length), Z = X x Y; [orthogonal_axes] when that part is shorter than 1e-3.
fn projected_axes(x: Vec3, n: Vec3) -> Option<(Vec3, Vec3)> {
    let n_perp = n - x * dot(n, x);
    let len = dot(n_perp, n_perp).sqrt();
    if len < 1e-3 {
        return orthogonal_axes(x);
    }
    let y = div(n_perp, len);
    Some((y, cross(x, y)))
}

/// The marker of an FEA mesh: its element (segment or triangle index) and its element coordinates
/// (`flex1D_BCEcoords` / `flex2D_BCEcoords`): segment parameter and cross-section offsets (m), or
/// the first two barycentric coordinates and the offset along the normal (m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshMarker {
    pub element: usize,
    pub coords: Vec3,
}

impl From<crate::bce::FlexMarker> for MeshMarker {
    fn from(m: crate::bce::FlexMarker) -> Self {
        Self {
            element: m.element,
            coords: m.coords,
        }
    }
}

pub(super) fn valid_elements<const N: usize>(nodes: usize, elements: &[[usize; N]]) -> bool {
    nodes <= MAX_ITEMS
        && elements.len() <= MAX_ITEMS
        && elements.iter().all(|e| e.iter().all(|&i| i < nodes))
}

fn valid_markers(elements: usize, markers: &[MeshMarker]) -> bool {
    markers.len() <= MAX_ITEMS
        && markers
            .iter()
            .all(|m| m.element < elements && m.coords.is_finite())
}

pub(super) fn finite(v: &[Vec3]) -> bool {
    v.iter().all(|x| x.is_finite())
}

/// `CalcNodeDirections1D`: the normalized sum of the unit directions `P1 - P0` of the segments
/// at each node (`CalcNodeDir1D_D`, `CombineNodeDirections` with `normalize`); zero for a node of
/// no segment. The sum runs in segment order, as `thrust::sort_by_key` keeps it per node here
/// (the two entries of a segment carry the same direction). None for a degenerate segment, a node
/// whose directions cancel or an index out of range.
pub fn node_directions_1d(nodes: &[Vec3], segments: &[[usize; 2]]) -> Option<Vec<Vec3>> {
    if !valid_elements(nodes.len(), segments) || !finite(nodes) {
        return None;
    }
    let mut sum = vec![Vec3::ZERO; nodes.len()];
    let mut used = vec![false; nodes.len()];
    for s in segments {
        let d = normalized(nodes[s[1]] - nodes[s[0]])?;
        for &i in s {
            sum[i] += d;
            used[i] = true;
        }
    }
    let mut out = vec![Vec3::ZERO; nodes.len()];
    for i in 0..nodes.len() {
        if used[i] {
            out[i] = normalized(sum[i])?;
        }
    }
    Some(out)
}

/// `CalcNodeDirections2D`: the average of the normals `(P1 - P0) x (P2 - P0)` of the triangles at
/// each node, not normalized (`CalcNodeDir2D_D`, `CombineNodeDirections` without `normalize`,
/// `NODAL_DIR_METHOD` 1); zero for a node of no triangle. The sum runs in triangle order. None
/// for an index out of range or a non-finite node.
pub fn node_directions_2d(nodes: &[Vec3], triangles: &[[usize; 3]]) -> Option<Vec<Vec3>> {
    if !valid_elements(nodes.len(), triangles) || !finite(nodes) {
        return None;
    }
    let mut sum = vec![Vec3::ZERO; nodes.len()];
    let mut count = vec![0u32; nodes.len()];
    for t in triangles {
        let [p0, p1, p2] = t.map(|i| nodes[i]);
        let d = cross(p1 - p0, p2 - p0);
        for &i in t {
            sum[i] += d;
            count[i] += 1;
        }
    }
    let out: Vec<Vec3> = (0..nodes.len())
        .map(|i| {
            if count[i] == 0 {
                Vec3::ZERO
            } else {
                div(sum[i], f64::from(count[i]))
            }
        })
        .collect();
    finite(&out).then_some(out)
}

/// `GetSegmentNormal` for each segment (`flex1D_Normals` of `AddFeaMesh1DBce`): the initial reference
/// normal, the Y axis of `get_orthogonal_axes` for its direction. None for a degenerate segment or invalid
/// input.
pub fn segment_normals(nodes: &[Vec3], segments: &[[usize; 2]]) -> Option<Vec<Vec3>> {
    if !valid_elements(nodes.len(), segments) || !finite(nodes) {
        return None;
    }
    let normal = |s: &[usize; 2]| Some(orthogonal_axes(normalized(nodes[s[1]] - nodes[s[0]])?)?.0);
    segments.iter().map(normal).collect()
}

/// `UpdateSegmentNormals1D_D`: each segment reference normal becomes the Y axis of the projected
/// axes (`get_projected_axes`) of the current unit segment direction. Idempotent for unchanged
/// nodes.
/// Returns false (normals unchanged) for a degenerate segment or invalid input.
pub fn update_segment_normals(
    nodes: &[Vec3],
    segments: &[[usize; 2]],
    normals: &mut [Vec3],
) -> bool {
    if normals.len() != segments.len()
        || !valid_elements(nodes.len(), segments)
        || !finite(nodes)
        || !finite(normals)
    {
        return false;
    }
    let mut out = Vec::with_capacity(segments.len());
    for (s, &n) in segments.iter().zip(normals.iter()) {
        let Some(x) = normalized(nodes[s[1]] - nodes[s[0]]) else {
            return false;
        };
        let Some((y, _)) = projected_axes(x, n) else {
            return false;
        };
        out.push(y);
    }
    normals.copy_from_slice(&out);
    true
}

/// The node states of a mesh: positions (m), velocities (m/s) and, for `EXACT` or `AVERAGE`
/// node directions, the directions (`fsiMesh1DState->dir`).
#[derive(Clone, Copy, Debug)]
pub struct NodeStates<'a> {
    pub positions: &'a [Vec3],
    pub velocities: &'a [Vec3],
    pub directions: Option<&'a [Vec3]>,
}

impl NodeStates<'_> {
    fn valid(&self) -> bool {
        let n = self.positions.len();
        self.velocities.len() == n
            && self.directions.is_none_or(|d| d.len() == n && finite(d))
            && finite(self.positions)
            && finite(self.velocities)
    }
}

/// `UpdateMeshMarker1DState_D`: position and velocity of each cable marker. With node directions
/// the center line is the cubic Hermite curve whose tangents are the node directions times the
/// segment length, else the straight segment; the cross-section axes are the projected axes of the
/// unit center-line derivative and the segment reference normal; the velocity interpolates the
/// node velocities linearly. Call [update_segment_normals] first, as the device does. None for
/// invalid input or a degenerate center line.
pub fn cable_marker_states(
    nodes: NodeStates,
    segments: &[[usize; 2]],
    normals: &[Vec3],
    markers: &[MeshMarker],
) -> Option<Vec<(Vec3, Vec3)>> {
    if !nodes.valid()
        || !valid_elements(nodes.positions.len(), segments)
        || normals.len() != segments.len()
        || !finite(normals)
        || !valid_markers(segments.len(), markers)
    {
        return None;
    }
    let (pos, vel) = (nodes.positions, nodes.velocities);
    let mut out = Vec::with_capacity(markers.len());
    for m in markers {
        let [i0, i1] = segments[m.element];
        let (p0, p1, v0, v1) = (pos[i0], pos[i1], vel[i0], vel[i1]);
        let (t, y_val, z_val) = (m.coords.x, m.coords.y, m.coords.z);
        let (mut p, d) = match nodes.directions {
            Some(dirs) => {
                let len = dot(p1 - p0, p1 - p0).sqrt();
                let (t0, t1) = (dirs[i0] * len, dirs[i1] * len);
                let t2 = t * t;
                let t3 = t2 * t;
                let a0 = 2. * t3 - 3. * t2 + 1.;
                let a1 = -2. * t3 + 3. * t2;
                let b0 = t3 - 2. * t2 + t;
                let b1 = t3 - t2;
                let a0d = 6. * t2 - 6. * t;
                let a1d = -6. * t2 + 6. * t;
                let b0d = 3. * t2 - 4. * t + 1.;
                let b1d = 3. * t2 - 2. * t;
                (
                    p0 * a0 + p1 * a1 + t0 * b0 + t1 * b1,
                    p0 * a0d + p1 * a1d + t0 * b0d + t1 * b1d,
                )
            }
            None => (p0 * (1. - t) + p1 * t, p1 - p0),
        };
        let x = normalized(d)?;
        let (y_dir, z_dir) = projected_axes(x, normals[m.element])?;
        p += y_dir * y_val + z_dir * z_val;
        out.push((p, v0 * (1. - t) + v1 * t));
    }
    Some(out)
}

/// `UpdateMeshMarker2DState_D`: position and velocity of each shell marker, the barycentric
/// interpolation of the node positions plus the offset along the unit normal
/// `(P1 - P0) x (P2 - P1)`, and of the node velocities. The node directions are not used (the
/// device kernel leaves them out). None for invalid input or a degenerate triangle.
pub fn shell_marker_states(
    nodes: NodeStates,
    triangles: &[[usize; 3]],
    markers: &[MeshMarker],
) -> Option<Vec<(Vec3, Vec3)>> {
    if !nodes.valid()
        || !valid_elements(nodes.positions.len(), triangles)
        || !valid_markers(triangles.len(), markers)
    {
        return None;
    }
    let (pos, vel) = (nodes.positions, nodes.velocities);
    let mut out = Vec::with_capacity(markers.len());
    for m in markers {
        let [p0, p1, p2] = triangles[m.element].map(|i| pos[i]);
        let [v0, v1, v2] = triangles[m.element].map(|i| vel[i]);
        let (l0, l1) = (m.coords.x, m.coords.y);
        let l2 = 1. - l0 - l1;
        let mut p = p0 * l0 + p1 * l1 + p2 * l2;
        p += normalized(cross(p1 - p0, p2 - p1))? * m.coords.z;
        out.push((p, v0 * l0 + v1 * l1 + v2 * l2));
    }
    Some(out)
}

/// The node weights of a marker: `1 - t, t` on a segment, `lambda0, lambda1, 1 - lambda0 -
/// lambda1` on a triangle.
pub(super) fn weights<const N: usize>(c: Vec3) -> [f64; N] {
    let mut w = [0.; N];
    if N == 2 {
        w[0] = 1. - c.x;
        w[1] = c.x;
    } else {
        w[0] = c.x;
        w[1] = c.y;
        w[2] = 1. - c.x - c.y;
    }
    w
}

/// `CalcFeaMesh1DBceAcceleration_D` (N = 2) and `CalcFeaMesh2DBceAcceleration_D` (N = 3): the
/// acceleration of each marker, the node accelerations interpolated with the weights of its
/// element (`A0 (1 - t) + A1 t`, `A0 lambda0 + A1 lambda1 + A2 lambda2`).
pub fn marker_accelerations<const N: usize>(
    accelerations: &[Vec3],
    elements: &[[usize; N]],
    markers: &[MeshMarker],
) -> Option<Vec<Vec3>> {
    if !(N == 2 || N == 3)
        || !valid_elements(accelerations.len(), elements)
        || !finite(accelerations)
        || !valid_markers(elements.len(), markers)
    {
        return None;
    }
    let out = markers
        .iter()
        .map(|m| {
            let w = weights::<N>(m.coords);
            let e = elements[m.element];
            let mut a = accelerations[e[0]] * w[0];
            for k in 1..N {
                a += accelerations[e[k]] * w[k];
            }
            a
        })
        .collect();
    Some(out)
}

/// The node-to-marker map of `SetMeshForceMap`: for each node, the contributions
/// `N marker + local node` of the markers on its elements, in marker order.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ForceMap<const N: usize> {
    offsets: Vec<u32>,
    contributions: Vec<u32>,
}

impl<const N: usize> ForceMap<N> {
    /// `SetMeshForceMap` for `num_nodes` nodes, the element node indices and the marker elements.
    /// None for an index out of range or more than [MAX_ITEMS] nodes, elements or markers (the map
    /// holds `N` contributions per marker).
    pub fn new(num_nodes: usize, elements: &[[usize; N]], markers: &[MeshMarker]) -> Option<Self> {
        if !(N == 2 || N == 3)
            || !valid_elements(num_nodes, elements)
            || !valid_markers(elements.len(), markers)
        {
            return None;
        }
        let mut offsets = vec![0u32; num_nodes + 1];
        let nodes: Vec<usize> = markers.iter().flat_map(|m| elements[m.element]).collect();
        for &node in &nodes {
            offsets[node + 1] += 1;
        }
        for node in 0..num_nodes {
            offsets[node + 1] += offsets[node];
        }
        let mut cursor = offsets.clone();
        let mut contributions = vec![0u32; nodes.len()];
        for (i, &node) in nodes.iter().enumerate() {
            contributions[cursor[node] as usize] = i as u32;
            cursor[node] += 1;
        }
        Some(Self {
            offsets,
            contributions,
        })
    }

    /// `node_offsets` (one more than the nodes) and `contributions`.
    pub fn offsets(&self) -> &[u32] {
        &self.offsets
    }

    pub fn contributions(&self) -> &[u32] {
        &self.contributions
    }

    /// `CalcMeshForces_D`: the force on each node, the sum of `marker_force * weight` over its
    /// contributions, where the marker force is `derivatives[marker] * marker_mass` (kg m/s² per
    /// kg times kg), or `derivatives[marker]` itself after the implicit step (whose rates already
    /// carry the mass). The sum follows the device order: thread `k` of the node's block sums the
    /// contributions `k, k + 256, ...`, then the threads add in a tree of strides 128, 64, ..., 1.
    /// `derivatives` and `coords` are indexed by the marker of the mesh (in the original order).
    pub fn node_forces(
        &self,
        derivatives: &[Vec3],
        coords: &[Vec3],
        marker_mass: f64,
        implicit: bool,
    ) -> Option<Vec<Vec3>> {
        let markers = self.contributions.len() / N;
        if derivatives.len() != markers
            || coords.len() != markers
            || !finite(derivatives)
            || !finite(coords)
            || !marker_mass.is_finite()
        {
            return None;
        }
        let num_nodes = self.offsets.len() - 1;
        let mut out = vec![Vec3::ZERO; num_nodes];
        let mut shared = [Vec3::ZERO; BLOCK_SIZE];
        for (node, f) in out.iter_mut().enumerate() {
            let (start, end) = (self.offsets[node] as usize, self.offsets[node + 1] as usize);
            for (k, s) in shared.iter_mut().enumerate() {
                let mut force = Vec3::ZERO;
                for &c in self.contributions[start..end]
                    .iter()
                    .skip(k)
                    .step_by(BLOCK_SIZE)
                {
                    let (marker, local) = (c as usize / N, c as usize % N);
                    let weight = weights::<N>(coords[marker])[local];
                    let mut marker_force = derivatives[marker];
                    if !implicit {
                        marker_force *= marker_mass;
                    }
                    force += marker_force * weight;
                }
                *s = force;
            }
            let mut stride = BLOCK_SIZE / 2;
            while stride > 0 {
                for k in 0..stride {
                    let t = shared[k] + shared[k + stride];
                    shared[k] = t;
                }
                stride /= 2;
            }
            *f = shared[0];
        }
        Some(out)
    }
}

/// The node directions of a mesh for [NodeStates] under `NodeDirections`: none for `NONE`, the
/// given directions for `EXACT`, [node_directions_1d] of the current nodes for `AVERAGE`.
pub fn cable_directions(
    mode: NodeDirections,
    nodes: &[Vec3],
    segments: &[[usize; 2]],
    exact: &[Vec3],
) -> Option<Option<Vec<Vec3>>> {
    match mode {
        NodeDirections::None => Some(None),
        NodeDirections::Exact => {
            (exact.len() == nodes.len() && finite(exact)).then(|| Some(exact.to_vec()))
        }
        NodeDirections::Average => node_directions_1d(nodes, segments).map(Some),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A straight cable of two segments along X: node directions X, the markers on the center
    /// line with their offsets along the projected axes, and linear velocities; the bent cable
    /// takes the normalized sum at its middle node.
    #[test]
    fn a_cable_places_its_markers_on_the_projected_axes() {
        let nodes = [Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(2., 0., 0.)];
        let segments = [[0, 1], [1, 2]];
        let dirs = node_directions_1d(&nodes, &segments).unwrap();
        assert!(dirs.iter().all(|d| *d == Vec3::X));
        let mut normals = [Vec3::new(0.3, 1., 0.), Vec3::new(0., 1., 0.)];
        assert!(update_segment_normals(&nodes, &segments, &mut normals));
        assert_eq!(normals, [Vec3::Y, Vec3::Y]);
        let vel = [Vec3::ZERO, Vec3::new(0., 0., 2.), Vec3::ZERO];
        let markers = [MeshMarker {
            element: 1,
            coords: Vec3::new(0.25, 0.1, -0.2),
        }];
        for d in [None, Some(&dirs[..])] {
            let s = cable_marker_states(
                NodeStates {
                    positions: &nodes,
                    velocities: &vel,
                    directions: d,
                },
                &segments,
                &normals,
                &markers,
            )
            .unwrap();
            assert_eq!(s[0].0, Vec3::new(1.25, 0.1, -0.2));
            assert_eq!(s[0].1, Vec3::new(0., 0., 1.5));
        }
        let bent = [Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::new(1., 1., 0.)];
        let d = node_directions_1d(&bent, &segments).unwrap();
        let h = 0.5f64.sqrt();
        assert!((d[1] - Vec3::new(h, h, 0.)).norm() < 1e-15);
        // Opposite segments cancel at the middle node.
        let back = [Vec3::ZERO, Vec3::new(1., 0., 0.), Vec3::ZERO];
        assert_eq!(node_directions_1d(&back, &segments), None);
        assert_eq!(node_directions_1d(&nodes, &[[0, 3]]), None);
    }

    /// The force map spreads a marker force with the weights of its element: the node forces sum to
    /// the marker forces times the mass; the implicit step takes the rates as forces.
    #[test]
    fn the_node_forces_keep_the_resultant() {
        let tri = [[0, 1, 2]];
        let markers: Vec<MeshMarker> = (0..600)
            .map(|k| MeshMarker {
                element: 0,
                coords: Vec3::new(0.2 + 0.0005 * k as f64, 0.3, 0.),
            })
            .collect();
        let map = ForceMap::<3>::new(3, &tri, &markers).unwrap();
        assert_eq!(map.offsets(), &[0, 600, 1200, 1800]);
        let coords: Vec<Vec3> = markers.iter().map(|m| m.coords).collect();
        let der: Vec<Vec3> = (0..600)
            .map(|k| Vec3::new(1., -2., 0.5 * k as f64))
            .collect();
        let f = map.node_forces(&der, &coords, 0.5, false).unwrap();
        let total = f.iter().fold(Vec3::ZERO, |a, &b| a + b);
        let expect = der.iter().fold(Vec3::ZERO, |a, &b| a + b) * 0.5;
        assert!((total - expect).norm() < 1e-9 * expect.norm());
        let g = map.node_forces(&der, &coords, 0.5, true).unwrap();
        assert!((g[0] * 0.5 - f[0]).norm() < 1e-9 * f[0].norm());
        assert_eq!(map.node_forces(&der[1..], &coords[1..], 0.5, false), None);
        assert_eq!(ForceMap::<3>::new(2, &tri, &markers), None);
    }

    #[test]
    fn rejected_normals_stay_unchanged() {
        let nodes = [Vec3::ZERO, Vec3::ZERO];
        let mut normals = [Vec3::Y];
        assert!(!update_segment_normals(&nodes, &[[0, 1]], &mut normals));
        assert_eq!(normals, [Vec3::Y]);
    }
}

//! `CreateMesh`, `CreateMeshANCF4`, `CreateMeshANCF8` and `GetConnectedNodes`
//! of the FEA tires, and the lugs of `ReissnerTire` with `AttachNodeToShell`.

use super::{Error, Geometry, Layer, LayerMaterial, Section, Shell, TireSpec, WheelFrame};
use crate::cubic_spline::CubicSpline;
use crate::math::{Quat, Vec3};
use crate::mbd_matrix::Matrix33;
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Kind of a mesh node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeKind {
    /// `ChNodeFEAxyzD`: position and slope (6 coordinates).
    Slope,
    /// `ChNodeFEAxyzDD`: position, slope and curvature (9 coordinates).
    SlopeCurvature,
    /// `ChNodeFEAxyzrot`: position and rotation (6 velocity coordinates).
    Frame,
    /// `ChNodeFEAxyz`: position (3 coordinates), the lug nodes.
    Point,
}

impl NodeKind {
    /// Number of velocity-level coordinates of the node.
    pub fn coordinates(self) -> usize {
        match self {
            Self::Slope | Self::Frame => 6,
            Self::SlopeCurvature => 9,
            Self::Point => 3,
        }
    }
}

/// A node with its state. Fields that the kind does not use are zero (or
/// the identity rotation).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TireNode {
    pub kind: NodeKind,
    pub position: Vec3,
    /// Slope vector `D` of the ANCF nodes (unit normal of the profile).
    pub slope: Vec3,
    /// Curvature vector `DD` of the 8-node ANCF nodes.
    pub curvature: Vec3,
    /// Rotation of the Reissner nodes.
    pub rotation: Quat,
    /// Linear velocity, m/s.
    pub velocity: Vec3,
    /// Time derivative of the slope (ANCF), 1/s.
    pub slope_velocity: Vec3,
    /// Time derivative of the curvature (8-node ANCF), 1/(m s).
    pub curvature_velocity: Vec3,
    /// Angular velocity in the node frame (Reissner), rad/s.
    pub angular_velocity: Vec3,
}

impl TireNode {
    fn new(kind: NodeKind, position: Vec3) -> Self {
        Self {
            kind,
            position,
            slope: Vec3::ZERO,
            curvature: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            slope_velocity: Vec3::ZERO,
            curvature_velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        }
    }
}

/// Region of the profile an element belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    Bead,
    Sidewall,
    Tread,
    /// The single section of a toroidal tire.
    Torus,
    /// A `ChElementHexaCorot_8` of a lug.
    Lug,
}

/// An element of the mesh: its nodes in the order of `SetNodes`, its region,
/// the dimensions of `SetDimensions` (ANCF shells, zero otherwise) and its layers.
#[derive(Clone, Debug, PartialEq)]
pub struct TireElement {
    pub nodes: Vec<usize>,
    pub region: Region,
    pub lengths: [f64; 2],
    pub layers: Vec<Layer>,
}

/// A tire mesh as `ChFEATire::Initialize` creates it.
#[derive(Clone, Debug, PartialEq)]
pub struct TireMesh {
    /// FEA display shapes attached to this mesh.
    pub visual_shapes: Vec<std::sync::Arc<crate::assets::record::FeaShape>>,
    pub shell: Shell,
    pub nodes: Vec<TireNode>,
    pub elements: Vec<TireElement>,
    /// Nodes attached to the rim, in the order of `GetConnectedNodes`.
    pub rim_nodes: Vec<usize>,
    /// Lug nodes and the three shell nodes of their `ChLinkNodeFace`.
    pub lug_links: Vec<(usize, [usize; 3])>,
    pub materials: Vec<LayerMaterial>,
    /// Structural damping of the ANCF elements, seconds.
    pub alpha: f64,
    /// `ChContinuumElastic` of the lugs: Young modulus, Poisson ratio,
    /// density and Rayleigh `beta`.
    pub lug_material: Option<[f64; 4]>,
}

impl TireMesh {
    /// Offset of each node in the generalised coordinates and their total number.
    pub fn offsets(&self) -> (Vec<usize>, usize) {
        let mut offsets = Vec::with_capacity(self.nodes.len());
        let mut total = 0;
        for n in &self.nodes {
            offsets.push(total);
            total += n.kind.coordinates();
        }
        (offsets, total)
    }
}

/// Profile point and its first derivatives at parameter `t`.
struct ProfileCurve {
    x: CubicSpline,
    y: CubicSpline,
}

impl ProfileCurve {
    fn at(&self, t: f64) -> Result<([f64; 2], [f64; 2]), Error> {
        let [x, xp, _] = self.x.evaluate(t).ok_or(Error::InvalidProfile)?;
        let [y, yp, _] = self.y.evaluate(t).ok_or(Error::InvalidProfile)?;
        Ok(([x, y], [xp, yp]))
    }
}

/// Section of the element in column `j` of a profile mesh with `width` columns.
fn region(j: usize, width: usize, bead: &Section, sidewall: &Section) -> Region {
    let b1 = bead.divisions;
    let b2 = width - bead.divisions;
    let s1 = b1 + sidewall.divisions;
    let s2 = b2 as isize - sidewall.divisions as isize;
    if j < b1 || j >= b2 {
        Region::Bead
    } else if j < s1 || (j as isize) >= s2 {
        Region::Sidewall
    } else {
        Region::Tread
    }
}

pub(super) fn build(
    spec: &TireSpec,
    frame: &WheelFrame,
    compiled_quirks: bool,
) -> Result<TireMesh, Error> {
    let factor = if spec.shell == Shell::Ancf8 { 2 } else { 1 };
    let (circumference, width) = match &spec.geometry {
        Geometry::Profile {
            divisions_circumference,
            ..
        }
        | Geometry::Toroidal {
            divisions_circumference,
            ..
        } => (*divisions_circumference, spec.divisions_width()),
    };
    let rows = factor * circumference;
    let columns = factor * width + 1;
    let mut nodes = Vec::with_capacity(rows * columns);
    let curve = match &spec.geometry {
        Geometry::Profile { profile, .. } => Some(ProfileCurve {
            x: CubicSpline::new(&profile.t, &profile.x).ok_or(Error::InvalidProfile)?,
            y: CubicSpline::new(&profile.t, &profile.y).ok_or(Error::InvalidProfile)?,
        }),
        Geometry::Toroidal { .. } => None,
    };
    let kind = match spec.shell {
        Shell::Ancf4 => NodeKind::Slope,
        Shell::Ancf8 => NodeKind::SlopeCurvature,
        Shell::Reissner => NodeKind::Frame,
    };
    let dt = 1.0 / (2 * width) as f64;
    for i in 0..rows {
        // CreateMeshANCF8 steps by dphi = 2 pi / (2 n), the others by 2 pi i / n.
        let phi = if factor == 2 {
            i as f64 * (TAU / rows as f64)
        } else {
            (TAU * i as f64) / circumference as f64
        };
        // A one-ulp shift at the first 45-degree meridian can reverse the
        // near-zero spindle cross product in a free Reissner tire's first step.
        let (sin, cos) = if kind == NodeKind::Frame || spec.lugs.is_some() {
            crate::math::turn_sin_cos(phi)
        } else {
            phi.sin_cos()
        };
        for j in 0..columns {
            let mut node;
            match (&spec.geometry, &curve) {
                (Geometry::Profile { .. }, Some(curve)) => {
                    let t = if factor == 2 {
                        j as f64 * dt
                    } else {
                        j as f64 / width as f64
                    };
                    let ([xp, yp], [dxp, dyp]) = curve.at(t)?;
                    let r = spec.rim_radius + xp;
                    let local = Vec3::new(r * cos, yp, r * sin);
                    let nrm = Vec3::new(-sin, 0., cos);
                    let tangent = Vec3::new(cos * dxp, dyp, sin * dxp);
                    let normal = tangent.cross(nrm).normalized();
                    node = TireNode::new(kind, frame.point(local));
                    node.velocity = frame.point_speed(local);
                    if kind == NodeKind::Frame {
                        let m = Matrix33::from_raw_axis(0, tangent, Some(normal))
                            .ok_or(Error::InvalidProfile)?;
                        let [x, y, z] = m.columns();
                        let local_rotation = Quat::from_axes(x, y, z);
                        node.rotation = if compiled_quirks {
                            local_rotation
                        } else {
                            (frame.rotation * local_rotation).normalized()
                        };
                    } else {
                        node.slope = frame.direction(normal);
                    }
                }
                (Geometry::Toroidal { height, .. }, _) => {
                    let theta = -FRAC_PI_2 + (PI * j as f64) / width as f64;
                    let (st, ct) = if kind == NodeKind::Frame {
                        crate::math::turn_sin_cos(theta)
                    } else {
                        theta.sin_cos()
                    };
                    let r = spec.rim_radius + height * ct;
                    let local = Vec3::new(r * cos, height * st, r * sin);
                    let dir = frame.direction(Vec3::new(ct * cos, st, ct * sin));
                    node = TireNode::new(kind, frame.point(local));
                    if kind == NodeKind::Frame {
                        let m = Matrix33::from_raw_axis(0, dir, Some(Vec3::Y))
                            .ok_or(Error::InvalidInput)?;
                        let [x, y, z] = m.columns();
                        node.rotation = Quat::from_axes(x, y, z);
                    } else {
                        node.slope = dir;
                    }
                    // Before #533 the toroidal builders started at rest even on a moving wheel.
                    if !compiled_quirks {
                        node.velocity = frame.point_speed(local);
                        if kind == NodeKind::Frame {
                            node.angular_velocity =
                                node.rotation.rotate_back(frame.angular_velocity);
                        } else {
                            node.slope_velocity = frame.angular_velocity.cross(dir);
                        }
                    }
                }
                _ => return Err(Error::InvalidInput),
            }
            if !node.position.is_finite()
                || !node.slope.is_finite()
                || !node.velocity.is_finite()
                || !node.angular_velocity.is_finite()
                || !node.slope_velocity.is_finite()
            {
                return Err(Error::InvalidProfile);
            }
            nodes.push(node);
        }
    }
    let (bead, sidewall) = match &spec.geometry {
        Geometry::Profile { bead, sidewall, .. } => (Some(bead), Some(sidewall)),
        Geometry::Toroidal { .. } => (None, None),
    };
    let layers_of = |region: Region| -> Vec<Layer> {
        match (&spec.geometry, region) {
            (Geometry::Profile { bead, .. }, Region::Bead) => bead.layers.clone(),
            (Geometry::Profile { sidewall, .. }, Region::Sidewall) => sidewall.layers.clone(),
            (Geometry::Profile { tread, .. }, Region::Tread) => tread.layers.clone(),
            (Geometry::Toroidal { section, .. }, _) => section.layers.clone(),
            _ => Vec::new(),
        }
    };
    let mut elements = Vec::with_capacity(circumference * width);
    let mut rim_nodes = Vec::with_capacity(2 * circumference);
    let length =
        |a: usize, b: usize, nodes: &[TireNode]| (nodes[a].position - nodes[b].position).norm();
    for i in 0..circumference {
        for j in 0..width {
            let region = match (bead, sidewall) {
                (Some(b), Some(s)) => region(j, width, b, s),
                _ => Region::Torus,
            };
            let (ids, lengths) = if factor == 2 {
                let nw = columns;
                let mut ids = [
                    2 * i * nw + 2 * j,
                    2 * i * nw + 2 * j + 2,
                    (2 * i + 2) * nw + 2 * j + 2,
                    (2 * i + 2) * nw + 2 * j,
                    2 * i * nw + 2 * j + 1,
                    (2 * i + 1) * nw + 2 * j + 2,
                    (2 * i + 2) * nw + 2 * j + 1,
                    (2 * i + 1) * nw + 2 * j,
                ];
                if i == circumference - 1 {
                    ids[3] = 2 * j;
                    ids[6] = 2 * j + 1;
                    ids[2] = 2 * j + 2;
                }
                // Rim nodes in the order of CreateMeshANCF8: A and H of the
                // first column, B and F of the last one.
                if j == 0 {
                    rim_nodes.extend([ids[0], ids[7]]);
                } else if j == width - 1 {
                    rim_nodes.extend([ids[1], ids[5]]);
                }
                let lengths = [
                    length(ids[6], ids[4], &nodes),
                    length(ids[5], ids[7], &nodes),
                ];
                (ids.to_vec(), lengths)
            } else {
                let n1 = j + i * columns;
                let n2 = j + 1 + i * columns;
                let (n0, n3) = if i == circumference - 1 {
                    (j, j + 1)
                } else {
                    (j + (i + 1) * columns, j + 1 + (i + 1) * columns)
                };
                let lengths = if spec.shell == Shell::Reissner {
                    [0., 0.]
                } else {
                    [
                        0.5 * (length(n1, n0, &nodes) + length(n3, n2, &nodes)),
                        0.5 * (length(n2, n1, &nodes) + length(n3, n0, &nodes)),
                    ]
                };
                (vec![n0, n1, n2, n3], lengths)
            };
            elements.push(TireElement {
                nodes: ids,
                region,
                lengths,
                layers: layers_of(region),
            });
        }
    }
    if factor == 1 {
        // GetConnectedNodes and CreateMeshANCF4: the first and the last node of every ring.
        for i in 0..circumference {
            rim_nodes.extend([i * columns, i * columns + width]);
        }
    }
    let mut mesh = TireMesh {
        visual_shapes: Vec::new(),
        shell: spec.shell,
        nodes,
        elements,
        rim_nodes,
        lug_links: Vec::new(),
        materials: spec.materials.clone(),
        alpha: spec.alpha,
        lug_material: None,
    };
    if let (Some(lugs), Some(curve)) = (&spec.lugs, &curve) {
        add_lugs(&mut mesh, spec, lugs, curve, frame)?;
    }
    Ok(mesh)
}

/// The four lug nodes at one ribbon point of `ReissnerTire::CreateMesh`.
fn lug_point(
    spec: &TireSpec,
    curve: &ProfileCurve,
    frame: &WheelFrame,
    t: f64,
    alpha: f64,
    height: f64,
) -> Result<TireNode, Error> {
    let ([xp, yp], _) = curve.at(t)?;
    let r = spec.rim_radius + xp + height;
    let (sin, cos) = crate::math::turn_sin_cos(alpha);
    let local = Vec3::new(r * cos, yp, r * sin);
    let mut node = TireNode::new(NodeKind::Point, frame.point(local));
    node.velocity = frame.point_speed(local);
    if !node.position.is_finite() || !node.velocity.is_finite() {
        return Err(Error::InvalidProfile);
    }
    Ok(node)
}

fn add_lugs(
    mesh: &mut TireMesh,
    spec: &TireSpec,
    lugs: &super::Lugs,
    curve: &ProfileCurve,
    frame: &WheelFrame,
) -> Result<(), Error> {
    mesh.lug_material = Some([lugs.young, lugs.poisson, lugs.density, lugs.damping]);
    let shells = mesh.elements.len();
    for p in 0..lugs.copies {
        let phi = (TAU * p as f64) / lugs.copies as f64;
        for ribbon in &lugs.ribbons {
            let mut previous: Option<[usize; 4]> = None;
            for point in ribbon {
                let alpha_a = crate::math::lug_angle(phi, lugs.copies, point.va);
                let alpha_b = crate::math::lug_angle(phi, lugs.copies, point.vb);
                let corners = [
                    lug_point(spec, curve, frame, point.ua, alpha_a, 0.)?,
                    lug_point(spec, curve, frame, point.ub, alpha_b, 0.)?,
                    lug_point(spec, curve, frame, point.ub, alpha_b, point.hb)?,
                    lug_point(spec, curve, frame, point.ua, alpha_a, point.ha)?,
                ];
                let mut ids = [0; 4];
                for (k, node) in corners.into_iter().enumerate() {
                    ids[k] = mesh.nodes.len();
                    mesh.nodes.push(node);
                    // The two nodes on the tread are stitched to the shells.
                    if k < 2 {
                        let link = attach(mesh, shells, node.position);
                        mesh.lug_links.push((ids[k], link));
                    }
                }
                if let Some(prev) = previous {
                    let mut nodes = prev.to_vec();
                    nodes.extend(ids);
                    mesh.elements.push(TireElement {
                        nodes,
                        region: super::Region::Lug,
                        lengths: [0., 0.],
                        layers: Vec::new(),
                    });
                }
                previous = Some(ids);
            }
        }
    }
    Ok(())
}

/// `AttachNodeToShell`: the triangle (A, B, C) or (C, D, A) of the Reissner
/// shells that fits the point best. On an exact tie keep the first triangle in element
/// order, ABC before CDA, as in C++. For shared edges an epsilon tie would reorder real
/// C++ choices. Sample both shells and lugs with the same portable circular arithmetic.
fn attach(mesh: &TireMesh, shells: usize, point: Vec3) -> [usize; 3] {
    let mut best = 1e23;
    let mut nodes = [0; 3];
    for element in &mesh.elements[..shells] {
        let [a, b, c, d] = [0, 1, 2, 3].map(|k| element.nodes[k]);
        for tri in [[a, b, c], [c, d, a]] {
            let mut val = triangle_fit(tri.map(|n| mesh.nodes[n].position), point);
            if !val.is_finite() {
                continue;
            }
            val = val.abs();
            if val < best {
                best = val;
                nodes = tri;
            }
        }
    }
    nodes
}

/// `utils::PointTrianglePlaneDistance` with the penalty of `AttachNodeToShell`
/// for a projection outside the triangle.
fn triangle_fit([a1, a2, a3]: [Vec3; 3], b: Vec3) -> f64 {
    let dx = a2 - a1;
    let dy = a3 - a1;
    let normal = dx.cross(dy);
    let len = normal.norm_squared().sqrt();
    if len < 1e-10 {
        return f64::MAX;
    }
    // ChVector3::operator/(Real) multiplies by the reciprocal; a division
    // flips the choice between two mirror triangles of equal fit.
    let normal = normal * (1. / len);
    let distance = (b - a1).dot(normal);
    let projected = b - normal * distance;
    let [u, v] = crate::geometry::triangle_uv([a1, a2, a3], projected);
    let w = 1. - u - v;
    let inside = u >= 0. && v >= 0. && u + v <= 1.;
    let mut val = distance.abs();
    if !inside {
        val += (-u).max(0.) + (-v).max(0.) + (-w).max(0.);
    }
    val
}

//! Rigid parts of the robot models in `src/chrono_models/robot`.
//!
//! The Turtlebot, Curiosity and Viper parts are `ChBodyAuxRef` bodies whose
//! reference frame is the mesh origin. A part either takes its mass
//! properties from a closed triangle mesh at a density, as the
//! `CalcMassProperties` and `Turtlebot_Part::Initialize` methods do
//! (`RepairDuplicateVertices(1e-9)`, `ComputeMassProperties` and the
//! principal inertia), or it has a fixed mass and diagonal inertia at the
//! reference frame. Units are meters, kilograms and seconds.

use crate::{
    math::{Frame, Quat, Vec3},
    physics::Body,
    surface::{ConnectedAsset, MeshMassProperties},
};

/// Mass properties of one body in world axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartState {
    /// Mass in kg.
    pub mass: f64,
    /// Reference frame, the mesh origin, in the world.
    pub reference: Frame,
    /// Center of mass in the world.
    pub com: Vec3,
    /// Inertia about the center of mass in world axes in kg m^2: xx, yy, zz, xy, xz, yz.
    pub inertia: [f64; 6],
}

/// Mass properties of a mesh at unit density in the mesh axes, as
/// `ChTriangleMeshConnected::CreateFromWavefrontFile(file, false, false)`,
/// `RepairDuplicateVertices(1e-9)` and `ComputeMassProperties(true, ...)`
/// give them. The C++ does not test closure: a mesh that lists every face
/// twice has the mass of two coincident solids. Returns `None` for text that
/// is not a usable OBJ mesh.
pub fn mesh_properties(text: &str) -> Option<MeshMassProperties> {
    ConnectedAsset::from_obj(text, false, false)
        .ok()
        .and_then(|asset| asset.mesh.welded(1e-9))
        .and_then(|welded| welded.mesh.mass_properties_unchecked(true, 1.))
}

/// Body of a mesh part at `density` in kg/m^3 with its reference frame at
/// `reference` in the world.
pub fn mesh_body(props: &MeshMassProperties, density: f64, reference: Frame) -> Option<Body> {
    let j = |a: usize, b: usize| density * props.inertia[a][b];
    let com = reference.transform_point(props.center);
    let mut body = Body::from_local_inertia(
        density * props.mass,
        Frame::new(com, reference.rotation),
        Vec3::new(j(0, 0), j(1, 1), j(2, 2)),
        Vec3::new(j(0, 1), j(0, 2), j(1, 2)),
    )
    .ok()?;
    body.set_reference_to_com(body.frame().inverse() * reference)
        .ok()?;
    Some(body)
}

/// Body with the center of mass at the reference frame and the diagonal
/// inertia `inertia` in kg m^2 in the reference axes, as `SetMass`,
/// `SetInertiaXX` and an identity `SetFrameCOMToRef` give it.
pub fn fixed_body(mass: f64, inertia: Vec3, reference: Frame) -> Option<Body> {
    Body::from_local_inertia(mass, reference, inertia, Vec3::ZERO)
        .ok()
        .and_then(|mut body| {
            body.set_reference_to_com(body.frame().inverse() * reference)
                .ok()?;
            Some(body)
        })
}

/// Body with the center of mass at `com` in the reference frame and the
/// moments `inertia_xx` and products `inertia_xy` (xy, xz, yz) in kg m^2
/// about the center of mass in the reference axes, as `SetMass`,
/// `SetFrameCOMToRef` with an identity rotation, `SetInertiaXX` and
/// `SetInertiaXY` give it on a `ChBodyAuxRef`.
pub fn centroidal_body(
    mass: f64,
    com: Vec3,
    inertia_xx: Vec3,
    inertia_xy: Vec3,
    reference: Frame,
) -> Option<Body> {
    let center = Frame::new(reference.transform_point(com), reference.rotation);
    let mut body = Body::from_local_inertia(mass, center, inertia_xx, inertia_xy).ok()?;
    body.set_reference_to_com(body.frame().inverse() * reference)
        .ok()?;
    Some(body)
}

/// Mass properties of `body` in world axes.
pub fn state(body: &Body) -> PartState {
    let com = body.frame();
    let mut inertia = [0.; 6];
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|e| com.rotation.rotate(e));
    let lambda = [body.inertia.x, body.inertia.y, body.inertia.z];
    for (axis, l) in axes.iter().zip(lambda) {
        let a = [axis.x, axis.y, axis.z];
        for (slot, (i, j)) in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)]
            .into_iter()
            .enumerate()
        {
            inertia[slot] += l * a[i] * a[j];
        }
    }
    PartState {
        mass: body.mass(),
        reference: body.collision_frame(),
        com: com.position,
        inertia,
    }
}

/// Validated base pose: a finite position and a rotation that can be normalized.
pub fn base_pose(position: Vec3, rotation: Quat) -> Option<Frame> {
    (position.is_finite() && rotation.norm().is_normal())
        .then(|| Frame::new(position, rotation.normalized()))
}

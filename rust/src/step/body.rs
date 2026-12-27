//! A rigid body from a STEP shape: `ChBodyEasyCascade` (`src/chrono_cascade/ChBodyEasyCascade.h`).
use super::{find_named, parse, parse_tree, tessellate, Triangulate};
use crate::composite::MassProperties;
use crate::geometry::CollisionMesh;
use crate::math::{Frame, Vec3};
use crate::physics::Body;
use crate::robot::part::centroidal_body;
use crate::surface::TriangleMesh;

/// The body of `ChBodyEasyCascade::Init`: its reference frame is the location of the shape, and the mass properties and
/// the mesh are in that frame.
#[derive(Clone, Debug)]
pub struct StepBody {
    /// Mass (kg), center of mass (m) in the reference frame and inertia (kg m²) about it in the reference axes.
    pub properties: MassProperties,
    /// `GetFrameRefToAbs`.
    pub reference: Frame,
    /// The mesh of the visual shape.
    pub visual: Option<TriangleMesh>,
    /// The mesh of the collision shape (sweep radius 0); collision is enabled with it.
    pub collision: Option<TriangleMesh>,
}

impl StepBody {
    /// The body of the shape at `index` in [parse] order with a uniform `density` (kg/m³). `triangulate` gives the visual
    /// mesh, or none. `collide` makes the collision shape from the same mesh; without a visual mesh it takes the default
    /// tessellation. The C++ then makes no collision shape and says nothing (ChBodyEasyCascade.cpp:109), which is the
    /// result with `compiled_quirks`. None for a density that is not positive, a shape that does not exist, malformed or
    /// unsupported input and the limits of [parse] and [tessellate].
    pub fn new(
        text: &str,
        index: usize,
        density: f64,
        triangulate: Option<&Triangulate>,
        collide: bool,
        compiled_quirks: bool,
    ) -> Option<Self> {
        if !(density.is_finite() && density > 0.) {
            return None;
        }
        let shape = parse(text)?.into_iter().nth(index)?;
        let mesh = |settings: &Triangulate| tessellate(text, index, settings);
        let visual = match triangulate {
            Some(settings) => Some(mesh(settings)?),
            None => None,
        };
        let collision = match &visual {
            _ if !collide => None,
            None if compiled_quirks => None,
            None => Some(mesh(&Triangulate::default())?),
            Some(visual) => Some(visual.clone()),
        };
        Some(Self {
            properties: shape.local_mass_properties(density)?,
            reference: shape.frame,
            visual,
            collision,
        })
    }

    /// The body of the first shape that `ChCascadeDoc::GetNamedShape` finds for `name`. `Some(None)` when there is no
    /// such shape, where the C++ leaves a new body unchanged; None as for [StepBody::new].
    pub fn named(
        text: &str,
        name: &str,
        density: f64,
        triangulate: Option<&Triangulate>,
        collide: bool,
        compiled_quirks: bool,
    ) -> Option<Option<Self>> {
        let found = find_named(&parse_tree(text)?, name, true, compiled_quirks)?;
        let Some(&(index, _)) = found.first() else {
            return Some(None);
        };
        Self::new(text, index, density, triangulate, collide, compiled_quirks).map(Some)
    }

    /// The body for a [crate::physics::System], with the collision mesh.
    pub fn body(&self) -> Option<Body> {
        reference_body(&self.properties, self.reference, self.collision.as_ref())
    }
}

/// The `ChBodyAuxRef` with the mass properties `p` in the axes of `reference` (`SetMass`, `SetFrameCOMToRef`,
/// `SetInertiaXX`, `SetInertiaXY`, `SetFrameRefToAbs`) and a collision mesh with the sweep radius 0. None for values that
/// no body can have and above [CollisionMesh::MAX_ELEMENTS].
pub fn reference_body(
    p: &MassProperties,
    reference: Frame,
    collision: Option<&TriangleMesh>,
) -> Option<Body> {
    let j = p.inertia;
    let mut body = centroidal_body(
        p.mass,
        p.com,
        Vec3::new(j[0][0], j[1][1], j[2][2]),
        Vec3::new(j[0][1], j[0][2], j[1][2]),
        reference,
    )?;
    if let Some(mesh) = collision {
        body.mesh = Some(CollisionMesh::new(mesh.clone())?);
    }
    body.validate().ok()?;
    Some(body)
}

//! Deformable FEA tires of Chrono::Vehicle: `ChDeformableTire`, `ChFEATire`,
//! `ChANCFTire`, `ANCFTire`, `ANCFToroidalTire`, `ChReissnerTire`,
//! `ReissnerTire`, `ReissnerToroidalTire`, and the HMMWV tires
//! `HMMWV_ANCFTire`, `HMMWV_ANCF4LumpedTire` and `HMMWV_ReissnerTire`.
//!
//! A [`TireSpec`] holds what the C++ classes read from their JSON file or
//! their constants: the profile spline (or the torus of the toroidal tires),
//! the bead, sidewall and tread sections with their layers, the layer
//! materials, the structural damping and the default pressure. [`TireSpec::build`]
//! creates the mesh in the frame of a moving wheel as `CreateMesh` does:
//! node positions, slopes (ANCF) or frames (Reissner), node velocities,
//! the shell elements with their dimensions and layers, the lugs of
//! `ReissnerTire`, and the list of nodes that `CreateRimConnections`
//! attaches to the rim. [`analysis`] computes the mass properties of
//! `ChMesh::ComputeMassProperties`, the generalised forces of the
//! `ChLoaderPressure` loads that `CreatePressureLoad` adds, and the internal
//! forces of the shell elements.
//!
//! The wheel axis is the Y axis of the wheel frame. Units: metres, kilograms,
//! seconds, pascals, degrees for the ply angles of the specifications.
//!
//! Chrono defects that are corrected by default (`compiled_quirks` gives the
//! compiled result):
//! - `ReissnerTire.cpp:293-294` and `HMMWV_ReissnerTire.cpp:180-181` build
//!   the node rotation from the tangent and the normal in the wheel frame and
//!   pair it with the position in the absolute frame, although the comment at
//!   `ReissnerTire.cpp:269` states that the nodes are transformed to the
//!   global frame. A rotated wheel then gets node frames that do not follow
//!   the wheel; the default rotates them with the wheel.
//! - `ChMesh::ComputeMassProperties` (`ChMesh.cpp:452`) sums the masses that
//!   the elements lump with `ComputeNodalMass`. `ChElementShellReissner4` and
//!   `ChElementHexaCorot_8` do not override it, so `GetTireMass` of every
//!   Reissner tire is zero and its inertia is the zero matrix, while
//!   `ChDeformableTire.h` documents the tire mass. The default takes the node
//!   masses of the lumped Reissner mass matrix (`ComputeKRMmatricesGlobal`
//!   with `Mfactor = 1`) and the lumped lug masses `V rho / 8` of
//!   `ChElementHexaCorot_8::ComputeKRMmatricesGlobal`.
//! - `ChDampingReissnerRayleigh::ComputeStress` (`ChMaterialShellReissner.cpp:616`)
//!   computes the stiffness matrix of the first layer that uses it and keeps
//!   it, so every other layer of a shared material is damped with the
//!   stiffness of that first layer, while `ChMaterialShellReissner.h:385`
//!   documents damping proportional to the stiffness of the layer. The
//!   default damps each layer with its own stiffness.
//! - `ANCFTire(const rapidjson::Document&)` (`ANCFTire.cpp:41`) leaves
//!   `m_ANCF8` uninitialised, so a document without "8-Node Elements" builds
//!   either element type. The file constructor sets it to false, which this
//!   port uses for both.
//!
//! Both modes build the Reissner toroidal node frame from the transformed
//! normal and the absolute Y axis. The default transports toroidal nodes,
//! slopes and frames with the wheel. Compatibility mode keeps the zero rates
//! and centered mounting of the C++ revision before #406 and #533.
//!
//! [`links`] holds the rest of `ChFEATire::Initialize`: the switches, the
//! contact surface, the rim connections and `ReportTireForce`.
#![allow(clippy::needless_range_loop)]

pub mod analysis;
mod json;
pub mod links;
mod mesh;
pub mod solid;
pub mod solid_loads;
pub mod stepping;
mod visual;

pub use mesh::{NodeKind, Region, TireElement, TireMesh, TireNode};

use crate::math::{Quat, Vec3};
use crate::mbd_matrix::Matrix33;
use crate::physics::contact_material::ContactMaterialSmc;
use crate::shell_ancf;
use crate::shell_reissner::{Elasticity, Material as ReissnerMaterial};

/// Largest number of circumferential divisions.
pub const MAX_DIVISIONS_CIRCUMFERENCE: usize = 512;
/// Largest number of divisions across the width (both halves together).
pub const MAX_DIVISIONS_WIDTH: usize = 256;
/// Largest number of mesh nodes, lug nodes included.
pub const MAX_NODES: usize = 20_000;
/// Largest number of layers of one section.
pub const MAX_LAYERS: usize = 16;
/// Largest number of layer materials.
pub const MAX_MATERIALS: usize = 64;
/// Largest number of profile points.
pub const MAX_PROFILE_POINTS: usize = 4096;
/// Largest number of lug points (copies times points of all ribbons), and
/// of lug ribbons (copies times ribbons, empty ribbons included).
pub const MAX_LUG_POINTS: usize = 4096;
/// Largest number of point-triangle fits of `AttachNodeToShell` (two per lug
/// node on the tread and shell element).
pub const MAX_ATTACH_FITS: usize = 50_000_000;
/// Largest JSON text in bytes.
pub const MAX_JSON_BYTES: usize = 1 << 20;

/// Reasons a tire specification or a mesh is refused. The object is left unchanged.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// A value is not finite, out of range, or a key is missing.
    InvalidInput,
    /// The profile is not a valid spline input.
    InvalidProfile,
    /// A section has no layers or refers to an unknown material.
    InvalidSection,
    /// A layer material is not admissible.
    InvalidMaterial,
    /// A division count or a size is beyond the limits of this module.
    TooLarge,
    /// A shell element refused its geometry.
    Element,
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidInput => "invalid tire input",
            Self::InvalidProfile => "invalid tire profile",
            Self::InvalidSection => "invalid tire section",
            Self::InvalidMaterial => "invalid tire material",
            Self::TooLarge => "tire mesh too large",
            Self::Element => "tire element refused its geometry",
        })
    }
}

impl std::error::Error for Error {}

/// Shell element of the tire.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shell {
    /// `ChElementShellANCF_3423` with `ChNodeFEAxyzD` nodes (`CreateMeshANCF4`).
    Ancf4,
    /// `ChElementShellANCF_3833` with `ChNodeFEAxyzDD` nodes (`CreateMeshANCF8`).
    Ancf8,
    /// `ChElementShellReissner4` with `ChNodeFEAxyzrot` nodes.
    Reissner,
}

/// One layer of a section: thickness in metres, ply angle in degrees and the
/// index of its material in [`TireSpec::materials`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Layer {
    pub thickness: f64,
    pub angle_deg: f64,
    pub material: usize,
}

/// `ChANCFTire::Section`: the number of divisions of one half of the profile
/// and the layers from the inside out.
#[derive(Clone, Debug, PartialEq)]
pub struct Section {
    pub divisions: usize,
    pub layers: Vec<Layer>,
}

/// Material of a layer.
#[derive(Clone, Debug, PartialEq)]
pub enum LayerMaterial {
    /// `ChMaterialShellANCF`.
    Ancf(Box<shell_ancf::Material>),
    /// `ChMaterialShellReissner` with its Rayleigh damping.
    Reissner(Box<ReissnerMaterial>),
}

/// The tire profile: parameter `t` in [0, 1], radial offset `x` from the rim
/// radius and transversal coordinate `y`, in metres.
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    pub t: Vec<f64>,
    pub x: Vec<f64>,
    pub y: Vec<f64>,
}

/// One point of a lug ribbon of `ReissnerTire`: the profile parameters
/// `ua`, `ub`, the circumferential fractions `va`, `vb` of one copy and the
/// heights `ha`, `hb` in metres.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LugPoint {
    pub ua: f64,
    pub ub: f64,
    pub va: f64,
    pub vb: f64,
    pub ha: f64,
    pub hb: f64,
}

/// The lugs of `ReissnerTire`: copies around the tire, ribbons of points and
/// the `ChContinuumElastic` material of their `ChElementHexaCorot_8` elements.
#[derive(Clone, Debug, PartialEq)]
pub struct Lugs {
    pub copies: usize,
    pub ribbons: Vec<Vec<LugPoint>>,
    pub young: f64,
    pub poisson: f64,
    pub density: f64,
    /// Rayleigh damping `beta`, seconds.
    pub damping: f64,
}

/// Mesh geometry: a profile spline (`ANCFTire`, `ReissnerTire`, the HMMWV
/// tires) or a torus (`ANCFToroidalTire`, `ReissnerToroidalTire`).
#[derive(Clone, Debug, PartialEq)]
pub enum Geometry {
    Profile {
        profile: Profile,
        bead: Section,
        sidewall: Section,
        tread: Section,
        divisions_circumference: usize,
    },
    Toroidal {
        /// Radius of the torus cross section, metres.
        height: f64,
        /// The single section of all elements.
        section: Section,
        divisions_circumference: usize,
        divisions_width: usize,
    },
}

/// A deformable tire as the C++ classes describe it.
#[derive(Clone, Debug, PartialEq)]
pub struct TireSpec {
    visual_requests: Vec<std::sync::Arc<crate::assets::record::FeaShape>>,
    pub name: String,
    pub shell: Shell,
    /// `GetRadius`, metres.
    pub tire_radius: f64,
    /// `GetRimRadius`, metres.
    pub rim_radius: f64,
    /// `GetWidth`, metres.
    pub width: f64,
    /// Structural damping coefficient of the ANCF elements, seconds.
    pub alpha: f64,
    /// `GetDefaultPressure`, pascals.
    pub default_pressure: f64,
    pub materials: Vec<LayerMaterial>,
    pub geometry: Geometry,
    pub lugs: Option<Lugs>,
    /// Full SMC coefficients. Use set_contact_material to update the rigid projection too.
    smc: ContactMaterialSmc,
    /// Rigid solver projection retained for callers that set the four coefficients directly.
    pub contact: Option<crate::physics::Material>,
}

/// Frame of the wheel: position, rotation, linear velocity and angular
/// velocity in the absolute frame (`ChFrameMoving` of the spindle).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WheelFrame {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
}

impl Default for WheelFrame {
    fn default() -> Self {
        Self {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
        }
    }
}

impl WheelFrame {
    fn is_valid(&self) -> bool {
        let q = self.rotation;
        let norm2 = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        self.position.is_finite()
            && self.velocity.is_finite()
            && self.angular_velocity.is_finite()
            && q.is_finite()
            && (norm2 - 1.).abs() < 1e-9
    }

    /// The rotation matrix of `ChMatrix33::SetFromQuaternion`, applied as
    /// `ChMatrix33 * ChVector3` does (row by row, in column order).
    fn rotate(&self, v: Vec3) -> Vec3 {
        let [c0, c1, c2] = Matrix33::from_raw_quaternion(self.rotation)
            .map(Matrix33::columns)
            .unwrap_or([Vec3::X, Vec3::Y, Vec3::Z]);
        Vec3::new(
            c0.x * v.x + c1.x * v.y + c2.x * v.z,
            c0.y * v.x + c1.y * v.y + c2.y * v.z,
            c0.z * v.x + c1.z * v.y + c2.z * v.z,
        )
    }

    /// `TransformPointLocalToParent`.
    pub fn point(&self, local: Vec3) -> Vec3 {
        self.position + self.rotate(local)
    }

    /// `TransformDirectionLocalToParent`.
    pub fn direction(&self, local: Vec3) -> Vec3 {
        self.rotate(local)
    }

    /// `PointSpeedLocalToParent`.
    pub fn point_speed(&self, local: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(self.rotate(local))
    }
}

/// `ChTire::GetTireMass` and friends of an initialised tire.
impl TireSpec {
    /// `GetTemplateName` of `ChANCFTire` ("ANCFTire") and `ChReissnerTire`
    /// ("ReissnerTire"); the toroidal classes inherit it.
    pub fn template_name(&self) -> &'static str {
        match self.shell {
            Shell::Ancf4 | Shell::Ancf8 => "ANCFTire",
            Shell::Reissner => "ReissnerTire",
        }
    }

    /// `ChDeformableTire::GetAddedMass` in kg: zero, because the mesh nodes
    /// carry the tire mass and the spindle gets none.
    pub fn added_mass(&self) -> f64 {
        0.
    }

    /// `ChDeformableTire::GetAddedInertia` in kg·m²: zero, as [Self::added_mass].
    pub fn added_inertia(&self) -> Vec3 {
        Vec3::ZERO
    }

    /// Pressure that `ChDeformableTire::Initialize` uses: `pressure` when it
    /// is positive, otherwise the default pressure.
    pub fn effective_pressure(&self, pressure: f64) -> f64 {
        if pressure > 0. {
            pressure
        } else {
            self.default_pressure
        }
    }

    /// Number of divisions across the width.
    pub fn divisions_width(&self) -> usize {
        match &self.geometry {
            Geometry::Profile {
                bead,
                sidewall,
                tread,
                ..
            } => 2 * (bead.divisions + sidewall.divisions + tread.divisions),
            Geometry::Toroidal {
                divisions_width, ..
            } => *divisions_width,
        }
    }

    fn validate(&self) -> Result<(), Error> {
        let positive = |v: f64| v.is_finite() && v > 0.;
        if !positive(self.rim_radius)
            || !self.tire_radius.is_finite()
            || !self.width.is_finite()
            || !self.alpha.is_finite()
            || self.alpha < 0.
            || !self.default_pressure.is_finite()
        {
            return Err(Error::InvalidInput);
        }
        if self.materials.is_empty() || self.materials.len() > MAX_MATERIALS {
            return Err(if self.materials.is_empty() {
                Error::InvalidMaterial
            } else {
                Error::TooLarge
            });
        }
        for m in &self.materials {
            match (self.shell, m) {
                (Shell::Ancf4 | Shell::Ancf8, LayerMaterial::Ancf(_))
                | (Shell::Reissner, LayerMaterial::Reissner(_)) => {}
                _ => return Err(Error::InvalidMaterial),
            }
        }
        let check_section = |s: &Section| -> Result<(), Error> {
            if s.layers.len() > MAX_LAYERS || s.divisions > MAX_DIVISIONS_WIDTH {
                return Err(Error::TooLarge);
            }
            if s.layers.is_empty()
                || s.layers.iter().any(|l| {
                    !positive(l.thickness)
                        || !l.angle_deg.is_finite()
                        || l.material >= self.materials.len()
                })
            {
                return Err(Error::InvalidSection);
            }
            Ok(())
        };
        let (circumference, width, ancf8_halves) = match &self.geometry {
            Geometry::Profile {
                profile,
                bead,
                sidewall,
                tread,
                divisions_circumference,
            } => {
                for s in [bead, sidewall, tread] {
                    check_section(s)?;
                }
                let n = profile.t.len();
                if n > MAX_PROFILE_POINTS {
                    return Err(Error::TooLarge);
                }
                if n < 2 || profile.x.len() != n || profile.y.len() != n {
                    return Err(Error::InvalidProfile);
                }
                (*divisions_circumference, self.divisions_width(), true)
            }
            Geometry::Toroidal {
                height,
                section,
                divisions_circumference,
                divisions_width,
            } => {
                check_section(section)?;
                if !positive(*height) || self.shell == Shell::Ancf8 {
                    return Err(Error::InvalidInput);
                }
                (*divisions_circumference, *divisions_width, false)
            }
        };
        let _ = ancf8_halves;
        if circumference > MAX_DIVISIONS_CIRCUMFERENCE || width > MAX_DIVISIONS_WIDTH {
            return Err(Error::TooLarge);
        }
        // Three circumferential divisions and one across the width are needed
        // for a closed ring of non-degenerate elements.
        if circumference < 3 || width == 0 {
            return Err(Error::InvalidInput);
        }
        let factor = if self.shell == Shell::Ancf8 { 2 } else { 1 };
        let shell_nodes = factor * circumference * (factor * width + 1);
        if shell_nodes > MAX_NODES {
            return Err(Error::TooLarge);
        }
        if let Some(lugs) = &self.lugs {
            if self.shell != Shell::Reissner {
                return Err(Error::InvalidInput);
            }
            let points: usize = lugs.ribbons.iter().map(Vec::len).sum();
            if lugs.copies > MAX_LUG_POINTS
                || points > MAX_LUG_POINTS
                || lugs.copies.saturating_mul(points) > MAX_LUG_POINTS
                || lugs.copies.saturating_mul(lugs.ribbons.len()) > MAX_LUG_POINTS
                || shell_nodes + 4 * lugs.copies * points > MAX_NODES
                || 4 * lugs.copies * points * circumference * width > MAX_ATTACH_FITS
            {
                return Err(Error::TooLarge);
            }
            let finite = lugs.ribbons.iter().flatten().all(|p| {
                [p.ua, p.ub, p.va, p.vb, p.ha, p.hb]
                    .iter()
                    .all(|v| v.is_finite())
            });
            if lugs.copies == 0
                || !finite
                || !positive(lugs.young)
                || !lugs.poisson.is_finite()
                || lugs.poisson <= -1.
                || lugs.poisson >= 0.5
                || !lugs.density.is_finite()
                || lugs.density < 0.
                || !lugs.damping.is_finite()
                || lugs.damping < 0.
            {
                return Err(Error::InvalidInput);
            }
        }
        Ok(())
    }

    /// Create the mesh in the given wheel frame (`CreateMesh`) together with
    /// the rim nodes (`GetConnectedNodes`) and the lug attachments.
    pub fn build(&self, frame: &WheelFrame, compiled_quirks: bool) -> Result<TireMesh, Error> {
        self.validate()?;
        if !frame.is_valid() {
            return Err(Error::InvalidInput);
        }
        mesh::build(self, frame, compiled_quirks)
    }

    /// Read an `ANCFTire` JSON file.
    pub fn from_ancf_json(text: &str) -> Result<Self, Error> {
        json::ancf(text)
    }

    /// Read a `ReissnerTire` JSON file, lugs included.
    pub fn from_reissner_json(text: &str) -> Result<Self, Error> {
        json::reissner(text)
    }

    /// Read an `ANCFTire` or a `ReissnerTire` JSON file by its "Template".
    pub fn from_json(text: &str) -> Result<Self, Error> {
        json::any(text)
    }

    /// `ANCFToroidalTire` with its constructor defaults: rim radius 0.35 m,
    /// height 0.195 m, thickness 0.014 m, 60 x 12 divisions, pressure
    /// 320 kPa, damping 0.15 s, material (500 kg/m³, 90 MPa, 0.3).
    pub fn ancf_toroidal() -> Self {
        let material =
            shell_ancf::Material::isotropic(500., 9.0e7, 0.3).expect("constant isotropic material");
        Self::toroidal(Shell::Ancf4, LayerMaterial::Ancf(Box::new(material)), 0.15)
    }

    /// `ReissnerToroidalTire` with its constructor defaults: as
    /// [`TireSpec::ancf_toroidal`], with the isotropic Reissner material
    /// (90 MPa, 0.3, shear factor 1, torque factor 0.01, density 500) and the
    /// Rayleigh damping 0.015 s.
    pub fn reissner_toroidal() -> Self {
        let elasticity =
            Elasticity::isotropic(9.0e7, 0.3, 1.0, 0.01).expect("constant isotropic elasticity");
        let material =
            ReissnerMaterial::new(500., elasticity, Some(0.015)).expect("constant material");
        Self::toroidal(
            Shell::Reissner,
            LayerMaterial::Reissner(Box::new(material)),
            0.015,
        )
    }

    fn toroidal(shell: Shell, material: LayerMaterial, alpha: f64) -> Self {
        let (rim, height) = (0.35, 0.195);
        Self {
            name: String::new(),
            shell,
            tire_radius: rim + height,
            rim_radius: rim,
            width: 2. * height,
            alpha,
            default_pressure: 320.0e3,
            materials: vec![material],
            geometry: Geometry::Toroidal {
                height,
                section: Section {
                    divisions: 0,
                    layers: vec![Layer {
                        thickness: 0.014,
                        angle_deg: 0.,
                        material: 0,
                    }],
                },
                divisions_circumference: 60,
                divisions_width: 12,
            },
            lugs: None,
            visual_requests: Vec::new(),
            smc: ContactMaterialSmc::default(),
            contact: Some(Self::default_contact()),
        }
    }

    /// The `ChContactMaterialSMC` defaults, which the toroidal tires use as
    /// their contact material until [`TireSpec::contact`] is replaced
    /// (`SetContactMaterial`): friction 0.6, restitution 0.4, `kn` 2e5 N/m and
    /// `gn` 40 N·s/m.
    pub fn default_contact() -> crate::physics::Material {
        projection(ContactMaterialSmc::default())
    }

    /// Contact material used when building the next surface. Direct edits of
    /// the legacy friction coefficient set both static and sliding friction.
    pub fn contact_material(&self) -> Option<ContactMaterialSmc> {
        let c = self.contact?;
        let mut m = self.smc;
        if let Some(mu) = c.friction {
            if mu as f32 != m.friction.static_friction && !m.friction.set_friction(mu as f32) {
                return None;
            }
        }
        if let Some(cr) = c.restitution {
            m.friction.restitution = cr as f32;
        }
        if let Some(kn) = c.stiffness {
            m.kn = kn as f32;
        }
        if let Some(gn) = c.damping {
            m.gn = gn as f32;
        }
        m.valid().then_some(m)
    }

    /// `SetContactMaterial`. Reject invalid coefficients without changing the tire.
    pub fn set_contact_material(&mut self, material: ContactMaterialSmc) -> bool {
        if !material.valid() {
            return false;
        }
        self.smc = material;
        self.contact = Some(projection(material));
        true
    }

    /// Change the parameters of a toroidal tire (`SetRimRadius`,
    /// `SetHeight`, `SetThickness`, `SetDivCircumference`, `SetDivWidth`).
    /// The radius and the width follow as in `GetRadius` and `GetWidth`.
    /// The specification is unchanged when it is not toroidal or a value is invalid.
    pub fn set_toroidal(
        &mut self,
        rim_radius: f64,
        height: f64,
        thickness: f64,
        divisions_circumference: usize,
        divisions_width: usize,
    ) -> Result<(), Error> {
        let mut next = self.clone();
        let Geometry::Toroidal {
            height: h,
            section,
            divisions_circumference: dc,
            divisions_width: dw,
        } = &mut next.geometry
        else {
            return Err(Error::InvalidInput);
        };
        *h = height;
        section
            .layers
            .first_mut()
            .ok_or(Error::InvalidSection)?
            .thickness = thickness;
        *dc = divisions_circumference;
        *dw = divisions_width;
        next.rim_radius = rim_radius;
        next.tire_radius = rim_radius + height;
        next.width = 2. * height;
        next.validate()?;
        *self = next;
        Ok(())
    }

    /// `HMMWV_ANCFTire` with 4-node (`ANCF_4`) or 8-node (`ANCF_8`) elements.
    /// The 8-node mesh halves the division counts, as the C++ class does.
    pub fn hmmwv_ancf(eight_node: bool) -> Self {
        let g = 0.1634e8;
        let ortho = |rho: f64, e: [f64; 3]| {
            LayerMaterial::Ancf(Box::new(
                shell_ancf::Material::orthotropic(rho, e, [0.45; 3], [g; 3])
                    .expect("constant orthotropic material"),
            ))
        };
        let materials = vec![
            ortho(0.1e4, [0.756e10, 0.474e8, 0.474e8]),
            ortho(0.2639e4, [0.18e12, 0.474e8, 0.474e8]),
            ortho(0.11e4, [0.474e8, 0.474e8, 0.474e8]),
        ];
        let half = if eight_node { 2 } else { 1 };
        let (bead, sidewall, tread) = hmmwv_sections(half);
        Self {
            name: String::new(),
            shell: if eight_node {
                Shell::Ancf8
            } else {
                Shell::Ancf4
            },
            tire_radius: 0.4673,
            rim_radius: 0.2683,
            width: 0.254,
            alpha: 0.15,
            default_pressure: 200e3,
            materials,
            geometry: Geometry::Profile {
                profile: hmmwv_profile(),
                bead,
                sidewall,
                tread,
                divisions_circumference: 90 / half,
            },
            lugs: None,
            visual_requests: Vec::new(),
            smc: hmmwv_contact(),
            contact: Some(projection(hmmwv_contact())),
        }
    }

    /// `HMMWV_ANCF4LumpedTire` with the mesh resolution of
    /// `SetMeshResolution` (the constructor uses 40, 1, 2, 2): single-layer
    /// sections with lumped orthotropic materials, pressure 300 kPa.
    pub fn hmmwv_ancf4_lumped(
        divisions_circumference: usize,
        bead: usize,
        sidewall: usize,
        tread: usize,
    ) -> Self {
        let material = |rho: f64, e: [f64; 3], nu: [f64; 3], g: [f64; 3]| {
            LayerMaterial::Ancf(Box::new(
                shell_ancf::Material::orthotropic(rho, e, nu, g)
                    .expect("constant orthotropic material"),
            ))
        };
        let materials = vec![
            material(
                0.108333E+04,
                [0.0569311E+09, 1.2995000E+09, 0.0569311E+09],
                [0.0196939E+00, 0.7415553E+00, 0.4500000E+00],
                [1.6344800E+07, 1.6344800E+07, 1.6344800E+07],
            ),
            material(
                0.10090909E+04,
                [0.0484797E+09, 6.8770364E+09, 0.0484797E+09],
                [0.0031508E+00, 0.4830288E+00, 0.4500000E+00],
                [1.6344800E+07, 1.6344800E+07, 1.6344800E+07],
            ),
            material(
                0.11515900E+04,
                [0.7522762E+09, 1.8424304E+09, 0.0819833E+09],
                [0.0139820E+00, 0.6983265E+00, 0.6514890E+00],
                [5.3971520E+09, 0.0163448E+09, 0.0163448E+09],
            ),
        ];
        let single = |divisions: usize, thickness: f64, material: usize| Section {
            divisions,
            layers: vec![Layer {
                thickness,
                angle_deg: 0.,
                material,
            }],
        };
        Self {
            name: String::new(),
            shell: Shell::Ancf4,
            tire_radius: 0.4673,
            rim_radius: 0.2683,
            width: 0.254,
            alpha: 0.15,
            default_pressure: 300e3,
            materials,
            geometry: Geometry::Profile {
                profile: hmmwv_profile(),
                bead: single(bead, 9e-3, 0),
                sidewall: single(sidewall, 3.1e-3, 1),
                tread: single(tread, 8.1e-3, 2),
                divisions_circumference,
            },
            lugs: None,
            visual_requests: Vec::new(),
            smc: ContactMaterialSmc::default(),
            contact: Some(Self::default_contact()),
        }
    }

    /// `HMMWV_ReissnerTire`: orthotropic Reissner layers with Rayleigh
    /// damping 0.15 s, 90 circumferential divisions, pressure 200 kPa.
    pub fn hmmwv_reissner() -> Self {
        let g = 0.1634e8;
        let ortho = |rho: f64, ex: f64, ey: f64| {
            let e = Elasticity::orthotropic(ex, ey, 0.45, g, g, g, 1.0, 0.1)
                .expect("constant orthotropic elasticity");
            LayerMaterial::Reissner(Box::new(
                ReissnerMaterial::new(rho, e, Some(0.15)).expect("constant material"),
            ))
        };
        let materials = vec![
            ortho(0.1e4, 0.756e10, 0.474e8),
            ortho(0.2639e4, 0.18e12, 0.474e8),
            ortho(0.11e4, 0.474e8, 0.474e8),
        ];
        let (bead, sidewall, tread) = hmmwv_sections(1);
        Self {
            name: String::new(),
            shell: Shell::Reissner,
            tire_radius: 0.4673,
            rim_radius: 0.2683,
            width: 0.254,
            alpha: 0.15,
            default_pressure: 200e3,
            materials,
            geometry: Geometry::Profile {
                profile: hmmwv_profile(),
                bead,
                sidewall,
                tread,
                divisions_circumference: 90,
            },
            lugs: None,
            visual_requests: Vec::new(),
            smc: hmmwv_contact(),
            contact: Some(projection(hmmwv_contact())),
        }
    }

    /// Change the circumferential divisions and the section divisions of a
    /// profile tire, keeping everything else (a smaller mesh of the same tire).
    pub fn set_divisions(
        &mut self,
        circumference: usize,
        bead: usize,
        sidewall: usize,
        tread: usize,
    ) -> Result<(), Error> {
        let mut next = self.clone();
        let Geometry::Profile {
            bead: b,
            sidewall: s,
            tread: t,
            divisions_circumference,
            ..
        } = &mut next.geometry
        else {
            return Err(Error::InvalidInput);
        };
        b.divisions = bead;
        s.divisions = sidewall;
        t.divisions = tread;
        *divisions_circumference = circumference;
        next.validate()?;
        *self = next;
        Ok(())
    }
}

/// The contact material constants of `HMMWV_ANCFTire` and `HMMWV_ReissnerTire`
/// (single precision in C++).
fn hmmwv_contact() -> ContactMaterialSmc {
    let mut m = ContactMaterialSmc {
        young_modulus: 2e6,
        kn: 2e6,
        kt: 1e6,
        gn: 13.,
        gt: 0.,
        ..Default::default()
    };
    m.friction.set_friction(0.9);
    m.friction.restitution = 0.1;
    m
}

fn projection(m: ContactMaterialSmc) -> crate::physics::Material {
    crate::physics::Material {
        friction: Some(m.friction.static_friction.into()),
        restitution: Some(m.friction.restitution.into()),
        stiffness: Some(m.kn.into()),
        damping: Some(m.gn.into()),
    }
}

/// The bead, sidewall and tread sections of the HMMWV tires, with the
/// division counts divided by `half`.
fn hmmwv_sections(half: usize) -> (Section, Section, Section) {
    let section =
        |divisions: usize, thickness: &[f64], angle: &[f64], material: &[usize]| Section {
            divisions: divisions / half,
            layers: (0..thickness.len())
                .map(|k| Layer {
                    thickness: thickness[k],
                    angle_deg: angle[k],
                    material: material[k],
                })
                .collect(),
        };
    (
        section(2, &[0.5e-03, 0.5e-02, 0.5e-03], &[90., 0., 90.], &[0, 2, 0]),
        section(4, &[0.5e-03, 0.1e-03, 0.5e-03], &[90., 0., 90.], &[0, 2, 0]),
        section(
            6,
            &[0.1e-02, 0.3e-03, 0.3e-03, 0.5e-03],
            &[0., -20., 20., 90.],
            &[2, 1, 1, 0],
        ),
    )
}

/// The profile table shared by the three HMMWV tire classes.
fn hmmwv_profile() -> Profile {
    Profile {
        t: HMMWV_PROFILE.iter().map(|p| p[0]).collect(),
        x: HMMWV_PROFILE.iter().map(|p| p[1]).collect(),
        y: HMMWV_PROFILE.iter().map(|p| p[2]).collect(),
    }
}

#[rustfmt::skip]
const HMMWV_PROFILE: [[f64; 3]; 71] = [
    [0.000000E+00, 0.000000E+00, -1.150000E-01], [1.428571E-02, 1.166670E-02, -1.164180E-01],
    [2.857143E-02, 2.333330E-02, -1.192300E-01], [4.285714E-02, 3.500000E-02, -1.230200E-01],
    [5.714286E-02, 4.666670E-02, -1.273710E-01], [7.142857E-02, 5.833330E-02, -1.318700E-01],
    [8.571429E-02, 7.000000E-02, -1.361330E-01], [1.000000E-01, 8.166670E-02, -1.399910E-01],
    [1.142857E-01, 9.333330E-02, -1.433510E-01], [1.285714E-01, 1.050000E-01, -1.461240E-01],
    [1.428571E-01, 1.166670E-01, -1.482160E-01], [1.571429E-01, 1.283330E-01, -1.495390E-01],
    [1.714286E-01, 1.400000E-01, -1.500000E-01], [1.857143E-01, 1.475000E-01, -1.486380E-01],
    [2.000000E-01, 1.550000E-01, -1.457860E-01], [2.142857E-01, 1.625000E-01, -1.419760E-01],
    [2.285714E-01, 1.700000E-01, -1.360000E-01], [2.428571E-01, 1.768970E-01, -1.288420E-01],
    [2.571429E-01, 1.831090E-01, -1.216840E-01], [2.714286E-01, 1.883940E-01, -1.145260E-01],
    [2.857143E-01, 1.925100E-01, -1.073680E-01], [3.000000E-01, 1.953230E-01, -1.002110E-01],
    [3.142857E-01, 1.970380E-01, -9.305260E-02], [3.285714E-01, 1.979260E-01, -8.589470E-02],
    [3.428571E-01, 1.982580E-01, -7.873680E-02], [3.571429E-01, 1.983020E-01, -7.157890E-02],
    [3.714286E-01, 1.983090E-01, -6.442110E-02], [3.857143E-01, 1.983540E-01, -5.726320E-02],
    [4.000000E-01, 1.984290E-01, -5.010530E-02], [4.142857E-01, 1.985240E-01, -4.294740E-02],
    [4.285714E-01, 1.986300E-01, -3.578950E-02], [4.428571E-01, 1.987380E-01, -2.863160E-02],
    [4.571429E-01, 1.988390E-01, -2.147370E-02], [4.714286E-01, 1.989220E-01, -1.431580E-02],
    [4.857143E-01, 1.989790E-01, -7.157890E-03], [5.000000E-01, 1.990000E-01, 0.000000E+00],
    [5.142857E-01, 1.989790E-01, 7.157890E-03], [5.285714E-01, 1.989220E-01, 1.431580E-02],
    [5.428571E-01, 1.988390E-01, 2.147370E-02], [5.571429E-01, 1.987380E-01, 2.863160E-02],
    [5.714286E-01, 1.986300E-01, 3.578950E-02], [5.857143E-01, 1.985240E-01, 4.294740E-02],
    [6.000000E-01, 1.984290E-01, 5.010530E-02], [6.142857E-01, 1.983540E-01, 5.726320E-02],
    [6.285714E-01, 1.983090E-01, 6.442110E-02], [6.428571E-01, 1.983020E-01, 7.157890E-02],
    [6.571429E-01, 1.982580E-01, 7.873680E-02], [6.714286E-01, 1.979260E-01, 8.589470E-02],
    [6.857143E-01, 1.970380E-01, 9.305260E-02], [7.000000E-01, 1.953230E-01, 1.002110E-01],
    [7.142857E-01, 1.925100E-01, 1.073680E-01], [7.285714E-01, 1.883940E-01, 1.145260E-01],
    [7.428571E-01, 1.831090E-01, 1.216840E-01], [7.571429E-01, 1.768970E-01, 1.288420E-01],
    [7.714286E-01, 1.700000E-01, 1.360000E-01], [7.857143E-01, 1.625000E-01, 1.419760E-01],
    [8.000000E-01, 1.550000E-01, 1.457860E-01], [8.142857E-01, 1.475000E-01, 1.486380E-01],
    [8.285714E-01, 1.400000E-01, 1.500000E-01], [8.428571E-01, 1.283330E-01, 1.495390E-01],
    [8.571429E-01, 1.166670E-01, 1.482160E-01], [8.714286E-01, 1.050000E-01, 1.461240E-01],
    [8.857143E-01, 9.333330E-02, 1.433510E-01], [9.000000E-01, 8.166670E-02, 1.399910E-01],
    [9.142857E-01, 7.000000E-02, 1.361330E-01], [9.285714E-01, 5.833330E-02, 1.318700E-01],
    [9.428571E-01, 4.666670E-02, 1.273710E-01], [9.571429E-01, 3.500000E-02, 1.230200E-01],
    [9.714286E-01, 2.333330E-02, 1.192300E-01], [9.857143E-01, 1.166670E-02, 1.164180E-01],
    [1.000000E+00, 0.000000E+00, 1.150000E-01],
];

#[cfg(test)]
mod tests;

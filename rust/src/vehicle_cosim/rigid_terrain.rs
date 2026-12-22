//! `ChVehicleCosimTerrainNodeRigid` with the SMC contact method: a fixed
//! container box `length` x `width` x 0.2 m with its top face at z = 0, and
//! one proxy body per tire (BODY interface) that carries the tire's contact
//! geometry. The proxy follows the spindle state received at each exchange;
//! the terrain node returns the contact force and torque on the proxy from
//! the last integration step (`GetContactForce`, `GetContactTorque`).
//!
//! With "Fix proxies" the C++ container is a 1 kg body welded to a fixed
//! ground and the proxies are fixed bodies. Chrono keeps the velocity of a
//! fixed body for the contact damping, while [System] treats fixed bodies as
//! at rest, so here fixed proxies are free bodies whose state is reset to the
//! received spindle state before every integration step. Smooth contact forces
//! are evaluated at the start of the step, so the force is that of the fixed
//! proxy. Units are SI.

use super::nodes::{substeps, Terrain, TerrainSetup};
use super::{BodyState, CosimError, TerrainForce, GRAVITY};
use crate::geometry::CollisionMesh;
use crate::joints::Joint;
use crate::math::{Frame, Quat, Vec3};
use crate::mbs_yaml::utils::ContactMaterial;
use crate::physics::{
    Body, HertzMaterial, Material, MeshContactMode, Smc, SmcMaterial, SmcModel, System,
};
use crate::surface::TriangleMesh;
use crate::vehicle_json::Object;

/// Largest specification file accepted, in bytes.
pub const MAX_SPEC_BYTES: usize = 1 << 16;

/// Collision margin of Bullet boxes in Chrono (`ChCollisionModel` default), in m.
const BOX_MARGIN: f64 = 0.01;

/// SMC material of the terrain surface (`ChContactMaterialSMC`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TerrainMaterial {
    pub friction: f64,
    pub restitution: f64,
    /// Young modulus in Pa and Poisson ratio.
    pub young: f64,
    pub poisson: f64,
    /// Stiffness (N/m) and damping (N s/m) coefficients.
    pub kn: f64,
    pub gn: f64,
    pub kt: f64,
    pub gt: f64,
}

impl Default for TerrainMaterial {
    /// `ChContactMaterialSMC` defaults.
    fn default() -> Self {
        Self {
            friction: 0.6,
            restitution: 0.4,
            young: 2e5,
            poisson: 0.3,
            kn: 2e5,
            gn: 40.,
            kt: 2e5,
            gt: 20.,
        }
    }
}

/// Tangential displacement model of `ChSystemSMC`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TangentialModel {
    None,
    OneStep,
    MultiStep,
}

/// `ChVehicleCosimTerrainNodeRigid` (SMC).
#[derive(Clone, Debug)]
pub struct RigidTerrain {
    /// Patch length (X) and width (Y), in m.
    pub length: f64,
    pub width: f64,
    pub material: TerrainMaterial,
    pub model: SmcModel,
    pub tangential: TangentialModel,
    pub use_material_properties: bool,
    /// Sweep radius of proxy meshes, in m.
    pub proxy_radius: f64,
    pub fixed_proxies: bool,
    /// Integration step of the terrain system (`SetStepSize`), in s.
    pub step_size: f64,
    /// Reproduce the compiled C++: "PlainCoulomb" in a specification file
    /// selects Hertz (the reader tests "Hertz" twice).
    pub compiled_quirks: bool,
    system: Option<System>,
    proxies: Vec<usize>,
    states: Vec<BodyState>,
    forces: Vec<TerrainForce>,
}

impl Default for RigidTerrain {
    fn default() -> Self {
        Self {
            length: 0.,
            width: 0.,
            material: TerrainMaterial::default(),
            model: SmcModel::Hertz,
            tangential: TangentialModel::OneStep,
            use_material_properties: true,
            proxy_radius: 0.01,
            fixed_proxies: false,
            step_size: 1e-4,
            compiled_quirks: false,
            system: None,
            proxies: Vec::new(),
            states: Vec::new(),
            forces: Vec::new(),
        }
    }
}

fn spec_error() -> CosimError {
    CosimError::Invalid("rigid terrain specification")
}

impl RigidTerrain {
    /// `ChVehicleCosimTerrainNodeRigid(length, width, SMC)`.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        let ok = |x: f64| x.is_finite() && x > 0.;
        (ok(length) && ok(width)).then(|| Self {
            length,
            width,
            ..Self::default()
        })
    }

    /// `ChVehicleCosimTerrainNodeRigid(specfile, SMC)`: the text of a RIGID
    /// terrain specification such as `data/vehicle/cosim/terrain/rigid.json`.
    /// Rejects texts above [MAX_SPEC_BYTES], missing or nonpositive
    /// dimensions, invalid materials and the MultiStep tangential model, which
    /// [System] does not provide. Unknown model names keep the defaults, as
    /// in the C++.
    pub fn from_json(text: &str, compiled_quirks: bool) -> Result<Self, CosimError> {
        if text.len() > MAX_SPEC_BYTES {
            return Err(spec_error());
        }
        let d = Object::parse_vehicle(text).ok_or_else(spec_error)?;
        if d.string("Type") != Some("RIGID") {
            return Err(spec_error());
        }
        let dims = d.object("Patch dimensions").ok_or_else(spec_error)?;
        let mut t = Self::new(
            dims.number("Length").ok_or_else(spec_error)?,
            dims.number("Width").ok_or_else(spec_error)?,
        )
        .ok_or_else(spec_error)?;
        t.compiled_quirks = compiled_quirks;
        let m = d.object("Material properties").ok_or_else(spec_error)?;
        let n = |k: &str| m.number(k).ok_or_else(spec_error);
        t.material = TerrainMaterial {
            friction: n("Coefficient of friction")?,
            restitution: n("Coefficient of restitution")?,
            young: n("Young modulus")?,
            poisson: n("Poisson ratio")?,
            kn: n("Kn")?,
            gn: n("Gn")?,
            kt: n("Kt")?,
            gt: n("Gt")?,
        };
        let s = d.object("Simulation settings").ok_or_else(spec_error)?;
        match s.string("Normal contact model").ok_or_else(spec_error)? {
            "Hertz" => t.model = SmcModel::Hertz,
            "Hooke" => t.model = SmcModel::Hooke,
            "Flores" => t.model = SmcModel::Flores,
            "PlainCoulomb" if !compiled_quirks => t.model = SmcModel::PlainCoulomb,
            _ => {}
        }
        match s
            .string("Tangential displacement model")
            .ok_or_else(spec_error)?
        {
            "MultiStep" => t.tangential = TangentialModel::MultiStep,
            "OneStep" => t.tangential = TangentialModel::OneStep,
            "None" => t.tangential = TangentialModel::None,
            _ => {}
        }
        t.use_material_properties = s
            .boolean("Use material properties")
            .ok_or_else(spec_error)?;
        t.proxy_radius = s.number("Proxy contact radius").ok_or_else(spec_error)?;
        t.fixed_proxies = s.boolean("Fix proxies").ok_or_else(spec_error)?;
        t.validate()?;
        Ok(t)
    }

    fn validate(&self) -> Result<(), CosimError> {
        let m = &self.material;
        let hertz = HertzMaterial {
            young: m.young,
            poisson: m.poisson,
        };
        let coefficients = [m.kn, m.gn, m.kt, m.gt];
        let ok = self.length.is_finite()
            && self.length > 0.
            && self.width.is_finite()
            && self.width > 0.
            && m.friction.is_finite()
            && m.friction >= 0.
            && (0.0..=1.0).contains(&m.restitution)
            && hertz.valid()
            && coefficients.iter().all(|c| c.is_finite() && *c >= 0.)
            && self.proxy_radius.is_finite()
            && self.proxy_radius >= 0.
            && self.step_size.is_finite()
            && self.step_size > 0.;
        if !ok {
            return Err(spec_error());
        }
        if self.tangential == TangentialModel::MultiStep {
            return Err(CosimError::Invalid(
                "the MultiStep tangential displacement model is not available",
            ));
        }
        Ok(())
    }

    pub fn system(&self) -> Option<&System> {
        self.system.as_ref()
    }

    /// Proxy body of object `i` in [Self::system].
    pub fn proxy(&self, i: usize) -> Option<usize> {
        self.proxies.get(i).copied()
    }

    fn terrain_surface(&self, body: &mut Body) {
        let m = &self.material;
        body.material = Material {
            friction: Some(m.friction),
            restitution: Some(m.restitution),
            ..Material::default()
        };
        body.hertz_material = HertzMaterial {
            young: m.young,
            poisson: m.poisson,
        };
        body.smc_material = SmcMaterial {
            kn: m.kn,
            gn: m.gn,
            kt: m.kt,
            gt: m.gt,
            ..SmcMaterial::default()
        };
    }

    fn set_proxy(sys: &mut System, id: usize, s: &BodyState) {
        if let Some(b) = sys.body_mut(id) {
            b.position = s.pos;
            b.orientation = s.rot;
            b.velocity = s.lin_vel;
            b.angular_velocity = s.ang_vel;
        }
    }
}

fn tire_surface(body: &mut Body, m: &ContactMaterial) {
    let f = f64::from;
    body.material = Material {
        friction: Some(f(m.mu)),
        restitution: Some(f(m.cr)),
        ..Material::default()
    };
    body.hertz_material = HertzMaterial {
        young: f(m.young),
        poisson: f(m.poisson),
    };
    body.smc_material = SmcMaterial {
        kn: f(m.kn),
        gn: f(m.gn),
        kt: f(m.kt),
        gt: f(m.gt),
        ..SmcMaterial::default()
    };
}

/// The proxy body of one tire geometry: a single triangle mesh, cylinder or
/// sphere (the shapes of the rigid, flexible and bypass tire nodes). The mass
/// is the load of the object's shape, as `ChVehicleCosimTerrainNodeSCM` reads
/// it: one per tire, or one for all track shoes. The rigid node reads
/// `m_load_mass[i]`, past the end of the single shoe mass for shoe 1 on.
pub(super) fn proxy_body(setup: &TerrainSetup, i: usize, radius: f64) -> Result<Body, CosimError> {
    let bad = CosimError::Invalid("unsupported proxy geometry");
    let shape = *setup.object_map.get(i).ok_or(bad.clone())?;
    let g = setup.geometry.get(shape).ok_or(bad.clone())?;
    let mass = *setup.load_mass.get(shape).ok_or(bad.clone())?;
    let location = setup.locations.get(i).copied().unwrap_or(Vec3::ZERO);
    let mut body = Body::new(mass, location).map_err(|_| bad.clone())?;
    let shapes = g.meshes.len() + g.cylinders.len() + g.spheres.len() + g.boxes.len();
    if shapes != 1 || g.hulls != 0 {
        return Err(bad);
    }
    let material = if let Some(m) = g.meshes.first() {
        let faces = m
            .face_vertices
            .iter()
            .map(|f| f.map(|v| usize::try_from(v).ok()))
            .map(|f| Some([f[0]?, f[1]?, f[2]?]))
            .collect::<Option<Vec<_>>>()
            .ok_or(bad.clone())?;
        let surface = TriangleMesh::new(m.vertices.clone(), faces).map_err(|_| bad.clone())?;
        body.mesh = Some(CollisionMesh::new(surface).ok_or(bad.clone())?);
        body.mesh_sweep_radius = radius;
        m.material
    } else if let Some(c) = g.cylinders.first() {
        body.cylinder =
            Some(crate::geometry::Cylinder::new(c.radius, c.length).ok_or(bad.clone())?);
        body.reference_to_com = Frame::new(c.pos, c.rot);
        c.material
    } else if let Some(s) = g.spheres.first() {
        if s.pos != Vec3::ZERO {
            return Err(bad);
        }
        body.radius = s.radius;
        s.material
    } else {
        return Err(bad);
    };
    let m = usize::try_from(material)
        .ok()
        .and_then(|k| g.materials.get(k))
        .ok_or(bad)?;
    tire_surface(&mut body, m);
    // Proxies collide with the terrain only (family 1, not with family 1).
    body.family = 1;
    body.mask = !(1 << 1);
    Ok(body)
}

impl Terrain for RigidTerrain {
    fn init_height(&self) -> f64 {
        0.
    }

    fn supports_mesh(&self) -> bool {
        false
    }

    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        self.validate()?;
        let mut sys = System::new(Vec3::new(0., 0., GRAVITY));
        sys.mesh_contact_mode = MeshContactMode::Scalar;
        let smc = Smc {
            model: self.model,
            use_material_properties: self.use_material_properties,
            one_step: self.tangential == TangentialModel::OneStep,
            ..Smc::default()
        };
        if !sys.set_smc(Some(smc)) {
            return Err(spec_error());
        }
        // The container: mass 1 kg, unit inertia, box below z = 0.
        let lengths = Vec3::new(self.length, self.width, 0.2);
        let mut container = Body::cuboid(1., Vec3::new(self.length / 2., 0., -0.1), lengths)
            .map_err(|_| spec_error())?;
        container.inertia = Vec3::new(1., 1., 1.);
        container.mesh_box_margin = BOX_MARGIN;
        self.terrain_surface(&mut container);
        let c = sys.add_body(container);
        if self.fixed_proxies {
            let mut ground = Body::new(1., Vec3::ZERO).map_err(|_| spec_error())?;
            ground.fixed = true;
            let g = sys.add_body(ground);
            let weld = Joint::weld(g, c, sys.bodies()).ok_or_else(spec_error)?;
            sys.joints.push(weld);
        } else if let Some(b) = sys.body_mut(c) {
            b.fixed = true;
        }
        let mut proxies = Vec::with_capacity(setup.locations.len());
        for i in 0..setup.locations.len() {
            proxies.push(sys.add_body(proxy_body(setup, i, self.proxy_radius)?));
        }
        let n = proxies.len();
        self.states = proxies
            .iter()
            .map(|&id| {
                let b = &sys.bodies()[id];
                BodyState {
                    pos: b.position,
                    rot: Quat::IDENTITY,
                    ..BodyState::default()
                }
            })
            .collect();
        self.forces = vec![TerrainForce::default(); n];
        self.proxies = proxies;
        self.system = Some(sys);
        Ok(())
    }

    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        if let (Some(sys), Some(&id)) = (&mut self.system, self.proxies.get(i)) {
            Self::set_proxy(sys, id, state);
            self.states[i] = *state;
        }
    }

    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        self.forces.get(i).copied().unwrap_or_default()
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let Some(sys) = &mut self.system else {
            return Err(CosimError::Phase("rigid terrain not initialized"));
        };
        for h in substeps(step_size, self.step_size)? {
            if self.fixed_proxies {
                for (s, &id) in self.states.iter().zip(&self.proxies) {
                    Self::set_proxy(sys, id, s);
                }
            }
            sys.step(h)
                .map_err(|_| CosimError::Invalid("rigid terrain step failed"))?;
        }
        for (f, &id) in self.forces.iter_mut().zip(&self.proxies) {
            let load = sys.contact_load(id).unwrap_or_default();
            *f = TerrainForce {
                point: Vec3::ZERO,
                force: load.force,
                moment: load.torque,
            };
        }
        Ok(())
    }
}

//! `ChVehicleCosimTerrainNodeSCM`: a Soil Contact Model patch `length` x
//! `width` centred at (length / 2, 0, 0) with its surface at z = 0, and one
//! free proxy body per tire (BODY interface) that carries the tire's contact
//! geometry. The SCM grid ([crate::scm::Grid] on [System]) computes the soil
//! force and torque on each proxy (`GetContactForceBody`) at the start of
//! every terrain step; a proxy mesh is ray-cast with its faces moved by the
//! proxy contact radius (see `swept_mesh`).
//!
//! In co-simulation mode the C++ terrain does not apply the soil forces to the
//! proxies, which fall freely between exchanges. [System] applies them, so a
//! second system without soil carries the free proxies, and their state is
//! copied into the soil system before every step. Units are SI.

use super::nodes::{substeps, Terrain, TerrainSetup};
use super::rigid_terrain::{proxy_body, MAX_SPEC_BYTES};
use super::{BodyState, CosimError, TerrainForce, GRAVITY};
use crate::math::{Frame, Quat, Vec3};
use crate::physics::System;
use crate::scm::{Grid, Mesh};
use crate::soil::Soil;
use crate::vehicle_json::Object;

/// `ChVehicleCosimTerrainNodeSCM` (SMC system).
#[derive(Clone, Debug)]
pub struct ScmTerrain {
    /// Patch length (X) and width (Y), in m.
    pub length: f64,
    pub width: f64,
    /// Requested grid spacing (`SetPropertiesSCM`), in m.
    pub spacing: f64,
    pub soil: Soil,
    /// Collision margin of proxy meshes for the soil rays, in m.
    pub proxy_radius: f64,
    /// Integration step of the terrain system (`SetStepSize`), in s.
    pub step_size: f64,
    system: Option<System>,
    free: Option<System>,
    proxies: Vec<usize>,
    forces: Vec<TerrainForce>,
}

fn spec_error() -> CosimError {
    CosimError::Invalid("SCM terrain specification")
}

impl ScmTerrain {
    /// `ChVehicleCosimTerrainNodeSCM(length, width)`: default soil, spacing
    /// 0.1 m and proxy radius 5 mm.
    pub fn new(length: f64, width: f64) -> Option<Self> {
        let ok = |x: f64| x.is_finite() && x > 0.;
        (ok(length) && ok(width)).then(|| Self {
            length,
            width,
            spacing: 0.1,
            soil: Soil::default(),
            proxy_radius: 5e-3,
            step_size: 1e-4,
            system: None,
            free: None,
            proxies: Vec::new(),
            forces: Vec::new(),
        })
    }

    /// `ChVehicleCosimTerrainNodeSCM(specfile)`: the text of an SCM terrain
    /// specification such as `data/vehicle/cosim/terrain/scm_soft.json`, at
    /// most [MAX_SPEC_BYTES]. "Fix proxies" is read and ignored: SCM proxies
    /// are always free, as in the C++.
    pub fn from_json(text: &str) -> Result<Self, CosimError> {
        if text.len() > MAX_SPEC_BYTES {
            return Err(spec_error());
        }
        let d = Object::parse_vehicle(text).ok_or_else(spec_error)?;
        if d.string("Type") != Some("SCM") {
            return Err(spec_error());
        }
        let dims = d.object("Patch dimensions").ok_or_else(spec_error)?;
        let mut t = Self::new(
            dims.number("Length").ok_or_else(spec_error)?,
            dims.number("Width").ok_or_else(spec_error)?,
        )
        .ok_or_else(spec_error)?;
        t.spacing = d.number("Grid spacing").ok_or_else(spec_error)?;
        let p = d.object("Soil parameters").ok_or_else(spec_error)?;
        let n = |k: &str| p.number(k).ok_or_else(spec_error);
        t.soil = Soil {
            k_phi: n("Bekker Kphi")?,
            k_c: n("Bekker Kc")?,
            n: n("Bekker n exponent")?,
            cohesion: n("Mohr cohesive limit")?,
            friction_deg: n("Mohr friction limit")?,
            janosi: n("Janosi shear coefficient")?,
            elastic: n("Elastic stiffness")?,
            damping: n("Damping")?,
        };
        let s = d.object("Simulation settings").ok_or_else(spec_error)?;
        t.proxy_radius = s.number("Proxy contact radius").ok_or_else(spec_error)?;
        s.boolean("Fix proxies").ok_or_else(spec_error)?;
        t.validate()?;
        Ok(t)
    }

    fn validate(&self) -> Result<(), CosimError> {
        let positive = |x: f64| x.is_finite() && x > 0.;
        let ok = positive(self.length)
            && positive(self.width)
            && positive(self.spacing)
            && self.soil.valid()
            && self.proxy_radius.is_finite()
            && self.proxy_radius >= 0.
            && positive(self.step_size);
        ok.then_some(()).ok_or_else(spec_error)
    }

    /// The SCM grid of `SCMTerrain::Initialize(length, width, spacing)`:
    /// 2 nx + 1 by 2 ny + 1 nodes with nx = ceil(length / 2 / spacing),
    /// ny = ceil(width / 2 / spacing) and the spacing length / (2 nx).
    pub fn grid(&self) -> Result<Grid, CosimError> {
        let nx = (self.length / 2. / self.spacing).ceil();
        let ny = (self.width / 2. / self.spacing).ceil();
        let nodes = (2. * nx + 1.) * (2. * ny + 1.);
        if !nodes.is_finite() || nodes > (1u64 << 18) as f64 {
            return Err(CosimError::Invalid("SCM grid above 2^18 nodes"));
        }
        let delta = self.length / (2. * nx);
        let origin = Vec3::new(-nx * delta, -ny * delta, 0.);
        let frame = Frame::new(Vec3::new(self.length / 2., 0., 0.), Quat::IDENTITY);
        Grid::new(
            origin,
            2 * nx as usize + 1,
            2 * ny as usize + 1,
            delta,
            self.soil,
        )
        .and_then(|g| g.with_reference_frame(frame))
        .ok_or_else(spec_error)
    }

    pub fn system(&self) -> Option<&System> {
        self.system.as_ref()
    }

    fn set_proxy(sys: &mut System, id: usize, s: &BodyState) {
        if let Some(b) = sys.body_mut(id) {
            b.position = s.pos;
            b.orientation = s.rot;
            b.velocity = s.lin_vel;
            b.angular_velocity = s.ang_vel;
        }
    }

    fn state(sys: &System, id: usize) -> BodyState {
        let b = &sys.bodies()[id];
        BodyState {
            pos: b.position,
            rot: b.orientation,
            lin_vel: b.velocity,
            ang_vel: b.angular_velocity,
        }
    }
}

/// The mesh as the soil rays see it. `cbtChTriangleShape::rayTest` (the
/// closed-form ray test that `cbtCollisionWorld::rayTestSingleInternal` uses
/// for mesh triangles) meets the face moved by `radius` toward the ray
/// origin, a cylinder of `radius` around each edge and a sphere at each
/// vertex; the SMC system has no collision envelope. Here each face and two
/// copies moved by `radius` along both normals are ray-cast, so a vertical
/// ray meets a face `radius / |n_z|` below it, as in the C++, for either
/// winding. The cylinders and spheres are not modelled: in the gap that the
/// moved copies leave at a convex edge the ray meets the face itself, up to
/// `radius / |n_z|` above the C++ hit.
fn swept_mesh(vertices: &[Vec3], faces: &[[usize; 3]], radius: f64) -> Option<Mesh> {
    let mut points = Vec::with_capacity(vertices.len() + 6 * faces.len());
    points.extend_from_slice(vertices);
    let mut triangles = Vec::with_capacity(3 * faces.len());
    triangles.extend_from_slice(faces);
    if radius > 0. {
        for f in faces {
            let [a, b, c] = f.map(|i| vertices[i]);
            let n = (b - a).cross(c - a).normalized() * radius;
            for n in [n, -n] {
                let first = points.len();
                points.extend([a + n, b + n, c + n]);
                triangles.push([first, first + 1, first + 2]);
            }
        }
    }
    Mesh::new(points, triangles, 0.)
}

impl Terrain for ScmTerrain {
    fn init_height(&self) -> f64 {
        0.
    }

    fn supports_mesh(&self) -> bool {
        false
    }

    fn on_initialize(&mut self, setup: &TerrainSetup) -> Result<(), CosimError> {
        self.validate()?;
        let mut grid = self.grid()?;
        let g = Vec3::new(0., 0., GRAVITY);
        let (mut sys, mut free) = (System::new(g), System::new(g));
        let mut proxies = Vec::with_capacity(setup.locations.len());
        for i in 0..setup.locations.len() {
            let mut body = proxy_body(setup, i, self.proxy_radius)?;
            // The soil rays see the mesh with its margin; no rigid contact.
            let mesh = body
                .mesh
                .take()
                .map(|m| swept_mesh(m.vertices(), m.faces(), self.proxy_radius))
                .map(|m| m.ok_or(CosimError::Invalid("unsupported proxy geometry")))
                .transpose()?;
            body.mesh_sweep_radius = 0.;
            body.mask = 0;
            let id = sys.add_body(body.clone());
            free.add_body(body);
            grid.add_body(id, mesh, None)
                .ok_or(CosimError::Invalid("SCM proxy above the mesh limits"))?;
            proxies.push(id);
        }
        if !sys.set_scm(Some(grid)) {
            return Err(CosimError::Invalid("SCM grid needs a proxy"));
        }
        self.forces = vec![TerrainForce::default(); proxies.len()];
        self.proxies = proxies;
        self.system = Some(sys);
        self.free = Some(free);
        Ok(())
    }

    fn update_rigid_proxy(&mut self, i: usize, state: &BodyState) {
        if let (Some(sys), Some(free), Some(&id)) =
            (&mut self.system, &mut self.free, self.proxies.get(i))
        {
            Self::set_proxy(sys, id, state);
            Self::set_proxy(free, id, state);
        }
    }

    fn rigid_force(&mut self, i: usize) -> TerrainForce {
        self.forces.get(i).copied().unwrap_or_default()
    }

    fn advance(&mut self, step_size: f64) -> Result<(), CosimError> {
        let (Some(sys), Some(free)) = (&mut self.system, &mut self.free) else {
            return Err(CosimError::Phase("SCM terrain not initialized"));
        };
        let failed = |_| CosimError::Invalid("SCM terrain step failed");
        for h in substeps(step_size, self.step_size)? {
            for &id in &self.proxies {
                let s = Self::state(free, id);
                Self::set_proxy(sys, id, &s);
            }
            sys.step(h).map_err(failed)?;
            free.step(h).map_err(failed)?;
        }
        for (f, &id) in self.forces.iter_mut().zip(&self.proxies) {
            let load = sys.scm_load(id).unwrap_or_default();
            *f = TerrainForce {
                point: Self::state(free, id).pos,
                force: load.force,
                moment: load.torque,
            };
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // `cbtChTriangleShape::rayTest` moves a face by the radius toward the ray
    // origin, whatever the winding of the face.
    #[test]
    fn swept_faces_do_not_depend_on_the_winding() {
        let v = [
            Vec3::new(0., 0., 1.),
            Vec3::new(1., 0., 1.),
            Vec3::new(0., 1., 1.),
        ];
        for face in [[0, 1, 2], [0, 2, 1]] {
            let m = swept_mesh(&v, &[face], 0.01).unwrap();
            let z = |f: fn(f64, f64) -> f64, s| m.vertices().iter().map(|p| p.z).fold(s, f);
            assert!(
                (z(f64::min, f64::INFINITY) - 0.99).abs() < 1e-15,
                "{face:?}"
            );
            assert!(
                (z(f64::max, f64::NEG_INFINITY) - 1.01).abs() < 1e-15,
                "{face:?}"
            );
        }
    }
}

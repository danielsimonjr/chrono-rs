//! The SPH driver of this crate ([System]) as the fluid of
//! [Sph](super::Sph): `ChFsiProblemSPH` with its solids and
//! `ChFsiFluidSystemSPH`.
use super::sph::{BodyMarkers, BodyMotion, CableMesh, NodeMotion, SphFluid, MAX_SOLIDS};
use super::Error;
use crate::math::{Frame, Vec3};
use crate::mbs_yaml::sph::SphDescription;
use crate::sph::problem::{ParticleProperties, Problem};
use crate::sph::run::{BodyState, Config, ProblemBody, System};

/// An SPH problem that collects its bodies and then runs. The driver has no
/// markers of FEA meshes and a fixed gravity, so cable meshes and frame
/// accelerations are refused.
#[derive(Clone, Debug)]
pub struct SphProblem {
    problem: Problem,
    config: Config,
    props: ParticleProperties,
    bodies: Vec<(Frame, BodyMarkers)>,
    /// The running system and its index of each body.
    system: Option<(System, Vec<usize>)>,
    compiled_quirks: bool,
}

/// The state that ChFsiFluidSystemSPH::LoadSolidStates stores: the angular
/// quantities in body axes.
fn body_state(b: &BodyMotion) -> BodyState {
    let local = |v: Vec3| b.rotation.conjugate().rotate(v);
    BodyState {
        position: b.position,
        orientation: b.rotation,
        velocity: b.velocity,
        acceleration: b.acceleration,
        angular_velocity: local(b.angular_velocity),
        angular_acceleration: local(b.angular_acceleration),
    }
}

impl SphProblem {
    /// The fluid, walls and domain of `problem`, stepped with `config`.
    /// `compiled_quirks` as in [System::set_compiled_quirks].
    pub fn new(
        problem: Problem,
        config: Config,
        props: ParticleProperties,
        compiled_quirks: bool,
    ) -> Self {
        Self {
            problem,
            config,
            props,
            bodies: Vec::new(),
            system: None,
            compiled_quirks,
        }
    }

    /// `ChParserSphYAML::CreateFsiProblemSPH(false)`. [Error::Model] for
    /// settings that the driver does not have.
    pub fn from_description(d: &SphDescription, compiled_quirks: bool) -> Result<Self, Error> {
        let (mut problem, props) = Problem::from_description(d).map_err(|_| Error::Model)?;
        problem.set_compiled_quirks(compiled_quirks);
        let config = Config::from_description(d, &props).map_err(|_| Error::Model)?;
        Ok(Self::new(problem, config, props, compiled_quirks))
    }

    /// The running system, after [SphFluid::start].
    pub fn system(&self) -> Option<&System> {
        self.system.as_ref().map(|(s, _)| s)
    }
}

impl SphFluid for SphProblem {
    fn add_body(&mut self, frame: Frame, markers: &BodyMarkers) -> Result<(), Error> {
        if self.system.is_some() || self.bodies.len() >= MAX_SOLIDS {
            return Err(Error::InvalidInput);
        }
        self.bodies.push((frame, markers.clone()));
        Ok(())
    }

    fn add_mesh(&mut self, _mesh: &CableMesh) -> Result<(), Error> {
        Err(Error::Interface)
    }

    fn use_node_directions(&mut self, _average: bool) -> Result<(), Error> {
        Ok(())
    }

    /// `ChFsiProblemSPH::Initialize`: the particles inside the shapes of
    /// the bodies are removed. A body of points removes none; the C++
    /// follows a null geometry there (ChFsiProblemSPH.cpp:441).
    fn start(&mut self) -> Result<(), Error> {
        if self.system.is_some() {
            return Err(Error::State);
        }
        let state = |f: &Frame| body_state(&BodyMotion::at_rest(*f));
        let mut shaped = Vec::new();
        let mut index = vec![0; self.bodies.len()];
        for (i, (frame, markers)) in self.bodies.iter().enumerate() {
            if let BodyMarkers::Shapes(shapes) = markers {
                index[i] = shaped.len();
                shaped.push(ProblemBody {
                    shapes: shapes.clone(),
                    state: state(frame),
                    check_embedded: true,
                });
            }
        }
        let mut problem = self.problem.clone();
        let (mut system, _) = System::from_problem(&mut problem, self.config, &self.props, &shaped)
            .map_err(|_| Error::Model)?;
        for (i, (frame, markers)) in self.bodies.iter().enumerate() {
            if let BodyMarkers::Points(points) = markers {
                index[i] = system.add_body(points, state(frame)).ok_or(Error::Model)?;
            }
        }
        system.set_compiled_quirks(self.compiled_quirks);
        self.system = Some((system, index));
        Ok(())
    }

    fn time(&self) -> f64 {
        self.system().map_or(0., System::time)
    }

    fn load_states(&mut self, bodies: &[BodyMotion], meshes: &[NodeMotion]) -> Result<(), Error> {
        let (system, index) = self.system.as_mut().ok_or(Error::State)?;
        if bodies.len() != index.len() || !meshes.is_empty() {
            return Err(Error::InvalidInput);
        }
        // The checks of [System::set_body_state] on all bodies first, so that
        // a refused state changes none.
        let valid = |b: &BodyMotion| {
            [
                b.position,
                b.velocity,
                b.angular_velocity,
                b.acceleration,
                b.angular_acceleration,
            ]
            .iter()
            .all(|v| v.is_finite())
                && (b.rotation.norm() - 1.).abs() <= 1e-9
        };
        if !bodies.iter().all(valid) {
            return Err(Error::InvalidInput);
        }
        for (b, &id) in bodies.iter().zip(index.iter()) {
            if !system.set_body_state(id, body_state(b)) {
                return Err(Error::InvalidInput);
            }
        }
        Ok(())
    }

    fn step(&mut self, dt: f64) -> Result<(), Error> {
        let (system, _) = self.system.as_mut().ok_or(Error::State)?;
        system.step(dt).map_err(|_| Error::Solver)
    }

    fn body_load(&self, body: usize) -> Option<(Vec3, Vec3)> {
        let (system, index) = self.system.as_ref()?;
        system.body_load(*index.get(body)?)
    }

    fn node_forces(&self, _mesh: usize) -> Option<Vec<Vec3>> {
        None
    }

    fn gravity(&self) -> Vec3 {
        self.config.gravity
    }
    fn set_gravity(&mut self, gravity: Vec3) -> bool {
        gravity == self.config.gravity
    }
    fn supports_gravity(&self) -> bool {
        false
    }
}

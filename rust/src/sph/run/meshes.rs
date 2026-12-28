//! The FEA meshes and the extra fixed boundaries of a [System]: `AddFeaMesh1DBce`,
//! `AddFeaMesh2DBce`, `AddBCEBoundary` and the mesh part of the exchanges of
//! `ChFsiFluidSystemSPH`.
use super::{Arrays, BodyState, Particle, System, MAX_MARKERS};
use crate::{
    fsi::{FsiMesh1D, FsiMesh2D, FsiMeshForce, FsiMeshState},
    math::{Frame, Vec3},
    mbs_yaml::fsi::NodeDirections,
    sph::{
        boundary::Problem,
        crm::Rheology,
        fea::{self, ForceMap, MeshMarker, NodeStates},
        isph::Prescribed,
        problem::{FeaSurface, ParticleProperties},
    },
};
use std::ops::Range;

/// The segments (N = 2) or triangles (N = 3) of one FEA mesh with their markers.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Mesh<const N: usize> {
    elements: Vec<[usize; N]>,
    markers: Vec<MeshMarker>,
    /// The element coordinates of `markers`.
    coords: Vec<Vec3>,
    map: ForceMap<N>,
    state: FsiMeshState,
    /// `flex1D_Normals`: the reference normal of each segment, empty for triangles.
    normals: Vec<Vec3>,
    /// The force on each node (N) of the last step.
    forces: Vec<Vec3>,
    /// The active box of `SetActiveDomainMesh1D` or `SetActiveDomainMesh2D` about each node (m).
    pub(super) active_box: Option<(Vec3, Vec3)>,
}

/// The positions and velocities of the markers of a mesh, and the reference normals of its segments.
type Placed = (Vec<(Vec3, Vec3)>, Vec<Vec3>);

impl<const N: usize> Mesh<N> {
    fn new(nodes: &[Vec3], elements: Vec<[usize; N]>, markers: Vec<MeshMarker>) -> Option<Self> {
        let map = ForceMap::new(nodes.len(), &elements, &markers)?;
        let zero = vec![Vec3::ZERO; nodes.len()];
        Some(Self {
            elements,
            coords: markers.iter().map(|m| m.coords).collect(),
            markers,
            map,
            state: FsiMeshState {
                pos: nodes.to_vec(),
                vel: zero.clone(),
                acc: zero.clone(),
                ..Default::default()
            },
            normals: Vec::new(),
            forces: zero,
            active_box: None,
        })
    }

    pub(super) fn num_markers(&self) -> usize {
        self.markers.len()
    }

    /// The node positions (m).
    pub(super) fn nodes(&self) -> &[Vec3] {
        &self.state.pos
    }

    // The vectors of `s` fit the nodes and are finite.
    fn accepts(&self, s: &FsiMeshState) -> bool {
        let n = self.state.pos.len();
        let fits = |v: &[Vec3]| v.len() == n && v.iter().all(|x| x.is_finite());
        fits(&s.pos) && fits(&s.vel) && fits(&s.acc) && (!s.has_node_directions || fits(&s.dir))
    }

    /// `CalcFeaMesh1DBceAcceleration_D` or `CalcFeaMesh2DBceAcceleration_D`.
    pub(super) fn accelerations(&self) -> Vec<Vec3> {
        fea::marker_accelerations(&self.state.acc, &self.elements, &self.markers)
            .unwrap_or_default()
    }

    /// `BCE_Vel_Acc` for each marker.
    pub(super) fn prescribed(&self, quirks: bool) -> impl Iterator<Item = Prescribed> + '_ {
        self.markers.iter().map(move |m| {
            let e = self.elements[m.element];
            let (vel, acc) = (e.map(|i| self.state.vel[i]), e.map(|i| self.state.acc[i]));
            Prescribed::mesh(vel, acc, m.coords, quirks)
        })
    }

    // `CalcMeshForces_D` from the derivatives of the markers of the mesh.
    fn node_forces(&self, d: &[[f64; 4]], mass: f64, implicit: bool) -> Option<Vec<Vec3>> {
        let d: Vec<Vec3> = d.iter().map(|d| Vec3::new(d[0], d[1], d[2])).collect();
        self.map.node_forces(&d, &self.coords, mass, implicit)
    }
}

impl Mesh<2> {
    // UpdateSegmentNormals1D and UpdateMeshMarker1DState.
    fn place(&self, mode: NodeDirections, s: &FsiMeshState) -> Option<Placed> {
        let exact = if s.has_node_directions {
            &s.dir[..]
        } else {
            &[]
        };
        let directions = fea::cable_directions(mode, &s.pos, &self.elements, exact)?;
        let mut normals = self.normals.clone();
        if !fea::update_segment_normals(&s.pos, &self.elements, &mut normals) {
            return None;
        }
        let nodes = NodeStates {
            positions: &s.pos,
            velocities: &s.vel,
            directions: directions.as_deref(),
        };
        let placed = fea::cable_marker_states(nodes, &self.elements, &normals, &self.markers)?;
        Some((placed, normals))
    }
}

impl Mesh<3> {
    // UpdateMeshMarker2DState, which leaves the node directions out.
    fn place(&self, s: &FsiMeshState) -> Option<Placed> {
        let nodes = NodeStates {
            positions: &s.pos,
            velocities: &s.vel,
            directions: None,
        };
        let placed = fea::shell_marker_states(nodes, &self.elements, &self.markers)?;
        Some((placed, Vec::new()))
    }
}

impl Arrays {
    // `n` markers of density, pressure, viscosity and code `rpm` and stresses `tau` at index `at`.
    pub(super) fn insert(&mut self, at: usize, n: usize, rpm: [f64; 4], tau: [Vec3; 3]) {
        fn put<T: Copy>(v: &mut Vec<T>, at: usize, n: usize, x: T) {
            v.splice(at..at, std::iter::repeat_n(x, n));
        }
        put(&mut self.position, at, n, Vec3::ZERO);
        put(&mut self.velocity, at, n, Vec3::ZERO);
        put(&mut self.rho_pres_mu, at, n, rpm);
        put(&mut self.tau_diag, at, n, tau[0]);
        put(&mut self.tau_off, at, n, tau[1]);
        put(&mut self.pc_ev_sv, at, n, tau[2]);
    }
}

impl System {
    // The markers of the bodies and of the meshes follow the particles and the walls: bodies, 1-D
    // meshes, 2-D meshes.
    pub(super) fn solids(&self) -> Range<usize> {
        self.num_fluid + self.num_wall..self.state.len()
    }

    pub(super) fn num_mesh_markers(&self) -> usize {
        self.meshes_1d.iter().map(Mesh::num_markers).sum::<usize>()
            + self.meshes_2d.iter().map(Mesh::num_markers).sum::<usize>()
    }

    // The first marker of each mesh, 1-D meshes first.
    pub(super) fn mesh_starts(&self) -> (Vec<usize>, Vec<usize>) {
        let mut next = self.state.len() - self.num_mesh_markers();
        let mut start = |n: usize| {
            next += n;
            next - n
        };
        let one = self.meshes_1d.iter().map(|m| start(m.num_markers()));
        let one = one.collect();
        let two = self.meshes_2d.iter().map(|m| start(m.num_markers()));
        (one, two.collect())
    }

    // `FsiDataManager::AddBceMarker` for `n` markers of `code` at index `at`, at rest at the origin.
    // False, unchanged, above [MAX_MARKERS].
    pub(super) fn insert_bce(&mut self, at: usize, n: usize, code: f64) -> bool {
        if n > Self::marker_limit(self.large_coupling) - self.state.len() {
            return false;
        }
        let c = &self.config;
        let mcc = c.problem == Problem::Crm && c.granular.rheology == Rheology::Mcc;
        let pc = Vec3::new(if mcc { 1e3 } else { 0. }, 0., 0.);
        let rpm = [c.rho0, c.base_pressure, c.mu0, code];
        self.state.insert(at, n, rpm, [Vec3::ZERO, Vec3::ZERO, pc]);
        self.derivatives
            .splice(at..at, std::iter::repeat_n(Vec3::ZERO, n));
        self.free_surface
            .splice(at..at, std::iter::repeat_n(false, n));
        self.neighbors = None;
        true
    }

    /// `ChFsiFluidSystemSPH::AddBoxSPH`: fluid particles at the points of `ChGridSampler` (`sampling::grid`)
    /// in the box with `center` and `half_dim` (m) at the initial spacing, with the state that `props` gives.
    /// They follow the particles of the system. Returns their number; None, unchanged, after the first
    /// step, for refused input or for too many markers.
    pub fn add_box_sph(
        &mut self,
        center: Vec3,
        half_dim: Vec3,
        props: &ParticleProperties,
    ) -> Option<usize> {
        // The sampler rejects a box that is not finite; its lattice has a limit before it allocates.
        let sites = |half: f64| (2. * half / self.config.d0).round() + 1.;
        let lattice = sites(half_dim.x) * sites(half_dim.y) * sites(half_dim.z);
        if self.frame != 0 || lattice.is_nan() || lattice > MAX_MARKERS as f64 {
            return None;
        }
        let points = crate::sampling::grid(
            center,
            crate::sampling::Volume::Box(half_dim),
            Vec3::splat(self.config.d0),
        )?;
        let rows = (points.iter())
            .map(|&p| self.config.particle_row(&Particle::at(p, props.state(p)?)))
            .collect::<Option<Vec<_>>>()?;
        let at = self.num_fluid;
        if !self.insert_bce(at, points.len(), -1.) {
            return None;
        }
        for (k, (r, &p)) in rows.iter().zip(&points).enumerate() {
            let k = at + k;
            self.state.position[k] = p;
            self.state.velocity[k] = r.velocity;
            self.state.rho_pres_mu[k] = r.rho_pres_mu;
            [
                self.state.tau_diag[k],
                self.state.tau_off[k],
                self.state.pc_ev_sv[k],
            ] = r.tau;
        }
        self.num_fluid += points.len();
        Some(points.len())
    }

    /// `ChFsiSystemSPH::AddFsiBoundary` (`ChFsiFluidSystemSPH::AddBCEBoundary`): fixed boundary
    /// markers at `points`, given in `frame`, which is relative to the absolute frame (m). They
    /// follow the walls of the problem. False, unchanged, after the first step, for a point that is
    /// not finite or for too many markers.
    pub fn add_boundary(&mut self, points: &[Vec3], frame: Frame) -> bool {
        let placed: Vec<Vec3> = points.iter().map(|&p| frame.transform_point(p)).collect();
        let at = self.num_fluid + self.num_wall;
        if self.frame != 0
            || !placed.iter().all(|p| p.is_finite())
            || !self.insert_bce(at, placed.len(), 0.)
        {
            return false;
        }
        self.state.position[at..at + placed.len()].copy_from_slice(&placed);
        self.num_wall += placed.len();
        true
    }

    /// `ChFsiSystemSPH::AddRigidBody` with explicit markers: `points` are given in `frame`, which is
    /// relative to the frame of `state` at the center of mass (m). The C++ takes it relative to the
    /// reference frame for the first positions, but its later updates start from the center of mass
    /// (ChFsiSystemSPH.cpp:66-68): for an offset center the caller includes the offset in `frame`.
    /// The C++ takes `check_embedded` here too, but it removes no particles, because the body has
    /// no geometry. Returns the body index of [Self::add_body]; None,
    /// unchanged, after the first step or for refused input.
    pub fn add_rigid_body(
        &mut self,
        points: &[Vec3],
        frame: Frame,
        state: BodyState,
    ) -> Option<usize> {
        if self.frame != 0 {
            return None;
        }
        let local: Vec<Vec3> = points.iter().map(|&p| frame.transform_point(p)).collect();
        self.add_body(&local, state)
    }

    /// `AddFeaMesh1D` or `AddFeaMesh2D`: the BCE markers of an FEA surface with nodes at rest
    /// (`CreateFeaMesh1DBce`, `CreateFeaMesh2DBce`). Returns the index of the mesh among those of
    /// its dimension; None, unchanged, after the first step or for a refused surface.
    pub fn add_fea_surface(&mut self, surface: &FeaSurface) -> Option<usize> {
        if self.frame != 0 {
            return None;
        }
        let markers = surface.markers(self.config.d0, self.layers)?;
        let markers: Vec<MeshMarker> = markers.into_iter().map(MeshMarker::from).collect();
        let n = markers.len();
        match surface {
            FeaSurface::Cable {
                nodes, segments, ..
            } => {
                let segments: Vec<_> = segments.iter().map(|s| s.nodes).collect();
                let mut mesh = Mesh::new(nodes, segments, markers)?;
                mesh.normals = fea::segment_normals(nodes, &mesh.elements)?;
                // The mode EXACT has no directions before the first states.
                let mode = match self.directions {
                    NodeDirections::Exact => NodeDirections::None,
                    mode => mode,
                };
                let (placed, normals) = mesh.place(mode, &mesh.state)?;
                let at =
                    self.state.len() - self.meshes_2d.iter().map(Mesh::num_markers).sum::<usize>();
                if !self.insert_bce(at, n, 2.) {
                    return None;
                }
                mesh.normals = normals;
                self.meshes_1d.push(mesh);
                self.put_markers(at, &placed);
                Some(self.meshes_1d.len() - 1)
            }
            FeaSurface::Shell {
                nodes, triangles, ..
            } => {
                let triangles = triangles.iter().map(|t| t.nodes).collect();
                let mesh = Mesh::new(nodes, triangles, markers)?;
                let (placed, _) = mesh.place(&mesh.state)?;
                let at = self.state.len();
                if !self.insert_bce(at, n, 3.) {
                    return None;
                }
                self.meshes_2d.push(mesh);
                self.put_markers(at, &placed);
                Some(self.meshes_2d.len() - 1)
            }
        }
    }

    fn put_markers(&mut self, at: usize, placed: &[(Vec3, Vec3)]) {
        for (i, &(p, v)) in placed.iter().enumerate() {
            self.state.position[at + i] = p;
            self.state.velocity[at + i] = v;
        }
    }

    /// `UseNodeDirections`: how the cables curve between their nodes. With
    /// [NodeDirections::Exact] the states of [Self::set_mesh_states] give the directions, so set the
    /// states first. False, unchanged, after the first step or where a mesh lacks the directions.
    pub fn use_node_directions(&mut self, mode: NodeDirections) -> bool {
        self.frame == 0 && self.place_meshes(mode, None)
    }

    pub fn node_directions(&self) -> NodeDirections {
        self.directions
    }

    /// `LoadSolidStates` and `OnExchangeSolidStates` for the nodes of all 1-D and 2-D meshes, in
    /// the order of their addition. False, unchanged, for another number of meshes or nodes, a state
    /// that is not finite, a segment or triangle of no size, or missing directions of
    /// [NodeDirections::Exact].
    pub fn set_mesh_states(&mut self, one: &[FsiMeshState], two: &[FsiMeshState]) -> bool {
        let fit = |a: usize, b: usize| a == b;
        fit(one.len(), self.meshes_1d.len())
            && fit(two.len(), self.meshes_2d.len())
            && self.meshes_1d.iter().zip(one).all(|(m, s)| m.accepts(s))
            && self.meshes_2d.iter().zip(two).all(|(m, s)| m.accepts(s))
            && self.place_meshes(self.directions, Some((one, two)))
    }

    /// `OnAddFeaMesh1D` with the pattern of [Self::set_bce_pattern_1d].
    pub fn add_segments(&mut self, mesh: &FsiMesh1D) -> Option<usize> {
        let (pattern, remove_center) = self.pattern_1d;
        let average = self.directions == NodeDirections::Average;
        let surface = FeaSurface::from_segments(mesh, pattern, average);
        self.add_fea_surface(&surface.without_center(remove_center))
    }

    /// `OnAddFeaMesh2D` with the pattern of [Self::set_bce_pattern_2d].
    pub fn add_triangles(&mut self, mesh: &FsiMesh2D) -> Option<usize> {
        let (pattern, remove_center) = self.pattern_2d;
        let surface = FeaSurface::from_triangles(mesh, pattern);
        self.add_fea_surface(&surface.without_center(remove_center))
    }

    // Place the markers of all meshes at `states` (the kept ones without). On failure nothing changes.
    fn place_meshes(
        &mut self,
        mode: NodeDirections,
        states: Option<(&[FsiMeshState], &[FsiMeshState])>,
    ) -> bool {
        let pick = |given: Option<&[FsiMeshState]>, i: usize, own: &FsiMeshState| {
            given.map_or_else(|| own.clone(), |s| s[i].clone())
        };
        let one: Option<Vec<_>> = (self.meshes_1d.iter().enumerate())
            .map(|(i, m)| {
                let s = pick(states.map(|s| s.0), i, &m.state);
                Some((m.place(mode, &s)?, s))
            })
            .collect();
        let two: Option<Vec<_>> = (self.meshes_2d.iter().enumerate())
            .map(|(i, m)| {
                let s = pick(states.map(|s| s.1), i, &m.state);
                Some((m.place(&s)?, s))
            })
            .collect();
        let (Some(one), Some(two)) = (one, two) else {
            return false;
        };
        let (at_1d, at_2d) = self.mesh_starts();
        for (i, ((placed, normals), s)) in one.into_iter().enumerate() {
            self.put_markers(at_1d[i], &placed);
            (self.meshes_1d[i].normals, self.meshes_1d[i].state) = (normals, s);
        }
        for (i, ((placed, _), s)) in two.into_iter().enumerate() {
            self.put_markers(at_2d[i], &placed);
            self.meshes_2d[i].state = s;
        }
        self.directions = mode;
        true
    }

    /// `StoreSolidForces` for the meshes: the fluid force (N) on each node of the 1-D and of the
    /// 2-D meshes in the last force evaluation of the last step, zero before it.
    pub fn mesh_forces(&self) -> (Vec<FsiMeshForce>, Vec<FsiMeshForce>) {
        let force = |f: &Vec<Vec3>| FsiMeshForce { force: f.clone() };
        (
            self.meshes_1d.iter().map(|m| force(&m.forces)).collect(),
            self.meshes_2d.iter().map(|m| force(&m.forces)).collect(),
        )
    }

    // CalcFeaMesh1DForces and CalcFeaMesh2DForces from the derivatives in original order.
    pub(super) fn forces_on_nodes(
        &self,
        derivatives: &[[f64; 4]],
        implicit: bool,
    ) -> Option<[Vec<Vec<Vec3>>; 2]> {
        let (at_1d, at_2d) = self.mesh_starts();
        let mass = self.marker_mass;
        let one = (self.meshes_1d.iter().zip(at_1d))
            .map(|(m, at)| m.node_forces(&derivatives[at..at + m.num_markers()], mass, implicit))
            .collect::<Option<_>>()?;
        let two = (self.meshes_2d.iter().zip(at_2d))
            .map(|(m, at)| m.node_forces(&derivatives[at..at + m.num_markers()], mass, implicit))
            .collect::<Option<_>>()?;
        Some([one, two])
    }

    pub(super) fn store_mesh_forces(&mut self, [one, two]: [Vec<Vec<Vec3>>; 2]) {
        for (m, f) in self.meshes_1d.iter_mut().zip(one) {
            m.forces = f;
        }
        for (m, f) in self.meshes_2d.iter_mut().zip(two) {
            m.forces = f;
        }
    }

    /// `SetActiveDomainMesh1D`: the active box about each node of 1-D mesh `i`, along the absolute
    /// axes (m). False, unchanged, for an unknown mesh or an inverted or non-finite box.
    pub fn set_active_domain_mesh_1d(&mut self, i: usize, min: Vec3, max: Vec3) -> bool {
        let slot = self.meshes_1d.get_mut(i).map(|m| &mut m.active_box);
        super::set_box(slot, min, max) && self.forget_neighbors()
    }

    /// `SetActiveDomainMesh2D`, as [Self::set_active_domain_mesh_1d].
    pub fn set_active_domain_mesh_2d(&mut self, i: usize, min: Vec3, max: Vec3) -> bool {
        let slot = self.meshes_2d.get_mut(i).map(|m| &mut m.active_box);
        super::set_box(slot, min, max) && self.forget_neighbors()
    }

    pub(super) fn forget_neighbors(&mut self) -> bool {
        self.neighbors = None;
        true
    }

    /// `SetBcePattern1D` and `SetBcePattern2D` for the meshes that a coupling adds later
    /// ([crate::fsi::FsiSystem::add_fea_mesh_1d]): the pattern and whether the central markers are
    /// left out.
    pub fn set_bce_pattern_1d(&mut self, pattern: crate::bce::CablePattern, remove_center: bool) {
        self.pattern_1d = (pattern, remove_center);
    }

    pub fn set_bce_pattern_2d(&mut self, pattern: crate::bce::ShellPattern, remove_center: bool) {
        self.pattern_2d = (pattern, remove_center);
    }

    pub fn num_meshes_1d(&self) -> usize {
        self.meshes_1d.len()
    }

    pub fn num_meshes_2d(&self) -> usize {
        self.meshes_2d.len()
    }
}

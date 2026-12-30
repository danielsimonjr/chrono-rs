//! HMMWV flexible tire assembly and bounded vehicle stepping.
use super::{
    ContactMethod, Couplings, ModelError, ModelVehicle, SteeringKind, System, TireKind, Train,
    Vec3, VehicleModel, WheeledVehicle,
};
use crate::{
    ancf_core::{ContactMaterial, ContactSettings as MeshContact, Mesh},
    fea::step::Element,
    physics::{HertzMaterial, Material, SmcMaterial},
    tire_fea::{
        links::{ContactSettings, ContactSurface, TireAssembly, TireOptions},
        Shell, TireSpec, WheelFrame,
    },
    wheel::Side,
};

/// One initialized tire, with its mounting frame and the requested collision family.
/// This is an initial condition. Its FEA spindle is not advanced by the wheeled solver.
#[derive(Clone, Debug)]
pub struct MountedTire {
    pub frame: WheelFrame,
    pub contact: ContactSettings,
    pub assembly: TireAssembly,
}

impl VehicleModel {
    /// HMMWV::SetTireContactSurfaceType. Defaults to a 1 cm node cloud in family 13.
    pub fn set_tire_contact_surface_type(&mut self, settings: ContactSettings) -> bool {
        if !matches!(self.name(), "HMMWV_Full" | "HMMWV_Reduced")
            || !settings.size.is_finite()
            || settings.size < 0.
            || settings.family >= 15
        {
            return false;
        }
        self.tire_surface = settings;
        true
    }

    /// Exclude one collision family on the fixed box in HMMWV tire contact queries and runs
    /// (`ChCollisionModel::DisallowCollisionsWith`). None restores the default
    /// unfiltered box. A refused setting leaves the previous filter intact.
    pub fn set_tire_ground_exclusion(&mut self, family: Option<u8>) -> bool {
        let mut ground = crate::collision::CollisionModel::default();
        if !matches!(self.name(), "HMMWV_Full" | "HMMWV_Reduced")
            || family.is_some_and(|f| !ground.disallow_collisions_with(f.into()))
        {
            return false;
        }
        self.tire_ground_mask = ground.family_mask();
        true
    }

    pub(super) fn deformable_spec(&self) -> Option<TireSpec> {
        if !matches!(self.name(), "HMMWV_Full" | "HMMWV_Reduced") {
            return None;
        }
        Some(match self.options.tire {
            TireKind::Ancf => TireSpec::hmmwv_ancf(false),
            TireKind::Ancf4Lumped => TireSpec::hmmwv_ancf4_lumped(40, 1, 2, 2),
            TireKind::Reissner => TireSpec::hmmwv_reissner(),
            _ => return None,
        })
    }

    /// Initialize HMMWV FEA tires in front-left, front-right, rear-left, rear-right order.
    /// Requires SMC. Returns mesh, pressure, contact geometry and rim links on the
    /// actual initial spindle frames. The assemblies do not provide coupled vehicle stepping.
    pub fn initialize_deformable_tires(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
    ) -> Result<[MountedTire; 4], ModelError> {
        let spec = self.deformable_spec().ok_or(ModelError::NoTireClass)?;
        let mut world = System::new(-9.81 * Vec3::Z);
        if self.options.contact_method != ContactMethod::Smc
            || !world.set_smc(Some(Default::default()))
        {
            return Err(ModelError::Invalid);
        }
        let mut train = Train::default();
        let mut links = Couplings::default();
        let car =
            self.initialize_components((&mut world, &mut train, &mut links), files, None, true)?;
        self.mount_deformable_tires(&world, &car, [&spec; 2])
    }

    fn mount_deformable_tires(
        &self,
        world: &System,
        car: &WheeledVehicle,
        specs: [&TireSpec; 2],
    ) -> Result<[MountedTire; 4], ModelError> {
        let options = TireOptions {
            contact: Some(self.tire_surface),
            ..Default::default()
        };
        let mount = |axle, side| {
            let spindle = car.spindle(world, axle, side).ok_or(ModelError::Invalid)?;
            let frame = WheelFrame {
                position: spindle.frame.position,
                rotation: spindle.frame.rotation,
                velocity: spindle.velocity,
                angular_velocity: spindle.angular_velocity,
            };
            // Both HMMWV classes have single wheels centered on the spindle.
            let assembly = specs[axle]
                .assemble(&frame, 0., &options, self.compiled_quirks)
                .map_err(|_| ModelError::Invalid)?;
            Ok::<_, ModelError>(MountedTire {
                frame,
                contact: self.tire_surface,
                assembly,
            })
        };
        Ok([
            mount(0, Side::Left)?,
            mount(0, Side::Right)?,
            mount(1, Side::Left)?,
            mount(1, Side::Right)?,
        ])
    }
}

/// A flexible shell tire in the coupled vehicle system. The tire nodes retain
/// their assembly order. The last node carries the stationary test surface.
#[derive(Clone, Copy, Debug)]
pub struct CoupledTire {
    pub mesh: usize,
    pub ground_node: usize,
}

/// Initial contact of one mounted tire with the stationary box.
#[derive(Clone, Copy, Debug)]
pub struct InitialTireContact {
    pub contacts: usize,
    /// Force on the box in world axes (N).
    pub ground_force: [f64; 3],
}

impl VehicleModel {
    /// Evaluate SMC contact on the four stock tires, in the order of
    /// [Self::initialize_deformable_tires], without stepping the vehicle.
    /// Ground is the box of [Self::initialize_ancf4_tires]. The contact law
    /// uses the initial ChSystem step (0.04 s). No structural solve is made.
    pub fn initial_tire_contacts(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        ground: (Vec3, Vec3),
    ) -> Result<[InitialTireContact; 4], ModelError> {
        let mut results = Vec::with_capacity(4);
        for tire in self.initialize_deformable_tires(files)? {
            let mut assembly = tire.assembly;
            let mut mesh = assembly
                .shell_nodes(Vec3::ZERO)
                .map_err(|_| ModelError::Invalid)?;
            let id = self.install_tire_contact(&mut mesh, &mut assembly, ground)?;
            mesh.evaluate_tire_contacts(0.04)
                .map_err(|_| ModelError::Invalid)?;
            results.push(InitialTireContact {
                contacts: mesh.contacts().len(),
                ground_force: mesh.contact_force(id).ok_or(ModelError::Invalid)?.0,
            });
        }
        results.try_into().map_err(|_| ModelError::Invalid)
    }

    fn install_tire_contact(
        &self,
        mesh: &mut Mesh<Element>,
        assembly: &mut TireAssembly,
        (centre, lengths): (Vec3, Vec3),
    ) -> Result<usize, ModelError> {
        let smc = Default::default();
        let mut ground = crate::collision::CollisionModel::default();
        ground.set_family_mask(self.tire_ground_mask);
        let enabled = ground
            .collides_with(self.tire_surface.family.into())
            .ok_or(ModelError::Invalid)?;
        let refused = |_| ModelError::Invalid;
        let m = assembly.contact_material.ok_or(ModelError::Invalid)?;
        let material = ContactMaterial {
            material: Material {
                friction: Some(m.friction.static_friction.into()),
                restitution: Some(m.friction.restitution.into()),
                ..Default::default()
            },
            hertz: HertzMaterial {
                young: m.young_modulus.into(),
                poisson: m.poisson_ratio.into(),
            },
            smc: SmcMaterial {
                kn: m.kn.into(),
                kt: m.kt.into(),
                gn: m.gn.into(),
                gt: m.gt.into(),
                ..Default::default()
            },
        };
        mesh.set_contact(MeshContact {
            smc,
            envelope: 0.,
            margin: 0.01,
        })
        .map_err(refused)?;
        match assembly.contact.take().ok_or(ModelError::Invalid)? {
            ContactSurface::Nodes(radius) => {
                let ids: Vec<_> = (0..assembly.mesh.nodes.len()).collect();
                mesh.add_node_cloud(&ids, radius, material)
                    .map_err(refused)?;
            }
            ContactSurface::Faces(faces, radius) => {
                mesh.add_tire_triangles(faces, radius, material)
                    .map_err(refused)?;
            }
        }
        let ground_node = mesh
            .add_rotation_node(
                [centre.x, centre.y, centre.z],
                [1., 0., 0., 0.],
                [0.; 3],
                [0.; 3],
                true,
            )
            .map_err(refused)?;
        mesh.set_node_mass(ground_node, 1., [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]])
            .map_err(refused)?;
        mesh.add_tire_ground(ground_node, [lengths.x, lengths.y, lengths.z], enabled)
            .map_err(refused)?;
        Ok(ground_node)
    }

    /// Lumped-only variant of [Self::initialize_ancf4_tires].
    pub fn initialize_lumped_tires(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        resolution: [usize; 4],
        ground: (Vec3, Vec3),
    ) -> Result<(ModelVehicle, [CoupledTire; 4]), ModelError> {
        self.initialize_lumped_tires_by_axle(files, [resolution; 2], ground)
    }

    /// Install four stock 40/1/2/2 lumped ANCF4 tires on HMMWV_Reduced or HMMWV_Full.
    /// Requires SMC node clouds and the fixed box of [Self::initialize_ancf4_tires].
    /// Each independent mesh is limited to 400 single-layer shells and 441 nodes.
    /// Meshes cannot be enlarged, edited or joined to one another. The ordinary
    /// matrix and factor limits still apply when stepping.
    pub fn initialize_stock_lumped_tires(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        ground: (Vec3, Vec3),
    ) -> Result<(ModelVehicle, [CoupledTire; 4]), ModelError> {
        if !matches!(self.name(), "HMMWV_Reduced" | "HMMWV_Full")
            || self.options.tire != TireKind::Ancf4Lumped
            || self.tire_surface.surface != crate::tire_fea::links::ContactSurfaceType::NodeCloud
        {
            return Err(ModelError::Unsupported(
                "stock lumped tires require HMMWV ANCF4 lumped node clouds",
            ));
        }
        self.coupled_tires(files, None, ground, Shell::Ancf4)
    }

    /// Select the lumped ANCF4 tire grid separately on the front and rear axles.
    /// Resolution order and ground follow [Self::initialize_ancf4_tires]. The
    /// 1024-element limit applies to the four tires together.
    pub fn initialize_lumped_tires_by_axle(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        resolutions: [[usize; 4]; 2],
        ground: (Vec3, Vec3),
    ) -> Result<(ModelVehicle, [CoupledTire; 4]), ModelError> {
        if self.options.tire != TireKind::Ancf4Lumped {
            return Err(ModelError::NoTireClass);
        }
        self.coupled_tires(files, Some(resolutions), ground, Shell::Ancf4)
    }

    /// Install four pressure-loaded HMMWV ANCF4 tires (layered or lumped) with point and
    /// slope links on the vehicle spindles. Resolution is circumference, bead,
    /// sidewall and tread divisions as in SetMeshResolution. The portable
    /// aggregate limit is 1024 elements. Requires SMC node clouds or swept triangle surfaces.
    ///
    /// Ground is one stationary, axis-aligned box (centre and side lengths
    /// in m) with default SMC material. Each mesh evaluates only its own
    /// contacts against this box. [Self::set_tire_ground_exclusion] filters
    /// these pairs at installation. Sum the four ground reactions for the
    /// total. The tire handles are in FL, FR, RL, RR order.
    pub fn initialize_ancf4_tires(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        resolution: [usize; 4],
        ground: (Vec3, Vec3),
    ) -> Result<(ModelVehicle, [CoupledTire; 4]), ModelError> {
        self.coupled_tires(files, Some([resolution; 2]), ground, Shell::Ancf4)
    }

    /// Install four pressure-loaded HMMWV Reissner tires. Each rotation node
    /// on the rim is fixed to the spindle with a single frame mate.
    /// Resolution, contact, ground and storage limits are as for
    /// [Self::initialize_ancf4_tires]. The stock 90-sector tire exceeds them.
    pub fn initialize_reissner_tires(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        resolution: [usize; 4],
        ground: (Vec3, Vec3),
    ) -> Result<(ModelVehicle, [CoupledTire; 4]), ModelError> {
        self.coupled_tires(files, Some([resolution; 2]), ground, Shell::Reissner)
    }

    fn coupled_tires(
        &self,
        files: &dyn Fn(&str) -> Option<String>,
        resolutions: Option<[[usize; 4]; 2]>,
        ground: (Vec3, Vec3),
        shell: Shell,
    ) -> Result<(ModelVehicle, [CoupledTire; 4]), ModelError> {
        let spec = self
            .deformable_spec()
            .filter(|spec| spec.shell == shell)
            .ok_or(ModelError::NoTireClass)?;
        if self.options.contact_method != ContactMethod::Smc {
            return Err(ModelError::Unsupported("coupled tires require SMC"));
        }
        if self.tire_surface.size <= 0. {
            return Err(ModelError::Invalid);
        }
        // Two tires per axle, two symmetric halves per tire. Bound each
        // dimension before multiplication, including on 32-bit targets.
        const PORTABLE_ELEMENTS: usize = 1024;
        let mut total = 0;
        let mut specs = [spec.clone(), spec];
        for (spec, [circ, bead, side, tread]) in
            specs.iter_mut().zip(resolutions.into_iter().flatten())
        {
            if circ < 3
                || [circ, bead, side, tread]
                    .iter()
                    .any(|n| !(1..=PORTABLE_ELEMENTS).contains(n))
            {
                return Err(ModelError::Invalid);
            }
            total += 4 * circ * (bead + side + tread);
            if total > PORTABLE_ELEMENTS {
                return Err(ModelError::Invalid);
            }
            spec.set_divisions(circ, bead, side, tread)
                .map_err(|_| ModelError::Invalid)?;
        }
        let mut world = System::new(-9.81 * Vec3::Z);
        let smc = Default::default();
        if !world.set_smc(Some(smc)) {
            return Err(ModelError::Invalid);
        }
        let mut train = Train::default();
        let mut links = Couplings::default();
        let vehicle =
            self.initialize_components((&mut world, &mut train, &mut links), files, None, true)?;
        // The Full Pitman arm uses a revolute-spherical idler. Its compiled
        // plane row changes the front spindle velocities even in free flight.
        if self.compiled_quirks
            && matches!(
                self.options.steering,
                SteeringKind::PitmanArm | SteeringKind::PitmanArmShafts
            )
        {
            world.set_compiled_quirks(crate::physics::CompiledQuirks {
                revolute_spherical_jacobian: true,
                ..world.compiled_quirks()
            });
        }
        let tires = self.mount_deformable_tires(&world, &vehicle, specs.each_ref())?;
        let mut installed = Vec::new();
        let hubs = vehicle.axles().flat_map(|a| a.spindles());
        for (hub, tire) in hubs.zip(tires) {
            let mut assembly = tire.assembly;
            let mut mesh = assembly
                .shell_mesh(world.gravity, self.compiled_quirks)
                .map_err(|_| ModelError::Invalid)?;
            // Replay the compiled Euler damping convention only when requested.
            mesh.set_compiled_quirks(self.compiled_quirks);
            let ground_node = self.install_tire_contact(&mut mesh, &mut assembly, ground)?;
            let mesh = if resolutions.is_none() {
                world.add_shell_component(mesh)
            } else {
                world.add_mesh(mesh)
            }
            .ok_or(ModelError::Invalid)?;
            for c in assembly.rim {
                if c.fixed {
                    let link = world
                        .mate_fix_link(mesh, c.node, hub)
                        .ok_or(ModelError::Invalid)?;
                    world.add_mesh_link(mesh, link).ok_or(ModelError::Invalid)?;
                } else {
                    for link in [
                        world.node_frame_link(mesh, c.node, hub, None),
                        world.node_slope_frame_link(mesh, c.node, hub, None),
                    ] {
                        world
                            .add_mesh_link(mesh, link.ok_or(ModelError::Invalid)?)
                            .ok_or(ModelError::Invalid)?;
                    }
                }
            }
            installed.push(CoupledTire { mesh, ground_node });
        }
        Ok((
            ModelVehicle {
                world,
                train,
                links,
                vehicle,
            },
            installed.try_into().map_err(|_| ModelError::Invalid)?,
        ))
    }
}

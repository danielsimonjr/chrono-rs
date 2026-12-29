//! HMMWV::Initialize for flexible tires, up to and including the rim links.
use super::{ContactMethod, Couplings, ModelError, System, TireKind, Train, Vec3, VehicleModel};
use crate::{
    tire_fea::{
        links::{ContactSettings, TireAssembly, TireOptions},
        TireSpec, WheelFrame,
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
            || settings.family > 15
        {
            return false;
        }
        self.tire_surface = settings;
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
        let options = TireOptions {
            contact: Some(self.tire_surface),
            ..Default::default()
        };
        let mount = |axle, side| {
            let spindle = car.spindle(&world, axle, side).ok_or(ModelError::Invalid)?;
            let frame = WheelFrame {
                position: spindle.frame.position,
                rotation: spindle.frame.rotation,
                velocity: spindle.velocity,
                angular_velocity: spindle.angular_velocity,
            };
            // Both HMMWV classes have single wheels centered on the spindle.
            let assembly = spec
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

//! Wheel mass properties are already part of the serialized spindle.
//! Recreate only the mounts and tire parameters on restore.
use super::handling::{read_state, write_state};
use super::{
    DiscMethod, FialaTire, HandlingModel, RigidTire, TMeasyModel, TMeasyState, TMeasyTire, Terrain,
    Tire, Wheel,
};
use crate::{
    archive::{Reader, Writer},
    math::Vec3,
    physics::Body,
    tire::Fiala,
};

// Bit 4 appends one f64 only when TMeasy retained a compressed radius.
// Old records and unloaded wheels start with the tire's free radius.
const RADIUS: u8 = 0x10;
// Bit 5 appends five vertical coefficients and 13 pairs of measured
// handling values after the existing TMeasy record, including any radius.
const FULL: u8 = 0x20;
// Bit 6 saves the last forward axis for ChTire's in-flight slip report.
// Older checkpoints begin with the same +X heading as a newly fitted tire.
const HEADING: u8 = 0x40;

// Bit 7 marks a Pac89, Pac02 or TMsimple tire. Bits 0..1 then give the model
// and bits 2..3 the geometry sampler. Records of the other tires never set it.
const HANDLING: u8 = 0x80;

// The one-step force lag (System::set_tire_force_lag) appends the six lagged
// load components after the record: kind 3 instead of 2 for a TMeasy tire,
// bit 4 for a Fiala or a handling tire. Records without the lag are unchanged.
const LAGGED_TMEASY: u8 = 3;
const LAGGED_HANDLING: u8 = 0x10;
const LAGGED_FIALA: u8 = 0x10;

// A record of a tire with its own step size (System::set_tire_step) starts
// with this tag, a bare rim with the unused sampler 3, and the step in s. The
// record without it follows.
const STEP: u8 = 0x0c;

fn write_lagged(w: &mut Writer, lagged: Option<[Vec3; 2]>) -> Option<()> {
    if let Some([force, moment]) = lagged {
        w.vec3(force)?;
        w.vec3(moment)?;
    }
    Some(())
}

fn read_lagged(r: &mut Reader<'_>, lagged: bool) -> Option<Option<[Vec3; 2]>> {
    if !lagged {
        return Some(None);
    }
    let loads = [r.vec3()?, r.vec3()?];
    loads.iter().all(|v| v.is_finite()).then_some(Some(loads))
}

impl Wheel {
    pub(crate) const MIN_BYTES: usize = 4 + 8 + 1;

    fn read_handling(r: &mut Reader<'_>, spindle: usize, offset: f64, tag: u8) -> Option<Self> {
        if tag & 0x60 != 0 || (tag & LAGGED_HANDLING != 0 && tag & 3 == 3) {
            return None;
        }
        let method = match (tag & 0x0c) >> 2 {
            0 => DiscMethod::Single,
            1 => DiscMethod::FourPoints,
            2 => DiscMethod::Envelope,
            _ => return None,
        };
        let road = if r.bool()? {
            Some(Terrain::read(r)?)
        } else {
            None
        };
        if tag & 3 == 3 {
            let tire = RigidTire::read(r)?;
            return Some(Self {
                method,
                spindle,
                offset,
                road,
                tire: Some(Tire::Rigid(tire)),
                step: None,
            });
        }
        let model = HandlingModel::read(tag & 3, r)?;
        let mut state = read_state(r, model.radius())?;
        state.lagged = read_lagged(r, tag & LAGGED_HANDLING != 0)?;
        Some(Self {
            method,
            spindle,
            offset,
            road,
            tire: Some(Tire::Handling(model, state)),
            step: None,
        })
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.spindle)?;
        w.f64(self.offset)?;
        if let Some(step) = self.step {
            w.u8(STEP)?;
            w.f64(step)?;
        }
        // Bits 0..1 identify the tire, bits 2..3 its geometry sampler.
        // Legacy single-point records keep tags 0, 1 and 2 byte for byte.
        let kind = match &self.tire {
            None => 0,
            Some(Tire::Fiala(_, old)) if old.lagged.is_some() => LAGGED_FIALA | 1,
            Some(Tire::Fiala(..)) => 1,
            Some(Tire::Handling(model, old)) => {
                let lagged = if old.lagged.is_some() {
                    LAGGED_HANDLING
                } else {
                    0
                };
                HANDLING | lagged | model.kind()
            }
            Some(Tire::Rigid(_)) => HANDLING | 3,
            Some(Tire::TMeasy(t, old)) => {
                let radius = if old.radius == t.design.radius {
                    0
                } else {
                    RADIUS
                };
                let full = if t.is_full() { FULL } else { 0 };
                let heading = if old.forward == Vec3::X { 0 } else { HEADING };
                let kind = if old.lagged.is_some() {
                    LAGGED_TMEASY
                } else {
                    2
                };
                kind | radius | full | heading
            }
        };
        let method = match self.method {
            DiscMethod::Single => 0,
            DiscMethod::FourPoints => 1,
            DiscMethod::Envelope => 2,
        };
        w.u8(kind | (method << 2))?;
        if let Some(tire) = &self.tire {
            w.bool(self.road.is_some())?;
            if let Some(road) = &self.road {
                road.write(w)?;
            }
            let (t, lagged) = match tire {
                Tire::Rigid(t) => return t.write(w),
                Tire::Handling(model, old) => {
                    model.write(w)?;
                    write_state(w, old)?;
                    return write_lagged(w, old.lagged);
                }
                Tire::Fiala(t, old) => (t, old.lagged),
                Tire::TMeasy(model, old) => {
                    let t = &model.design;
                    w.f64(t.mass)?;
                    w.vec3(t.inertia)?;
                    for x in [
                        t.radius,
                        t.width,
                        t.rim_radius,
                        t.nominal_load,
                        t.stiffness,
                        t.rolling_resistance,
                        t.friction,
                    ] {
                        w.f64(x)?;
                    }
                    w.bool(t.passenger)?;
                    w.f64(old.bristles[0])?;
                    w.f64(old.bristles[1])?;
                    if kind & RADIUS != 0 {
                        w.f64(old.radius)?;
                    }
                    if kind & HEADING != 0 {
                        w.vec3(old.forward)?;
                    }
                    model.write_parameters(w)?;
                    return write_lagged(w, old.lagged);
                }
            };
            w.f64(t.mass)?;
            w.vec3(t.inertia)?;
            for value in [
                t.radius,
                t.stiffness,
                t.damping,
                t.rolling_resistance,
                t.patch.width,
                t.patch.c_slip,
                t.patch.c_alpha,
                t.patch.u_min,
                t.patch.u_max,
                t.patch.mu_0,
            ] {
                w.f64(value)?;
            }
            w.usize(t.curve.len())?;
            for &[depth, force] in &t.curve {
                w.f64(depth)?;
                w.f64(force)?;
            }
            write_lagged(w, lagged)?;
        }
        Some(())
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let spindle = r.usize()?;
        bodies.get(spindle)?;
        let offset = r.f64()?;
        let tag = r.u8()?;
        if tag != STEP {
            return Self::read_tire(r, spindle, offset, tag);
        }
        let step = r.f64()?;
        let tag = r.u8()?;
        if tag == STEP || tag == 0 || !(step > 0. && step.is_finite()) {
            return None;
        }
        let mut wheel = Self::read_tire(r, spindle, offset, tag)?;
        wheel.step = Some(step);
        Some(wheel)
    }

    fn read_tire(r: &mut Reader<'_>, spindle: usize, offset: f64, tag: u8) -> Option<Self> {
        if tag & HANDLING != 0 {
            return Self::read_handling(r, spindle, offset, tag);
        }
        let saved_radius = tag & RADIUS != 0;
        let tmeasy = matches!(tag & 3, 2 | LAGGED_TMEASY);
        let lagged_fiala = tag & 3 == 1 && tag & (FULL | RADIUS | HEADING) == LAGGED_FIALA;
        if tag & (FULL | RADIUS | HEADING) != 0 && !tmeasy && !lagged_fiala {
            return None;
        }
        let full = tag & FULL != 0;
        let saved_heading = tag & HEADING != 0;
        let method = match (tag & !(FULL | RADIUS | HEADING)) >> 2 {
            0 => DiscMethod::Single,
            1 => DiscMethod::FourPoints,
            2 => DiscMethod::Envelope,
            _ => return None,
        };
        let mut wheel = Self {
            method,
            spindle,
            offset,
            road: None,
            tire: None,
            step: None,
        };
        if tag != 0 {
            let lagged = tag & 3 == LAGGED_TMEASY;
            let tag = if lagged { 2 } else { tag & 3 };
            if tag != 1 && tag != 2 {
                return None;
            }
            if r.bool()? {
                wheel.road = Some(Terrain::read(r)?);
            }
            if tag == 2 {
                let t = TMeasyTire {
                    mass: r.f64()?,
                    inertia: r.vec3()?,
                    radius: r.f64()?,
                    width: r.f64()?,
                    rim_radius: r.f64()?,
                    nominal_load: r.f64()?,
                    stiffness: r.f64()?,
                    rolling_resistance: r.f64()?,
                    friction: r.f64()?,
                    passenger: r.bool()?,
                };
                if !t.valid() {
                    return None;
                }
                let bristles = [r.f64()?, r.f64()?];
                let radius = if saved_radius { r.f64()? } else { t.radius };
                if radius <= 0. || radius > t.radius {
                    return None;
                }
                let forward = if saved_heading { r.vec3()? } else { Vec3::X };
                // Single-point contact uses unnormalized tangents under camber.
                if forward == Vec3::ZERO || forward.norm() > 1. + 1e-10 {
                    return None;
                }
                let model = if full {
                    TMeasyModel::read_parameters(t, r)?
                } else {
                    t.into()
                };
                let lagged = read_lagged(r, lagged)?;
                wheel.tire = Some(Tire::TMeasy(
                    model,
                    TMeasyState {
                        bristles,
                        radius,
                        forward,
                        dpi: 0.,
                        lagged,
                    },
                ));
                return Some(wheel);
            }
            let mut tire = FialaTire {
                mass: r.f64()?,
                inertia: r.vec3()?,
                radius: r.f64()?,
                stiffness: r.f64()?,
                damping: r.f64()?,
                rolling_resistance: r.f64()?,
                patch: Fiala {
                    width: r.f64()?,
                    c_slip: r.f64()?,
                    c_alpha: r.f64()?,
                    u_min: r.f64()?,
                    u_max: r.f64()?,
                    mu_0: r.f64()?,
                },
                curve: Vec::new(),
            };
            let count = r.count(16)?;
            tire.curve.try_reserve_exact(count).ok()?;
            for _ in 0..count {
                tire.curve.push([r.f64()?, r.f64()?]);
            }
            if !tire.valid() {
                return None;
            }
            let mut state = TMeasyState::fresh(tire.radius);
            state.lagged = read_lagged(r, lagged_fiala)?;
            wheel.tire = Some(Tire::Fiala(tire, state));
        }
        Some(wheel)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Vec3, physics::System, wheel::WheelSpec};

    #[test]
    fn restored_mounts_must_refer_to_spindles_and_valid_tire_parameters() {
        let mut world = System::new(Vec3::ZERO);
        let id = world.add_body(Body::new(1., Vec3::Z).unwrap());
        let before = world.checkpoint().unwrap();
        let tire = FialaTire::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json"
        ))
        .unwrap();
        let spec = WheelSpec::from_json(include_str!(
            "../../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
        ))
        .unwrap();
        world.add_wheel(id, spec, -0.2, Some(tire)).unwrap();
        let saved = world.checkpoint().unwrap();
        let mut copy = System::from_checkpoint(&saved).unwrap();
        assert_eq!(saved, copy.checkpoint().unwrap());
        assert!(System::from_checkpoint(&before).unwrap().wheels.is_empty());
        copy.wheels[0].spindle = id + 1;
        assert!(copy.checkpoint().is_none());
        copy.wheels[0].spindle = id;
        let Some(Tire::Fiala(tire, _)) = &mut copy.wheels[0].tire else {
            panic!()
        };
        tire.curve[1][0] = 0.;
        assert!(copy.checkpoint().is_none());
    }

    #[test]
    fn the_tire_force_lag_survives_a_checkpoint() {
        let mut world = System::new(-9.81 * Vec3::Z);
        let id = world.add_body(Body::new(80., 0.45 * Vec3::Z).unwrap());
        let spec = WheelSpec::from_json(include_str!(
            "../../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
        ))
        .unwrap();
        let tire = TMeasyModel::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"
        ))
        .unwrap();
        let wheel = world.add_tmeasy_wheel(id, spec, 0., tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
        for _ in 0..3 {
            world.step(1e-3).unwrap();
        }
        let saved = world.checkpoint().unwrap();
        let mut plain = world.clone();
        assert!(plain.set_tire_force_lag(wheel, false));
        assert_eq!(plain.checkpoint().unwrap().len() + 48, saved.len());
        let mut copy = System::from_checkpoint(&saved).unwrap();
        assert_eq!(copy.tire_force_lag(wheel), Some(true));
        assert_eq!(copy.checkpoint().unwrap(), saved);
        // The restored wheel applies the same lagged load in the next step.
        world.step(1e-3).unwrap();
        copy.step(1e-3).unwrap();
        assert_eq!(
            world.body(id).unwrap().velocity,
            copy.body(id).unwrap().velocity
        );
    }

    /// A tire that leaves the terrain so fast that the damping outweighs the spring has no contact, and the force of the
    /// step before does not act on the spindle either (ChTMeasyTire.cpp:144, ChForceElementTire.cpp:51).
    #[test]
    fn a_tire_that_leaves_the_terrain_drops_its_lagged_force() {
        let mut world = System::new(-9.81 * Vec3::Z);
        let id = world.add_body(Body::new(80., 0.45 * Vec3::Z).unwrap());
        let spec = WheelSpec::from_json(include_str!(
            "../../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
        ))
        .unwrap();
        let tire = TMeasyModel::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_TMeasyTire.json"
        ))
        .unwrap();
        let wheel = world.add_tmeasy_wheel(id, spec, 0., tire).unwrap();
        assert!(world.set_tire_force_lag(wheel, true));
        for _ in 0..2 {
            world.step(1e-3).unwrap();
        }
        let fall = |mut world: System, speed: f64| {
            world.body_mut(id).unwrap().velocity = speed * Vec3::Z;
            world.step(1e-3).unwrap();
            world.body(id).unwrap().velocity.z - speed
        };
        // At 1 m/s the tire still pushes with the force of the last step; at 50 m/s only gravity acts.
        assert!(fall(world.clone(), 1.) > 0.);
        assert!((fall(world, 50.) + 9.81e-3).abs() < 1e-13);
    }

    /// ChFialaTire::Synchronize keeps `in_contact` while the damping outweighs the spring (ChFialaTire.cpp:96), so
    /// that ChForceElementTire::GetTireForce applies the force of the last Advance one more time, and zero after it.
    #[test]
    fn a_fiala_tire_applies_its_force_one_step_late() {
        let mut world = System::new(-9.81 * Vec3::Z);
        let id = world.add_body(Body::new(80., 0.45 * Vec3::Z).unwrap());
        let spec = WheelSpec::from_json(include_str!(
            "../../../data/vehicle/hmmwv/wheel/HMMWV_Wheel.json"
        ))
        .unwrap();
        let tire = FialaTire::from_json(include_str!(
            "../../../data/vehicle/hmmwv/tire/HMMWV_FialaTire.json"
        ))
        .unwrap();
        let wheel = world.add_wheel(id, spec, 0., Some(tire)).unwrap();
        assert_eq!(world.tire_force_lag(wheel), Some(false));
        assert!(world.set_tire_force_lag(wheel, true));
        assert_eq!(world.tire_force_lag(wheel), Some(true));
        // The first step applies no tire force, the second one that of the first state.
        let load = world.tire_report(wheel).unwrap().force;
        assert!(load.z > 1000.);
        world.step(1e-3).unwrap();
        assert!((world.body(id).unwrap().velocity.z + 9.81e-3).abs() < 1e-15);
        assert_eq!(world.tire_lagged_loads(wheel).unwrap()[0], load);
        let saved = world.checkpoint().unwrap();
        let mut plain = world.clone();
        assert!(plain.set_tire_force_lag(wheel, false));
        assert_eq!(plain.checkpoint().unwrap().len() + 48, saved.len());
        let mut copy = System::from_checkpoint(&saved).unwrap();
        assert_eq!(copy.checkpoint().unwrap(), saved);
        let speed = 50. * Vec3::Z;
        let mass = copy.body(id).unwrap().mass();
        for push in [load.z, 0.] {
            copy.body_mut(id).unwrap().velocity = speed;
            copy.step(1e-3).unwrap();
            let change = copy.body(id).unwrap().velocity.z - speed.z;
            assert!((change - (push / mass - 9.81) * 1e-3).abs() < 1e-13);
        }
        // A Fiala tire has no bristles to restore.
        let loads = Some([Vec3::X, Vec3::Y]);
        assert!(!world.set_tmeasy_history(wheel, [1e-3, 0.], loads));
        assert!(!world.set_tmeasy_history(wheel, [0.; 2], None));
        assert_eq!(world.checkpoint().unwrap(), saved);
        assert!(world.set_tmeasy_history(wheel, [0.; 2], loads));
        assert_eq!(world.tire_lagged_loads(wheel), loads);
    }
}

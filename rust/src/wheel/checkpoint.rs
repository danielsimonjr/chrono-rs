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

impl Wheel {
    pub(crate) const MIN_BYTES: usize = 4 + 8 + 1;

    fn read_handling(r: &mut Reader<'_>, spindle: usize, offset: f64, tag: u8) -> Option<Self> {
        if tag & 0x70 != 0 {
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
            });
        }
        let model = HandlingModel::read(tag & 3, r)?;
        let state = read_state(r, model.radius())?;
        Some(Self {
            method,
            spindle,
            offset,
            road,
            tire: Some(Tire::Handling(model, state)),
        })
    }

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.spindle)?;
        w.f64(self.offset)?;
        // Bits 0..1 identify the tire, bits 2..3 its geometry sampler.
        // Legacy single-point records keep tags 0, 1 and 2 byte for byte.
        let kind = match &self.tire {
            None => 0,
            Some(Tire::Fiala(_)) => 1,
            Some(Tire::Handling(model, _)) => HANDLING | model.kind(),
            Some(Tire::Rigid(_)) => HANDLING | 3,
            Some(Tire::TMeasy(t, old)) => {
                let radius = if old.radius == t.design.radius {
                    0
                } else {
                    RADIUS
                };
                let full = if t.is_full() { FULL } else { 0 };
                let heading = if old.forward == Vec3::X { 0 } else { HEADING };
                2 | radius | full | heading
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
            let t = match tire {
                Tire::Rigid(t) => return t.write(w),
                Tire::Handling(model, old) => {
                    model.write(w)?;
                    return write_state(w, old);
                }
                Tire::Fiala(t) => t,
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
                    return model.write_parameters(w);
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
        }
        Some(())
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let spindle = r.usize()?;
        bodies.get(spindle)?;
        let offset = r.f64()?;
        let tag = r.u8()?;
        if tag & HANDLING != 0 {
            return Self::read_handling(r, spindle, offset, tag);
        }
        let saved_radius = tag & RADIUS != 0;
        if tag & (FULL | RADIUS | HEADING) != 0 && (tag & 3) != 2 {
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
        };
        if tag != 0 {
            let tag = tag & 3;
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
                wheel.tire = Some(Tire::TMeasy(
                    model,
                    TMeasyState {
                        bristles,
                        radius,
                        forward,
                        dpi: 0.,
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
            wheel.tire = Some(Tire::Fiala(tire));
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
        let Some(Tire::Fiala(tire)) = &mut copy.wheels[0].tire else {
            panic!()
        };
        tire.curve[1][0] = 0.;
        assert!(copy.checkpoint().is_none());
    }
}

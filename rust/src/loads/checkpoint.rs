//! Persistent-load records in the optional rigid-system checkpoint trailer.
use super::{
    step::LoadKind, BodyInertiaLoad, BodyLoad, BodyLoadable, Bushing, LoadCustom, Matrix6,
    Modulation, SystemLoad,
};
use crate::{
    archive::{Reader, Writer},
    math::{Frame, Vec3},
    physics::{Body, System},
};

impl Modulation {
    pub(crate) fn write(self, w: &mut Writer) -> Option<()> {
        match self {
            Self::Constant(value) => {
                w.u8(0)?;
                w.f64(value)
            }
            Self::Ramp { intercept, slope } => {
                w.u8(1)?;
                w.f64(intercept)?;
                w.f64(slope)
            }
            Self::Sine {
                amplitude,
                frequency_hz,
                phase,
                shift,
            } => {
                w.u8(2)?;
                w.f64(amplitude)?;
                w.f64(frequency_hz)?;
                w.f64(phase)?;
                w.f64(shift)
            }
            Self::SineStep {
                start,
                end,
                from,
                to,
            } => {
                w.u8(3)?;
                w.f64(start)?;
                w.f64(end)?;
                w.f64(from)?;
                w.f64(to)
            }
        }
    }

    pub(crate) fn read(r: &mut Reader<'_>) -> Option<Self> {
        Some(match r.u8()? {
            0 => Self::Constant(r.f64()?),
            1 => Self::Ramp {
                intercept: r.f64()?,
                slope: r.f64()?,
            },
            2 => Self::Sine {
                amplitude: r.f64()?,
                frequency_hz: r.f64()?,
                phase: r.f64()?,
                shift: r.f64()?,
            },
            3 => Self::SineStep {
                start: r.f64()?,
                end: r.f64()?,
                from: r.f64()?,
                to: r.f64()?,
            },
            _ => return None,
        })
    }
}

impl BodyLoad {
    // Body index, vector, four flags, modulation tag and at least one scalar.
    pub(crate) const MIN_BYTES: usize = 4 + 24 + 4 + 1 + 8;

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.body)?;
        w.vec3(self.vector)?;
        w.bool(self.local)?;
        // 0 no point, 1 a point, 2 the compiled frame of a torque pair (records with 2 are not read by older readers).
        match (self.point, self.compiled_frame) {
            (Some(point), _) => {
                w.u8(1)?;
                w.vec3(point)?;
            }
            (None, Some(frame)) => {
                w.u8(2)?;
                w.quat(frame)?;
            }
            (None, None) => w.u8(0)?,
        }
        w.bool(self.point_local)?;
        w.bool(self.reaction.is_some())?;
        if let Some(other) = self.reaction {
            w.usize(other)?;
        }
        self.modulation.write(w)
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let (body, vector, local) = (r.usize()?, r.vec3()?, r.bool()?);
        let (point, compiled_frame) = match r.u8()? {
            0 => (None, None),
            1 => (Some(r.vec3()?), None),
            2 => (None, Some(r.quat()?)),
            _ => return None,
        };
        let load = Self {
            body,
            vector,
            local,
            point,
            point_local: r.bool()?,
            reaction: if r.bool()? { Some(r.usize()?) } else { None },
            modulation: Modulation::read(r)?,
            compiled_frame,
        };
        load.valid(bodies).then_some(load)
    }
}

fn write_frame(w: &mut Writer, frame: Frame) -> Option<()> {
    w.vec3(frame.position)?;
    w.quat(frame.rotation)
}

fn read_frame(r: &mut Reader<'_>) -> Option<Frame> {
    // Do not normalize an archived rotation. Preserve the exact bits so
    // replay follows the same trajectory and invalid quaternions fail.
    Some(Frame {
        position: r.vec3()?,
        rotation: r.quat()?,
    })
}

fn read_matrix(r: &mut Reader<'_>) -> Option<Matrix6> {
    let mut matrix = [[0.0; 6]; 6];
    for value in matrix.iter_mut().flatten() {
        *value = r.f64()?;
    }
    Some(matrix)
}

impl Bushing {
    // Body pair, three frames, two matrices, preload, yield flag and history.
    pub(crate) const MIN_BYTES: usize = 8 + 8 * (3 * 7 + 2 * 36 + 6 + 3) + 1;

    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.a)?;
        w.usize(self.b)?;
        write_frame(w, self.local_a)?;
        write_frame(w, self.local_b)?;
        for value in self.stiffness.iter().chain(&self.damping).flatten() {
            w.f64(*value)?;
        }
        write_frame(w, self.neutral)?;
        for value in self.preload {
            w.f64(value)?;
        }
        // Bit 0: yield limits follow. Bit 1: the damping acts once. Bit 2: compiled quirks.
        w.u8(u8::from(self.yield_force.is_some())
            | (u8::from(self.consistent_damping) << 1)
            | (u8::from(self.compiled_quirks) << 2))?;
        if let Some(yield_force) = self.yield_force {
            w.vec3(yield_force)?;
        }
        w.vec3(self.plastic)
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let mut mount = Self {
            a: r.usize()?,
            b: r.usize()?,
            local_a: read_frame(r)?,
            local_b: read_frame(r)?,
            stiffness: read_matrix(r)?,
            damping: read_matrix(r)?,
            neutral: read_frame(r)?,
            preload: [0.0; 6],
            yield_force: None,
            plastic: crate::math::Vec3::ZERO,
            consistent_damping: false,
            compiled_quirks: false,
        };
        for value in &mut mount.preload {
            *value = r.f64()?;
        }
        let flags = r.u8()?;
        if flags > 7 {
            return None;
        }
        mount.consistent_damping = flags & 2 != 0;
        mount.compiled_quirks = flags & 4 != 0;
        if flags & 1 != 0 {
            mount.yield_force = Some(r.vec3()?);
        }
        mount.plastic = r.vec3()?;
        mount.valid(bodies).then_some(mount)
    }
}

impl SystemLoad {
    /// The fewest bytes of a record with its kind: the kind, the body, 13 numbers and five flags.
    pub(crate) const MIN_MIXED_BYTES: usize = 1 + 4 + 13 * 8 + 5;

    fn inertia(&self) -> Option<(BodyInertiaLoad, bool)> {
        match &self.kind {
            LoadKind::Custom(load) => Some((load.model().inertia_load()?, load.compiled_quirks())),
            LoadKind::Hydrodynamic(_) => None,
        }
    }

    /// Whether [Self::write] has a record for the load: another custom load is code.
    pub(crate) fn has_record(&self) -> bool {
        self.is_hydrodynamic() || self.inertia().is_some()
    }

    /// The record of a ChLoadBodyInertia.
    pub(super) fn write_inertia(&self, w: &mut Writer) -> Option<()> {
        let (load, quirks) = self.inertia()?;
        w.usize(*self.bodies.first()?)?;
        w.vec3(load.offset)?;
        w.f64(load.mass)?;
        load.inertia
            .as_flattened()
            .iter()
            .try_for_each(|&v| w.f64(v))?;
        w.bool(load.damping_matrix)?;
        w.bool(load.stiffness_matrix)?;
        w.bool(load.gyroscopic_torque)?;
        w.bool(load.compiled_quirks)?;
        w.bool(quirks)
    }
}

impl System {
    /// Read a record of [SystemLoad::write_inertia] and add its load.
    pub(crate) fn read_inertia_load(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let id = r.usize()?;
        let (offset, mass) = (r.vec3()?, r.f64()?);
        let mut tensor = [[0.; 3]; 3];
        for v in tensor.as_flattened_mut() {
            *v = r.f64()?;
        }
        let mut model = BodyInertiaLoad::new(offset, mass, Vec3::ZERO, Vec3::ZERO)?;
        model.set_inertia(tensor)?;
        model.damping_matrix = r.bool()?;
        model.stiffness_matrix = r.bool()?;
        model.gyroscopic_torque = r.bool()?;
        model.compiled_quirks = r.bool()?;
        let quirks = r.bool()?;
        let on = BodyLoadable::from_body(self.bodies().get(id)?, 0)?;
        let mut load = LoadCustom::new(vec![on], Box::new(model))?;
        load.set_compiled_quirks(quirks);
        self.add_custom_load(&[id], load).map(|_| ())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::Vec3;

    #[test]
    fn rejects_invalid_modulation_tags_and_incomplete_values() {
        for tag in [0, 1, 2, 3, 255] {
            let mut writer = Writer::new(*b"TEST");
            writer.u8(tag).unwrap();
            let bytes = writer.finish();
            let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
            assert!(Modulation::read(&mut reader).is_none());
        }
    }

    #[test]
    fn bushing_flags_survive_in_every_combination() {
        let bodies = [0., 1.].map(|x| Body::new(1., Vec3::X * x).unwrap());
        let mut stiffness = [[0.; 6]; 6];
        (0..3).for_each(|i| stiffness[i][i] = 5.);
        let mut mount =
            Bushing::new(0, 1, Frame::IDENTITY, stiffness, [[0.; 6]; 6], &bodies).unwrap();
        for (limit, once, quirks) in [
            (None, false, false),
            (None, true, true),
            (Some(2.), false, true),
            (Some(2.), true, false),
        ] {
            mount.yield_force = limit.map(|f| Vec3::new(f, f, f));
            mount.consistent_damping = once;
            mount.compiled_quirks = quirks;
            let mut writer = Writer::new(*b"TEST");
            mount.write(&mut writer).unwrap();
            let bytes = writer.finish();
            let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
            assert_eq!(Bushing::read(&mut reader, &bodies), Some(mount.clone()));
        }
    }

    #[test]
    fn invalid_body_reference_is_rejected_even_with_valid_checksum() {
        let load = BodyLoad {
            body: 0,
            vector: Vec3::X,
            local: false,
            point: None,
            point_local: false,
            reaction: Some(1),
            modulation: Modulation::Constant(1.0),
            compiled_frame: None,
        };
        let mut writer = Writer::new(*b"TEST");
        load.write(&mut writer).unwrap();
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
        let body = Body::new(1.0, Vec3::ZERO).unwrap();
        assert!(BodyLoad::read(&mut reader, &[body]).is_none());
    }
}

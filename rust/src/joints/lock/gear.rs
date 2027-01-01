//! ChLinkLockGear: a [LinkLock] with the X row only, whose markers sit on the contact point of the two pitch circles;
//! see [GearState]. The teeth are rigid or compliant.
use super::{
    pulley::{frames, put_frames, read_frame, set_shaft, shafts_abs, write_frame},
    LinkLock, LockBodyState, LockType,
};
use crate::{
    archive::{Reader, Writer},
    joints::{GearSpec, GearState},
    math::{Frame, Vec3},
};

/// Count of values of [LinkLockGear::save_internal_state].
const INTERNAL: usize = 33;

/// ChLinkLockGear between body 1 and body 2. With compliant teeth the row is a spring and damper along the tooth normal
/// in place of a constraint.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkLockGear {
    link: LinkLock,
    state: GearState,
    contact: Vec3,
    compliant: bool,
    stiffness: f64,
    damping: f64,
}

impl Default for LinkLockGear {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkLockGear {
    /// `ChLinkLockGear()`: ratio 1, angles 0, rigid teeth, shafts at the body origins.
    pub fn new() -> Self {
        let mut link = LinkLock::with_type(LockType::Free);
        link.build_link_mask([true, false, false, false, false, false, false]);
        Self {
            link,
            state: GearState {
                spec: GearSpec::default(),
                shaft_a: Frame::IDENTITY,
                shaft_b: Frame::IDENTITY,
                rotations: [0.; 2],
                radii: [0.; 2],
                axis_b: Vec3::X,
                output_b: None,
                reaction: 0.,
                compiled: false,
            },
            contact: Vec3::ZERO,
            compliant: false,
            stiffness: 1e4,
            damping: 1.,
        }
    }

    /// The lock joint that carries the rows.
    pub fn link(&self) -> &LinkLock {
        &self.link
    }

    /// The lock joint, for `Initialize` and the force and limit terms.
    pub fn link_mut(&mut self) -> &mut LinkLock {
        &mut self.link
    }

    /// The options: `GetTransmissionRatio`, `GetPressureAngle`, `GetPitchAngle` (`helix_angle`), `GetEpicyclic`,
    /// `GetEnforcePhase`, `GetPhase`, and whether the next update takes the phase (`SetPhaseAutomatically`).
    pub fn spec(&self) -> GearSpec {
        self.state.spec
    }

    /// `SetTransmissionRatio(ratio)`, `SetPressureAngle`, `SetPitchAngle`, `SetEpicyclic`, `SetEnforcePhase`, `SetPhase`
    /// and `SetPhaseAutomatically` at once. The ratio is stored as its absolute value. False, unchanged, for a ratio of
    /// zero or a value that is not finite.
    pub fn set_spec(&mut self, spec: GearSpec) -> bool {
        let next = GearState {
            spec: GearSpec {
                ratio: spec.ratio.abs(),
                ..spec
            },
            ..self.state
        };
        let ok = next.valid();
        if ok {
            self.state = next;
        }
        ok
    }

    /// `SetTransmissionRatio(z1, z2)`: the ratio of the tooth counts (or radii) of gear 1 and gear 2. False, unchanged,
    /// as [Self::set_spec].
    pub fn set_transmission_ratio_teeth(&mut self, z1: f64, z2: f64) -> bool {
        self.set_spec(GearSpec {
            ratio: z1 / z2,
            ..self.state.spec
        })
    }

    /// `GetRotation1` and `GetRotation2`: the total rotations of the interaxis in the shaft axes, in radians.
    pub fn rotations(&self) -> [f64; 2] {
        self.state.rotations
    }

    /// `ResetRotations`.
    pub fn reset_rotations(&mut self) {
        self.state.rotations = [0.; 2];
    }

    /// `GetRadius1` and `GetRadius2` of the last placement, in metres.
    pub fn radii(&self) -> [f64; 2] {
        self.state.radii
    }

    /// The contact point of the last placement, in world axes.
    pub fn contact_point(&self) -> Vec3 {
        self.contact
    }

    /// `SetFrameShaft1` (`which` 0) and `SetFrameShaft2` (1): the shaft along Z in the axes of its body. False,
    /// unchanged, for an invalid frame or index.
    pub fn set_frame_shaft(&mut self, which: usize, frame: Frame) -> bool {
        let mut shafts = self.frame_shafts();
        let ok = set_shaft(&mut shafts, which, frame);
        [self.state.shaft_a, self.state.shaft_b] = shafts;
        ok
    }

    /// `GetFrameShaft1` and `GetFrameShaft2`; an update moves shaft 1 along its axis onto the plane of the contact.
    pub fn frame_shafts(&self) -> [Frame; 2] {
        [self.state.shaft_a, self.state.shaft_b]
    }

    /// `GetPosShaft1`, `GetPosShaft2` and, as the Z axes, `GetDirShaft1` and `GetDirShaft2`: the shafts in world axes.
    pub fn shafts_abs(&self, body1: &LockBodyState, body2: &LockBodyState) -> [Frame; 2] {
        shafts_abs(&self.frame_shafts(), body1, body2)
    }

    /// `SetTeethCompliant(on, stiffness, damping)`; enforces the phase, even with `on` false, as C++ does. False,
    /// unchanged, for a stiffness or damping that is negative or not finite.
    pub fn set_teeth_compliant(&mut self, on: bool, stiffness: f64, damping: f64) -> bool {
        let ok = [stiffness, damping]
            .iter()
            .all(|v| v.is_finite() && *v >= 0.);
        if ok {
            self.compliant = on;
            self.stiffness = stiffness;
            self.damping = damping;
            self.state.spec.enforce_phase = true;
        }
        ok
    }

    /// `SetTeethRigid`.
    pub fn set_teeth_rigid(&mut self) {
        self.compliant = false;
    }

    /// `IsTeethCompliant`.
    pub fn is_teeth_compliant(&self) -> bool {
        self.compliant
    }

    /// `SetTeethStiffness`, along the tooth normal, in N/m; makes the teeth compliant and enforces the phase.
    pub fn set_teeth_stiffness(&mut self, stiffness: f64) -> bool {
        self.set_teeth_compliant(true, stiffness, self.damping)
    }

    /// `SetTeethStiffnessTangential`: the stiffness along the pitch circles, divided by `cos²` of the present pressure
    /// and helix angles.
    pub fn set_teeth_stiffness_tangential(&mut self, stiffness: f64) -> bool {
        let s = self.state.spec;
        let (a, b) = (s.pressure_angle.cos(), s.helix_angle.cos());
        self.set_teeth_stiffness(stiffness / (a * a * b * b))
    }

    /// `GetTeethStiffness`.
    pub fn teeth_stiffness(&self) -> f64 {
        self.stiffness
    }

    /// `SetTeethDamping`, along the tooth normal, in N·s/m; makes the teeth compliant and enforces the phase.
    pub fn set_teeth_damping(&mut self, damping: f64) -> bool {
        self.set_teeth_compliant(true, self.stiffness, damping)
    }

    /// `GetTeethDamping`.
    pub fn teeth_damping(&self) -> f64 {
        self.damping
    }

    /// `GetContactForce` along the tooth normal, in N: the reaction X with rigid teeth, else the spring and damper.
    pub fn contact_force(&self) -> f64 {
        if self.compliant {
            self.teeth_force()
        } else {
            self.link.react_force.x
        }
    }

    fn teeth_force(&self) -> f64 {
        let s = &self.link.state;
        // Without an active row the teeth carry nothing.
        s.c.first()
            .zip(s.c_dt.first())
            .map_or(0., |(c, c_dt)| c * self.stiffness + c_dt * self.damping)
    }

    /// Place the markers on the first physics update and again when `visual_assets` is true at the end of a step.
    /// Intermediate solver updates keep both local frames fixed. Returns None with the gear unchanged as in
    /// [LinkLock::update], and for a geometry without a contact point (coincident shafts, a shaft along the line between
    /// the shafts, or an internal gear of ratio one).
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
        visual_assets: bool,
    ) -> Option<()> {
        if !body1.valid() || !body2.valid() {
            return None;
        }
        let mut next = self.clone();
        if visual_assets || next.state.radii == [0.; 2] {
            next.state.reaction = next.link.react_force.x;
            let frame = |b: &LockBodyState| Frame::new(b.position, b.rotation);
            let markers =
                next.state
                    .place(frame(body1), frame(body2), next.link.compiled_quirks)?;
            next.contact = frame(body2).transform_point(markers[1].position);
            [next.link.marker1, next.link.marker2] = markers;
        }
        next.link.update(time, body1, body2)?;
        *self = next;
        Some(())
    }

    /// `IntLoadResidual_F`: the force and limit terms, and with compliant teeth `-c` times the tooth force on the
    /// transposed row.
    pub fn int_load_residual_f(
        &self,
        c: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> [[f64; 6]; 2] {
        let mut out = self.link.int_load_residual_f(c, body1, body2);
        if self.compliant {
            let s = &self.link.state;
            for (body, rows) in [&s.cqw1, &s.cqw2].into_iter().enumerate() {
                for (o, j) in out[body].iter_mut().zip(rows.first().into_iter().flatten()) {
                    *o -= j * self.teeth_force() * c;
                }
            }
        }
        out
    }

    /// `IntLoadConstraint_C`: as [LinkLock::int_load_constraint_c], or zeros with compliant teeth.
    pub fn int_load_constraint_c(&self, c: f64, do_clamp: bool, recovery_clamp: f64) -> Vec<f64> {
        let mut out = self.link.int_load_constraint_c(c, do_clamp, recovery_clamp);
        if self.compliant {
            out.fill(0.);
        }
        out
    }

    /// `IntLoadResidual_CqL`: as [LinkLock::int_load_residual_cql], or zeros with compliant teeth.
    pub fn int_load_residual_cql(
        &self,
        l: &[f64],
        c: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<[[f64; 6]; 2]> {
        let c = if self.compliant { 0. } else { c };
        self.link.int_load_residual_cql(l, c, body1, body2)
    }

    /// `LoadKRMMatrices`: the compliance of the row, `1 / (stiffness Kfactor + damping Rfactor)`; zero with rigid teeth.
    /// None when it is not finite.
    pub fn load_krm(&self, kfactor: f64, rfactor: f64) -> Option<f64> {
        if !self.compliant {
            return Some(0.);
        }
        let compliance = 1. / (self.stiffness * kfactor + self.damping * rfactor);
        compliance.is_finite().then_some(compliance)
    }

    /// `SaveInternalState`, in the order of the C++ checkpoint: the rotations, the phase, whether the phase is still to
    /// be taken, the radii, the contact point, the frame of shaft 1, the reaction force, then markers 1 and 2.
    pub fn save_internal_state(&self) -> [f64; INTERNAL] {
        let s = &self.state;
        let mut v = [0.; INTERNAL];
        let (c, f) = (self.contact, self.link.react_force);
        v[..9].copy_from_slice(&[
            s.rotations[0],
            s.rotations[1],
            s.spec.phase,
            f64::from(s.spec.automatic_phase),
            s.radii[0],
            s.radii[1],
            c.x,
            c.y,
            c.z,
        ]);
        put_frames(&mut v[9..16], &[s.shaft_a]);
        v[16..19].copy_from_slice(&[f.x, f.y, f.z]);
        put_frames(&mut v[19..], &self.link.marker_frames());
        v
    }

    /// `LoadInternalState`: False, unchanged, for another length, a value that is not finite, a flag other than 0 or 1
    /// or a rotation that is not a unit quaternion.
    pub fn load_internal_state(&mut self, v: &[f64]) -> bool {
        if v.len() != INTERNAL || !v.iter().all(|x| x.is_finite()) || (v[3] != 0. && v[3] != 1.) {
            return false;
        }
        let shaft = frames(&[&v[9..16], &v[9..16]].concat());
        let (Some([shaft, _]), Some([m1, m2])) = (shaft, frames(&v[19..])) else {
            return false;
        };
        self.state.rotations = [v[0], v[1]];
        self.state.spec.phase = v[2];
        self.state.spec.automatic_phase = v[3] == 1.;
        self.state.radii = [v[4], v[5]];
        self.contact = Vec3::new(v[6], v[7], v[8]);
        self.state.shaft_a = shaft;
        self.link.react_force = Vec3::new(v[16], v[17], v[18]);
        (self.link.marker1, self.link.marker2) = (m1, m2);
        true
    }

    /// `ArchiveOut`: every setting, the internal state and the lock joint ([LinkLock::write_archive]).
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"GEAR");
        let ok = (|| {
            let s = self.state.spec;
            for v in [
                s.ratio,
                s.pressure_angle,
                s.helix_angle,
                self.stiffness,
                self.damping,
            ] {
                w.f64(v)?;
            }
            for v in [s.epicyclic, s.enforce_phase, self.compliant] {
                w.bool(v)?;
            }
            write_frame(&mut w, self.state.shaft_b)?;
            for v in self.save_internal_state() {
                w.f64(v)?;
            }
            w.bytes(&self.link.write_archive())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`: None for a damaged record or a value that a setter refuses.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"GEAR")?;
        let mut g = Self::new();
        let (ratio, pressure_angle, helix_angle) = (r.f64()?, r.f64()?, r.f64()?);
        let (stiffness, damping) = (r.f64()?, r.f64()?);
        let (epicyclic, enforce_phase, compliant) = (r.bool()?, r.bool()?, r.bool()?);
        let ok = g.set_teeth_compliant(compliant, stiffness, damping)
            && g.set_spec(GearSpec {
                ratio,
                pressure_angle,
                helix_angle,
                epicyclic,
                enforce_phase,
                ..GearSpec::default()
            })
            && g.set_frame_shaft(1, read_frame(&mut r)?);
        let mut state = [0.; INTERNAL];
        for v in &mut state {
            *v = r.f64()?;
        }
        g.link = LinkLock::read_archive(r.bytes()?)?;
        (ok && g.load_internal_state(&state) && r.done()).then_some(g)
    }
}

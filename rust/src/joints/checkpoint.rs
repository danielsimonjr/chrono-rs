//! Stable tags independent of the compiler's enum layout.
use super::{
    pair, sequence_code, sequence_from_code, universal_markers, Joint, LineSegment, MarkerLink,
    MarkerRule, Mode, MotionImposedLink, Rotation,
};
use crate::{
    archive::{Reader, Writer},
    drive::Drive,
    math::{Frame, Quat, Vec3},
    physics::Body,
    shaft::MotorFunction,
};

fn read_pair(r: &mut Reader<'_>, bodies: &[Body]) -> Option<(usize, usize)> {
    let a = r.usize()?;
    let b = r.usize()?;
    pair(a, b, bodies)?;
    Some((a, b))
}

fn axis(r: &mut Reader<'_>) -> Option<Vec3> {
    let v = r.vec3()?;
    ((v.norm() - 1.0).abs() <= 1e-10).then_some(v)
}

fn relative_rotation(r: &mut Reader<'_>) -> Option<Quat> {
    let q = r.quat()?;
    ((q.norm() - 1.0).abs() <= 1e-10).then_some(q)
}

impl Joint {
    pub(crate) fn write(&self, w: &mut Writer) -> Option<()> {
        match *self {
            Self::Distance { a, b, length, mode }
            | Self::DistanceAt {
                a, b, length, mode, ..
            } => {
                // Tag 0 keeps the original center-to-center payload.
                w.u8(if matches!(self, Self::DistanceAt { .. }) {
                    8
                } else {
                    0
                })?;
                w.usize(a)?;
                w.usize(b)?;
                if let Self::DistanceAt {
                    local_a, local_b, ..
                } = *self
                {
                    w.vec3(local_a)?;
                    w.vec3(local_b)?;
                }
                w.f64(length)?;
                w.u8(match mode {
                    Mode::Rod => 0,
                    Mode::MaxDistance => 1,
                    Mode::MinDistance => 2,
                })
            }
            Self::Anchored {
                a,
                b,
                local_a,
                local_b,
                rotation,
            } => {
                w.u8(1)?;
                w.usize(a)?;
                w.usize(b)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                match rotation {
                    Rotation::Free => w.u8(0),
                    Rotation::Hinge { axis_a, axis_b } => {
                        w.u8(1)?;
                        w.vec3(axis_a)?;
                        w.vec3(axis_b)
                    }
                    Rotation::Locked(q) => {
                        w.u8(2)?;
                        w.quat(q)
                    }
                    Rotation::Universal { axis_a, axis_b } => {
                        w.u8(3)?;
                        w.vec3(axis_a)?;
                        w.vec3(axis_b)
                    }
                    Rotation::LockRevolute { marker_a, marker_b } => {
                        w.u8(4)?;
                        w.quat(marker_a)?;
                        w.quat(marker_b)
                    }
                    Rotation::LockFixed { marker_a, marker_b } => {
                        w.u8(5)?;
                        w.quat(marker_a)?;
                        w.quat(marker_b)
                    }
                    Rotation::LockSpherical { marker_a, marker_b } => {
                        // Preserve the old encoding when the missing first
                        // marker is exactly aligned with body A.
                        if marker_a == Quat::IDENTITY {
                            w.u8(6)?;
                        } else {
                            w.u8(8)?;
                            w.quat(marker_a)?;
                        }
                        w.quat(marker_b)
                    }
                    Rotation::UniversalMarkers { marker_a, marker_b } => {
                        w.u8(7)?;
                        w.quat(marker_a)?;
                        w.quat(marker_b)
                    }
                }
            }
            Self::Prismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
            }
            | Self::LimitedPrismatic {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
                ..
            } => {
                let [min, max] = self.stops()?;
                let mask = u8::from(min.is_some()) | (u8::from(max.is_some()) << 1);
                // Plain guides keep tag 2 and the original geometry layout.
                w.u8(if mask == 0 { 2 } else { 10 })?;
                w.usize(a)?;
                w.usize(b)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                w.vec3(axis_a)?;
                w.quat(relative)?;
                if mask != 0 {
                    w.u8(mask)?;
                    for value in [min, max].into_iter().flatten() {
                        w.f64(value)?;
                    }
                }
                Some(())
            }
            Self::Guide { body, origin, axis } => {
                w.u8(3)?;
                w.usize(body)?;
                w.vec3(origin)?;
                w.vec3(axis)
            }
            Self::Drive(drive) => {
                w.u8(4)?;
                drive.write(w)
            }
            Self::Slide {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                axis_b,
                plane,
                marker_b,
            } => {
                w.u8(if marker_b.is_some() { 18 } else { 5 })?;
                w.usize(a)?;
                w.usize(b)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                w.vec3(axis_a)?;
                w.bool(axis_b.is_some())?;
                if let Some(axis) = axis_b {
                    w.vec3(axis)?;
                }
                w.bool(plane)?;
                if let Some(marker) = marker_b {
                    w.quat(marker)?;
                }
                Some(())
            }
            Self::RevolutePrismatic {
                a,
                b,
                local_a,
                local_b,
                slide_a,
                hinge_a,
                hinge_b,
                marker_b,
            } => {
                w.u8(if marker_b.is_some() { 19 } else { 9 })?;
                w.usize(a)?;
                w.usize(b)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                w.vec3(slide_a)?;
                w.vec3(hinge_a)?;
                w.vec3(hinge_b)?;
                if let Some(marker) = marker_b {
                    w.quat(marker)?;
                }
                Some(())
            }
            Self::RevoluteSpherical {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                length,
            } => {
                w.u8(6)?;
                w.usize(a)?;
                w.usize(b)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                w.vec3(axis_a)?;
                w.f64(length)
            }
            Self::RotationSpeed(link) => {
                // Tag 15: the mate as a masked motion record, then the speed and the angle. Tag 16, for a spindle
                // other than REVOLUTE, puts the spindle code (0 FREE, 2 CYLINDRICAL, 3 OLDHAM) in front.
                // Tag 17 preserves the measured turn history separately from the target.
                if link.measured != 0. {
                    w.u8(17)?;
                    w.u8(link.spindle as u8)?;
                    w.f64(link.measured)?;
                } else if link.spindle == crate::coupled::Spindle::Revolute {
                    w.u8(15)?;
                } else {
                    w.u8(16)?;
                    w.u8(match link.spindle {
                        crate::coupled::Spindle::Free => 0,
                        crate::coupled::Spindle::Cylindrical => 2,
                        _ => 3,
                    })?;
                }
                Self::MotionImposed(link.mate).write(w)?;
                w.f64(link.speed)?;
                w.f64(link.target)
            }
            Self::MotionImposed(link) => {
                // Tag 14 adds the row mask in front.
                if link.mask == [true; 6] {
                    w.u8(13)?;
                } else {
                    w.u8(14)?;
                    w.u8(link
                        .mask
                        .iter()
                        .enumerate()
                        .fold(0, |m, (i, &on)| m | (u8::from(on) << i)))?;
                }
                w.usize(link.a)?;
                w.usize(link.b)?;
                for p in [link.p1, link.p2] {
                    w.vec3(p)?;
                }
                for q in [link.q1, link.q2] {
                    for v in [q.w, q.x, q.y, q.z] {
                        w.f64(v)?;
                    }
                }
                w.u8(sequence_code(link.sequence))?;
                for law in link.position.iter().chain(&link.angles) {
                    let (kind, values) = law.packed();
                    w.u8(kind)?;
                    for v in values {
                        w.f64(v)?;
                    }
                }
                Some(())
            }
            Self::Marker(link) => {
                w.u8(12)?;
                w.usize(link.a)?;
                w.usize(link.b)?;
                w.vec3(link.p1)?;
                w.vec3(link.p2)?;
                w.u8(link
                    .mask
                    .iter()
                    .enumerate()
                    .fold(0, |m, (i, &on)| m | (u8::from(on) << i)))?;
                match link.rule {
                    MarkerRule::Actuator { law, offset } => {
                        if link.output_a == Quat::IDENTITY {
                            w.u8(0)?;
                        } else {
                            w.u8(6)?;
                            w.quat(link.output_a)?;
                        }
                        let (kind, values) = law.packed();
                        w.u8(kind)?;
                        for v in values {
                            w.f64(v)?;
                        }
                        w.f64(offset)
                    }
                    MarkerRule::Trajectory { line, law, modulo } => {
                        w.u8(1)?;
                        w.vec3(line.a)?;
                        w.vec3(line.b)?;
                        let (kind, values) = law.packed();
                        w.u8(kind)?;
                        for v in values {
                            w.f64(v)?;
                        }
                        w.u8(u8::from(modulo))
                    }
                    MarkerRule::Pulley {
                        shaft_a,
                        axis_a,
                        shaft_b,
                        axis_b,
                        radius_a,
                        radius_b,
                    } => {
                        w.u8(3)?;
                        for v in [shaft_a, axis_a, shaft_b, axis_b] {
                            w.vec3(v)?;
                        }
                        w.f64(radius_a)?;
                        w.f64(radius_b)
                    }
                    MarkerRule::PointSpline { line, tolerance } => {
                        if link.output_a == Quat::IDENTITY {
                            w.u8(2)?;
                        } else {
                            w.u8(7)?;
                            w.quat(link.output_a)?;
                        }
                        w.vec3(line.a)?;
                        w.vec3(line.b)?;
                        w.f64(tolerance)
                    }
                    MarkerRule::Clearance {
                        marker_a,
                        axis_b,
                        clearance,
                    } => {
                        w.u8(4)?;
                        w.quat(marker_a)?;
                        w.vec3(axis_b)?;
                        w.f64(clearance)
                    }
                    MarkerRule::Gear(g) => {
                        // Tag 5 stores only the force axis. Keep its original layout
                        // until a gear update provides both output marker frames.
                        if let Some(output_b) = g.output_b {
                            w.u8(8)?;
                            w.quat(link.output_a)?;
                            w.quat(output_b)?;
                        } else {
                            w.u8(5)?;
                        }
                        let s = g.spec;
                        for v in [s.ratio, s.pressure_angle, s.helix_angle, s.phase] {
                            w.f64(v)?;
                        }
                        for flag in [s.epicyclic, s.enforce_phase, s.automatic_phase] {
                            w.bool(flag)?;
                        }
                        for f in [g.shaft_a, g.shaft_b] {
                            w.vec3(f.position)?;
                            w.quat(f.rotation)?;
                        }
                        for v in g.rotations.iter().chain(&g.radii) {
                            w.f64(*v)?;
                        }
                        if g.output_b.is_none() {
                            w.vec3(g.axis_b)?;
                        }
                        w.f64(g.reaction)
                    }
                }
            }
            Self::RevoluteTranslational {
                a,
                b,
                p1,
                z1,
                p2,
                x2,
                y2,
                distance,
            } => {
                w.u8(11)?;
                w.usize(a)?;
                w.usize(b)?;
                for v in [p1, z1, p2, x2, y2] {
                    w.vec3(v)?;
                }
                w.f64(distance)
            }
            Self::Screw {
                a,
                b,
                local_a,
                local_b,
                axis_a,
                relative,
                lead,
            } => {
                w.u8(7)?;
                w.usize(a)?;
                w.usize(b)?;
                w.vec3(local_a)?;
                w.vec3(local_b)?;
                w.vec3(axis_a)?;
                w.quat(relative)?;
                w.f64(lead)
            }
        }
    }

    pub(crate) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        Some(match r.u8()? {
            tag @ (0 | 8) => {
                let (a, b) = read_pair(r, bodies)?;
                let anchors = if tag == 8 {
                    Some((r.vec3()?, r.vec3()?))
                } else {
                    None
                };
                let length = r.f64()?;
                if length <= 0.0 {
                    return None;
                }
                let mode = match r.u8()? {
                    0 => Mode::Rod,
                    1 => Mode::MaxDistance,
                    2 => Mode::MinDistance,
                    _ => return None,
                };
                if let Some((local_a, local_b)) = anchors {
                    Self::DistanceAt {
                        a,
                        b,
                        local_a,
                        local_b,
                        length,
                        mode,
                    }
                } else {
                    Self::Distance { a, b, length, mode }
                }
            }
            1 => {
                let (a, b) = read_pair(r, bodies)?;
                let local_a = r.vec3()?;
                let local_b = r.vec3()?;
                let rotation = match r.u8()? {
                    0 => Rotation::Free,
                    1 => Rotation::Hinge {
                        axis_a: axis(r)?,
                        axis_b: axis(r)?,
                    },
                    2 => Rotation::Locked(relative_rotation(r)?),
                    // Axes are local to different bodies. Orthogonality is a
                    // world-space constraint enforced by the solver.
                    3 => Rotation::Universal {
                        axis_a: axis(r)?,
                        axis_b: axis(r)?,
                    },
                    4 => Rotation::LockRevolute {
                        marker_a: relative_rotation(r)?,
                        marker_b: relative_rotation(r)?,
                    },
                    5 => Rotation::LockFixed {
                        marker_a: relative_rotation(r)?,
                        marker_b: relative_rotation(r)?,
                    },
                    tag @ (6 | 8) => Rotation::LockSpherical {
                        marker_a: if tag == 6 {
                            Quat::IDENTITY
                        } else {
                            relative_rotation(r)?
                        },
                        marker_b: relative_rotation(r)?,
                    },
                    7 => {
                        let mut marker = || r.quat().filter(|q| universal_markers::valid(*q));
                        Rotation::UniversalMarkers {
                            marker_a: marker()?,
                            marker_b: marker()?,
                        }
                    }
                    _ => return None,
                };
                Self::Anchored {
                    a,
                    b,
                    local_a,
                    local_b,
                    rotation,
                }
            }
            tag @ (2 | 10) => {
                let (a, b) = read_pair(r, bodies)?;
                let slide = Self::Prismatic {
                    a,
                    b,
                    local_a: r.vec3()?,
                    local_b: r.vec3()?,
                    axis_a: axis(r)?,
                    relative: relative_rotation(r)?,
                };
                if tag == 2 {
                    slide
                } else {
                    let (min, max) = match r.u8()? {
                        1 => (Some(r.f64()?), None),
                        2 => (None, Some(r.f64()?)),
                        3 => (Some(r.f64()?), Some(r.f64()?)),
                        _ => return None,
                    };
                    slide.with_stops(min, max)?
                }
            }
            3 => {
                let body = r.usize()?;
                let origin = r.vec3()?;
                let axis = r.vec3()?;
                // Guide accepts non-unit directions and normalizes at solve time.
                if bodies.get(body)?.fixed || !axis.norm().is_normal() {
                    return None;
                }
                Self::Guide { body, origin, axis }
            }
            4 => Self::Drive(Drive::read(r, bodies)?),
            tag @ (5 | 18) => {
                let (a, b) = read_pair(r, bodies)?;
                Self::Slide {
                    a,
                    b,
                    local_a: r.vec3()?,
                    local_b: r.vec3()?,
                    axis_a: axis(r)?,
                    axis_b: if r.bool()? { Some(axis(r)?) } else { None },
                    plane: r.bool()?,
                    marker_b: if tag == 18 {
                        Some(relative_rotation(r)?)
                    } else {
                        None
                    },
                }
            }
            6 => {
                let (a, b) = read_pair(r, bodies)?;
                let local_a = r.vec3()?;
                let local_b = r.vec3()?;
                let axis_a = axis(r)?;
                let length = r.f64()?;
                if length < f64::MIN_POSITIVE {
                    return None;
                }
                Self::RevoluteSpherical {
                    a,
                    b,
                    local_a,
                    local_b,
                    axis_a,
                    length,
                }
            }
            12 => {
                let (a, b) = read_pair(r, bodies)?;
                let (p1, p2) = (r.vec3()?, r.vec3()?);
                let bits = r.u8()?;
                let mask = [bits & 1 != 0, bits & 2 != 0, bits & 4 != 0];
                // Tags 0 and 2 predate stored output axes. Those checkpoints
                // retain body A's frame and their original byte layout.
                let (tag, output_a) = match r.u8()? {
                    6 => (0, relative_rotation(r)?),
                    7 => (2, relative_rotation(r)?),
                    8 => (8, relative_rotation(r)?),
                    tag => (tag, Quat::IDENTITY),
                };
                let rule = match tag {
                    0 => {
                        let kind = r.u8()?;
                        let values = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
                        MarkerRule::Actuator {
                            law: MotorFunction::unpack(kind, values)?,
                            offset: r.f64()?,
                        }
                    }
                    1 => {
                        let line = LineSegment {
                            a: r.vec3()?,
                            b: r.vec3()?,
                        };
                        let kind = r.u8()?;
                        let values = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
                        let modulo = match r.u8()? {
                            0 => false,
                            1 => true,
                            _ => return None,
                        };
                        MarkerRule::Trajectory {
                            line,
                            law: MotorFunction::unpack(kind, values)?,
                            modulo,
                        }
                    }
                    3 => MarkerRule::Pulley {
                        shaft_a: r.vec3()?,
                        axis_a: r.vec3()?,
                        shaft_b: r.vec3()?,
                        axis_b: r.vec3()?,
                        radius_a: r.f64()?,
                        radius_b: r.f64()?,
                    },
                    2 => MarkerRule::PointSpline {
                        line: LineSegment {
                            a: r.vec3()?,
                            b: r.vec3()?,
                        },
                        tolerance: r.f64()?,
                    },
                    4 => MarkerRule::Clearance {
                        marker_a: r.quat()?,
                        axis_b: r.vec3()?,
                        clearance: r.f64()?,
                    },
                    5 | 8 => {
                        let output_b = if tag == 8 {
                            Some(relative_rotation(r)?)
                        } else {
                            None
                        };
                        let [ratio, pressure_angle, helix_angle, phase] =
                            [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
                        let [epicyclic, enforce_phase, automatic_phase] =
                            [r.bool()?, r.bool()?, r.bool()?];
                        let spec = super::GearSpec {
                            ratio,
                            pressure_angle,
                            helix_angle,
                            epicyclic,
                            enforce_phase,
                            phase,
                            automatic_phase,
                        };
                        let shaft_a = Frame::new(r.vec3()?, r.quat()?);
                        let shaft_b = Frame::new(r.vec3()?, r.quat()?);
                        MarkerRule::Gear(super::GearState {
                            spec,
                            shaft_a,
                            shaft_b,
                            rotations: [r.f64()?, r.f64()?],
                            radii: [r.f64()?, r.f64()?],
                            axis_b: match output_b {
                                Some(q) => q.rotate(Vec3::X).normalized(),
                                None => r.vec3()?,
                            },
                            output_b,
                            reaction: r.f64()?,
                            compiled: false,
                        })
                    }
                    _ => return None,
                };
                let link = MarkerLink {
                    output_a,
                    a,
                    b,
                    p1,
                    p2,
                    mask,
                    rule,
                };
                if bits > 7 || !link.valid() {
                    return None;
                }
                Self::Marker(link)
            }
            tag @ (13 | 14) => Self::MotionImposed(read_motion_imposed(tag, r, bodies)?),
            tag @ (15..=17) => {
                use crate::coupled::Spindle;
                let spindle = if tag == 17 {
                    *Spindle::ALL.get(usize::from(r.u8()?))?
                } else if tag == 15 {
                    Spindle::Revolute
                } else {
                    match r.u8()? {
                        0 => Spindle::Free,
                        2 => Spindle::Cylindrical,
                        3 => Spindle::Oldham,
                        _ => return None,
                    }
                };
                let measured = if tag == 17 { r.f64()? } else { 0. };
                // The mate of a motor is always a masked motion record (tag 14).
                if r.u8()? != 14 {
                    return None;
                }
                let mate = read_motion_imposed(14, r, bodies)?;
                let link = super::RotationSpeedLink {
                    mate,
                    speed: r.f64()?,
                    target: r.f64()?,
                    measured,
                    spindle,
                };
                if !link.valid() {
                    return None;
                }
                Self::RotationSpeed(link)
            }
            11 => {
                let (a, b) = read_pair(r, bodies)?;
                let p1 = r.vec3()?;
                let z1 = axis(r)?;
                let p2 = r.vec3()?;
                let x2 = axis(r)?;
                let y2 = axis(r)?;
                let joint = Self::RevoluteTranslational {
                    a,
                    b,
                    p1,
                    z1,
                    p2,
                    x2,
                    y2,
                    distance: r.f64()?,
                };
                if !joint.rev_trans_valid() {
                    return None;
                }
                joint
            }
            7 => {
                let (a, b) = read_pair(r, bodies)?;
                let local_a = r.vec3()?;
                let local_b = r.vec3()?;
                let axis_a = axis(r)?;
                let relative = relative_rotation(r)?;
                let lead = r.f64()?;
                if !(lead / std::f64::consts::TAU).is_normal() {
                    return None;
                }
                Self::Screw {
                    a,
                    b,
                    local_a,
                    local_b,
                    axis_a,
                    relative,
                    lead,
                }
            }
            tag @ (9 | 19) => {
                let (a, b) = read_pair(r, bodies)?;
                let local_a = r.vec3()?;
                let local_b = r.vec3()?;
                let slide_a = axis(r)?;
                let hinge_a = axis(r)?;
                if slide_a.dot(hinge_a).abs() > 1e-10 {
                    return None;
                }
                Self::RevolutePrismatic {
                    a,
                    b,
                    local_a,
                    local_b,
                    slide_a,
                    hinge_a,
                    hinge_b: axis(r)?,
                    marker_b: if tag == 19 {
                        Some(relative_rotation(r)?)
                    } else {
                        None
                    },
                }
            }
            _ => return None,
        })
    }
}

/// The motion record of tag 13 (all six rows) or tag 14 (a row mask follows), after its tag. Never re-enters
/// [Joint::read], so a record nested in another one cannot recurse.
fn read_motion_imposed(tag: u8, r: &mut Reader<'_>, bodies: &[Body]) -> Option<MotionImposedLink> {
    let bits = if tag == 14 { r.u8()? } else { 63 };
    if bits > 63 || (tag == 14 && bits == 63) {
        return None;
    }
    let (a, b) = if bits == 0 {
        // The place of a removed joint: its bodies may be fixed or removed since.
        let (a, b) = (r.usize()?, r.usize()?);
        (a < bodies.len() && b < bodies.len()).then_some((a, b))?
    } else {
        read_pair(r, bodies)?
    };
    let (p1, p2) = (r.vec3()?, r.vec3()?);
    let mut quat = || -> Option<Quat> { Some(Quat::new(r.f64()?, r.f64()?, r.f64()?, r.f64()?)) };
    let (q1, q2) = (quat()?, quat()?);
    let sequence = sequence_from_code(r.u8()?)?;
    let mut laws = [MotorFunction::Constant(0.); 6];
    for law in &mut laws {
        let kind = r.u8()?;
        let values = [r.f64()?, r.f64()?, r.f64()?, r.f64()?];
        *law = MotorFunction::unpack(kind, values)?;
    }
    let link = MotionImposedLink {
        a,
        b,
        p1,
        q1,
        p2,
        q2,
        position: [laws[0], laws[1], laws[2]],
        angles: [laws[3], laws[4], laws[5]],
        sequence,
        mask: std::array::from_fn(|i| bits & (1 << i) != 0),
    };
    link.valid().then_some(link)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bodies() -> [Body; 2] {
        let mut first = Body::new(1.0, Vec3::ZERO).unwrap();
        first.fixed = true;
        let mut second = Body::new(2.0, Vec3::X).unwrap();
        second.orientation = Quat::from_axis_angle(Vec3::Y, 0.5);
        [first, second]
    }

    fn restore(joint: Joint, bodies: &[Body]) -> Option<Joint> {
        let mut writer = Writer::new(*b"TEST");
        joint.write(&mut writer)?;
        let bytes = writer.finish();
        let mut reader = Reader::new(&bytes, *b"TEST")?;
        let restored = Joint::read(&mut reader, bodies)?;
        reader.done().then_some(restored)
    }

    #[test]
    fn all_joint_types_preserve_local_frames_and_modes() {
        let b = bodies();
        for mode in [Mode::Rod, Mode::MinDistance, Mode::MaxDistance] {
            let joint = Joint::Distance {
                a: 0,
                b: 1,
                length: 1.5,
                mode,
            };
            assert_eq!(restore(joint, &b), Some(joint));
            let offset =
                Joint::distance_at(0, 1, Vec3::Y, Vec3::X + Vec3::Z, 1.5, mode, &b).unwrap();
            assert_eq!(restore(offset, &b), Some(offset));
        }
        for joint in [
            Joint::spherical(0, 1, Vec3::X, &b).unwrap(),
            Joint::revolute(0, 1, Vec3::Y, Vec3::Z, &b).unwrap(),
            Joint::weld(0, 1, &b).unwrap(),
            Joint::prismatic(0, 1, Vec3::X, Vec3::Y, &b).unwrap(),
            Joint::Guide {
                body: 1,
                origin: Vec3::Z,
                axis: Vec3::Y * 2.0,
            },
            Joint::Drive(Drive::rotation(0, 1, Vec3::X, 2.0, Some(4.0), &b).unwrap()),
        ] {
            assert_eq!(restore(joint, &b), Some(joint));
        }
    }

    #[test]
    fn preserves_slide_options_universal_and_revolute_spherical() {
        let b = bodies();
        let point = Vec3::Y * 0.25;
        // The second body is rotated around Y, so these two perpendicular
        // world axes have a nonzero dot product in their respective local frames.
        for joint in [
            Joint::universal(0, 1, point, Vec3::X, Vec3::Z, &b).unwrap(),
            Joint::point_line(0, 1, point, Vec3::X, &b).unwrap(),
            Joint::point_plane(0, 1, point, Vec3::X, &b).unwrap(),
            Joint::cylindrical(0, 1, point, Vec3::X, &b).unwrap(),
            Joint::planar(0, 1, point, Vec3::X, &b).unwrap(),
            Joint::revolute_spherical(0, 1, point, Vec3::X, Vec3::ZERO, &b).unwrap(),
        ] {
            assert_eq!(restore(joint, &b), Some(joint));
        }
    }

    #[test]
    fn lock_revolute_preserves_and_validates_each_local_marker() {
        let b = bodies();
        let joint = |marker_a, marker_b| Joint::Anchored {
            a: 0,
            b: 1,
            local_a: Vec3::X + Vec3::Y,
            local_b: Vec3::Y,
            rotation: Rotation::LockRevolute { marker_a, marker_b },
        };
        // Distinct local orientations, including the sign of the first
        // quaternion, must survive without reconstructing a frame from Z.
        let a = Quat::new(-0.5, 0.5, -0.5, 0.5);
        let other = Quat::from_axis_angle(Vec3::X + Vec3::Z, 0.73);
        let valid = joint(a, other);
        assert_eq!(restore(valid, &b), Some(valid));
        for bad in [
            Quat::new(0., 0., 0., 0.),
            Quat::new(1., 0.1, 0., 0.),
            Quat::new(1., 0., f64::NAN, 0.),
        ] {
            assert!(restore(joint(bad, other), &b).is_none());
            assert!(restore(joint(a, bad), &b).is_none());
        }
    }

    #[test]
    fn revolute_prismatic_rejects_corrupt_local_axes() {
        let b = bodies();
        let mut joint = Joint::revolute_prismatic(0, 1, Vec3::Y, Vec3::Z, Vec3::X, &b).unwrap();
        assert_eq!(restore(joint, &b), Some(joint));
        if let Joint::RevolutePrismatic { hinge_a, .. } = &mut joint {
            *hinge_a = Vec3::Z;
        }
        assert_eq!(restore(joint, &b), None);
        if let Joint::RevolutePrismatic {
            hinge_a, hinge_b, ..
        } = &mut joint
        {
            *hinge_a = Vec3::X;
            *hinge_b = Vec3::ZERO;
        }
        assert_eq!(restore(joint, &b), None);
    }

    #[test]
    fn screw_preserves_local_frames_and_handedness() {
        let b = bodies();
        for lead in [0.012, -0.012] {
            let joint = Joint::screw(0, 1, Vec3::Y * 0.25, Vec3::X + Vec3::Z, lead, &b).unwrap();
            assert_eq!(restore(joint, &b), Some(joint));
        }
    }

    #[test]
    fn rejects_invalid_screw_frames_and_leads() {
        let b = bodies();
        let screw = |axis_a, relative, lead| Joint::Screw {
            a: 0,
            b: 1,
            local_a: Vec3::ZERO,
            local_b: Vec3::X,
            axis_a,
            relative,
            lead,
        };
        for lead in [
            0.,
            f64::MIN_POSITIVE,
            -f64::MIN_POSITIVE,
            f64::INFINITY,
            f64::NAN,
        ] {
            assert_eq!(restore(screw(Vec3::Z, Quat::IDENTITY, lead), &b), None);
        }
        assert_eq!(restore(screw(Vec3::ZERO, Quat::IDENTITY, 1.), &b), None);
        assert_eq!(
            restore(screw(Vec3::X, Quat::new(2., 0., 0., 0.), -1.), &b),
            None
        );
    }

    #[test]
    fn markers_of_a_compiled_universal_joint_stay_near_unit_length() {
        let bodies = bodies();
        for (w, read) in [
            (1. - 1.2e-4, true),
            (0.951, true),
            (1.049, true),
            (0.949, false),
            (1.051, false),
            (f64::NAN, false),
        ] {
            let (near, unit) = (Quat::new(w, 0., 0., 0.), Quat::IDENTITY);
            for (marker_a, marker_b) in [(near, unit), (unit, near)] {
                let joint = Joint::Anchored {
                    a: 0,
                    b: 1,
                    local_a: Vec3::ZERO,
                    local_b: Vec3::X,
                    rotation: Rotation::UniversalMarkers { marker_a, marker_b },
                };
                assert_eq!(restore(joint, &bodies), read.then_some(joint), "{w}");
            }
        }
    }

    #[test]
    fn rejects_invalid_new_axes_and_link_lengths() {
        let bodies = bodies();
        for (axis_a, axis_b) in [(Vec3::ZERO, Vec3::Y), (Vec3::X, Vec3::Y * 2.)] {
            let universal = Joint::Anchored {
                a: 0,
                b: 1,
                local_a: Vec3::ZERO,
                local_b: Vec3::X,
                rotation: Rotation::Universal { axis_a, axis_b },
            };
            let slide = Joint::Slide {
                a: 0,
                b: 1,
                local_a: Vec3::ZERO,
                local_b: Vec3::X,
                axis_a,
                axis_b: Some(axis_b),
                plane: true,
                marker_b: None,
            };
            assert!(restore(universal, &bodies).is_none());
            assert!(restore(slide, &bodies).is_none());
        }
        for (axis_a, length) in [
            (Vec3::ZERO, 1.),
            (Vec3::X, 0.),
            (Vec3::X, -1.),
            (Vec3::X, f64::from_bits(1)),
        ] {
            let joint = Joint::RevoluteSpherical {
                a: 0,
                b: 1,
                local_a: Vec3::ZERO,
                local_b: Vec3::X,
                axis_a,
                length,
            };
            assert!(restore(joint, &bodies).is_none());
        }
    }

    #[test]
    fn rejects_invalid_joint_parameters() {
        let b = bodies();
        for invalid in [
            Joint::Distance {
                a: 0,
                b: 1,
                length: 0.0,
                mode: Mode::Rod,
            },
            Joint::Distance {
                a: 1,
                b: 1,
                length: 1.0,
                mode: Mode::Rod,
            },
            Joint::Guide {
                body: 2,
                origin: Vec3::ZERO,
                axis: Vec3::Y,
            },
            Joint::Guide {
                body: 1,
                origin: Vec3::ZERO,
                axis: Vec3::ZERO,
            },
            Joint::Anchored {
                a: 0,
                b: 1,
                local_a: Vec3::ZERO,
                local_b: Vec3::X,
                rotation: Rotation::Locked(Quat::new(2.0, 0.0, 0.0, 0.0)),
            },
            Joint::Anchored {
                a: 0,
                b: 1,
                local_a: Vec3::ZERO,
                local_b: Vec3::X,
                rotation: Rotation::Hinge {
                    axis_a: Vec3::ZERO,
                    axis_b: Vec3::Y,
                },
            },
        ] {
            assert_eq!(restore(invalid, &b), None);
        }
    }

    #[test]
    fn distance_checkpoint_preserves_legacy_layout_and_rejects_bad_anchor_mode() {
        let mut legacy = Writer::new(*b"TEST");
        legacy.u8(0).unwrap();
        legacy.usize(0).unwrap();
        legacy.usize(1).unwrap();
        legacy.f64(2.).unwrap();
        legacy.u8(1).unwrap();
        let mut current = Writer::new(*b"TEST");
        Joint::Distance {
            a: 0,
            b: 1,
            length: 2.,
            mode: Mode::MaxDistance,
        }
        .write(&mut current)
        .unwrap();
        assert_eq!(legacy.finish(), current.finish());

        let mut malformed = Writer::new(*b"TEST");
        malformed.u8(8).unwrap();
        malformed.usize(0).unwrap();
        malformed.usize(1).unwrap();
        malformed.vec3(Vec3::Y).unwrap();
        malformed.vec3(Vec3::Z).unwrap();
        malformed.f64(2.).unwrap();
        malformed.u8(3).unwrap();
        let bytes = malformed.finish();
        let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
        assert!(Joint::read(&mut reader, &bodies()).is_none());
    }

    #[test]
    fn rejects_unknown_joint_tags_and_incomplete_rows() {
        for tag in [0, 1, 2, 3, 4, 5, 6, 7, 8, 255] {
            let mut writer = Writer::new(*b"TEST");
            writer.u8(tag).unwrap();
            let bytes = writer.finish();
            let mut reader = Reader::new(&bytes, *b"TEST").unwrap();
            assert_eq!(Joint::read(&mut reader, &bodies()), None);
        }
    }
}

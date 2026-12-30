//! Inertia properties of the parts of an installed track assembly:
//! `ChPart::GetMass`, `GetTransform`, `GetCOMFrame` and `GetInertia` after the
//! `InitializeInertiaProperties` and `UpdateInertiaProperties` of `ChSprocket`,
//! `ChTrackBrake`, `ChTranslationalIdler`, `ChDistanceIdler`, `ChTrackWheel`,
//! `ChTranslationalDamperSuspension`, `ChRotationalDamperSuspension`,
//! `ChTrackShoeSinglePin`, `ChTrackShoeDoublePin` and `ChTrackAssembly`, from the bodies of a [System].
//!
//! Composites are formed by [crate::composite::from_components]. Masses are in kg,
//! lengths in m and inertias in kg·m².
use super::TrackAssembly;
use crate::{
    composite::{self, Component, Tensor},
    math::{Frame, Quat, Vec3},
    physics::System,
};

/// The inertia properties of one part (`ChPart`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartInertia {
    /// `GetMass`.
    pub mass: f64,
    /// `GetTransform`: the part reference frame in world axes.
    pub transform: Frame,
    /// `GetCOMFrame`: the centre of mass frame, relative to and expressed in the
    /// part reference frame.
    pub com: Frame,
    /// `GetInertia`: the inertia about the centre of mass, in the axes of the COM frame.
    pub inertia: Tensor,
}

/// `Rᵀ J R`: a symmetric world tensor expressed in the axes of the rotation `q`. The
/// lower triangle mirrors the upper one, so the result is exactly symmetric.
fn to_local(q: Quat, j: Tensor) -> Tensor {
    let u = [Vec3::X, Vec3::Y, Vec3::Z].map(|a| {
        let v = q.rotate(a);
        [v.x, v.y, v.z]
    });
    let mut out = [[0.; 3]; 3];
    for i in 0..3 {
        for k in i..3 {
            let mut s = 0.;
            for a in 0..3 {
                for b in 0..3 {
                    s += u[i][a] * j[a][b] * u[k][b];
                }
            }
            out[i][k] = s;
            out[k][i] = s;
        }
    }
    out
}

/// `R J Rᵀ`: a tensor in the axes of the rotation `q` expressed in world axes.
fn to_world(q: Quat, j: Tensor) -> Tensor {
    to_local(q.conjugate(), j)
}

fn diagonal(v: Vec3) -> Tensor {
    [[v.x, 0., 0.], [0., v.y, 0.], [0., 0., v.z]]
}

impl PartInertia {
    /// A part of one body (`ChSprocket`, `ChTrackWheel`, `ChTrackShoeSinglePin`): the
    /// mass and inertia of the body, the COM frame at the part frame, which is the
    /// body frame.
    pub(crate) fn body(world: &System, id: usize) -> Option<Self> {
        let b = world.body(id)?;
        Some(Self {
            mass: b.mass(),
            transform: Frame::new(b.position, b.orientation),
            com: Frame::new(Vec3::ZERO, Quat::IDENTITY),
            inertia: diagonal(b.inertia),
        })
    }

    /// A part of several bodies at the reference frame `transform` (the idlers and the
    /// damper suspensions): the composite of the bodies, its centre in the part frame
    /// with the part axes.
    fn bodies(world: &System, ids: &[usize], transform: Frame) -> Option<Self> {
        let mut parts = Vec::with_capacity(ids.len());
        for &id in ids {
            let b = world.body(id)?;
            parts.push(Component {
                frame: Frame::new(b.position, b.orientation),
                mass: b.mass(),
                inertia: diagonal(b.inertia),
                is_void: false,
            });
        }
        let c = composite::from_components(&parts)?;
        Some(Self {
            mass: c.mass,
            transform,
            com: Frame::new(transform.inverse_transform_point(c.com), Quat::IDENTITY),
            inertia: to_local(transform.rotation, c.inertia),
        })
    }

    /// `ChTrackShoeBandANCF::UpdateInertiaProperties`: a part of the given `mass` at the frame
    /// `transform` of its tread body, with the centre and the inertia of the tread and the `web`.
    pub(super) fn shoe(
        mass: f64,
        transform: Frame,
        tread_mass: f64,
        tread_inertia: Vec3,
        web: Component,
    ) -> Option<Self> {
        let tread = Component {
            frame: transform,
            mass: tread_mass,
            inertia: diagonal(tread_inertia),
            is_void: false,
        };
        let c = composite::from_components(&[tread, web])?;
        Some(Self {
            mass,
            transform,
            com: Frame::new(transform.inverse_transform_point(c.com), Quat::IDENTITY),
            inertia: to_local(transform.rotation, c.inertia),
        })
    }

    /// The composite of `parts` as a part at `transform`; with `compiled_quirks` as the
    /// compiled `UpdateInertiaProperties` of [TrackAssembly::inertia] and of
    /// `ChTrackedVehicle` (ChTrackedVehicle.cpp:344 and :350, which repeat the errors of the assembly).
    pub(crate) fn composite(
        parts: &[Self],
        transform: Frame,
        compiled_quirks: bool,
    ) -> Option<Self> {
        if compiled_quirks {
            return Self::compiled_composite(parts, transform);
        }
        let components: Vec<Component> = parts
            .iter()
            .map(|p| Component {
                frame: p.com_in_world(),
                mass: p.mass,
                inertia: p.inertia,
                is_void: false,
            })
            .collect();
        let c = composite::from_components(&components)?;
        Some(Self {
            mass: c.mass,
            transform,
            com: Frame::new(transform.inverse_transform_point(c.com), Quat::IDENTITY),
            inertia: to_local(transform.rotation, c.inertia),
        })
    }

    // The sums of `ChPart::AddInertiaProperties` and the shift by the mass-weighted centre `M c` in place of `c`. The
    // result need not be positive definite, and neither need the inertia of a part.
    fn compiled_composite(parts: &[Self], transform: Frame) -> Option<Self> {
        let mass: f64 = parts.iter().map(|p| p.mass).sum();
        let mut moment = Vec3::ZERO;
        let mut inertia = [[0.; 3]; 3];
        let mut add = |term: Tensor, sign: f64| {
            for (sum, x) in inertia
                .as_flattened_mut()
                .iter_mut()
                .zip(term.as_flattened())
            {
                *sum += sign * x;
            }
        };
        for p in parts {
            let frame = p.com_in_world();
            moment += p.mass * frame.position;
            add(to_world(frame.rotation, p.inertia), 1.);
            add(composite::shift(p.mass, frame.position), 1.);
        }
        add(composite::shift(1., moment), -1.);
        let finite = inertia.as_flattened().iter().all(|x| x.is_finite());
        (mass > 0. && finite).then(|| Self {
            mass,
            transform,
            com: Frame::new(
                transform.inverse_transform_point(moment / mass),
                transform.rotation,
            ),
            inertia: to_local(transform.rotation, inertia),
        })
    }

    /// The centroidal frame of the part in world axes (`m_xform * m_com`).
    pub fn com_in_world(&self) -> Frame {
        Frame::new(
            self.transform.transform_point(self.com.position),
            self.transform.rotation * self.com.rotation,
        )
    }
}

impl TrackAssembly {
    fn part_frame(&self, world: &System, location: Vec3) -> Option<Frame> {
        let c = world.body(self.chassis)?;
        let chassis = Frame::new(c.position, c.orientation);
        Some(Frame::new(
            chassis.transform_point(location),
            chassis.rotation,
        ))
    }

    /// `ChSprocket`: the gear body.
    pub fn sprocket_inertia(&self, world: &System) -> Option<PartInertia> {
        PartInertia::body(world, self.sprocket)
    }

    /// `ChTrackBrake`: a brake has no mass and the identity transform.
    pub fn brake_inertia(&self) -> PartInertia {
        PartInertia {
            mass: 0.,
            transform: Frame::new(Vec3::ZERO, Quat::IDENTITY),
            com: Frame::new(Vec3::ZERO, Quat::IDENTITY),
            inertia: [[0.; 3]; 3],
        }
    }

    /// `ChTranslationalIdler` or `ChDistanceIdler`: carrier and idler wheel, at the
    /// idler location on the chassis.
    pub fn idler_inertia(&self, world: &System) -> Option<PartInertia> {
        let frame = self.part_frame(world, self.idler_location)?;
        PartInertia::bodies(world, &[self.carrier, self.idler_wheel], frame)
    }

    /// `ChTrackWheel` of the idler.
    pub fn idler_wheel_inertia(&self, world: &System) -> Option<PartInertia> {
        PartInertia::body(world, self.idler_wheel)
    }

    /// `ChTranslationalDamperSuspension` or `ChRotationalDamperSuspension` `index`:
    /// arm and road wheel, at the suspension location on the chassis.
    pub fn suspension_inertia(&self, world: &System, index: usize) -> Option<PartInertia> {
        let frame = self.part_frame(world, *self.suspension_locations.get(index)?)?;
        let ids = [*self.arms.get(index)?, *self.road_wheels.get(index)?];
        PartInertia::bodies(world, &ids, frame)
    }

    /// `ChTrackWheel` of suspension `index`.
    pub fn road_wheel_inertia(&self, world: &System, index: usize) -> Option<PartInertia> {
        PartInertia::body(world, *self.road_wheels.get(index)?)
    }

    /// `ChTrackWheel` of roller `index`.
    pub fn roller_inertia(&self, world: &System, index: usize) -> Option<PartInertia> {
        PartInertia::body(world, *self.rollers.get(index)?)
    }

    /// `ChTrackShoeSinglePin` `index`, or `ChTrackShoeDoublePin` `index`: the shoe body with
    /// its connectors, at the shoe body frame.
    pub fn shoe_inertia(&self, world: &System, index: usize) -> Option<PartInertia> {
        if let Some((mesh, belt)) = &self.ancf {
            return belt
                .live_inertias(world, *mesh, &self.shoes, false)?
                .get(index)
                .copied();
        }
        let shoe = *self.shoes.get(index)?;
        let connectors = self.connectors.get(index)?;
        if connectors.is_empty() {
            return PartInertia::body(world, shoe);
        }
        let b = world.body(shoe)?;
        let mut ids = vec![shoe];
        ids.extend(connectors);
        PartInertia::bodies(world, &ids, Frame::new(b.position, b.orientation))
    }

    /// `ChTrackAssembly`: the composite of the sprocket, the idler, the suspensions, the
    /// rollers and the shoes (the brake has no mass), at the assembly location.
    ///
    /// The inertia is about the assembly centre of mass, as `ChPart::GetInertia`
    /// documents. With `compiled_quirks` it is the value of the compiled
    /// `ChTrackAssembly::UpdateInertiaProperties` (ChTrackAssembly.cpp:161), which
    /// subtracts the parallel-axis term of the mass-weighted centre `M c` without
    /// dividing it by the mass, `M² S(c)` in place of `M S(c)`, and which gives the COM
    /// frame the rotation of the transform in place of the identity
    /// (ChTrackAssembly.cpp:158). `ChWheeledVehicle::UpdateInertiaProperties` divides
    /// by the mass.
    pub fn inertia(&self, world: &System, compiled_quirks: bool) -> Option<PartInertia> {
        let transform = self.part_frame(world, self.location)?;
        let mut parts = vec![self.sprocket_inertia(world)?, self.idler_inertia(world)?];
        for i in 0..self.arms.len() {
            parts.push(self.suspension_inertia(world, i)?);
        }
        for i in 0..self.rollers.len() {
            parts.push(self.roller_inertia(world, i)?);
        }
        if let Some((mesh, belt)) = &self.ancf {
            parts.extend(belt.live_inertias(world, *mesh, &self.shoes, compiled_quirks)?);
        } else {
            for i in 0..self.shoes.len() {
                parts.push(self.shoe_inertia(world, i)?);
            }
        }
        PartInertia::composite(&parts, transform, compiled_quirks)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tensors_turn_both_ways() {
        let q = Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.7);
        let j = [[2., 0.1, -0.3], [0.1, 3., 0.2], [-0.3, 0.2, 4.]];
        let back = to_world(q, to_local(q, j));
        for (a, b) in back.iter().flatten().zip(j.iter().flatten()) {
            assert!((a - b).abs() < 1e-14);
        }
        // A quarter turn about Z swaps the X and Y moments.
        let z = Quat::from_axis_angle(Vec3::Z, core::f64::consts::FRAC_PI_2);
        let l = to_local(z, diagonal(Vec3::new(1., 2., 3.)));
        assert!((l[0][0] - 2.).abs() < 1e-15 && (l[1][1] - 1.).abs() < 1e-15);
    }
}

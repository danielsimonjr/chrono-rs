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
#[cfg(test)]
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
    fn body(world: &System, id: usize) -> Option<Self> {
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
        for i in 0..self.shoes.len() {
            parts.push(self.shoe_inertia(world, i)?);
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
        let mut world_inertia = c.inertia;
        let mut rotation = Quat::IDENTITY;
        if compiled_quirks {
            let excess = composite::shift(c.mass * (c.mass - 1.), c.com);
            for (row, e) in world_inertia.iter_mut().zip(excess) {
                for (v, e) in row.iter_mut().zip(e) {
                    *v -= e;
                }
            }
            rotation = transform.rotation;
        }
        Some(PartInertia {
            mass: c.mass,
            transform,
            com: Frame::new(transform.inverse_transform_point(c.com), rotation),
            inertia: to_local(transform.rotation, world_inertia),
        })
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

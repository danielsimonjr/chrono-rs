//! ChLinkDistance geometry and edits. Endpoints are fixed in the individual
//! COM frames. World points supplied at initialization are converted once.
use super::{DistanceData, Error, Frame, Mode, System, Vec3};
use crate::{basis::Basis3, physics::Body};

/// Live link geometry. Relative frames are in body order and their X axes
/// point toward the opposite anchor. Local endpoints are frame positions.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistanceLink {
    pub bodies: [usize; 2],
    pub frames: [Frame; 2],
    pub absolute: [Vec3; 2],
    pub mode: Mode,
    pub imposed_distance: f64,
    pub current_distance: f64,
    pub gap: f64,
}

impl DistanceLink {
    pub fn local(&self) -> [Vec3; 2] {
        self.frames.map(|frame| frame.position)
    }

    pub fn bilateral_count(&self) -> usize {
        usize::from(self.mode == Mode::Rod)
    }

    pub fn unilateral_count(&self) -> usize {
        usize::from(self.mode != Mode::Rod)
    }
}

impl System {
    pub(super) fn distance_bodies(&self, [a, b]: [usize; 2]) -> Result<[&Body; 2], Error> {
        let first = self.body(a).ok_or(Error::ConstraintFailure)?;
        let second = self.body(b).ok_or(Error::ConstraintFailure)?;
        if a == b || (first.fixed && second.fixed) {
            return Err(Error::ConstraintFailure);
        }
        first.validate()?;
        second.validate()?;
        Ok([first, second])
    }

    fn distance_data(&self, id: usize) -> Result<DistanceData, Error> {
        self.joints
            .get(id)
            .and_then(|j| j.distance_data())
            .ok_or(Error::ConstraintFailure)
    }

    fn distance_geometry(&self, data: DistanceData) -> Result<DistanceLink, Error> {
        let bodies = self.distance_bodies(data.bodies)?;
        let absolute = [
            bodies[0].point_to_world(data.local[0]),
            bodies[1].point_to_world(data.local[1]),
        ];
        let current_distance = (absolute[0] - absolute[1]).norm();
        if !data.length.is_finite() || data.length <= 0. || !current_distance.is_finite() {
            return Err(Error::ConstraintFailure);
        }
        let frame = |i: usize| -> Result<Frame, Error> {
            let direction = (absolute[1 - i] - absolute[i]).normalized();
            let local = bodies[i].direction_to_local(direction);
            let basis =
                Basis3::from_axis_x(local, Some(Vec3::Y)).ok_or(Error::ConstraintFailure)?;
            Ok(Frame {
                position: data.local[i],
                rotation: basis.quaternion(),
            })
        };
        let gap = current_distance - data.length;
        Ok(DistanceLink {
            bodies: data.bodies,
            frames: [frame(0)?, frame(1)?],
            absolute,
            mode: data.mode,
            imposed_distance: data.length,
            current_distance,
            gap: if data.mode == Mode::MaxDistance {
                -gap
            } else {
                gap
            },
        })
    }

    /// Current ChLinkDistance geometry at the most recent body poses.
    pub fn distance_link(&self, id: usize) -> Result<DistanceLink, Error> {
        self.distance_geometry(self.distance_data(id)?)
    }

    fn insert_distance(&mut self, data: DistanceData) -> Result<usize, Error> {
        self.distance_geometry(data)?;
        self.joints
            .try_reserve(1)
            .map_err(|_| Error::ConstraintFailure)?;
        let id = self.joints.len();
        self.edited_distance_output.remove(&id);
        self.joints.push(data.joint());
        Ok(id)
    }

    /// Initialize a rod or unilateral distance limit. With no imposed length
    /// the current anchor separation becomes the permanent positive target.
    pub fn add_distance_link(
        &mut self,
        bodies: [usize; 2],
        points: [Vec3; 2],
        relative: bool,
        length: Option<f64>,
        mode: Mode,
    ) -> Result<usize, Error> {
        let pair = self.distance_bodies(bodies)?;
        let local = if relative {
            points
        } else {
            [
                pair[0].point_to_local(points[0]),
                pair[1].point_to_local(points[1]),
            ]
        };
        let length = length.unwrap_or_else(|| {
            (pair[0].point_to_world(local[0]) - pair[1].point_to_world(local[1])).norm()
        });
        self.insert_distance(DistanceData {
            bodies,
            local,
            length,
            mode,
        })
    }

    /// Clone geometry and body references into a new joint slot. The copy
    /// has no stored force sample until a successful solve or scatter.
    pub fn clone_distance_link(&mut self, id: usize) -> Result<usize, Error> {
        self.insert_distance(self.distance_data(id)?)
    }

    pub(in crate::physics) fn pending_distance_output(
        &self,
        id: usize,
    ) -> Option<super::DistanceOutput> {
        let saved = *self.edited_distance_output.get(&id)?;
        (saved.current == self.joints.get(id)?.distance_data()?).then_some(saved)
    }

    fn edit_distance(&mut self, id: usize, data: DistanceData) -> Result<(), Error> {
        self.distance_geometry(data)?;
        // Live geometry and the next solve use the new settings. WriteOutput still
        // reports the previous gap and local tension, even after several edits.
        let previous = self
            .pending_distance_output(id)
            .map(|s| (s.gap, s.tension))
            .or_else(|| {
                let gap = self.distance_link(id).ok()?.gap;
                Some((gap, self.distance_reaction(id).unwrap_or(0.)))
            });
        if let Some((gap, tension)) = previous {
            self.edited_distance_output.insert(
                id,
                super::DistanceOutput {
                    current: data,
                    gap,
                    tension,
                },
            );
        } else {
            self.edited_distance_output.remove(&id);
        }
        self.joints[id] = data.joint();
        // Last accepted force snapshots refer to the old geometry or mode.
        self.distance_reactions.retain(|(joint, _)| *joint != id);
        Ok(())
    }

    /// Change endpoint 0 or 1 without changing the imposed length.
    pub fn set_distance_endpoint(
        &mut self,
        id: usize,
        end: usize,
        point: Vec3,
        relative: bool,
    ) -> Result<(), Error> {
        let mut data = self.distance_data(id)?;
        let local = data.local.get_mut(end).ok_or(Error::ConstraintFailure)?;
        *local = if relative {
            point
        } else {
            self.distance_bodies(data.bodies)?[end].point_to_local(point)
        };
        self.edit_distance(id, data)
    }

    pub fn set_imposed_distance(&mut self, id: usize, length: f64) -> Result<(), Error> {
        let mut data = self.distance_data(id)?;
        data.length = length;
        self.edit_distance(id, data)
    }

    pub fn set_distance_mode(&mut self, id: usize, mode: Mode) -> Result<(), Error> {
        let mut data = self.distance_data(id)?;
        data.mode = mode;
        self.edit_distance(id, data)
    }
}

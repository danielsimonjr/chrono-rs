//! Snapshot both solvers and their links together so that body and shaft
//! indices are always interpreted in the scene that produced them.
use super::{Coupling, Couplings, DrivelineShaft, InnerShaft};
use crate::{
    archive::{Reader, Writer},
    math::{Frame, Vec3},
    physics::System,
    shaft::checkpoint::{load, save_train, Train},
};

const TAG: [u8; 4] = *b"CPLD";

// A finite multiplier may still overflow the shaft or housing torque.
fn checked_reaction(link: Coupling, multiplier: f64) -> Option<f64> {
    if matches!(link, Coupling::Gearbox { .. }) {
        link.gearbox_torques(multiplier)?;
    }
    Some(multiplier)
}

impl Couplings {
    /// Save a coupled scene, including the last reactions. Links appended
    /// since the last successful solve need not have a reaction yet.
    pub fn checkpoint(&self, world: &System, train: &Train) -> Option<Vec<u8>> {
        let mut w = Writer::new(TAG);
        w.bytes(&world.checkpoint()?)?;
        self.write(&mut w, world, train)?;
        Some(w.finish())
    }

    /// The train, the links and the last reactions, for the bodies of `world`. A coupled scene and a system with
    /// shafts share this record.
    pub(crate) fn write(&self, w: &mut Writer, world: &System, train: &Train) -> Option<()> {
        if self.reactions.len() > self.links.len()
            || self.links.iter().any(|link| !link.valid(world, train))
        {
            return None;
        }
        w.bytes(&save_train(train)?)?;
        w.usize(self.links.len())?;
        for &link in &self.links {
            let (tag, shaft, body, axis) = match link {
                Coupling::Rotation { shaft, body, axis } => (0, shaft, body, axis),
                Coupling::Translation {
                    shaft, body, axis, ..
                } => (1, shaft, body, axis),
                Coupling::Gearbox {
                    a,
                    body,
                    axis,
                    output_axis,
                    ..
                } => (if output_axis.is_some() { 3 } else { 2 }, a, body, axis),
                Coupling::Driveline(inner) => (
                    5,
                    inner.shaft,
                    inner.bodies[0],
                    match inner.kind {
                        InnerShaft::LinearSpinB { direction } => direction,
                        _ => Vec3::Z,
                    },
                ),
            };
            w.u8(tag)?;
            w.usize(shaft)?;
            w.usize(body)?;
            w.vec3(axis)?;
            match link {
                Coupling::Rotation { .. } => {}
                Coupling::Translation { point, .. } => w.vec3(point)?,
                Coupling::Gearbox {
                    b,
                    ratio,
                    output_axis,
                    ..
                } => {
                    w.usize(b)?;
                    w.f64(ratio)?;
                    if let Some(output) = output_axis {
                        w.vec3(output)?;
                    }
                }
                Coupling::Driveline(inner) => {
                    w.usize(inner.bodies[1])?;
                    for frame in inner.frames {
                        w.vec3(frame.position)?;
                        w.quat(frame.rotation)?;
                    }
                    let (kind, other) = match inner.kind {
                        InnerShaft::RotationA { other } => (0, other),
                        InnerShaft::RotationB => (1, 0),
                        InnerShaft::LinearA => (2, 0),
                        InnerShaft::LinearB => (3, 0),
                        InnerShaft::LinearSpinB { .. } => (4, 0),
                    };
                    w.u8(kind)?;
                    w.usize(other)?;
                }
            }
        }
        w.usize(self.reactions.len())?;
        for (&link, &reaction) in self.links.iter().zip(&self.reactions) {
            w.f64(checked_reaction(link, reaction)?)?;
        }
        Some(())
    }

    /// Verify both nested checkpoints and every link before returning the scene.
    pub fn restore(bytes: &[u8]) -> Option<(Self, System, Train)> {
        let mut r = Reader::new(bytes, TAG)?;
        let world = System::from_checkpoint(r.bytes()?)?;
        let (couplings, train) = Self::read(&mut r, &world)?;
        r.done().then_some((couplings, world, train))
    }

    /// Read [Self::write], with every link checked against the bodies of `world` and the train.
    pub(crate) fn read(r: &mut Reader<'_>, world: &System) -> Option<(Self, Train)> {
        let train = load(r.bytes()?)?;
        let count = r.count(1 + 2 * 4 + 3 * 8)?;
        let mut links = Vec::new();
        links.try_reserve_exact(count).ok()?;
        for _ in 0..count {
            let kind = r.u8()?;
            let shaft = r.usize()?;
            let body = r.usize()?;
            let axis = r.vec3()?;
            let link = match kind {
                0 => Coupling::Rotation { shaft, body, axis },
                1 => Coupling::Translation {
                    shaft,
                    body,
                    axis,
                    point: r.vec3()?,
                },
                2 | 3 => Coupling::Gearbox {
                    a: shaft,
                    b: r.usize()?,
                    body,
                    ratio: r.f64()?,
                    axis,
                    output_axis: if kind == 3 { Some(r.vec3()?) } else { None },
                },
                5 => {
                    let second = r.usize()?;
                    let mut frame = || {
                        Some(Frame {
                            position: r.vec3()?,
                            rotation: r.quat()?,
                        })
                    };
                    let frames = [frame()?, frame()?];
                    let (tag, other) = (r.u8()?, r.usize()?);
                    let kind = match tag {
                        0 => InnerShaft::RotationA { other },
                        1 => InnerShaft::RotationB,
                        2 => InnerShaft::LinearA,
                        3 => InnerShaft::LinearB,
                        4 => InnerShaft::LinearSpinB { direction: axis },
                        _ => return None,
                    };
                    Coupling::Driveline(DrivelineShaft {
                        shaft,
                        bodies: [body, second],
                        frames,
                        kind,
                    })
                }
                _ => return None,
            };
            if !link.valid(world, &train) {
                return None;
            }
            links.push(link);
        }
        let n = r.count(8)?;
        if n > count {
            return None;
        }
        let mut reactions = Vec::new();
        reactions.try_reserve_exact(n).ok()?;
        for &link in &links[..n] {
            reactions.push(checked_reaction(link, r.f64()?)?);
        }
        Some((Self { links, reactions }, train))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::{Quat, Vec3},
        physics::Body,
        shaft::{engine::Engine, Shaft},
    };

    fn scene() -> (Couplings, System, Train) {
        let mut world = System::new(Vec3::ZERO);
        let mut body = Body::new(2., Vec3::Y).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::Y, 0.5);
        world.add_body(body);
        let shaft = Shaft {
            inertia: 1.,
            angle: 0.25,
            torque: 2.,
            speed: 1.,
            fixed: false,
        };
        let train = Train {
            shafts: vec![
                shaft,
                Shaft {
                    speed: 0.5,
                    ..shaft
                },
                Shaft {
                    fixed: true,
                    speed: 0.,
                    torque: 0.,
                    ..shaft
                },
            ],
            engines: vec![Engine {
                shafts: [1, 2],
                torque: vec![[0., 1.], [10., 2.]],
                losses: vec![],
                throttle: 0.5,
            }],
            ..Train::default()
        };
        let links = vec![
            Coupling::Rotation {
                shaft: 1,
                body: 0,
                axis: Vec3::Z,
            },
            Coupling::Translation {
                shaft: 0,
                body: 0,
                axis: Vec3::X,
                point: Vec3::Y * 0.2,
            },
        ];
        (
            Couplings {
                links,
                reactions: vec![-1.25],
            },
            world,
            train,
        )
    }

    #[test]
    fn combined_archive_preserves_subsystems_link_frames_and_partial_reactions() {
        let (links, world, train) = scene();
        let bytes = links.checkpoint(&world, &train).unwrap();
        let (restored, bodies, shafts) = Couplings::restore(&bytes).unwrap();
        assert_eq!(restored, links);
        assert_eq!(world.checkpoint().unwrap(), bodies.checkpoint().unwrap());
        assert_eq!(save_train(&train).unwrap(), save_train(&shafts).unwrap());
        assert_eq!(restored.checkpoint(&bodies, &shafts).unwrap(), bytes);
        for end in 0..bytes.len() {
            assert!(Couplings::restore(&bytes[..end]).is_none());
        }
    }

    #[test]
    fn restored_links_replay_the_same_motion_and_reactions() {
        let (links, world, train) = scene();
        replay(links, world, train);
    }

    fn replay(mut links: Couplings, mut world: System, mut train: Train) {
        links.step(&mut world, &mut train, 0.001).unwrap();
        let bytes = links.checkpoint(&world, &train).unwrap();
        let (mut copy, mut bodies, mut shafts) = Couplings::restore(&bytes).unwrap();
        assert_eq!(copy, links);
        for _ in 0..3 {
            links.step(&mut world, &mut train, 0.001).unwrap();
            copy.step(&mut bodies, &mut shafts, 0.001).unwrap();
            assert_eq!(copy.reactions, links.reactions);
            assert_eq!(
                copy.checkpoint(&bodies, &shafts).unwrap(),
                links.checkpoint(&world, &train).unwrap()
            );
        }
    }

    #[test]
    fn straight_and_angled_gearboxes_preserve_reaction_and_replay() {
        for output_axis in [None, Some(Vec3::X)] {
            let (_, world, train) = scene();
            let mut couplings = Couplings::default();
            let link = Coupling::Gearbox {
                a: 0,
                b: 1,
                body: 0,
                ratio: -2.,
                axis: Vec3::Z,
                output_axis,
            };
            couplings.links.push(link);
            let bytes = couplings.checkpoint(&world, &train).unwrap();
            assert_eq!(Couplings::restore(&bytes).unwrap().0, couplings);
            replay(couplings, world, train);
        }
    }

    #[test]
    fn rejects_invalid_gearbox_geometry_and_overflowing_torques() {
        let (_, world, train) = scene();
        for (b, ratio, output_axis, reaction) in [
            (0, -2., None, 1.),
            (3, -2., Some(Vec3::X), 1.),
            (1, 0., None, 1.),
            (1, -2., Some(Vec3::ZERO), 1.),
            (1, -2., None, f64::MAX),
            (1, -2., Some(Vec3::X), f64::MAX),
        ] {
            let link = Coupling::Gearbox {
                a: 0,
                b,
                body: 0,
                ratio,
                axis: Vec3::Z,
                output_axis,
            };
            let couplings = Couplings {
                links: vec![link],
                reactions: vec![reaction],
            };
            assert!(couplings.checkpoint(&world, &train).is_none());

            // Bypass the encoder checks to test a malformed, checksummed link.
            let mut w = Writer::new(TAG);
            w.bytes(&world.checkpoint().unwrap()).unwrap();
            w.bytes(&save_train(&train).unwrap()).unwrap();
            w.usize(1).unwrap();
            w.u8(if output_axis.is_some() { 3 } else { 2 }).unwrap();
            w.usize(0).unwrap();
            w.usize(0).unwrap();
            w.vec3(Vec3::Z).unwrap();
            w.usize(b).unwrap();
            w.f64(ratio).unwrap();
            if let Some(output) = output_axis {
                w.vec3(output).unwrap();
            }
            w.usize(1).unwrap();
            w.f64(reaction).unwrap();
            assert!(Couplings::restore(&w.finish()).is_none());
        }
    }

    #[test]
    fn invalid_subsystems_are_rejected_even_under_a_valid_outer_checksum() {
        let (_, world, train) = scene();
        let mut bodies = world.checkpoint().unwrap();
        let mut shafts = save_train(&train).unwrap();
        let archive = |a: &[u8], b: &[u8]| {
            let mut w = Writer::new(TAG);
            w.bytes(a).unwrap();
            w.bytes(b).unwrap();
            w.usize(0).unwrap();
            w.usize(0).unwrap();
            w.finish()
        };
        assert!(Couplings::restore(&archive(&bodies, &shafts)).is_some());
        assert!(Couplings::restore(&archive(&shafts, &bodies)).is_none());
        bodies[12] ^= 1;
        assert!(Couplings::restore(&archive(&bodies, &shafts)).is_none());
        bodies[12] ^= 1;
        shafts[12] ^= 1;
        assert!(Couplings::restore(&archive(&bodies, &shafts)).is_none());
        let mut w = Writer::new(TAG);
        w.usize(u32::MAX as usize).unwrap();
        assert!(Couplings::restore(&w.finish()).is_none());
    }

    #[test]
    fn link_ids_tags_axes_and_reaction_counts_are_checked() {
        let (mut links, world, train) = scene();
        links.reactions = vec![0.; 3];
        assert!(links.checkpoint(&world, &train).is_none());
        links.reactions.clear();
        links.links.push(Coupling::Rotation {
            shaft: 3,
            body: 0,
            axis: Vec3::X,
        });
        assert!(links.checkpoint(&world, &train).is_none());

        for (tag, shaft, body, axis, n) in [
            (4, 0, 0, Vec3::X, 0),
            (0, 3, 0, Vec3::X, 0),
            (0, 0, 1, Vec3::X, 0),
            (0, 0, 0, Vec3::ZERO, 0),
            (0, 0, 0, Vec3::X, 2),
        ] {
            let mut w = Writer::new(TAG);
            w.bytes(&world.checkpoint().unwrap()).unwrap();
            w.bytes(&save_train(&train).unwrap()).unwrap();
            w.usize(1).unwrap();
            w.u8(tag).unwrap();
            w.usize(shaft).unwrap();
            w.usize(body).unwrap();
            w.vec3(axis).unwrap();
            w.usize(n).unwrap();
            for _ in 0..n {
                w.f64(1.).unwrap();
            }
            assert!(Couplings::restore(&w.finish()).is_none());
        }
    }
}

//! Snapshot both solvers and their links together so that body and shaft
//! indices are always interpreted in the scene that produced them.
use super::{Coupling, Couplings};
use crate::{
    archive::{Reader, Writer},
    physics::System,
    shaft::checkpoint::{load, save_train, Train},
};

const TAG: [u8; 4] = *b"CPLD";

impl Couplings {
    /// Save a coupled scene, including the last reactions. Links appended
    /// since the last successful solve need not have a reaction yet.
    pub fn checkpoint(&self, world: &System, train: &Train) -> Option<Vec<u8>> {
        if self.reactions.len() > self.links.len()
            || self.links.iter().any(|link| !link.valid(world, train))
        {
            return None;
        }
        let mut w = Writer::new(TAG);
        w.bytes(&world.checkpoint()?)?;
        w.bytes(&save_train(train)?)?;
        w.usize(self.links.len())?;
        for &link in &self.links {
            let (shaft, body, axis, point) = match link {
                Coupling::Rotation { shaft, body, axis } => (shaft, body, axis, None),
                Coupling::Translation {
                    shaft,
                    body,
                    axis,
                    point,
                } => (shaft, body, axis, Some(point)),
            };
            w.u8(u8::from(point.is_some()))?;
            w.usize(shaft)?;
            w.usize(body)?;
            w.vec3(axis)?;
            if let Some(point) = point {
                w.vec3(point)?;
            }
        }
        w.usize(self.reactions.len())?;
        for &reaction in &self.reactions {
            w.f64(reaction)?;
        }
        Some(w.finish())
    }

    /// Verify both nested checkpoints and every link before returning the scene.
    pub fn restore(bytes: &[u8]) -> Option<(Self, System, Train)> {
        let mut r = Reader::new(bytes, TAG)?;
        let world = System::from_checkpoint(r.bytes()?)?;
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
                _ => return None,
            };
            if !link.valid(&world, &train) {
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
        for _ in 0..n {
            reactions.push(r.f64()?);
        }
        r.done()
            .then_some((Self { links, reactions }, world, train))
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
        let (mut links, mut world, mut train) = scene();
        links.step(&mut world, &mut train, 0.001).unwrap();
        let bytes = links.checkpoint(&world, &train).unwrap();
        let (mut copy, mut bodies, mut shafts) = Couplings::restore(&bytes).unwrap();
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
            (2, 0, 0, Vec3::X, 0),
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

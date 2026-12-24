//! Rigid-system hydraulic mount records. Geometry is local to the bodies,
//! so restoring a displaced mechanism must retain the initial length.
use super::{Body, Mount, Reader, Writer};
use crate::hydraulic::{Actuator, Cylinder, State, Throttle, Valve};

impl Mount {
    // Two body IDs, 29 scalars and a flag. A throttle adds four scalars.
    pub(super) const MIN_BYTES: usize = 2 * 4 + 29 * 8 + 1;

    pub(super) fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.a)?;
        w.usize(self.b)?;
        w.vec3(self.anchor_a)?;
        w.vec3(self.anchor_b)?;
        w.f64(self.initial_length)?;
        let a = self.actuator;
        let c = a.cylinder;
        let v = a.valve;
        for x in [
            a.pump,
            a.tank,
            a.oil_bulk,
            a.hose_bulk,
            a.cylinder_bulk,
            a.hoses[0],
            a.hoses[1],
            a.hoses[2],
            c.piston_diameter,
            c.rod_diameter,
            c.lengths[0],
            c.lengths[1],
            v.limit,
            v.dead_zone,
            v.frequency,
            v.nominal_flow,
            v.nominal_drop,
        ] {
            w.f64(x)?;
        }
        w.bool(a.throttle.is_some())?;
        if let Some(t) = a.throttle {
            for x in [t.diameter, t.density, t.limit, t.discharge] {
                w.f64(x)?;
            }
        }
        w.f64(self.state.spool)?;
        for pressure in self.state.pressure {
            w.f64(pressure)?;
        }
        w.f64(self.command)
    }

    pub(super) fn read(r: &mut Reader<'_>, bodies: &[Body]) -> Option<Self> {
        let mount = Self {
            a: r.usize()?,
            b: r.usize()?,
            anchor_a: r.vec3()?,
            anchor_b: r.vec3()?,
            initial_length: r.f64()?,
            actuator: Actuator {
                pump: r.f64()?,
                tank: r.f64()?,
                oil_bulk: r.f64()?,
                hose_bulk: r.f64()?,
                cylinder_bulk: r.f64()?,
                hoses: [r.f64()?, r.f64()?, r.f64()?],
                cylinder: Cylinder {
                    piston_diameter: r.f64()?,
                    rod_diameter: r.f64()?,
                    lengths: [r.f64()?, r.f64()?],
                },
                valve: Valve {
                    limit: r.f64()?,
                    dead_zone: r.f64()?,
                    frequency: r.f64()?,
                    nominal_flow: r.f64()?,
                    nominal_drop: r.f64()?,
                },
                throttle: if r.bool()? {
                    Some(Throttle {
                        diameter: r.f64()?,
                        density: r.f64()?,
                        limit: r.f64()?,
                        discharge: r.f64()?,
                    })
                } else {
                    None
                },
            },
            state: State {
                spool: r.f64()?,
                pressure: [r.f64()?, r.f64()?, r.f64()?],
            },
            command: r.f64()?,
        };
        mount.sample(bodies)?;
        Some(mount)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{math::Vec3, physics::System};

    fn mount() -> Mount {
        Mount {
            a: 0,
            b: 1,
            anchor_a: Vec3::Y * 0.02,
            anchor_b: Vec3::Z * 0.01,
            initial_length: 0.99,
            actuator: Actuator::default(),
            state: State {
                spool: -0.12,
                pressure: [4.1e6, 4.3e6, 5.1e6],
            },
            command: 0.37,
        }
    }

    #[test]
    fn mounted_actuators_replay_and_removal_restores_legacy_bytes() {
        let mut system = System::new(Vec3::ZERO);
        // The legacy layout has no mesh mode record.
        system.mesh_contact_mode = crate::physics::MeshContactMode::Auto;
        let mut support = Body::new(1., Vec3::ZERO).unwrap();
        support.fixed = true;
        support.family = 1;
        system.add_body(support);
        system.add_body(Body::new(50., Vec3::X).unwrap());
        let legacy = system.checkpoint().unwrap();
        let mut throttled = mount();
        throttled.actuator.throttle = Some(Throttle {
            diameter: 0.004,
            ..Throttle::default()
        });
        throttled.actuator.valve.frequency = 27.;
        system.hydraulics.push(throttled);
        system.hydraulics.push(mount());
        let saved = system.checkpoint().unwrap();
        let prefix = legacy.len() - 4;
        assert_eq!(&saved[..prefix], &legacy[..prefix]);
        assert_eq!(&saved[prefix..prefix + 4], b"HY01");
        assert_eq!(saved.len() - legacy.len(), 8 + 2 * Mount::MIN_BYTES + 4 * 8);
        let mut restored = System::from_checkpoint(&saved).unwrap();
        assert_eq!(restored.checkpoint().unwrap(), saved);
        assert_eq!(restored.hydraulics[0].initial_length, 0.99);
        assert_eq!(restored.hydraulics[1].state, mount().state);
        for _ in 0..3 {
            system.step(1e-6).unwrap();
            restored.step(1e-6).unwrap();
            assert_eq!(restored.checkpoint().unwrap(), system.checkpoint().unwrap());
        }
        let mut removed = System::from_checkpoint(&saved).unwrap();
        removed.hydraulics.clear();
        assert_eq!(removed.checkpoint().unwrap(), legacy);
    }

    #[test]
    fn rejects_invalid_mounts_and_geometry() {
        let mut system = System::new(Vec3::ZERO);
        system.add_body(Body::new(1., Vec3::ZERO).unwrap());
        system.add_body(Body::new(1., Vec3::X).unwrap());
        system.hydraulics.push(mount());
        assert!(system.checkpoint().is_some());
        system.hydraulics[0].b = 2;
        assert!(system.checkpoint().is_none());
        system.hydraulics[0] = mount();
        system.hydraulics[0].actuator.oil_bulk = -1.;
        assert!(system.checkpoint().is_none());
        system.hydraulics[0] = mount();
        system.hydraulics[0].initial_length = 5.;
        assert!(system.checkpoint().is_none());
    }
}

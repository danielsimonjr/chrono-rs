//! ChLinkBushing: a FREE [LinkLock] whose `LinkForce` terms of X, Y and Z (and of Rx, Ry and Rz for a mount) hold
//! the diagonal stiffness and damping of the bushing, so that `ChLinkLock::UpdateForces` applies the compliance.
//!
//! Units: metres, radians, seconds; stiffness in N/m and N·m/rad, damping in N·s/m and N·m·s/rad.
use super::lock::{LinkLock, LockBodyState, LockForceDof, LockType};
use crate::math::{Frame, Vec3};

/// `ChLinkBushing::Type`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BushingType {
    /// Six compliant degrees of freedom.
    Mount,
    /// Three compliant translations; the rotations are free.
    Spherical,
}

/// ChLinkBushing between body 1 and body 2.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkBushing {
    kind: BushingType,
    link: LinkLock,
}

const DOFS: [LockForceDof; 6] = [
    LockForceDof::X,
    LockForceDof::Y,
    LockForceDof::Z,
    LockForceDof::Rx,
    LockForceDof::Ry,
    LockForceDof::Rz,
];

impl LinkBushing {
    /// `ChLinkBushing(bushing_type)`: a ChLinkLock changed to the FREE type, without force terms until
    /// [Self::initialize].
    pub fn new(kind: BushingType) -> Self {
        Self {
            kind,
            link: LinkLock::with_type(LockType::Free),
        }
    }

    /// `ChLinkBushing::Type`.
    pub fn bushing_type(&self) -> BushingType {
        self.kind
    }

    /// The general lock joint that carries the bushing.
    pub fn link(&self) -> &LinkLock {
        &self.link
    }

    /// `Initialize(body1, body2, frame, K, R)`: both markers at the world frame `frame`, then an active force term
    /// for each compliant degree of freedom with the diagonal entry of `stiffness` and `damping` (X, Y, Z, then the
    /// rotations about X, Y, Z). The other entries of the matrices take no part, as in C++. Rejected, with the bushing
    /// unchanged, for an invalid body state or frame, or a non-finite diagonal entry.
    pub fn initialize(
        &mut self,
        body1: &LockBodyState,
        body2: &LockBodyState,
        frame: Frame,
        stiffness: &[[f64; 6]; 6],
        damping: &[[f64; 6]; 6],
    ) -> bool {
        let compliant = match self.kind {
            BushingType::Mount => 6,
            BushingType::Spherical => 3,
        };
        let mut next = self.link.clone();
        if !next.initialize(body1, body2, frame) {
            return false;
        }
        for (i, dof) in DOFS.into_iter().enumerate().take(compliant) {
            let f = next.force_mut(dof);
            f.set_active(true);
            if !f.set_spring_coefficient(stiffness[i][i])
                || !f.set_damping_coefficient(damping[i][i])
            {
                return false;
            }
        }
        self.link = next;
        true
    }

    /// `ChLinkLock::Update(time)` at the body states; see [LinkLock::update].
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<()> {
        self.link.update(time, body1, body2)
    }

    /// `GetForce`: the force terms of X, Y and Z at the relative position and speed of marker 1 in marker 2 of the
    /// last update (N, in the axes of marker 2).
    pub fn force(&self) -> Vec3 {
        let s = self.link.lock_state();
        self.terms(0, [s.rel_m.pos, s.rel_m_dt.pos])
    }

    /// `GetTorque`: the force terms of Rx, Ry and Rz at the relative rotation vector and angular speed of the last
    /// update (N·m, in the axes of marker 2); zero for a spherical bushing.
    pub fn torque(&self) -> Vec3 {
        let s = self.link.lock_state();
        self.terms(3, [s.rel_rotaxis, s.rel_wvel])
    }

    fn terms(&self, first: usize, [x, x_dt]: [Vec3; 2]) -> Vec3 {
        let t = self.link.lock_state().time;
        let term = |i: usize, x: f64, x_dt: f64| {
            self.link
                .force(DOFS[first + i])
                .filter(|f| f.is_active())
                .and_then(|f| f.force_torque(x, x_dt, t))
                .unwrap_or(0.)
        };
        Vec3::new(
            term(0, x.x, x_dt.x),
            term(1, x.y, x_dt.y),
            term(2, x.z, x_dt.z),
        )
    }

    /// `ArchiveOut`: the type, then the archive of the lock joint ([LinkLock::write_archive]), in one checked record.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = crate::archive::Writer::new(*b"BUSH");
        let ok = (|| {
            w.u8(match self.kind {
                BushingType::Mount => 0,
                BushingType::Spherical => 1,
            })?;
            w.bytes(&self.link.write_archive())
        })();
        debug_assert!(ok.is_some());
        w.finish()
    }

    /// `ArchiveIn`: None for a damaged record, an unknown type, a lock joint that [LinkLock::read_archive] refuses, or
    /// a lock type other than FREE.
    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = crate::archive::Reader::new(bytes, *b"BUSH")?;
        let kind = match r.u8()? {
            0 => BushingType::Mount,
            1 => BushingType::Spherical,
            _ => return None,
        };
        let link = LinkLock::read_archive(r.bytes()?)?;
        (r.done() && link.lock_type() == LockType::Free).then_some(Self { kind, link })
    }
}

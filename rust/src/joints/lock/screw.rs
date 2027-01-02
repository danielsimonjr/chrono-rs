//! Standalone ChLinkLockScrew. Extend the revolute lock by coupling its Z row to twist.
use super::{cqw_row, gl, LinkLock, LockBodyState, LockType};
use crate::archive::{Reader, Writer};
use crate::math::Vec3;
use std::f64::consts::{PI, TAU};

/// Marker 1 advances along marker 2's Z axis by one signed thread per turn.
#[derive(Clone, Debug, PartialEq)]
pub struct LinkLockScrew {
    link: LinkLock,
    tau: f64,
}

impl Default for LinkLockScrew {
    fn default() -> Self {
        Self::new()
    }
}

impl LinkLockScrew {
    /// The default thread is 0.05 m per revolution.
    pub fn new() -> Self {
        Self {
            link: LinkLock::with_type(LockType::Revolute),
            tau: 0.05 / TAU,
        }
    }

    pub fn link(&self) -> &LinkLock {
        &self.link
    }

    /// Configure the markers and other lock properties. Call [Self::update] for the screw rows.
    pub fn link_mut(&mut self) -> &mut LinkLock {
        &mut self.link
    }

    /// Signed travel in metres per revolution.
    pub fn thread(&self) -> f64 {
        self.tau * TAU
    }

    pub fn set_thread(&mut self, thread: f64) -> bool {
        self.set_transmission_ratio(thread / TAU)
    }

    /// Signed travel in metres per radian.
    pub fn transmission_ratio(&self) -> f64 {
        self.tau
    }

    /// Reject zero, subnormal or nonfinite ratios and overflowing threads without changing the joint.
    pub fn set_transmission_ratio(&mut self, tau: f64) -> bool {
        if !tau.is_normal() || !(tau * TAU).is_finite() {
            return false;
        }
        self.tau = tau;
        true
    }

    /// Compute the full lock state, replacing only the active axial constraint.
    pub fn update(
        &mut self,
        time: f64,
        body1: &LockBodyState,
        body2: &LockBodyState,
    ) -> Option<()> {
        let tau = self.tau;
        let lead = self.thread();
        self.link.update_with(
            body1,
            body2,
            |l| l.update_time(time),
            |l| {
                l.update_forces();
                let active = |i| l.mask.row(i).is_some_and(|r| r.is_active());
                if !active(2) {
                    return;
                }
                let row = usize::from(active(0)) + usize::from(active(1));
                let s = &mut l.state;
                let q = s.rel_m.rot;
                // Pick a component with a well-conditioned inverse and use its first
                // and second derivatives throughout the row. The sign follows the quadrant.
                // ChLinkLockScrew.cpp switches at this literal threshold.
                #[allow(clippy::approx_constant)]
                let (i, x, half, sign) = if q.w.abs() < 0.707 {
                    let sign = if q.z < 0. { -1. } else { 1. };
                    (3, q.w, sign * q.w.acos(), sign)
                } else if q.w < 0. {
                    (6, q.z, PI - q.z.asin(), 1.)
                } else {
                    (6, q.z, q.z.asin(), -1.)
                };
                let d = 1. - x * x;
                let a = 2. * tau * sign / d.sqrt();
                let b = a * x / d;
                let rate = s.rel_m_dt.component(i);
                let curvature = b * rate * rate;
                // Choose the nearest turn, retaining the C++ half-thread tie convention.
                let mut gap = s.rel_m.pos.z - 2. * tau * half;
                gap -= lead * (gap / lead).floor();
                let shifted = gap - lead * (gap / lead).ceil();
                s.c[row] = if shifted.abs() < gap.abs() {
                    shifted
                } else {
                    gap
                };
                s.c_dt[row] = s.rel_m_dt.pos.z + a * rate;
                s.c_dtdt[row] = s.rel_m_dtdt.pos.z + curvature + a * s.rel_m_dtdt.component(i);
                // Ct is zero for fixed markers. Qc moves the known curvature to the right side.
                s.qc[row] = s.qc_temp[2] + a * s.qc_temp[i] - curvature;
                // Retain just the twist part for reaction reporting. The base lock
                // already accounts for the axial force acting at marker 1.
                let gl2 = gl(body2.rotation);
                let twist = cqw_row(&s.cq2_temp[i], &gl2);
                l.axial_couple = Vec3::new(twist[3], twist[4], twist[5]) * a;
                for j in 3..7 {
                    s.cq1[row][j] += a * s.cq1_temp[i][j];
                    s.cq2[row][j] += a * s.cq2_temp[i][j];
                }
                s.cqw1[row] = cqw_row(&s.cq1[row], &gl(body1.rotation));
                s.cqw2[row] = cqw_row(&s.cq2[row], &gl2);
            },
        )
    }

    /// Binary port archive of the thread setting and the base lock.
    pub fn write_archive(&self) -> Vec<u8> {
        let mut w = Writer::new(*b"SCRW");
        let ok = w
            .f64(self.tau)
            .and_then(|_| w.bytes(&self.link.write_archive()));
        debug_assert!(ok.is_some());
        w.finish()
    }

    pub fn read_archive(bytes: &[u8]) -> Option<Self> {
        let mut r = Reader::new(bytes, *b"SCRW")?;
        let mut screw = Self::new();
        if !screw.set_transmission_ratio(r.f64()?) {
            return None;
        }
        screw.link = LinkLock::read_archive(r.bytes()?)?;
        r.done().then_some(screw)
    }
}

//! The added mass of `ChLoadHydrodynamics`: for `n` hydrodynamic bodies a full
//! 6n × 6n matrix `A` of coefficients (kg, kg·m, kg·m²), constant in inertial
//! axes or in the axes of the body reference frames ([AddedMassFrame]).
//!
//! The coefficients of body `i` refer to the velocity of the origin of its
//! reference frame and its angular velocity. With the velocity coordinates of
//! `ChBody`, `u_i = (v_i, w_i)` (the absolute velocity of the center of mass
//! and the angular velocity in the axes of the COM frame), these are `T_i u_i`
//! and the load is `f_i = -T_iᵀ Σ_j A_ij (T_j du_j/dt + c_j)`, where `c_j`
//! holds the centripetal acceleration of the reference origin of body `j`.
//! [AddedMass::matrix] gives `[T_iᵀ A_ij T_j]` and [AddedMass::force] the
//! velocity-dependent part.
use crate::math::{Frame, Quat, Vec3};

/// Most hydrodynamic bodies of one load.
pub const MAX_BODIES: usize = 64;

/// A 6 × 6 matrix, row-major.
pub type Matrix6 = [[f64; 6]; 6];

/// `ChLoadHydrodynamics::AddedMassFrame`: the axes in which the coefficients
/// are constant.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AddedMassFrame {
    #[default]
    Inertial,
    /// Axes of the body reference frame.
    Body,
}

/// The configuration of one hydrodynamic body: its center of mass with the
/// COM axes and its reference frame, in world coordinates (m), and its
/// angular velocity in world axes (rad/s).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pose {
    pub com: Frame,
    pub reference: Frame,
    pub angular_velocity: Vec3,
}

fn mul(a: &Matrix6, b: &Matrix6) -> Matrix6 {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..6).fold(0., |s, k| s + a[i][k] * b[k][j])))
}

fn transpose(a: &Matrix6) -> Matrix6 {
    std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
}

fn identity() -> Matrix6 {
    std::array::from_fn(|r| std::array::from_fn(|c| f64::from(r == c)))
}

/// `ComputeTransformation`: the matrix `T` of the module documentation.
pub fn transformation(frame: AddedMassFrame, pose: &Pose) -> Matrix6 {
    // The columns of [v_ref; w_abs] for unit v and w, turned to the axes of the frame.
    let d = pose.com.position - pose.reference.position;
    let axes = |v: Vec3| match frame {
        AddedMassFrame::Inertial => v,
        AddedMassFrame::Body => pose.reference.rotation.conjugate().rotate(v),
    };
    let mut t = [[0.; 6]; 6];
    for (c, e) in [Vec3::X, Vec3::Y, Vec3::Z].into_iter().enumerate() {
        let w = pose.com.rotation.rotate(e);
        for (row, col, v) in [(0, c, e), (0, 3 + c, d.cross(w)), (3, 3 + c, w)] {
            let v = axes(v);
            for (r, x) in [v.x, v.y, v.z].into_iter().enumerate() {
                t[row + r][col] = x;
            }
        }
    }
    t
}

/// `ComputeShiftTransformation`: the matrix `S` that takes coefficients about
/// `point` (in the body reference frame, m) to the reference origin as
/// `S_iᵀ A_ij S_j`, for a reference frame turned by `rotation`.
pub fn shift_transformation(rotation: Quat, point: Vec3, frame: AddedMassFrame) -> Matrix6 {
    let d = match frame {
        AddedMassFrame::Inertial => rotation.rotate(point),
        AddedMassFrame::Body => point,
    };
    let skew = [[0., -d.z, d.y], [d.z, 0., -d.x], [-d.y, d.x, 0.]];
    let mut s = identity();
    for r in 0..3 {
        for c in 0..3 {
            s[r][3 + c] = -skew[r][c];
        }
    }
    s
}

/// `Sᵀ A S` for one self block, as `OnReadDataAM` shifts the updated blocks.
pub fn shift_self_block(block: &Matrix6, shift: &Matrix6) -> Matrix6 {
    mul(&mul(&transpose(shift), block), shift)
}

/// The coefficients of `n` hydrodynamic bodies.
#[derive(Clone, Debug, PartialEq)]
pub struct AddedMass {
    bodies: usize,
    frame: AddedMassFrame,
    /// 6n × 6n, row-major.
    a: Vec<f64>,
}

impl AddedMass {
    /// `ChLoadHydrodynamics(body_blocks)`: one 6 × 6n block (row-major) per
    /// body. `Err` names the reason: no body or more than [MAX_BODIES], a
    /// block of another size (the C++ throws) or a nonfinite value.
    pub fn new(blocks: &[Vec<f64>], frame: AddedMassFrame) -> Result<Self, String> {
        let bodies = blocks.len();
        if !(1..=MAX_BODIES).contains(&bodies) {
            return Err(format!("{bodies} hydrodynamic bodies"));
        }
        let mut load = Self {
            bodies,
            frame,
            a: Vec::new(),
        };
        load.set_blocks(blocks)?;
        Ok(load)
    }

    pub fn bodies(&self) -> usize {
        self.bodies
    }
    /// `GetAddedMassFrame`.
    pub fn frame(&self) -> AddedMassFrame {
        self.frame
    }

    /// `SetAddedMassFrame`: the axes in which the coefficients are constant from now on.
    pub fn set_frame(&mut self, frame: AddedMassFrame) {
        self.frame = frame;
    }

    /// The coefficients, 6n × 6n row-major: the blocks of the bodies one after the other.
    pub fn coefficients(&self) -> &[f64] {
        &self.a
    }

    /// `SetBodyAddedMassBlocks`. `Err` (coefficients kept) for a count or
    /// size that differs (the C++ asserts) or a nonfinite value.
    pub fn set_blocks(&mut self, blocks: &[Vec<f64>]) -> Result<(), String> {
        let n = self.bodies;
        let n6 = 6 * n;
        if blocks.len() != n {
            return Err(format!("{} blocks for {n} bodies", blocks.len()));
        }
        if let Some(i) = blocks.iter().position(|b| b.len() != 6 * n6) {
            return Err(format!("block {i} is not 6 × {n6}"));
        }
        if !blocks.iter().flatten().all(|v| v.is_finite()) {
            return Err("added mass blocks must be finite".into());
        }
        self.a = blocks.concat();
        Ok(())
    }

    /// `UpdateBodyAddedMassBlocks`: replaces the self blocks `A_ii`. `Err`
    /// (coefficients kept) for another count or a nonfinite value.
    pub fn update_self_blocks(&mut self, blocks: &[Matrix6]) -> Result<(), String> {
        if blocks.len() != self.bodies {
            return Err(format!(
                "{} blocks for {} bodies",
                blocks.len(),
                self.bodies
            ));
        }
        if !blocks.iter().flatten().flatten().all(|v| v.is_finite()) {
            return Err("added mass blocks must be finite".into());
        }
        for (i, block) in blocks.iter().enumerate() {
            self.set(i, i, block);
        }
        Ok(())
    }

    /// `ShiftBlocks`: `A_ij` becomes `S_iᵀ A_ij S_j`. `Err` (coefficients
    /// kept) for another count of transformations or a nonfinite result.
    pub fn shift(&mut self, shifts: &[Matrix6]) -> Result<(), String> {
        if shifts.len() != self.bodies {
            return Err(format!(
                "{} shifts for {} bodies",
                shifts.len(),
                self.bodies
            ));
        }
        let next = Self {
            a: self.congruence(shifts),
            ..*self
        };
        if !next.a.iter().all(|v| v.is_finite()) {
            return Err("the shifted added mass is not finite".into());
        }
        *self = next;
        Ok(())
    }

    fn block(&self, i: usize, j: usize) -> Matrix6 {
        let n6 = 6 * self.bodies;
        std::array::from_fn(|r| std::array::from_fn(|c| self.a[(6 * i + r) * n6 + 6 * j + c]))
    }

    fn set(&mut self, i: usize, j: usize, block: &Matrix6) {
        let n6 = 6 * self.bodies;
        for (r, line) in block.iter().enumerate() {
            let at = (6 * i + r) * n6 + 6 * j;
            self.a[at..at + 6].copy_from_slice(line);
        }
    }

    /// `[T_iᵀ A_ij T_j]`, row-major.
    fn congruence(&self, t: &[Matrix6]) -> Vec<f64> {
        let mut out = self.clone();
        for i in 0..self.bodies {
            for j in 0..self.bodies {
                let block = mul(&mul(&transpose(&t[i]), &self.block(i, j)), &t[j]);
                out.set(i, j, &block);
            }
        }
        out.a
    }

    fn transformations(&self, poses: &[Pose]) -> Option<Vec<Matrix6>> {
        (poses.len() == self.bodies).then(|| {
            poses
                .iter()
                .map(|p| transformation(self.frame, p))
                .collect()
        })
    }

    /// `ComputeAddedMassMatrix`: the 6n × 6n added mass in the velocity
    /// coordinates `u` at the given poses, row-major. `None` for another
    /// count of poses.
    pub fn matrix(&self, poses: &[Pose]) -> Option<Vec<f64>> {
        Some(self.congruence(&self.transformations(poses)?))
    }

    /// `IntLoadResidual_F`: the velocity-dependent generalized forces
    /// `-T_iᵀ Σ_j A_ij c_j` (N, and N·m in COM axes), six per body. `None`
    /// for another count of poses.
    pub fn force(&self, poses: &[Pose]) -> Option<Vec<f64>> {
        let t = self.transformations(poses)?;
        let n6 = 6 * self.bodies;
        let mut c = vec![0.; n6];
        for (j, p) in poses.iter().enumerate() {
            // ComputeCentripetalTerm.
            let r = p.reference.position - p.com.position;
            let w = p.angular_velocity;
            let mut a = w.cross(w.cross(r));
            if self.frame == AddedMassFrame::Body {
                a = p.reference.rotation.conjugate().rotate(a);
            }
            c[6 * j..6 * j + 3].copy_from_slice(&[a.x, a.y, a.z]);
        }
        let f: Vec<f64> = self
            .a
            .chunks_exact(n6)
            .map(|row| -row.iter().zip(&c).fold(0., |s, (a, c)| s + a * c))
            .collect();
        Some(
            (0..n6)
                .map(|k| {
                    let (i, col) = (k / 6, k % 6);
                    (0..6).fold(0., |s, r| s + t[i][r][col] * f[6 * i + r])
                })
                .collect(),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pose(q: Quat, com: Vec3) -> Pose {
        let reference = Frame::new(Vec3::new(1., -2., 0.5), q);
        Pose {
            com: Frame::new(
                reference.transform_point(com),
                q * Quat::from_axis_angle(Vec3::Y, 0.7),
            ),
            reference,
            angular_velocity: Vec3::new(0.3, -1.1, 0.8),
        }
    }

    fn apply(m: &Matrix6, u: [f64; 6]) -> [f64; 6] {
        std::array::from_fn(|r| (0..6).fold(0., |s, c| s + m[r][c] * u[c]))
    }

    /// T u is the velocity of the reference origin and the angular velocity.
    #[test]
    fn the_transformation_gives_the_reference_velocity() {
        let p = pose(
            Quat::from_axis_angle(Vec3::X, 0.4),
            Vec3::new(0.2, 0.1, -0.3),
        );
        let v = Vec3::new(0.5, 0.25, -2.);
        let w = p.com.rotation.conjugate().rotate(p.angular_velocity);
        let u = [v.x, v.y, v.z, w.x, w.y, w.z];
        let at = v + p
            .angular_velocity
            .cross(p.reference.position - p.com.position);
        for (frame, turn) in [
            (AddedMassFrame::Inertial, Quat::IDENTITY),
            (AddedMassFrame::Body, p.reference.rotation.conjugate()),
        ] {
            let got = apply(&transformation(frame, &p), u);
            let (a, b) = (turn.rotate(at), turn.rotate(p.angular_velocity));
            for (x, y) in got.iter().zip([a.x, a.y, a.z, b.x, b.y, b.z]) {
                assert!((x - y).abs() < 1e-14, "{frame:?}: {got:?}");
            }
        }
    }

    #[test]
    fn invalid_blocks_keep_the_coefficients() {
        let eye: Vec<f64> = identity().concat();
        assert!(AddedMass::new(&[], AddedMassFrame::Inertial).is_err());
        assert!(AddedMass::new(&[vec![1.; 35]], AddedMassFrame::Inertial).is_err());
        let mut a = AddedMass::new(std::slice::from_ref(&eye), AddedMassFrame::Body).unwrap();
        let before = a.clone();
        assert!(a.set_blocks(&[eye.clone(), eye.clone()]).is_err());
        assert!(a.set_blocks(&[vec![f64::NAN; 36]]).is_err());
        assert!(a.update_self_blocks(&[]).is_err());
        assert!(a.update_self_blocks(&[[[f64::INFINITY; 6]; 6]]).is_err());
        assert!(a.shift(&[]).is_err());
        assert!(a.shift(&[[[1e200; 6]; 6]]).is_err());
        assert!(a.matrix(&[]).is_none() && a.force(&[]).is_none());
        assert_eq!(a, before);
        a.update_self_blocks(&[[[2.; 6]; 6]]).unwrap();
        assert_eq!(a.a, vec![2.; 36]);
    }
}

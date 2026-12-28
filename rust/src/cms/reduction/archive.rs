//! Archive of a reduced assembly (`ChCmsAssembly::SaveReducedModel` and `LoadReducedModel`) in the
//! shared checkpoint envelope of [crate::archive] (kind `CMSA`): the settings and sizes, the modal
//! analysis, every matrix of the reduction and the reduced state, so that a loaded assembly steps
//! as the saved one. Chrono writes the same members through its archive classes; the factors of
//! `K_IIc` are rebuilt from the internal stiffness and the scaled constraint rows, as Chrono
//! refactors the matrix it archives (`m_solver_invKIIc_MATRIX`).
use super::{
    interior_factor, CmsAssembly, CmsError, CmsSettings, CmsTimers, FloatingFrame, ModalSolver,
    Modes, ReductionType, TangentMatrices,
};
use crate::{
    archive::{Reader, Writer},
    cms::{damping::CmsQuirks, matrix::Mat},
};

const KIND: [u8; 4] = *b"CMSA";
// Bounds of a loaded archive: the items and constraints of a full model in Wasm, at most 720
// modes, and at most 32 MiB, checked before anything is decoded (the archive of the largest
// reduction in Wasm, 120 items, 720 constraints and 100 modes, takes about 16 MiB).
const MAX_ITEMS: usize = 120;
const MAX_CONSTRAINTS: usize = 720;
const MAX_MODES: usize = 720;
/// Largest archive [CmsAssembly::load_reduced_model] accepts (bytes).
pub const MAX_REDUCED_MODEL_BYTES: usize = 32 << 20;

fn write_mat(w: &mut Writer, m: &Mat) -> Option<()> {
    m.data().iter().try_for_each(|&v| w.f64(v))
}

fn write_list(w: &mut Writer, v: &[f64]) -> Option<()> {
    v.iter().try_for_each(|&x| w.f64(x))
}

fn write_frame(w: &mut Writer, f: &FloatingFrame) -> Option<()> {
    w.vec3(f.position)?;
    w.quat(f.rotation)?;
    w.vec3(f.velocity)?;
    w.vec3(f.angular_velocity)
}

fn read_list(r: &mut Reader, n: usize) -> Option<Vec<f64>> {
    (0..n).map(|_| r.f64()).collect()
}

fn read_mat(r: &mut Reader, rows: usize, cols: usize) -> Option<Mat> {
    Mat::from_rows(rows, cols, &read_list(r, rows.checked_mul(cols)?)?)
}

fn read_frame(r: &mut Reader) -> Option<FloatingFrame> {
    Some(FloatingFrame {
        position: r.vec3()?,
        rotation: r.quat()?,
        velocity: r.vec3()?,
        angular_velocity: r.vec3()?,
    })
}

impl CmsAssembly {
    /// Save the reduced assembly with its state (`SaveReducedModel`). Fails only on a non-finite
    /// value, which a valid assembly does not hold.
    pub fn save_reduced_model(&self) -> Result<Vec<u8>, CmsError> {
        self.write().ok_or(CmsError::InvalidInput)
    }

    fn write(&self) -> Option<Vec<u8>> {
        let mut w = Writer::new(KIND);
        let s = &self.settings;
        w.bool(s.reduction == ReductionType::Herting)?;
        w.bool(s.static_correction)?;
        w.bool(s.internal_nodes_update)?;
        w.bool(s.automatic_gravity)?;
        w.bool(s.quirks.compiled_quirks)?;
        w.bool(s.modal_solver == ModalSolver::SparseLu)?;
        for n in [
            self.nb,
            self.ni,
            self.nci,
            self.modes.eigenvalues.len(),
            self.nsc,
        ] {
            w.usize(n)?;
        }
        w.usize(self.cq_ii.len())?;
        for &(i, j, v) in &self.cq_ii {
            w.usize(i)?;
            w.usize(j)?;
            w.f64(v)?;
        }
        write_list(&mut w, &self.modes.eigenvalues)?;
        self.modes
            .vectors
            .iter()
            .try_for_each(|v| write_list(&mut w, v))?;
        write_list(&mut w, &self.frequencies)?;
        write_frame(&mut w, &self.f0)?;
        write_frame(&mut w, &self.f)?;
        w.f64(self.scale_cq)?;
        w.f64(self.tol_cf)?;
        for v in [
            &self.x0,
            &self.full_x,
            &self.full_v,
            &self.res_cf,
            &self.forces_internal,
            &self.xb,
            &self.vb,
            &self.q,
            &self.qd,
            &self.qdd,
        ] {
            write_list(&mut w, v)?;
        }
        for m in self.matrices() {
            write_mat(&mut w, m)?;
        }
        for m in [&self.ptkp, &self.ptrp] {
            w.bool(m.is_some())?;
            if let Some(m) = m {
                write_mat(&mut w, m)?;
            }
        }
        // Only projected static damping needs this extension. Existing archives have no suffix.
        if let Some(full) = &self.r_loc {
            write_mat(&mut w, full)?;
        }
        Some(w.finish())
    }

    // The matrices of the archive, in its order.
    fn matrices(&self) -> [&Mat; 23] {
        let t = &self.tangent;
        [
            &self.m_loc,
            &self.m_ii,
            &self.k_ii,
            &self.psi,
            &self.psi_s,
            &self.psi_d,
            &self.psi_cor,
            &self.psi_cor_l,
            &self.mbi_psist_mii,
            &self.m_red,
            &self.k_red,
            &self.r_red,
            &self.u0,
            &self.q0,
            &self.p_perp,
            &self.p_f,
            &self.n_red[0],
            &self.n_red[1],
            &self.n_red[2],
            &self.c_red,
            &t.mass,
            &t.stiffness,
            &t.damping,
        ]
    }

    /// Load a reduced assembly saved by [Self::save_reduced_model] (`LoadReducedModel`). Rejects
    /// an archive above [MAX_REDUCED_MODEL_BYTES], a damaged or truncated archive, another kind of
    /// archive, sizes beyond 120 items, 720 constraints and 720 modes, sizes that do not fit the
    /// settings, non-unit rotations and a singular `K_IIc`.
    pub fn load_reduced_model(bytes: &[u8]) -> Result<Self, CmsError> {
        Self::read(bytes).ok_or(CmsError::InvalidInput)?
    }

    fn read(bytes: &[u8]) -> Option<Result<Self, CmsError>> {
        if bytes.len() > MAX_REDUCED_MODEL_BYTES {
            return None;
        }
        let mut r = Reader::new(bytes, KIND)?;
        let herting = r.bool()?;
        let settings = CmsSettings {
            reduction: if herting {
                ReductionType::Herting
            } else {
                ReductionType::CraigBampton
            },
            static_correction: r.bool()?,
            internal_nodes_update: r.bool()?,
            automatic_gravity: r.bool()?,
            quirks: CmsQuirks {
                compiled_quirks: r.bool()?,
            },
            modal_solver: if r.bool()? {
                ModalSolver::SparseLu
            } else {
                ModalSolver::SparseQr
            },
        };
        let [nb, ni, nci, count, nsc] =
            [r.usize()?, r.usize()?, r.usize()?, r.usize()?, r.usize()?];
        let expected_nsc =
            usize::from(settings.static_correction && settings.internal_nodes_update);
        if nb == 0
            || nb > MAX_ITEMS
            || ni > MAX_ITEMS - nb
            || nci > MAX_CONSTRAINTS
            || count == 0
            || count > MAX_MODES
            || nsc != expected_nsc
            || (herting && count < 6)
        {
            return None;
        }
        let (nb6, ni6, items) = (6 * nb, 6 * ni, nb + ni);
        let rows = if herting { 6 * items } else { ni6 };
        let nm = count + nsc;
        let n_red = nb6 + nm;
        let entries = r.count(20)?;
        let mut cq_ii = Vec::with_capacity(entries);
        for _ in 0..entries {
            let (i, j, v) = (r.usize()?, r.usize()?, r.f64()?);
            if i >= nci || j >= ni6 || v == 0. {
                return None;
            }
            cq_ii.push((i, j, v));
        }
        let eigenvalues = read_list(&mut r, count)?;
        let vectors = (0..count)
            .map(|_| read_list(&mut r, rows))
            .collect::<Option<Vec<_>>>()?;
        let frequencies = read_list(&mut r, count)?;
        let f0 = read_frame(&mut r)?;
        let f = read_frame(&mut r)?;
        let (scale_cq, tol_cf) = (r.f64()?, r.f64()?);
        let lists = [
            7 * items,
            7 * items,
            6 * items,
            6,
            ni6,
            7 * nb,
            nb6,
            nm,
            nm,
            nm,
        ]
        .map(|n| read_list(&mut r, n));
        let [x0, full_x, full_v, res_cf, forces_internal, xb, vb, q, qd, qdd] = lists;
        let n = 6 * items;
        let shapes = [
            (n, n),
            (ni6, ni6),
            (ni6, ni6),
            (nb6 + ni6 + nci, n_red),
            (ni6, nb6),
            (ni6, count),
            (ni6, nsc),
            (nci, nsc),
            (nb6, ni6),
            (n_red, n_red),
            (n_red, n_red),
            (n_red, n_red),
            (n_red, 6),
            (6, n_red),
            (n_red, n_red),
            (6, 6),
            (n_red, n_red),
            (n_red, n_red),
            (n_red, n_red),
            (n_red, 9),
            (n_red, n_red),
            (n_red, n_red),
            (n_red, n_red),
        ];
        let mut m = shapes
            .iter()
            .map(|&(a, b)| read_mat(&mut r, a, b))
            .collect::<Option<Vec<_>>>()?
            .into_iter();
        let mut optional = || -> Option<Option<Mat>> {
            if r.bool()? {
                Some(Some(read_mat(&mut r, n_red, n_red)?))
            } else {
                Some(None)
            }
        };
        let (ptkp, ptrp) = (optional()?, optional()?);
        let r_loc = if nsc > 0 && !settings.quirks.compiled_quirks && !r.done() {
            Some(read_mat(&mut r, n, n)?)
        } else {
            None
        };
        if !r.done() {
            return None;
        }
        let unit = |q: crate::math::Quat| (q.norm() - 1.).abs() <= 1e-10;
        let rotations = xb.as_ref()?.chunks(7).chain(x0.as_ref()?.chunks(7));
        if !unit(f0.rotation)
            || !unit(f.rotation)
            || rotations
                .map(|c| crate::math::Quat::new(c[3], c[4], c[5], c[6]))
                .any(|q| !unit(q))
        {
            return None;
        }
        let mut next = || m.next();
        let (m_loc, m_ii, k_ii) = (next()?, next()?, next()?);
        let k_iic = match interior_factor(&k_ii, nci, &cq_ii, settings.modal_solver) {
            Ok(lu) => lu,
            Err(e) => return Some(Err(e)),
        };
        Some(Ok(Self {
            settings,
            nb,
            ni,
            nci,
            nm,
            nsc,
            x0: x0?,
            f0,
            f,
            full_x: full_x?,
            full_v: full_v?,
            frequencies,
            modes: Modes {
                eigenvalues,
                vectors,
            },
            m_loc,
            m_ii,
            k_ii,
            k_iic,
            cq_ii,
            scale_cq,
            psi: next()?,
            psi_s: next()?,
            psi_d: next()?,
            psi_cor: next()?,
            psi_cor_l: next()?,
            mbi_psist_mii: next()?,
            m_red: next()?,
            k_red: next()?,
            r_red: next()?,
            r_loc,
            u0: next()?,
            q0: next()?,
            p_perp: next()?,
            p_f: next()?,
            n_red: [next()?, next()?, next()?],
            c_red: next()?,
            ptkp,
            ptrp,
            tangent: TangentMatrices {
                mass: next()?,
                stiffness: next()?,
                damping: next()?,
            },
            tol_cf,
            res_cf: res_cf?,
            forces_internal: forces_internal?,
            xb: xb?,
            vb: vb?,
            q: q?,
            qd: qd?,
            qdd: qdd?,
            timers: CmsTimers::default(),
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        cms::{CmsDamping, FullModel},
        math::{Quat, Vec3},
    };

    // One boundary and one internal item on a spring chain, two Craig-Bampton shapes.
    fn tiny() -> CmsAssembly {
        let n = 12;
        let mut mass = vec![0.; n * n];
        let mut stiffness = vec![0.; n * n];
        for i in 0..n {
            mass[i * n + i] = 1.;
            stiffness[i * n + i] = 2.;
            if i + 1 < n {
                stiffness[i * n + i + 1] = -0.5;
                stiffness[(i + 1) * n + i] = -0.5;
            }
        }
        let model = FullModel {
            boundary_items: 1,
            internal_items: 1,
            boundary_constraints: 0,
            internal_constraints: 0,
            mass,
            stiffness,
            jacobian: vec![],
            positions: vec![0., 0., 0., 1., 0., 0., 0., 1., 0., 0., 1., 0., 0., 0.],
            frame_position: Vec3::ZERO,
            frame_rotation: Quat::new(1., 0., 0., 0.),
        };
        let unit = |k: usize| (0..6).map(|i| f64::from(u8::from(i == k))).collect();
        let modes = Modes {
            eigenvalues: vec![-1., -2.],
            vectors: vec![unit(0), unit(1)],
        };
        CmsAssembly::reduce_with_modes(&model, CmsSettings::default(), &CmsDamping::None, modes)
            .unwrap()
    }

    // Every truncation is refused; every byte changed, with the checksum made valid again, gives an
    // error or an assembly that saves to the same bytes, never a panic.
    #[test]
    fn truncated_and_corrupted_archives_at_every_length() {
        let mut a = tiny();
        a.qdd = vec![0.25, -0.5];
        let bytes = a.save_reduced_model().unwrap();
        let loaded = CmsAssembly::load_reduced_model(&bytes).unwrap();
        assert_eq!(loaded.modal_accelerations(), [0.25, -0.5]);
        for cut in 0..bytes.len() {
            assert!(
                CmsAssembly::load_reduced_model(&bytes[..cut]).is_err(),
                "{cut}"
            );
        }
        let content = bytes.len() - 4;
        for k in 0..content {
            for flip in [0x01_u8, 0x80, 0xff] {
                let mut damaged = bytes[..content].to_vec();
                damaged[k] ^= flip;
                let crc = crate::archive::crc32(&damaged);
                damaged.extend(crc.to_le_bytes());
                if let Ok(other) = CmsAssembly::load_reduced_model(&damaged) {
                    assert_eq!(other.save_reduced_model().unwrap(), damaged, "{k}");
                }
            }
        }
    }

    #[test]
    fn round_trip_and_checks_after_the_envelope() {
        let a = tiny();
        let loaded = CmsAssembly::load_reduced_model(&a.save_reduced_model().unwrap()).unwrap();
        assert_eq!(format!("{loaded:?}"), format!("{a:?}"));
        // Archives with a valid checksum that only the checks after the envelope refuse.
        let mut nsc = a.clone();
        nsc.nsc = 1;
        let mut rotation = a.clone();
        rotation.xb[3] = 2.;
        let mut frame = a.clone();
        frame.f.rotation = Quat::new(0.5, 0., 0., 0.);
        let mut row = a.clone();
        row.cq_ii.push((0, 0, 1.));
        let mut herting = a.clone();
        herting.settings.reduction = ReductionType::Herting;
        let mut no_boundary = a.clone();
        no_boundary.nb = 0;
        let mut extra = a.save_reduced_model().unwrap();
        extra.truncate(extra.len() - 4);
        extra.push(0);
        let crc = crate::archive::crc32(&extra);
        extra.extend(crc.to_le_bytes());
        for (name, bytes) in [
            ("static correction count", nsc.save_reduced_model().unwrap()),
            ("item rotation", rotation.save_reduced_model().unwrap()),
            ("frame rotation", frame.save_reduced_model().unwrap()),
            ("constraint row", row.save_reduced_model().unwrap()),
            ("Herting modes", herting.save_reduced_model().unwrap()),
            ("boundary items", no_boundary.save_reduced_model().unwrap()),
            ("trailing byte", extra),
            ("size", vec![0; MAX_REDUCED_MODEL_BYTES + 1]),
        ] {
            assert_eq!(
                CmsAssembly::load_reduced_model(&bytes).err(),
                Some(CmsError::InvalidInput),
                "{name}"
            );
        }
    }
}

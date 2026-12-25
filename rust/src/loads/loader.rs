//! `ChLoader` and its classes: a force field `F(u, v, w)` on a [Loadable] turned into the generalized load
//! `Q = N' F`, at one point (`ChLoaderUatomic`, `ChLoaderUVatomic`, `ChLoaderUVWatomic`) or integrated over the length,
//! surface or volume (`ChLoaderUdistributed`, `ChLoaderUVdistributed`, `ChLoaderUVWdistributed`).
//!
//! `ChLoad`, the load that wraps a loader, is a [LoadCustom] whose model is a [Loader] ([Load]): its state blocks,
//! finite-difference Jacobians and residual hooks are those of `ChLoadCustom`, as in C++.
use std::fmt;

use super::{ElementLoadable, LoadCustom, LoadModel, Loadable};
use crate::element_load::Gravity;
use crate::math::Vec3;
use crate::quadrature::{tetrahedron_rule, triangle_rule, GaussLegendre};

/// Largest integration order per coordinate: the size of `ChQuadrature::GetStaticTables`. The triangle and
/// tetrahedron tables end at 5.
pub const MAX_LOADER_POINTS: usize = 10;

/// Where a loader evaluates its force: the class of the C++ loader. Orders are those of `GetIntegrationPointsU`, `V`
/// and `W`; a triangle takes the order of `U` alone, a triangle prism those of `U` and `W`, a tetrahedron that of `U`.
/// A box and a line have coordinates in -1..1, a triangle and a tetrahedron in 0..1.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LoaderRule {
    /// `ChLoaderUdistributed`.
    DistributedU([usize; 1]),
    /// `ChLoaderUatomic`: the point of `SetApplication`, 0 by default.
    AtomicU([f64; 1]),
    /// `ChLoaderUVdistributed`.
    DistributedUV([usize; 2]),
    /// `ChLoaderUVatomic`.
    AtomicUV([f64; 2]),
    /// `ChLoaderUVWdistributed`.
    DistributedUVW([usize; 3]),
    /// `ChLoaderUVWatomic`.
    AtomicUVW([f64; 3]),
}

impl LoaderRule {
    fn valid(&self) -> bool {
        let orders = |n: &[usize]| n.iter().all(|n| (1..=MAX_LOADER_POINTS).contains(n));
        let point = |p: &[f64]| p.iter().all(|x| x.is_finite());
        match self {
            Self::DistributedU(n) => orders(n),
            Self::DistributedUV(n) => orders(n),
            Self::DistributedUVW(n) => orders(n),
            Self::AtomicU(p) => point(p),
            Self::AtomicUV(p) => point(p),
            Self::AtomicUVW(p) => point(p),
        }
    }
}

/// The `ComputeF` of a loader.
pub trait LoaderForce: fmt::Debug + Send {
    /// A boxed copy.
    fn clone_force(&self) -> Box<dyn LoaderForce>;
    /// `ComputeF`: write the field load `f` (zero on entry; `num_field_coords` values) at the parametric point `at`
    /// (unused coordinates are 0), at the states `x` and `w` when given, else at those of `loadable`. None refuses.
    fn compute_f(
        &self,
        at: [f64; 3],
        loadable: &dyn Loadable,
        x: Option<&[f64]>,
        w: Option<&[f64]>,
        f: &mut [f64],
    ) -> Option<()>;
    /// `ChLoader::IsStiff`.
    fn is_stiff(&self) -> bool {
        false
    }
}

impl Clone for Box<dyn LoaderForce> {
    fn clone(&self) -> Self {
        self.clone_force()
    }
}

/// `ChLoaderForceOnSurface`: a constant force (N, world axes) in the first three field coordinates. Not stiff.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ForceOnSurface(Vec3);

impl ForceOnSurface {
    /// The loader with `force`; None when it is not finite. The compiled constructor leaves the force zero.
    pub fn new(force: Vec3) -> Option<Self> {
        force.is_finite().then_some(Self(force))
    }
    /// `SetForce`; None and unchanged when not finite.
    pub fn set_force(&mut self, force: Vec3) -> Option<()> {
        *self = Self::new(force)?;
        Some(())
    }
    /// `GetForce`.
    pub fn force(&self) -> Vec3 {
        self.0
    }
}

impl LoaderForce for ForceOnSurface {
    fn clone_force(&self) -> Box<dyn LoaderForce> {
        Box::new(*self)
    }
    fn compute_f(
        &self,
        _: [f64; 3],
        _: &dyn Loadable,
        _: Option<&[f64]>,
        _: Option<&[f64]>,
        f: &mut [f64],
    ) -> Option<()> {
        f.get_mut(..3)?
            .copy_from_slice(&[self.0.x, self.0.y, self.0.z]);
        Some(())
    }
}

/// `ChLoaderGravity::ComputeF`: the acceleration times the density of the loadable, or the one that overrides it.
/// The order [Gravity::points] belongs to the rule of the [Loader].
impl LoaderForce for Gravity {
    fn clone_force(&self) -> Box<dyn LoaderForce> {
        Box::new(*self)
    }
    fn compute_f(
        &self,
        _: [f64; 3],
        loadable: &dyn Loadable,
        _: Option<&[f64]>,
        _: Option<&[f64]>,
        f: &mut [f64],
    ) -> Option<()> {
        if matches!(f.len(), 3 | 6 | 9) {
            let g = self.acceleration * self.point_density(loadable.density());
            f[..3].copy_from_slice(&[g.x, g.y, g.z]);
        }
        Some(())
    }
}

/// A field load that is a polynomial of the point, minus a spring and a damper on the first three coordinates of the
/// state: `F_i = c0_i + u cu_i + v cv_i + w cw_i + w² cww_i - k x_i - d w_i`, the spring and damper for `i < 3`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FieldForce {
    /// The rows `c0`, `cu`, `cv`, `cw` and `cww`, in the units of the field load (force, then torque).
    pub coefficients: [[f64; 6]; 5],
    /// `k`.
    pub stiffness: f64,
    /// `d`.
    pub damping: f64,
    /// `IsStiff`.
    pub stiff: bool,
}

impl LoaderForce for FieldForce {
    fn clone_force(&self) -> Box<dyn LoaderForce> {
        Box::new(*self)
    }
    fn compute_f(
        &self,
        [u, v, w]: [f64; 3],
        loadable: &dyn Loadable,
        x: Option<&[f64]>,
        rate: Option<&[f64]>,
        f: &mut [f64],
    ) -> Option<()> {
        let own = |given: Option<&[f64]>, stored: fn(&dyn Loadable) -> Vec<f64>| match given {
            Some(s) => s.to_vec(),
            None => stored(loadable),
        };
        let x = own(x, |l| l.loadable_state_block_x());
        let rate = own(rate, |l| l.loadable_state_block_w());
        let c = &self.coefficients;
        for (i, f) in f.iter_mut().enumerate().take(6) {
            *f = c[0][i] + u * c[1][i] + v * c[2][i] + w * c[3][i] + w * w * c[4][i];
            if i < 3 {
                *f -= self.stiffness * x.get(i)? + self.damping * rate.get(i)?;
            }
        }
        Some(())
    }
    fn is_stiff(&self) -> bool {
        self.stiff
    }
}

/// `ChLoader`: a force field and the rule that turns it into `Q`.
#[derive(Debug, Clone)]
pub struct Loader {
    rule: LoaderRule,
    force: Box<dyn LoaderForce>,
    compiled_quirks: bool,
}

/// One point of a rule: the coordinates and the factors of `detJ`, in the order of the C++ product.
type Point = ([f64; 3], [f64; 3]);

impl Loader {
    /// A loader of `force`. None for an order outside 1 to [MAX_LOADER_POINTS] or a point that is not finite.
    pub fn new(rule: LoaderRule, force: Box<dyn LoaderForce>) -> Option<Self> {
        rule.valid().then_some(Self {
            rule,
            force,
            compiled_quirks: false,
        })
    }

    /// Off (the default): the rule of a triangle prism takes `w` from the Gauss points of the thickness, in -1..1, as
    /// `ChLoadableUVW::IsTrianglePrismIntegrationNeeded` documents. On: `w` of thickness point `i` is the `v` root of
    /// triangle point `i`, as compiled (`Vlroots[iw]` in ChLoaderUVW.cpp); a thickness order above the number of
    /// triangle points, for which the compiled loop reads past the table, is refused.
    pub fn set_compiled_quirks(&mut self, on: bool) {
        self.compiled_quirks = on;
    }

    /// Whether [Self::set_compiled_quirks] is on.
    pub fn compiled_quirks(&self) -> bool {
        self.compiled_quirks
    }

    /// The rule: `GetIntegrationPointsU`, `V` and `W`, or the point of application.
    pub fn rule(&self) -> LoaderRule {
        self.rule
    }

    /// `SetApplication` of the atomic loaders, or other orders. None, unchanged, for a refused rule.
    pub fn set_rule(&mut self, rule: LoaderRule) -> Option<()> {
        rule.valid().then(|| self.rule = rule)
    }

    /// The force field.
    pub fn force(&self) -> &dyn LoaderForce {
        self.force.as_ref()
    }

    /// `ChLoader::IsStiff`.
    pub fn is_stiff(&self) -> bool {
        self.force.is_stiff()
    }

    /// `ComputeNF` of the interface of the rule: `ChLoadableU`, `ChLoadableUV` or `ChLoadableUVW`.
    fn nf(&self, loadable: &dyn Loadable, at: [f64; 3], f: &[f64], x: Option<&[f64]>) -> super::Nf {
        use LoaderRule::*;
        match self.rule {
            DistributedU(_) | AtomicU(_) => loadable.compute_nf_u(at[0], f),
            DistributedUV(_) | AtomicUV(_) => loadable.compute_nf_uv(at[0], at[1], f),
            DistributedUVW(_) | AtomicUVW(_) => {
                loadable.compute_nf_uvw(Vec3::new(at[0], at[1], at[2]), f, x)
            }
        }
    }

    /// Whether the loadable has the interface of the rule: what `ChLoaderU::SetLoadable`, `ChLoaderUV::SetLoadable`
    /// and `ChLoaderUVW::SetLoadable` accept, together with the tables that hold the orders.
    pub fn accepts(&self, loadable: &dyn Loadable) -> bool {
        let f = vec![0.; loadable.num_field_coords()];
        self.nf(loadable, [0.; 3], &f, None).is_some() && self.points(loadable).is_some()
    }

    /// The points of the rule on `loadable`, in the order of the compiled loops.
    fn points(&self, loadable: &dyn Loadable) -> Option<Vec<Point>> {
        let line = |n: usize| GaussLegendre::new(n).map(|r| r.points().to_vec());
        let mut out = Vec::new();
        match self.rule {
            LoaderRule::AtomicU([u]) => out.push(([u, 0., 0.], [0.; 3])),
            LoaderRule::AtomicUV([u, v]) => out.push(([u, v, 0.], [0.; 3])),
            LoaderRule::AtomicUVW(p) => out.push((p, [0.; 3])),
            LoaderRule::DistributedU([n]) => {
                out.extend(line(n)?.iter().map(|p| ([p[0], 0., 0.], [p[1], 1., 1.])));
            }
            LoaderRule::DistributedUV([n, _]) if loadable.is_triangle_integration_needed() => {
                let half = 1. / 2.;
                out.extend(
                    triangle_rule(n)?
                        .iter()
                        .map(|p| ([p[0], p[1], 0.], [p[2], half, 1.])),
                );
            }
            LoaderRule::DistributedUV([nu, nv]) => {
                let v = line(nv)?;
                for p in line(nu)? {
                    out.extend(v.iter().map(|q| ([p[0], q[0], 0.], [p[1], q[1], 1.])));
                }
            }
            LoaderRule::DistributedUVW([n, _, _])
                if loadable.is_tetrahedron_integration_needed() =>
            {
                let sixth = 1. / 6.;
                out.extend(
                    tetrahedron_rule(n)?
                        .iter()
                        .map(|p| ([p[0], p[1], p[2]], [p[3], sixth, 1.])),
                );
            }
            LoaderRule::DistributedUVW([n, _, nw])
                if loadable.is_triangle_prism_integration_needed() =>
            {
                let (triangle, w) = (triangle_rule(n)?, line(nw)?);
                if self.compiled_quirks && w.len() > triangle.len() {
                    return None;
                }
                for p in triangle {
                    for (i, q) in w.iter().enumerate() {
                        let w = if self.compiled_quirks {
                            triangle[i][1]
                        } else {
                            q[0]
                        };
                        out.push(([p[0], p[1], w], [p[2], q[1], 1. / 2.]));
                    }
                }
            }
            LoaderRule::DistributedUVW([nu, nv, nw]) => {
                let (v, w) = (line(nv)?, line(nw)?);
                for p in line(nu)? {
                    for q in &v {
                        out.extend(w.iter().map(|r| ([p[0], q[0], r[0]], [p[1], q[1], r[1]])));
                    }
                }
            }
        }
        Some(out)
    }

    /// `ComputeQ`: the generalized load of `loadable` (velocity size), at the states `x` and `w` when given, else at
    /// its own. None for a loadable without the interface of the rule, states of other sizes, or a load that is refused
    /// or not finite.
    pub fn compute_q(
        &self,
        loadable: &dyn Loadable,
        x: Option<&[f64]>,
        w: Option<&[f64]>,
    ) -> Option<Vec<f64>> {
        let n = loadable.loadable_num_coords_vel_level();
        let sized = |s: Option<&[f64]>, n: usize| {
            s.is_none_or(|s| s.len() == n && s.iter().all(|v| v.is_finite()))
        };
        (sized(x, loadable.loadable_num_coords_pos_level()) && sized(w, n)).then_some(())?;
        let atomic = matches!(
            self.rule,
            LoaderRule::AtomicU(_) | LoaderRule::AtomicUV(_) | LoaderRule::AtomicUVW(_)
        );
        let mut q = vec![0.; n];
        for (at, factors) in self.points(loadable)? {
            let mut f = vec![0.; loadable.num_field_coords()];
            self.force.compute_f(at, loadable, x, w, &mut f)?;
            let (nf, det) = self.nf(loadable, at, &f, x)?;
            (nf.len() == n).then_some(())?;
            if atomic {
                q = nf;
            } else {
                let scale = det * factors[0] * factors[1] * factors[2];
                for (q, nf) in q.iter_mut().zip(nf) {
                    *q += nf * scale;
                }
            }
        }
        q.iter().all(|v| v.is_finite()).then_some(q)
    }
}

impl<L: Loadable> LoadModel<L> for Loader {
    fn clone_model(&self) -> Box<dyn LoadModel<L>> {
        Box::new(self.clone())
    }
    /// `ChLoad::IsStiff`: that of the loader.
    fn is_stiff(&self) -> bool {
        Loader::is_stiff(self)
    }
    /// `ChLoad::SupportsCheckpoint`: true.
    fn supports_checkpoint(&self) -> bool {
        true
    }
    /// `ChLoad::ComputeQ`: that of the loader, on the one loadable.
    fn compute_q(&self, loadables: &[L], x: &[f64], w: &[f64], q: &mut [f64]) -> Option<()> {
        let [loadable] = loadables else { return None };
        q.copy_from_slice(&Loader::compute_q(self, loadable, Some(x), Some(w))?);
        Some(())
    }
}

/// `ChLoad`: the load of a [Loader] on its loadable.
pub type Load<L = ElementLoadable> = LoadCustom<L>;

impl<L: Loadable> LoadCustom<L> {
    /// `ChLoad(loader)`: the load of `loader` on `loadable`. None for a loadable that the loader does not accept.
    pub fn from_loader(loadable: L, loader: Loader) -> Option<Self> {
        loader.accepts(&loadable).then_some(())?;
        Self::new(vec![loadable], Box::new(loader))
    }

    /// `ChLoad::SetLoader`: another loader on the loadable. None, unchanged, when the load has several loadables or the
    /// loader does not accept it. `Q` becomes zero until the next update, and the Jacobians stay as they were created.
    pub fn set_loader(&mut self, loader: Loader) -> Option<()> {
        let [loadable] = self.loadables() else {
            return None;
        };
        loader.accepts(loadable).then_some(())?;
        self.set_model(Box::new(loader));
        Some(())
    }
}

//! `ChLoad` and the loaders of ChLoaderU.h, ChLoaderUV.h and ChLoaderUVW.h (`loads::Load`, `loads::Loader`) on a body,
//! a finite element, a face or a node. Each call takes the whole record of the load in the values buffer, so the module
//! keeps no state between the calls.
use super::geometry::{index, Input};
use super::load_hooks::{body_loadable, flag, vec3, MAX_SYSTEM};
use crate::beam::ancf::{CableElement, CableSection};
use crate::element_load::Gravity;
use crate::fea::elements::{FeaNode, ShellBst};
use crate::hexa::{self, Jacobian, Kind};
use crate::loads::{
    ElementLoadable, FieldForce, ForceOnSurface, Load, Loadable, Loader, LoaderForce, LoaderRule,
};
use crate::math::Vec3;
use crate::shell_material::{KirchhoffElasticity, KirchhoffMaterial};
use std::rc::Rc;

/// The numbers of a record, read in order.
pub(super) struct Reader<'a>(pub(super) &'a [f64]);

impl<'a> Reader<'a> {
    pub(super) fn take(&mut self, n: usize) -> Option<&'a [f64]> {
        let (head, rest) = self.0.split_at_checked(n)?;
        self.0 = rest;
        Some(head)
    }
    pub(super) fn vec3(&mut self) -> Option<Vec3> {
        self.take(3).map(vec3)
    }
    pub(super) fn number(&mut self) -> Option<f64> {
        self.take(1).map(|d| d[0])
    }
}

/// `count` nodes, each a value and a rate of its position (and of one gradient with `slope`), its reference position,
/// its velocity offset and whether it is free. Returns the nodes and the reference positions.
pub(super) fn nodes(
    r: &mut Reader,
    count: usize,
    slope: bool,
) -> Option<(Vec<FeaNode>, Vec<Vec3>)> {
    let mut out = Vec::with_capacity(count);
    let mut reference = Vec::with_capacity(count);
    for _ in 0..count {
        let p = r.vec3()?;
        let mut node = if slope {
            FeaNode::xyz_d(p, r.vec3()?)?
        } else {
            FeaNode::xyz(p)?
        };
        for k in 0..node.num_blocks() {
            node.set_rate(k, r.vec3()?)?;
        }
        reference.push(r.vec3()?);
        let offset = index(r.number()?).filter(|&o| o <= MAX_SYSTEM)?;
        node.set_offsets(offset as u32, offset as u32);
        node.set_fixed(!flag(r.number()?)?);
        out.push(node);
    }
    Some((out, reference))
}

/// The element of `kind` (1 cable, 2 hexahedron, 3 its face, 4 tetrahedron, 5 its face, 6 shell, 7 node, 8 node with a
/// gradient) from its density (kg/m³), its area (m²) or thickness (m), the mask of the neighbours of a shell and its
/// nodes.
fn element(kind: u32, r: &mut Reader, quirks: bool) -> Option<ElementLoadable> {
    let &[density, size, mask] = r.take(3)? else {
        return None;
    };
    let mask = index(mask).filter(|m| *m < 8 && (*m == 0 || kind == 6))?;
    match kind {
        1 => {
            let (nodes, x) = nodes(r, 2, true)?;
            let section = CableSection {
                area: size,
                density,
                ..CableSection::default()
            };
            let slope = |i: usize| nodes[i].value(1);
            let element = CableElement::new(&section, [x[0], slope(0)?, x[1], slope(1)?])?;
            ElementLoadable::cable(element, nodes)
        }
        2 => {
            let (nodes, x) = nodes(r, 8, false)?;
            let material = hexa::Material::new(1., 0., density).ok()?;
            let element = hexa::Element::new(Kind::Hexa8, &x, material, None).ok()?;
            ElementLoadable::hexahedron(element, nodes)
        }
        3 => {
            let jacobian = if quirks {
                Jacobian::Chrono
            } else {
                Jacobian::Exact
            };
            ElementLoadable::hexahedron_face(jacobian, nodes(r, 4, false)?.0)
        }
        4 => {
            let (nodes, x) = nodes(r, 4, false)?;
            let six = (x[1] - x[0]).cross(x[2] - x[0]).dot(x[3] - x[0]);
            ElementLoadable::tetrahedron(six.abs() / 6., density, nodes)
        }
        5 => ElementLoadable::tetrahedron_face(nodes(r, 3, false)?.0),
        6 => {
            let used = 3 + mask.count_ones() as usize;
            let (nodes, x) = nodes(r, used, false)?;
            let mut next = 3..;
            let neighbours =
                std::array::from_fn(|i| (mask >> i & 1 == 1).then(|| next.next()).flatten());
            let elasticity = KirchhoffElasticity::isotropic(1., 0.)?;
            let mut material = KirchhoffMaterial::new(elasticity, None, None);
            material.set_density(density)?;
            let mut shell = ShellBst::new();
            shell.set_nodes([0, 1, 2], neighbours)?;
            shell.add_layer(size, 0., Rc::new(material))?;
            let mut rest = x
                .into_iter()
                .map(FeaNode::xyz)
                .collect::<Option<Vec<_>>>()?;
            shell.setup_initial(&mut rest)?;
            ElementLoadable::shell(shell, nodes)
        }
        7 | 8 => ElementLoadable::node(nodes(r, 1, kind == 8)?.0.pop()?),
        _ => None,
    }
}

/// The loader of a record: the rule (0 U distributed, 1 U atomic, 2 and 3 UV, 4 and 5 UVW), three orders or
/// coordinates, the law (0 field: five rows of 6 coefficients, stiffness, damping, stiff; 1 force on a surface: force 3;
/// 2 gravity: acceleration 3 and density).
fn loader(r: &mut Reader, quirks: bool) -> Option<Loader> {
    let rule = index(r.number()?)?;
    let p: [f64; 3] = r.take(3)?.try_into().ok()?;
    let n = |i: usize| index(p[i]);
    let rule = match rule {
        0 => LoaderRule::DistributedU([n(0)?]),
        1 => LoaderRule::AtomicU([p[0]]),
        2 => LoaderRule::DistributedUV([n(0)?, n(1)?]),
        3 => LoaderRule::AtomicUV([p[0], p[1]]),
        4 => LoaderRule::DistributedUVW([n(0)?, n(1)?, n(2)?]),
        5 => LoaderRule::AtomicUVW(p),
        _ => return None,
    };
    let force: Box<dyn LoaderForce> = match index(r.number()?)? {
        0 => {
            let mut f = FieldForce::default();
            for row in &mut f.coefficients {
                *row = r.take(6)?.try_into().ok()?;
            }
            (f.stiffness, f.damping, f.stiff) = (r.number()?, r.number()?, flag(r.number()?)?);
            Box::new(f)
        }
        1 => Box::new(ForceOnSurface::new(r.vec3()?)?),
        2 => Box::new(Gravity {
            acceleration: r.vec3()?,
            density: r.number()?,
            compiled_quirks: quirks,
            ..Gravity::default()
        }),
        _ => return None,
    };
    let mut loader = Loader::new(rule, force)?;
    loader.set_compiled_quirks(quirks);
    Some(loader)
}

fn bit(b: bool) -> f64 {
    f64::from(u8::from(b))
}

/// Operation `op` of the load of `loader` on `loadable` with the arguments `a` (see [load_object]).
fn run<L: Loadable + Clone>(
    op: u32,
    loadable: L,
    loader: Loader,
    a: &[f64],
    quirks: bool,
) -> Option<Vec<f64>> {
    let mut load = Load::from_loader(loadable.clone(), loader.clone())?;
    load.set_compiled_quirks(quirks);
    let (nx, nw) = (load.num_coords_pos_level(), load.num_coords_vel_level());
    let (x, w) = (load.state_block_x(), load.state_block_w());
    // The states and factors of an operation, or its vector and factor.
    let state = |a: &[f64]| (a.len() == nx + nw).then(|| (a[..nx].to_vec(), a[nx..].to_vec()));
    let vector = |a: &[f64], k: usize| {
        let size = a.len().checked_sub(k)?;
        (size <= MAX_SYSTEM).then_some(size)
    };
    let none = || a.is_empty().then_some(());
    match op {
        0 => {
            none()?;
            loader.compute_q(&loadable, None, None)
        }
        1 => {
            let (x, w) = state(a)?;
            load.compute_q(&x, &w)?;
            Some(load.q().to_vec())
        }
        2 => {
            none()?;
            let mut out = vec![
                nx as f64,
                nw as f64,
                load.num_field_coords() as f64,
                loadable.num_sub_blocks() as f64,
                bit(load.is_stiff()),
                bit(load.supports_checkpoint()),
                loadable.density(),
            ];
            for b in 0..loadable.num_sub_blocks() {
                out.extend([
                    loadable.sub_block_offset(b) as f64,
                    loadable.sub_block_size(b) as f64,
                    bit(loadable.is_sub_block_active(b)),
                ]);
            }
            Some(out)
        }
        3 => none().map(|()| x.iter().chain(&w).copied().collect()),
        4 => {
            let (x, w) = state(a)?;
            load.compute_jacobian(&x, &w)?;
            let j = load.jacobians()?;
            let all = j.k.iter().chain(&j.r).chain(&j.m).chain(load.q());
            Some(all.copied().collect())
        }
        5 => {
            let (x, dw) = state(a)?;
            load.state_increment(&x, &dw)
        }
        6 => {
            none()?;
            load.update()?;
            let mut out = load.q().to_vec();
            if let Some(j) = load.jacobians() {
                out.extend(j.k.iter().chain(&j.r).chain(&j.m));
            }
            Some(out)
        }
        7 => {
            let size = vector(a, 1)?;
            load.compute_q(&x, &w)?;
            let mut out = a[1..].to_vec();
            out.resize(size, 0.);
            load.load_residual_f(&mut out, a[0])?;
            Some(out)
        }
        8 => {
            let size = vector(a, 2)?;
            let (r, v) = a[2..].split_at(size / 2);
            (r.len() == v.len()).then_some(())?;
            if flag(a[1])? {
                load.compute_jacobian(&x, &w)?;
            }
            let mut out = r.to_vec();
            load.load_residual_mv(&mut out, v, a[0])?;
            Some(out)
        }
        9 => {
            vector(a, 2)?;
            if flag(a[1])? {
                load.compute_jacobian(&x, &w)?;
            }
            let mut out = a[2..].to_vec();
            let error = load.load_lumped_mass(&mut out, a[0])?;
            out.push(error);
            Some(out)
        }
        10 => {
            let &[k, r, m] = a else { return None };
            load.compute_jacobian(&x, &w)?;
            load.load_krm(k, r, m)
        }
        11 => {
            let (at, f) = a.split_first_chunk::<4>()?;
            (f.len() == load.num_field_coords()).then_some(())?;
            let p = Vec3::new(at[1], at[2], at[3]);
            let (q, det) = match index(at[0])? {
                0 => loadable.compute_nf_u(p.x, f)?,
                1 => loadable.compute_nf_uv(p.x, p.y, f)?,
                2 => loadable.compute_nf_uvw(p, f, None)?,
                _ => return None,
            };
            Some(q.into_iter().chain([det]).collect())
        }
        12 => none().map(|()| {
            vec![
                bit(loadable.is_triangle_integration_needed()),
                bit(loadable.is_tetrahedron_integration_needed()),
                bit(loadable.is_triangle_prism_integration_needed()),
            ]
        }),
        _ => None,
    }
}

/// Operation `op` of a ChLoad. The values buffer holds the record of the loadable (its kind, then for a body, kind 0,
/// three zeros and the 21 numbers of `load_custom_hooks`; else what `element` reads), that of the loader (see
/// `loader`) and the arguments. With `quirks` 1 the hooks, the triangle prism, the face of a hexahedron and a gravity
/// override of zero are as compiled. Operations: 0 `ChLoader::ComputeQ(nullptr, nullptr)`; 1 `ComputeQ` at x and w; 2
/// the numbers of position, velocity and field coordinates and of sub-blocks, `IsStiff`, `SupportsCheckpoint`, the
/// density, and the offset, size and activity of each block; 3 the states x and w; 4 `ComputeJacobian` at x and w: K, R,
/// M and Q after it; 5 `LoadStateIncrement` of x by dw; 6 `Update`: Q, and K, R and M of a stiff load; 7
/// `LoadIntLoadResidual_F` (c, then R); 8 `LoadIntLoadResidual_Mv` (c, whether the Jacobians exist, R, w); 9
/// `LoadIntLoadLumpedMass_Md` (c, whether the Jacobians exist, Md), which appends the error; 10 `LoadKRMMatrices` (the
/// three factors); 11 `ComputeNF` (0 U, 1 UV, 2 UVW; u, v, w; F), then detJ; 12 the three `Is...IntegrationNeeded`.
/// Returns the length of the result, or -1 for a refused record or argument.
#[no_mangle]
pub extern "C" fn load_object(op: u32, quirks: u32) -> i32 {
    let input = Input::take();
    let mut r = Reader(&input);
    let out = (|| {
        let quirks = flag(f64::from(quirks))?;
        input.iter().all(|v| v.is_finite()).then_some(())?;
        let kind = u32::try_from(index(r.number()?)?).ok()?;
        if kind == 0 {
            (r.take(3)? == [0.; 3]).then_some(())?;
            let body = body_loadable(r.take(21)?.try_into().ok()?)?;
            let loader = loader(&mut r, quirks)?;
            run(op, body, loader, r.0, quirks)
        } else {
            let loadable = element(kind, &mut r, quirks)?;
            let loader = loader(&mut r, quirks)?;
            run(op, loadable, loader, r.0, quirks)
        }
    })()
    .filter(|out| out.iter().all(|v| v.is_finite()));
    match out {
        Some(out) => input.publish_within(out, 2 * MAX_SYSTEM) as i32,
        None => -1,
    }
}

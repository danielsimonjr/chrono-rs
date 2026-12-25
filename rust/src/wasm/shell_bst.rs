//! WebAssembly exports of `ChElementShellBST` ([crate::fea::elements::ShellBst]): xyz nodes, Kirchhoff materials
//! and elements of one instance, addressed by handle. Arguments arrive in `mesh_values`; results leave there.

use super::geometry::{index, Input, INPUT};
use super::kirchhoff::elasticity;
use super::mesh_io::placement;
use crate::fea::elements::{generic, FeaElement, FeaNode, ShellBst};
use crate::math::Vec3;
use crate::mesh_io::BstShellMesh;
use crate::shell_material::KirchhoffMaterial;
use std::cell::RefCell;
use std::rc::Rc;

/// Nodes, materials and elements held by one instance, each.
const MAX_ITEMS: usize = 4096;
/// Layers of one element: each `AddLayer` beyond it is refused, so repeated calls keep the memory bounded.
const MAX_LAYERS: usize = 256;
/// Entries of a state, residual or mass vector of one call: three per node.
const MAX_VECTOR: usize = 3 * MAX_ITEMS;

/// The longest Wavefront text.
const MAX_OBJ_BYTES: usize = 1 << 20;

#[derive(Default)]
struct Store {
    nodes: Vec<FeaNode>,
    materials: Vec<Rc<KirchhoffMaterial>>,
    elements: Vec<ShellBst>,
}

thread_local! {
    static STORE: RefCell<Store> = RefCell::new(Store::default());
}

fn push<T>(list: &mut Vec<T>, item: T) -> i32 {
    if list.len() >= MAX_ITEMS {
        return -1;
    }
    list.push(item);
    (list.len() - 1) as i32
}

/// An xyz node at `[x, y, z]`; returns its handle or -1.
#[no_mangle]
pub extern "C" fn bst_node() -> i32 {
    let input = Input::take();
    let Some(node) = (input.len() == 3)
        .then(|| FeaNode::xyz(Vec3::new(input[0], input[1], input[2])))
        .flatten()
    else {
        return -1;
    };
    STORE.with_borrow_mut(|s| push(&mut s.nodes, node))
}

/// A Kirchhoff material from `[elasticity..., density]` (the elasticity as `kirchhoff_elasticity_op` takes it);
/// returns its handle or -1.
#[no_mangle]
pub extern "C" fn bst_material() -> i32 {
    let input = Input::take();
    let Some((e, [density])) = elasticity(&input) else {
        return -1;
    };
    let mut m = KirchhoffMaterial::new(e, None, None);
    if m.set_density(*density).is_none() {
        return -1;
    }
    STORE.with_borrow_mut(|s| push(&mut s.materials, Rc::new(m)))
}

/// `GetDensity` of a material in kg/m³, NaN for an unknown handle.
#[no_mangle]
pub extern "C" fn bst_material_density(handle: u32) -> f64 {
    STORE.with_borrow(|s| {
        s.materials
            .get(handle as usize)
            .map_or(f64::NAN, |m| m.density())
    })
}

/// A new element without nodes; returns its handle or -1.
#[no_mangle]
pub extern "C" fn bst_element() -> i32 {
    Input::take();
    STORE.with_borrow_mut(|s| push(&mut s.elements, ShellBst::new()))
}

/// Remove every node, material and element.
#[no_mangle]
pub extern "C" fn bst_clear() {
    STORE.with_borrow_mut(|s| *s = Store::default());
}

/// `ChMeshFileLoader::BSTShellFromObjFile` of the Wavefront text in the byte input, placed by the twelve numbers of
/// `mesh_values` (position, then the rotation by rows): one node for each vertex and one element for each triangle,
/// with a layer of `thickness` and the material `material`. Leaves the first node handle, the node count, the first
/// element handle and the element count, then for each element its main nodes and the far nodes across the edges 1-2,
/// 2-0 and 0-1, counted from the first node (-1: none). Returns the count of numbers, 0 with nothing added for a refused
/// file.
#[no_mangle]
pub extern "C" fn bst_from_obj(material: u32, thickness: f64) -> usize {
    let input = Input::take();
    let Some(mesh) = placement(&[&[1.], &input[..]].concat()).and_then(|placement| {
        INPUT.with_borrow(|bytes| {
            (bytes.len() <= MAX_OBJ_BYTES).then_some(())?;
            BstShellMesh::wavefront(std::str::from_utf8(bytes).ok()?, placement).ok()
        })
    }) else {
        return 0;
    };
    STORE.with_borrow_mut(|s| {
        let (nodes, elements) = (s.nodes.len(), s.elements.len());
        if mesh.points.len() > MAX_ITEMS - nodes || mesh.elements.len() > MAX_ITEMS - elements {
            return 0;
        }
        let built =
            (s.materials.get(material as usize)).and_then(|m| mesh.build(nodes, thickness, m));
        let Some((new_nodes, shells)) = built else {
            return 0;
        };
        let mut out = [nodes, new_nodes.len(), elements, shells.len()]
            .map(|x| x as f64)
            .to_vec();
        for (main, far) in &mesh.elements {
            out.extend(main.map(|n| n as f64));
            out.extend(far.map(|n| n.map_or(-1., |n| n as f64)));
        }
        let count = input.publish_within(out, 4 + 6 * MAX_ITEMS);
        if count > 0 {
            s.nodes.extend(new_nodes);
            s.elements.extend(shells);
        }
        count
    })
}

fn v3(a: &[f64]) -> Option<Vec3> {
    (a.len() == 3).then(|| Vec3::new(a[0], a[1], a[2]))
}

fn node_op(n: &mut FeaNode, op: u32, a: &[f64]) -> Option<Vec<f64>> {
    match op {
        0 => n.set_value(0, v3(a)?).map(|_| vec![1.]),
        1 => n.set_rate(0, v3(a)?).map(|_| vec![1.]),
        2 if a.len() == 1 => {
            let w = u32::try_from(index(a[0])?).ok()?;
            n.set_offsets(n.offsets().0, w);
            Some(vec![1.])
        }
        3 if a.len() == 1 => {
            n.set_fixed(a[0] != 0.);
            Some(vec![1.])
        }
        4 if a.is_empty() => {
            let (p, v, x0) = (n.value(0)?, n.rate(0)?, n.x0());
            Some(vec![
                p.x,
                p.y,
                p.z,
                v.x,
                v.y,
                v.z,
                x0.x,
                x0.y,
                x0.z,
                f64::from(n.offsets().1),
                f64::from(u8::from(n.is_fixed())),
            ])
        }
        _ => None,
    }
}

/// Operation `op` of node `handle`: 0 position, 1 velocity, 2 velocity offset, 3 fixed, 4 the state (position,
/// velocity, reference position, offset, fixed). A refused call (0) leaves the node unchanged.
#[no_mangle]
pub extern "C" fn bst_node_op(handle: u32, op: u32) -> usize {
    let input = Input::take();
    STORE.with_borrow_mut(|s| {
        let Some(n) = s.nodes.get_mut(handle as usize) else {
            return 0;
        };
        let mut trial = n.clone();
        let Some(out) = node_op(&mut trial, op, &input) else {
            return 0;
        };
        let count = input.publish_within(out, 16);
        if count > 0 {
            *n = trial;
        }
        count
    })
}

fn push3(o: &mut Vec<f64>, v: Vec3) {
    o.extend([v.x, v.y, v.z]);
}

fn element_op(s: &mut Store, el: &mut ShellBst, op: u32, a: &[f64]) -> Option<Vec<f64>> {
    let one = Some(vec![1.]);
    let nodes = &mut s.nodes;
    let n = el.num_coords_pos_level();
    match op {
        0 if a.len() == 6 => {
            let id = |x: f64| {
                if x < 0. {
                    Some(None)
                } else {
                    index(x).map(Some)
                }
            };
            let main = [index(a[0])?, index(a[1])?, index(a[2])?];
            el.set_nodes(main, [id(a[3])?, id(a[4])?, id(a[5])?])
                .and(one)
        }
        1 if a.len() == 3 && el.num_layers() < MAX_LAYERS => {
            let m = s.materials.get(index(a[2])?)?.clone();
            el.add_layer(a[0], a[1], m).and(one)
        }
        2 if a.is_empty() => {
            el.set_layer_z_reference_centered();
            one
        }
        3 if a.len() == 1 => el.set_layer_z_reference(a[0]).and(one),
        4 if a.is_empty() => el.setup_initial(nodes).and(one),
        5 if a.is_empty() => el.set_as_neutral(nodes).and(one),
        6 if a.is_empty() => {
            let mut o = vec![el.area()];
            push3(&mut o, el.l0());
            el.cm()
                .into_iter()
                .chain(el.ci())
                .for_each(|q| push3(&mut o, q));
            push3(&mut o, el.ri());
            push3(&mut o, el.phi0());
            o.extend(el.jux().iter().flatten());
            o.push(el.thickness());
            o.extend(el.layers_z());
            o.push(el.density());
            Some(o)
        }
        7 if a.is_empty() => {
            let b = |x: bool| f64::from(u8::from(x));
            Some(vec![
                el.num_nodes() as f64,
                n as f64,
                el.node_num_coords_pos_level(0) as f64,
                el.loadable_num_coords_pos_level() as f64,
                el.loadable_num_coords_vel_level() as f64,
                el.num_field_coords() as f64,
                el.num_sub_blocks() as f64,
                el.num_layers() as f64,
                b(el.is_triangle_shell()),
                b(el.is_triangle_integration_needed()),
                b(el.is_triangle_prism_integration_needed()),
            ])
        }
        8 if a.is_empty() => {
            let mut o = el.state_block(nodes)?;
            let (mut x, mut w) = (vec![0.; n], vec![0.; n]);
            el.loadable_get_state_block_pos_level(nodes, 0, &mut x)?;
            el.loadable_get_state_block_vel_level(nodes, 0, &mut w)?;
            o.extend(x);
            o.extend(w);
            Some(o)
        }
        9 | 19 => {
            let mut o = if op == 9 {
                a.is_empty().then_some(())?;
                el.compute_internal_forces(nodes)?
            } else {
                (a.len() == 2 * n).then_some(())?;
                el.compute_internal_forces_impl(&a[..n], &a[n..])?
            };
            for q in [el.e(), el.k(), el.n(), el.m(), el.phi()] {
                push3(&mut o, q);
            }
            Some(o)
        }
        10 if a.len() == 3 => el.compute_krm_matrices_global(nodes, a[0], a[1], a[2]),
        11 if a.len() >= 2 && a.len() <= 2 + MAX_VECTOR => {
            let (mut md, mut error) = (a[2..].to_vec(), a[1]);
            el.ele_int_load_lumped_mass_md(nodes, &mut md, &mut error, a[0])?;
            md.push(error);
            Some(md)
        }
        12 if a.len() == 5 => {
            let mut o = Vec::new();
            push3(&mut o, el.evaluate_section_point(nodes, a[0], a[1])?);
            let (d, r) = el.evaluate_section_displacement(nodes, a[0], a[1])?;
            push3(&mut o, d);
            push3(&mut o, r);
            let (p, q) = el.evaluate_section_frame(nodes, a[0], a[1])?;
            push3(&mut o, p);
            o.extend([q.w, q.x, q.y, q.z]);
            push3(
                &mut o,
                el.evaluate_section_vel_norm(nodes, a[0], a[1], v3(&a[2..])?)?,
            );
            push3(&mut o, el.compute_normal(nodes, a[0], a[1])?);
            Some(o)
        }
        13 if a.len() == 6 => {
            let mut qi = vec![0.; n];
            let mut o = Vec::new();
            let det = el.compute_nf(a[0], a[1], &mut qi, &a[3..])?;
            o.extend(&qi);
            o.push(det);
            let det = el.compute_nf_volume(a[0], a[1], a[2], &mut qi, &a[3..])?;
            o.extend(&qi);
            o.push(det);
            Some(o)
        }
        14 if a.len() == 2 * n => {
            let mut xn = vec![0.; n];
            el.loadable_state_increment(nodes, 0, &mut xn, &a[..n], 0, &a[n..])?;
            Some(xn)
        }
        15 if a.is_empty() => {
            let mut o = vec![0.];
            for b in 0..el.num_sub_blocks() {
                let active = el.is_sub_block_active(nodes, b)?;
                o.extend([
                    f64::from(el.sub_block_offset(nodes, b)?),
                    el.sub_block_size(b) as f64,
                    f64::from(u8::from(active)),
                ]);
            }
            Some(o)
        }
        16 if a.len() == 1 => {
            el.set_compiled_quirks(a[0] != 0.);
            one
        }
        17 if a.is_empty() => {
            let f = |x: Option<usize>| x.map_or(-1., |i| i as f64);
            let mut o: Vec<f64> = (0..el.num_nodes()).map(|i| f(el.node(i))).collect();
            o.extend((0..3).map(|i| f(el.node_main_triangle(i))));
            o.extend((0..3).map(|i| f(el.node_neighbour(i))));
            o.extend(el.loadable_get_variables().iter().map(|&i| i as f64));
            Some(o)
        }
        18 if a.is_empty() => Some(
            std::iter::once(0.)
                .chain(
                    el.layers()
                        .iter()
                        .flat_map(|l| [l.thickness(), l.fiber_angle(), l.material().density()]),
                )
                .collect(),
        ),
        20 if a.is_empty() => {
            el.update();
            one
        }
        21 if a.len() == 2 => {
            let j = el.jux();
            Some(
                [
                    ShellBst::shape_functions(a[0], a[1]),
                    ShellBst::shape_functions_derivative_u(a[0], a[1]),
                    ShellBst::shape_functions_derivative_v(a[0], a[1]),
                    ShellBst::shape_functions_derivative_x(&j, a[0], a[1]),
                    ShellBst::shape_functions_derivative_y(&j, a[0], a[1]),
                ]
                .concat(),
            )
        }
        22 if !a.is_empty() && a.len() <= 1 + MAX_VECTOR => {
            let mut r = a[1..].to_vec();
            FeaElement::ele_int_load_residual_f(el, nodes, &mut r, a[0]).map(|_| r)
        }
        23 if a.len() % 2 == 1 && a.len() <= 1 + 2 * MAX_VECTOR => {
            let l = (a.len() - 1) / 2;
            let mut r = a[1..1 + l].to_vec();
            el.ele_int_load_residual_mv(nodes, &mut r, &a[1 + l..], a[0])
                .map(|_| r)
        }
        24 if a.len() >= 2 && a.len() <= 2 + MAX_VECTOR => {
            let (mut md, mut error) = (a[2..].to_vec(), a[1]);
            generic::ele_int_load_lumped_mass_md(el, nodes, &mut md, &mut error, a[0])?;
            md.push(error);
            Some(md)
        }
        25 if a.len() >= 4 && a.len() <= 4 + MAX_VECTOR => {
            let mut r = a[4..].to_vec();
            el.ele_int_load_residual_f_gravity(nodes, &mut r, v3(&a[..3])?, a[3])
                .map(|_| r)
        }
        26 => el.compute_gravity_forces(nodes, v3(a)?),
        27 if a.is_empty() => el.compute_mmatrix_global(nodes),
        28 if a.len() == 3 => {
            el.load_krm_matrices(nodes, a[0], a[1], a[2])?;
            Some(el.generic().krm.clone())
        }
        30 if a.is_empty() => {
            let b = |x: bool| f64::from(u8::from(x));
            Some(vec![
                b(el.generic().forces_up_to_date),
                b(el.supports_checkpoint()),
                el.num_coords_pos_level_active() as f64,
                el.node_num_coords_pos_level_active(0) as f64,
            ])
        }
        31 if a.len() == 1 => el.variables_fb_load_internal_forces(a[0]).map(|_| vec![1.]),
        32 if a.is_empty() => el.variables_fb_increment_mq().map(|_| vec![1.]),
        33 if a.is_empty() => Some([vec![0.], el.save_internal_state()].concat()),
        34 => el.load_internal_state(a).and(one),
        35 if a.len() == 1 => {
            el.ele_do_integration();
            el.element_update_end_step(a[0]);
            el.compute_nodal_mass();
            one
        }
        36 if a.is_empty() => Some(
            std::iter::once(0.)
                .chain(el.inject_krm_matrices().iter().map(|&i| i as f64))
                .collect(),
        ),
        _ => None,
    }
}

/// Operation `op` of element `handle` with the arguments in `mesh_values` (codes in `createShellBst` of
/// rust/web/chrono.mjs). A refused call (0) leaves the element and the nodes unchanged.
#[no_mangle]
pub extern "C" fn bst_element_op(handle: u32, op: u32) -> usize {
    let input = Input::take();
    STORE.with_borrow_mut(|s| {
        let Some(el) = s.elements.get(handle as usize) else {
            return 0;
        };
        let mut trial = el.clone();
        let saved = (op == 4 || op == 5).then(|| s.nodes.clone());
        let out = element_op(s, &mut trial, op, &input);
        let count = out.map_or(0, |o| input.publish_within(o, MAX_VECTOR + 1));
        if count > 0 {
            s.elements[handle as usize] = trial;
        } else if let Some(nodes) = saved {
            s.nodes = nodes;
        }
        count
    })
}

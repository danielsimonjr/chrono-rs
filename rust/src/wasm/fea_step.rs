//! WebAssembly access to the mixed mesh of `crate::fea::step`: one `ChMesh` with xyz, xyzD, xyzDD and xyzrot
//! nodes and rigid bodies, the elements `ChElementTetraCorot_4`, `ChElementShellANCF_3423`,
//! `ChElementShellANCF_3833` and `ChElementShellReissner4`, the links `ChLinkNodeFrame`, `ChLinkNodeSlopeFrame`
//! and `ChLinkMateFix`, `ChLoaderPressure` loads, node-to-body springs and bushings and `ChContactSurfaceNodeCloud` contact with
//! boxes, stepped by `ChTimestepperEulerImplicitLinearized`. One mesh
//! lives in each instance.
//!
//! Arrays cross the boundary as little-endian f64 values in the shared input buffer; results are read from the
//! shared output buffer. A call that returns an id returns `-code` when it fails; a call that returns a count
//! returns zero. A failed call leaves the mesh unchanged.
//!
//! Node kinds: 0 xyz (3 + 3 values), 1 xyzD (6 + 6), 2 xyzDD (9 + 9), 3 xyzrot (position, quaternion w x y z,
//! velocity, angular velocity in the node frame: 7 + 6), 4 xyzDDD (12 + 12). An ANCF layer is thickness, angle,
//! density, Young's modulus, Poisson's ratio (5 values); a Reissner layer adds the shear factor, the torque factor
//! and the Rayleigh damping `beta` (8 values). The shells of one mesh hold at most 1024 layers together.
use super::{
    geometry::{DATA, INPUT},
    WORLD,
};
use crate::timer::TimedStep;
use crate::{
    ancf_core::{
        solid::Method, ContactMaterial, ContactSettings, Error, LinearSolver, MAX_ACCUMULATORS,
    },
    beam::{
        ancf::CableSection,
        euler::{EulerBeam, MemberSection, Section, Shape},
        Section as Placement,
    },
    beam_ancf, beam_ancf_3243, beam_ancf_3333,
    chrono_io::checkpoint_block::{CheckpointEntry, CheckpointReader, CheckpointWriter},
    fea::contact::mesh_surface::{MeshFace, MAX_FACES},
    fea::step::{AncfCable, AxialBar, CorotTetra, Element, Mesh, ReissnerShell},
    math::{Frame, Quat, Vec3},
    physics::{HertzMaterial, Material, Smc},
    shell_ancf, shell_ancf_3833, shell_reissner,
    tetra::Rayleigh,
};
use std::cell::{Cell, RefCell};

/// Most layers of one element.
const MAX_LAYERS: usize = 16;

/// Most layers of all shells of one mesh. A layer of an ANCF 3833 shell keeps some 23 kB through a step (its
/// integration data, doubled while the step can still fail): 1024 layers stay near 40 MiB, where 1024 shells of 16
/// layers would need 377 MiB.
const MAX_TOTAL_LAYERS: usize = 1024;

thread_local! {
    static MESH: RefCell<Option<Mesh>> = const { RefCell::new(None) };
    /// The step of `fea_step_timed_begin`, which holds the mesh.
    static TIMED: RefCell<Option<TimedStep<Mesh, Result<(), Error>>>> = const { RefCell::new(None) };
    static LAYERS: Cell<usize> = const { Cell::new(0) };
    static TABLE_POINTS: Cell<usize> = const { Cell::new(0) };
    /// The mesh of the system that the calls for a finished mesh read and load; `None` for the mesh of `fea_step_new`.
    static TARGET: Cell<Option<usize>> = const { Cell::new(None) };
    /// Index, layers and table points of each mesh that `system_mesh_add` moved to the system.
    static MOVED: RefCell<Vec<(usize, usize, usize)>> = const { RefCell::new(Vec::new()) };
    /// The table points of each `ChLoadNodeXYZBodyBushing` by load id, for the budget of its copies.
    static LOAD_POINTS: RefCell<Vec<(usize, usize)>> = const { RefCell::new(Vec::new()) };
}

/// Layers and table points of the meshes that the system holds.
fn moved() -> (usize, usize) {
    WORLD.with_borrow(|world| {
        MOVED.with_borrow(|list| {
            let held = list.iter().filter(|m| world.mesh(m.0).is_some());
            held.fold((0, 0), |(l, p), m| (l + m.1, p + m.2))
        })
    })
}

/// Move the mesh of `fea_step_new` to the system of the instance: its index there. The mesh stays here when the
/// system refuses it.
pub(super) fn move_to_system() -> Option<usize> {
    let mesh = MESH.with_borrow(|slot| slot.clone())?;
    let id = WORLD.with_borrow_mut(|world| world.add_mesh(mesh))?;
    MESH.with_borrow_mut(|slot| *slot = None);
    MOVED.with_borrow_mut(|list| {
        list.retain(|m| m.0 != id);
        list.push((id, LAYERS.take(), TABLE_POINTS.take()));
    });
    LOAD_POINTS.with_borrow_mut(Vec::clear);
    Some(id)
}

/// Add the element built by `add` if its `count` layers fit in the budget of the mesh.
fn add_layered(count: usize, add: impl FnOnce() -> Result<usize, i32>) -> Result<usize, i32> {
    let used = LAYERS.get();
    if used + moved().0 + count > MAX_TOTAL_LAYERS {
        return Err(-code(Error::InvalidInput));
    }
    let id = add()?;
    LAYERS.set(used + count);
    Ok(id)
}

fn input() -> Vec<f64> {
    INPUT.with_borrow(|bytes| {
        bytes
            .as_chunks::<8>()
            .0
            .iter()
            .map(|c| f64::from_le_bytes(*c))
            .collect()
    })
}

fn code(error: Error) -> i32 {
    match error {
        Error::InvalidMaterial => 1,
        Error::InvalidLayer => 2,
        Error::InvalidGeometry => 3,
        Error::InvalidInput => 4,
        Error::Degenerate => 5,
        Error::NotEvaluated => 6,
        Error::NumericalFailure => 7,
        Error::SolveFailed => 8,
    }
}

fn publish(values: impl IntoIterator<Item = f64>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        data.extend(values);
        data.len()
    })
}

pub(super) fn with_mesh<T>(f: impl FnOnce(&mut Mesh) -> Result<T, Error>) -> Result<T, i32> {
    MESH.with_borrow_mut(|slot| match slot.as_mut() {
        Some(mesh) => f(mesh).map_err(|e| -code(e)),
        None => Err(-code(Error::InvalidInput)),
    })
}

/// [`with_mesh`] on the mesh that `fea_step_select` names.
fn with_target<T>(f: impl FnOnce(&mut Mesh) -> Result<T, Error>) -> Result<T, i32> {
    match TARGET.get() {
        None => with_mesh(f),
        Some(id) => WORLD.with_borrow_mut(|world| match world.mesh_mut(id) {
            Some(mesh) => f(mesh).map_err(|e| -code(e)),
            None => Err(-code(Error::InvalidInput)),
        }),
    }
}

/// Read the selected mesh without requesting permission to edit its topology or state.
/// Stock ANCF belts expose the same observations as other system meshes.
fn read_target<T>(f: impl FnOnce(&Mesh) -> Result<T, Error>) -> Result<T, i32> {
    let read = |mesh: Option<&Mesh>| {
        mesh.ok_or(Error::InvalidInput)
            .and_then(f)
            .map_err(|e| -code(e))
    };
    match TARGET.get() {
        None => MESH.with_borrow(|slot| read(slot.as_ref())),
        Some(id) => WORLD.with_borrow(|world| read(world.mesh(id))),
    }
}

/// Choose the mesh of the calls that read a finished mesh or set its state and loads: the mesh `mesh` of the system, or
/// the mesh of `fea_step_new` for -1. False, with the choice unchanged, for a mesh that the system does not hold.
#[no_mangle]
pub extern "C" fn fea_step_select(mesh: i32) -> bool {
    let target = usize::try_from(mesh).ok();
    let known = match target {
        None => mesh == -1,
        Some(id) => WORLD.with_borrow(|world| world.mesh(id).is_some()),
    };
    if known {
        TARGET.set(target);
    }
    known
}

pub(super) fn id_result(r: Result<usize, i32>) -> i32 {
    match r {
        Ok(id) => i32::try_from(id).unwrap_or(-code(Error::InvalidInput)),
        Err(c) => c,
    }
}

fn index(v: u32) -> usize {
    v as usize
}

/// The layers in the input from `start`, `per` values each.
fn layers(values: &[f64], start: usize, count: usize, per: usize) -> Result<Vec<&[f64]>, Error> {
    if count == 0 || count > MAX_LAYERS || values.len() != start + per * count {
        return Err(Error::InvalidInput);
    }
    Ok(values[start..].chunks_exact(per).collect())
}

fn ancf_layers(
    values: &[f64],
    start: usize,
    count: usize,
) -> Result<Vec<shell_ancf::Layer>, Error> {
    layers(values, start, count, 5)?
        .into_iter()
        .map(|l| {
            Ok(shell_ancf::Layer {
                thickness: l[0],
                angle: l[1],
                material: shell_ancf::Material::isotropic(l[2], l[3], l[4])?,
            })
        })
        .collect()
}

/// The `N` vectors of the coordinates `x` of the nodes of an element.
fn points<const N: usize>(x: &[f64]) -> Result<[Vec3; N], Error> {
    if x.len() != 3 * N {
        return Err(Error::InvalidInput);
    }
    let at = |i: usize| Vec3::new(x[3 * i], x[3 * i + 1], x[3 * i + 2]);
    Ok(std::array::from_fn(at))
}

/// The positions and rotations in the coordinates `x` of `N` xyzrot nodes.
fn frames<const N: usize>(x: &[f64]) -> Result<[(Vec3, Quat); N], Error> {
    if x.len() != 7 * N {
        return Err(Error::InvalidInput);
    }
    Ok(std::array::from_fn(|i| {
        let x = &x[7 * i..];
        let q = Quat::new(x[3], x[4], x[5], x[6]);
        (Vec3::new(x[0], x[1], x[2]), q)
    }))
}

/// Start a new, empty mesh with the gravity (m/s²).
#[no_mangle]
pub extern "C" fn fea_step_new(gx: f64, gy: f64, gz: f64) -> bool {
    match Mesh::new_mixed([gx, gy, gz]) {
        Ok(mesh) => {
            MESH.with_borrow_mut(|slot| *slot = Some(mesh));
            TIMED.set(None);
            TARGET.set(None);
            LAYERS.set(0);
            TABLE_POINTS.set(0);
            LOAD_POINTS.with_borrow_mut(Vec::clear);
            super::fea_extruder::forget_meshes();
            true
        }
        Err(_) => false,
    }
}

/// Add a node of the kind `kind` from its coordinates and velocities in the input; returns its id.
#[no_mangle]
pub extern "C" fn fea_step_node(kind: u32, fixed: u32) -> i32 {
    let v = input();
    id_result(with_mesh(|mesh| {
        let (np, nv) = match kind {
            0 => (3, 3),
            1 => (6, 6),
            2 => (9, 9),
            3 => (7, 6),
            4 => (12, 12),
            _ => return Err(Error::InvalidInput),
        };
        if v.len() != np + nv || fixed > 1 {
            return Err(Error::InvalidInput);
        }
        let (x, w) = v.split_at(np);
        if kind == 3 {
            mesh.add_rotation_node(
                [x[0], x[1], x[2]],
                [x[3], x[4], x[5], x[6]],
                [w[0], w[1], w[2]],
                [w[3], w[4], w[5]],
                fixed == 1,
            )
        } else {
            mesh.add_node(x, w, fixed == 1)
        }
    }))
}

/// Own mass (kg) of a node and its inertia tensor in the node frame (9 values in the input, row-major).
#[no_mangle]
pub extern "C" fn fea_step_mass(node: u32, mass: f64) -> bool {
    let v = input();
    with_mesh(|mesh| {
        if v.len() != 9 {
            return Err(Error::InvalidInput);
        }
        let inertia = std::array::from_fn(|i| std::array::from_fn(|j| v[3 * i + j]));
        mesh.set_node_mass(index(node), mass, inertia).map(|_| true)
    })
    .unwrap_or(false)
}

/// World force and node-frame torque of a node (the torque must be zero for a node that does not rotate).
#[no_mangle]
pub extern "C" fn fea_step_load(
    node: u32,
    fx: f64,
    fy: f64,
    fz: f64,
    tx: f64,
    ty: f64,
    tz: f64,
) -> bool {
    with_target(|mesh| {
        let id = index(node);
        let rotates = mesh.node(id).ok_or(Error::InvalidInput)?.0.len() == 7;
        let finite = [fx, fy, fz, tx, ty, tz].iter().all(|a| a.is_finite());
        if !finite || (!rotates && [tx, ty, tz] != [0.; 3]) {
            return Err(Error::InvalidInput);
        }
        mesh.set_force(id, [fx, fy, fz])?;
        if rotates {
            mesh.set_torque(id, [tx, ty, tz])?;
        }
        Ok(true)
    })
    .unwrap_or(false)
}

/// A corotational tetrahedron on four xyz nodes (density kg/m³, Young's modulus Pa, Poisson's ratio, Rayleigh
/// `alpha` 1/s and `beta` s), set up on their current positions.
#[no_mangle]
pub extern "C" fn fea_step_tetra(
    a: u32,
    b: u32,
    c: u32,
    d: u32,
    density: f64,
    young: f64,
    poisson: f64,
    alpha: f64,
    beta: f64,
) -> i32 {
    id_result(with_mesh(|mesh| {
        let ids = [a, b, c, d].map(index);
        mesh.add_built_element(&ids, move |x| {
            let damping = Rayleigh { alpha, beta };
            let tetra = CorotTetra::new(points(x)?, density, young, poisson, damping)?;
            Ok(Element::Tetra(Box::new(tetra)))
        })
    }))
}

/// A `ChElementBar` between two xyz nodes (area m², density kg/m³, Young's modulus Pa, damping ratio s), set up on
/// their current positions.
#[no_mangle]
pub extern "C" fn fea_step_bar(
    a: u32,
    b: u32,
    area: f64,
    density: f64,
    young: f64,
    damping: f64,
) -> i32 {
    id_result(with_mesh(|mesh| {
        let ids = [a, b].map(index);
        mesh.add_built_element(&ids, move |x| {
            let bar = AxialBar::new(points(x)?, area, density, young, damping)?;
            Ok(Element::Bar(Box::new(bar)))
        })
    }))
}

/// A `ChElementCableANCF` of a round section (diameter m, density kg/m³, Young's modulus Pa) between two xyzD nodes at
/// their current state; `alpha` is the strain-rate damping of `SetAlphaDamp` (s).
#[no_mangle]
pub extern "C" fn fea_step_cable(
    a: u32,
    b: u32,
    diameter: f64,
    density: f64,
    young: f64,
    alpha: f64,
) -> i32 {
    id_result(with_mesh(|mesh| {
        let ids = [a, b].map(index);
        if !(diameter > 0. && diameter.is_finite() && alpha.is_finite()) {
            return Err(Error::InvalidInput);
        }
        let section = CableSection {
            density,
            young,
            alpha,
            ..CableSection::with_diameter(diameter)
        };
        mesh.add_built_element(&ids, move |x| {
            Ok(Element::Cable(Box::new(AncfCable::new(
                &section,
                points(x)?,
            )?)))
        })
    }))
}

/// A `ChElementBeamEuler` between two xyzrot nodes at their current state, as `ChBuilderBeamEuler` sets it up with the
/// section direction `up`. The section is a `ChBeamSectionEulerSimple`: round with the diameter `width_y` when `width_z`
/// is zero, else a rectangle (m), with density (kg/m³), Young's and shear moduli (Pa) and Rayleigh damping.
#[no_mangle]
pub extern "C" fn fea_step_euler_beam(
    a: u32,
    b: u32,
    ux: f64,
    uy: f64,
    uz: f64,
    width_y: f64,
    width_z: f64,
    density: f64,
    young: f64,
    shear: f64,
    alpha: f64,
    beta: f64,
) -> i32 {
    id_result(with_mesh(|mesh| {
        let ids = [a, b].map(index);
        let section = Section {
            shape: if width_z == 0. {
                Shape::Circular { diameter: width_y }
            } else {
                Shape::Rectangular { width_y, width_z }
            },
            density,
            young,
            shear,
            alpha,
            beta,
        };
        let section = MemberSection::Homogeneous(section, Placement::default());
        mesh.add_built_element(&ids, move |x| {
            let [a, b] = frames(x)?;
            let nodes = [a, b].map(|(p, q)| Frame::new(p, q));
            let beam = EulerBeam::new(nodes, Vec3::new(ux, uy, uz), section)?;
            Ok(Element::Euler(Box::new(beam)))
        })
    }))
}

/// Set the position-level, velocity-level and acceleration-level coordinates of a node from the input
/// (`NodeIntStateScatter` and `NodeIntStateScatterAcceleration`).
#[no_mangle]
pub extern "C" fn fea_step_set_state(node: u32) -> bool {
    let values = input();
    with_target(|mesh| {
        let (x, v) = mesh.node(index(node)).ok_or(Error::InvalidInput)?;
        let (np, nv) = (x.len(), v.len());
        if values.len() != np + 2 * nv {
            return Err(Error::InvalidInput);
        }
        let (x, rest) = values.split_at(np);
        mesh.set_node_state(index(node), x, &rest[..nv], &rest[nv..])
    })
    .is_ok()
}

/// The accelerations of a node in the last step, in velocity coordinates.
#[no_mangle]
pub extern "C" fn fea_step_acceleration(node: u32) -> usize {
    read_target(|mesh| {
        let a = mesh.node_acceleration(index(node));
        Ok(publish(a.ok_or(Error::InvalidInput)?))
    })
    .unwrap_or(0)
}

/// A `ChElementShellANCF_3423` on four xyzD nodes, with `layer_count` ANCF layers in the input.
#[no_mangle]
pub extern "C" fn fea_step_shell_ancf(
    a: u32,
    b: u32,
    c: u32,
    d: u32,
    len_x: f64,
    len_y: f64,
    alpha: f64,
    layer_count: u32,
) -> i32 {
    let v = input();
    id_result(add_layered(index(layer_count), || {
        with_mesh(|mesh| {
            let ids = [a, b, c, d].map(index);
            let layers = ancf_layers(&v, 0, index(layer_count))?;
            mesh.add_built_element(&ids, move |x| {
                let reference: &[f64; 24] = x.try_into().map_err(|_| Error::InvalidInput)?;
                let shell = shell_ancf::Element::new(reference, len_x, len_y, &layers, alpha)?;
                Ok(Element::ShellAncf(Box::new(shell)))
            })
        })
    }))
}

/// A `ChElementShellANCF_3833` (continuous integration) on eight xyzDD nodes: the input holds the eight node ids,
/// then `layer_count` ANCF layers.
#[no_mangle]
pub extern "C" fn fea_step_shell_3833(alpha: f64, offset: f64, layer_count: u32) -> i32 {
    let v = input();
    id_result(add_layered(index(layer_count), || {
        with_mesh(|mesh| {
            if v.len() < 8
                || !v[..8]
                    .iter()
                    .all(|&i| i >= 0. && i.fract() == 0. && i < 1e9)
            {
                return Err(Error::InvalidInput);
            }
            let ids: Vec<usize> = v[..8].iter().map(|&i| i as usize).collect();
            let layers = ancf_layers(&v, 8, index(layer_count))?;
            mesh.add_built_element(&ids, move |x| {
                if x.len() != 72 {
                    return Err(Error::InvalidInput);
                }
                let shell = shell_ancf_3833::new(x, &layers, alpha, offset, Method::ContInt)?;
                Ok(Element::Solid(Box::new(shell)))
            })
        })
    }))
}

/// `ChBuilderBeamANCF_3243::BuildBeam` (`kind` 0) or `ChBuilderBeamANCF_3333::BuildBeam` (`kind` 1) of `count`
/// elements: the input holds A and B (m), the height and width (m), the nodal gradients (u, v, w for 3243; the
/// cross-section gradients d r / d y and d r / d z for 3333), then the material density, E, nu, k1 and k2
/// (`ChMaterialBeamANCF`); `method` 0 is `ContInt`, 1 `PreInt`, and `fix_first` fixes the node at A. Publishes the node
/// ids, then the element ids, and returns how many values it published (a negative error code on refusal, the mesh
/// unchanged).
#[no_mangle]
pub extern "C" fn fea_step_build_ancf_beam(
    kind: u32,
    count: u32,
    alpha: f64,
    method: u32,
    fix_first: u32,
) -> i32 {
    let v = input();
    let built = with_mesh(|mesh| {
        let method = match method {
            0 => Method::ContInt,
            1 => Method::PreInt,
            _ => return Err(Error::InvalidInput),
        };
        let gradients = match kind {
            0 => 3,
            1 => 2,
            _ => return Err(Error::InvalidInput),
        };
        let m = 8 + 3 * gradients;
        if v.len() != m + 5 || fix_first > 1 {
            return Err(Error::InvalidInput);
        }
        let vec = |k: usize| Vec3::new(v[k], v[k + 1], v[k + 2]);
        let material =
            beam_ancf::MaterialBeamAncf::isotropic(v[m], v[m + 1], v[m + 2], v[m + 3], v[m + 4])?;
        let segment = beam_ancf::Segment {
            n: index(count),
            a: vec(0),
            b: vec(3),
            fix_first: fix_first == 1,
        };
        let section = [v[6], v[7]];
        if kind == 0 {
            let directions = [vec(8), vec(11), vec(14)];
            beam_ancf_3243::build_beam(mesh, &material, segment, section, directions, alpha, method)
        } else {
            let gradients = [vec(8), vec(11)];
            beam_ancf_3333::build_beam(mesh, &material, segment, section, gradients, alpha, method)
        }
    });
    id_result(built.map(|b| publish(b.nodes.iter().chain(&b.elements).map(|&i| i as f64))))
}

/// A `ChElementShellReissner4` on four xyzrot nodes, with `layer_count` Reissner layers (isotropic elasticity) in
/// the input; `compiled_quirks` selects the compiled gravity of Chrono, twice the weight.
#[no_mangle]
pub extern "C" fn fea_step_reissner(
    a: u32,
    b: u32,
    c: u32,
    d: u32,
    layer_count: u32,
    compiled_quirks: u32,
) -> i32 {
    let v = input();
    id_result(add_layered(index(layer_count), || {
        with_mesh(|mesh| {
            let ids = [a, b, c, d].map(index);
            let reissner = |e: shell_reissner::Error| crate::fea::step::from_reissner(e);
            let mut built = Vec::new();
            for l in layers(&v, 0, index(layer_count), 8)? {
                let elasticity = shell_reissner::Elasticity::isotropic(l[3], l[4], l[5], l[6])
                    .map_err(reissner)?;
                let damping = (l[7] != 0.).then_some(l[7]);
                let material =
                    shell_reissner::Material::new(l[2], elasticity, damping).map_err(reissner)?;
                built.push(shell_reissner::Layer {
                    thickness: l[0],
                    angle: l[1],
                    material,
                });
            }
            mesh.add_built_element(&ids, move |x| {
                let nodes = frames(x)?.map(|(p, q)| shell_reissner::Node::new(p, q));
                let element = shell_reissner::Element::new(&nodes, built.clone(), None);
                let shell = ReissnerShell::new(element.map_err(reissner)?);
                let shell = shell.with_compiled_quirks(compiled_quirks != 0);
                Ok(Element::Reissner(Box::new(shell)))
            })
        })
    }))
}

/// A `ChLinkNodeFrame` of an additive node on a body, initialized from the current state at the node position.
#[no_mangle]
pub extern "C" fn fea_step_frame_link(node: u32, body: u32) -> i32 {
    id_result(with_mesh(|mesh| {
        let link = mesh.node_frame_link(index(node), index(body), None)?;
        mesh.add_link(link)
    }))
}

/// A `ChLinkNodeSlopeFrame` of a node with a slope on a body, initialized from the current slope.
#[no_mangle]
pub extern "C" fn fea_step_slope_link(node: u32, body: u32) -> i32 {
    id_result(with_mesh(|mesh| {
        let link = mesh.node_slope_frame_link(index(node), index(body), None)?;
        mesh.add_link(link)
    }))
}

/// A `ChLinkMateFix` of a rotation node (body 1) on a body (body 2), initialized from the current state.
#[no_mangle]
pub extern "C" fn fea_step_mate_link(node: u32, body: u32) -> i32 {
    id_result(with_mesh(|mesh| {
        let link = mesh.mate_fix_link(index(node), index(body))?;
        mesh.add_link(link)
    }))
}

/// A `ChLoad<ChLoaderPressure>` of `pressure` Pa on a shell element with `points` Gauss points per direction;
/// `compiled_quirks` selects the row shift of `ChLoad::LoadIntLoadResidual_F` behind fixed nodes.
#[no_mangle]
pub extern "C" fn fea_step_pressure(
    element: u32,
    pressure: f64,
    points: u32,
    compiled_quirks: u32,
) -> i32 {
    id_result(with_mesh(|mesh| {
        mesh.add_pressure(
            index(element),
            pressure,
            index(points),
            compiled_quirks != 0,
        )
    }))
}

/// A `ChLoadNodeXYZBodySpring` between an additive node and a body: stiffness (N/m), damping (N s/m), rest length
/// (m), `flags` bit 0 to add its Jacobians and bit 1 for `compiled_quirks` (`Mesh::add_node_body_spring`, refused on
/// a node with slopes); the input holds the application point in body axes (3 values) or nothing for
/// the node position.
#[no_mangle]
pub extern "C" fn fea_step_body_spring(
    node: u32,
    body: u32,
    stiffness: f64,
    damping: f64,
    rest: f64,
    flags: u32,
) -> i32 {
    let v = input();
    id_result(with_mesh(|mesh| {
        if flags > 3 {
            return Err(Error::InvalidInput);
        }
        let application = match v.len() {
            0 => None,
            3 => Some([v[0], v[1], v[2]]),
            _ => return Err(Error::InvalidInput),
        };
        mesh.add_node_body_spring(
            index(node),
            index(body),
            application,
            [stiffness, damping, rest],
            flags & 1 != 0,
            flags & 2 != 0,
        )
    }))
}

/// The most points of one force table of a `ChLoadNodeXYZBodyBushing`.
const MAX_TABLE_POINTS: usize = 4096;
/// The most force-table points of all the bushings of one mesh (16 bytes each: 4 MiB).
const MAX_TOTAL_TABLE_POINTS: usize = 1 << 18;

/// A `ChLoadNodeXYZBodyBushing` between an additive node and a body (`Mesh::add_node_xyz_body_bushing`), `stiff` 1
/// to add its Jacobians. The input holds 0, or 1 and the application frame in body axes (position, quaternion w x y
/// z); the damping vector; then for each axis the number of points `n` of its `ChFunctionInterp` force table (0 for
/// none), its extrapolation flag (0 or 1) and the `n` points as abscissa, value pairs. The tables of one mesh hold
/// at most 262,144 points.
#[no_mangle]
pub extern "C" fn fea_step_xyz_body_bushing(node: u32, body: u32, stiff: u32) -> i32 {
    use crate::functions::Interpolator;
    let v = input();
    id_result(with_mesh(|mesh| {
        let bad = Error::InvalidInput;
        if stiff > 1 || v.is_empty() {
            return Err(bad);
        }
        let (frame, mut at) = match v[0] {
            0. => (None, 1),
            1. if v.len() >= 8 => (
                Some(Frame {
                    position: Vec3::new(v[1], v[2], v[3]),
                    rotation: Quat::new(v[4], v[5], v[6], v[7]),
                }),
                8,
            ),
            _ => return Err(bad),
        };
        let damping: [f64; 3] = v.get(at..at + 3).ok_or(bad)?.try_into().map_err(|_| bad)?;
        at += 3;
        let at_points = at + 6;
        let mut forces = [None, None, None];
        for force in &mut forces {
            let (&n, &extrapolate) = (v.get(at).ok_or(bad)?, v.get(at + 1).ok_or(bad)?);
            if !(n >= 0. && n.fract() == 0. && n <= MAX_TABLE_POINTS as f64)
                || !(extrapolate == 0. || extrapolate == 1.)
            {
                return Err(bad);
            }
            let n = n as usize;
            let points = v.get(at + 2..at + 2 + 2 * n).ok_or(bad)?;
            at += 2 + 2 * n;
            if n > 0 {
                let pairs = points
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|&[x, y]| (x, y))
                    .collect();
                *force = Some(Interpolator::new(pairs, extrapolate == 1.).ok_or(bad)?);
            }
        }
        let points = (v.len() - at_points) / 2;
        if at != v.len() || TABLE_POINTS.get() + moved().1 + points > MAX_TOTAL_TABLE_POINTS {
            return Err(bad);
        }
        let id = mesh.add_node_xyz_body_bushing(
            index(node),
            index(body),
            frame,
            forces,
            damping,
            stiff == 1,
        )?;
        TABLE_POINTS.set(TABLE_POINTS.get() + points);
        LOAD_POINTS.with_borrow_mut(|l| l.push((id, points)));
        Ok(id)
    }))
}

/// A `ChLoadNodeXYZRotBodyBushing*` between a rotation node and a body. The input holds the world application frame
/// (position, quaternion w x y z), then for `kind` 0 (spherical) the stiffness and damping vectors, 1 (mate) those
/// and the rotational stiffness and damping vectors, 2 (generic) the 6 x 6 stiffness and damping matrices, rows
/// first.
#[no_mangle]
pub extern "C" fn fea_step_body_bushing(node: u32, body: u32, kind: u32) -> i32 {
    use crate::fea::node_load::NodeBushingLaw;
    let v = input();
    id_result(with_mesh(|mesh| {
        let need = 7 + [6, 12, 72].get(kind as usize).ok_or(Error::InvalidInput)?;
        if v.len() != need {
            return Err(Error::InvalidInput);
        }
        let vec3 = |i: usize| Vec3::new(v[i], v[i + 1], v[i + 2]);
        let frame = crate::math::Frame::new(vec3(0), Quat::new(v[3], v[4], v[5], v[6]));
        let matrix = |start: usize| -> [[f64; 6]; 6] {
            std::array::from_fn(|i| std::array::from_fn(|j| v[start + 6 * i + j]))
        };
        let law = match kind {
            0 => NodeBushingLaw::Spherical {
                stiffness: vec3(7),
                damping: vec3(10),
            },
            1 => NodeBushingLaw::Mate {
                stiffness: vec3(7),
                damping: vec3(10),
                rotational_stiffness: vec3(13),
                rotational_damping: vec3(16),
            },
            _ => NodeBushingLaw::Generic {
                stiffness: matrix(7),
                damping: matrix(43),
            },
        };
        mesh.add_node_body_bushing(index(node), index(body), law, frame)
    }))
}

/// `GetForce` and `GetTorque` of a node-to-body load at the start of the last step (six values).
#[no_mangle]
pub extern "C" fn fea_step_body_load_output(load: u32) -> usize {
    read_target(|mesh| {
        let (f, t) = mesh
            .body_load_output(index(load))
            .ok_or(Error::InvalidInput)?;
        Ok(publish(f.into_iter().chain(t)))
    })
    .unwrap_or(0)
}

/// `GetDamping` of a `ChLoadNodeXYZBodyBushing`: the three damping coefficients (N s/m), or nothing for another load.
#[no_mangle]
pub extern "C" fn fea_step_xyz_bushing_damping(load: u32) -> usize {
    with_mesh(|mesh| {
        let d = mesh
            .xyz_bushing_damping(index(load))
            .ok_or(Error::InvalidInput)?;
        Ok(publish(d))
    })
    .unwrap_or(0)
}

/// `GetStiffness`, `GetDamping` and `GetRestLength` of a `ChLoadNodeXYZBodySpring`, or nothing for another load.
#[no_mangle]
pub extern "C" fn fea_step_body_spring_law(load: u32) -> usize {
    with_mesh(|mesh| {
        let law = mesh
            .body_spring_law(index(load))
            .ok_or(Error::InvalidInput)?;
        Ok(publish(law))
    })
    .unwrap_or(0)
}

/// `Clone` of a node-to-body load, added to the mesh; the tables of a copied bushing count against the table budget
/// of the mesh. Returns the id of the copy, or a negative error code.
#[no_mangle]
pub extern "C" fn fea_step_copy_body_load(load: u32) -> i32 {
    let source = index(load);
    let points = LOAD_POINTS.with_borrow(|l| {
        l.iter()
            .find(|&&(id, _)| id == source)
            .map_or(0, |&(_, p)| p)
    });
    id_result(with_mesh(|mesh| {
        if TABLE_POINTS.get() + moved().1 + points > MAX_TOTAL_TABLE_POINTS {
            return Err(Error::InvalidInput);
        }
        let id = mesh.copy_body_load(source)?;
        TABLE_POINTS.set(TABLE_POINTS.get() + points);
        if points > 0 {
            LOAD_POINTS.with_borrow_mut(|l| l.push((id, points)));
        }
        Ok(id)
    }))
}

/// A contact material from friction, restitution, Young's modulus (Pa) and Poisson ratio.
fn contact_material(v: &[f64]) -> ContactMaterial {
    ContactMaterial {
        material: Material {
            friction: Some(v[0]),
            restitution: Some(v[1]),
            ..Material::default()
        },
        hertz: HertzMaterial {
            young: v[2],
            poisson: v[3],
        },
        ..ContactMaterial::default()
    }
}

/// Smooth contact (`ChSystemSMC` defaults: Hertz, one step of tangential displacement, material properties) with
/// the collision envelope and the safe margin of boxes (m).
#[no_mangle]
pub extern "C" fn fea_step_contact(envelope: f64, margin: f64) -> bool {
    with_mesh(|mesh| {
        mesh.set_contact(ContactSettings {
            smc: Smc::default(),
            envelope,
            margin,
        })
        .map(|_| true)
    })
    .unwrap_or(false)
}

/// A contact box of side lengths `lx`, `ly`, `lz` (m) on a rotation node; the input holds friction, restitution,
/// Young's modulus and Poisson ratio.
#[no_mangle]
pub extern "C" fn fea_step_contact_box(node: u32, lx: f64, ly: f64, lz: f64) -> i32 {
    let v = input();
    id_result(with_mesh(|mesh| {
        if v.len() != 4 {
            return Err(Error::InvalidInput);
        }
        mesh.add_contact_box(index(node), [lx, ly, lz], contact_material(&v))
    }))
}

/// A `ChContactSurfaceNodeCloud` of point radius `radius` (m); the input holds friction, restitution, Young's
/// modulus and Poisson ratio, then the distinct node ids (at most the node count).
#[no_mangle]
pub extern "C" fn fea_step_node_cloud(radius: f64) -> i32 {
    let v = input();
    id_result(with_mesh(|mesh| {
        if v.len() < 5 || v.len() - 4 > mesh.node_count() {
            return Err(Error::InvalidInput);
        }
        let ids = v[4..]
            .iter()
            .map(|&i| (i >= 0. && i.fract() == 0. && i < 1e9).then_some(i as usize))
            .collect::<Option<Vec<_>>>()
            .ok_or(Error::InvalidInput)?;
        mesh.add_node_cloud(&ids, radius, contact_material(&v))
    }))
}

/// The contacts of the last step, 17 values each: cloud, node, box, the point on the surface and on the box, the
/// normal from the surface to the box, the distance, the effective radius and the force on the box.
#[no_mangle]
pub extern "C" fn fea_step_contacts() -> usize {
    read_target(|mesh| {
        Ok(publish(mesh.contacts().iter().flat_map(|c| {
            [c.cloud as f64, c.node as f64, c.contact_box as f64]
                .into_iter()
                .chain(c.point_surface)
                .chain(c.point_box)
                .chain(c.normal)
                .chain([c.distance, c.effective_radius])
                .chain(c.force)
        })))
    })
    .unwrap_or(0)
}

/// The contact force and torque of a rotation node after the last step (six values, world axes).
#[no_mangle]
pub extern "C" fn fea_step_contact_force(node: u32) -> usize {
    read_target(|mesh| {
        let (f, t) = mesh.contact_force(index(node)).ok_or(Error::InvalidInput)?;
        Ok(publish(f.into_iter().chain(t)))
    })
    .unwrap_or(0)
}

/// A `ChLoad<ChLoaderForceOnSurface>`: the world force (`fx`, `fy`, `fz`, N) at the surface coordinates `u`, `v` of a
/// shell; `compiled_quirks` shifts the rows behind fixed nodes as `fea_step_pressure` does.
#[no_mangle]
pub extern "C" fn fea_step_surface_force(
    element: u32,
    u: f64,
    v: f64,
    fx: f64,
    fy: f64,
    fz: f64,
    compiled_quirks: u32,
) -> i32 {
    id_result(with_mesh(|mesh| {
        mesh.add_surface_force(index(element), u, v, [fx, fy, fz], compiled_quirks != 0)
    }))
}

/// A `ChLoad<ChLoaderPressure>` of `pressure` Pa on face `face` (0 to 3) of a tetrahedron with a triangle rule of
/// order `points` (1 to 5); `stiff` 1 adds its Jacobian, `compiled_quirks` 1 the compiled normal and no Jacobian.
#[no_mangle]
pub extern "C" fn fea_step_face_pressure(
    element: u32,
    face: u32,
    pressure: f64,
    points: u32,
    stiff: u32,
    compiled_quirks: u32,
) -> i32 {
    id_result(with_mesh(|mesh| {
        mesh.add_face_pressure(
            index(element),
            index(face),
            pressure,
            index(points),
            stiff != 0,
            compiled_quirks != 0,
        )
    }))
}

/// The direct solver of the steps (`Mesh::set_linear_solver`): 0 automatic (dense below `SPARSE_FROM` unknowns,
/// sparse from there), 1 dense (at most `MAX_DENSE` unknowns), 2 the sparse LU after its fill-reducing order.
/// False for another kind or without a mesh, which keep the solver.
#[no_mangle]
pub extern "C" fn fea_step_solver(kind: u32) -> bool {
    let solver = match kind {
        0 => LinearSolver::Automatic,
        1 => LinearSolver::Dense,
        2 => LinearSolver::Sparse,
        _ => return false,
    };
    with_mesh(|mesh| {
        mesh.set_linear_solver(solver);
        Ok(true)
    })
    .unwrap_or(false)
}

/// `Mesh::set_compiled_quirks`: 1 replays the compiled step, which damps a force with a damping Jacobian twice; 0
/// (the default) adds `dt R v` to the right-hand side, the documented first Newton iteration. False for another
/// value or without a mesh, which keep the setting.
#[no_mangle]
pub extern "C" fn fea_step_compiled_quirks(on: u32) -> bool {
    if on > 1 {
        return false;
    }
    with_target(|mesh| {
        mesh.set_compiled_quirks(on == 1);
        Ok(true)
    })
    .unwrap_or(false)
}

/// One linearized implicit Euler step of `dt` seconds.
#[no_mangle]
pub extern "C" fn fea_step_step(dt: f64) -> bool {
    with_mesh(|mesh| mesh.step_chrono_implicit(dt).map(|_| true)).unwrap_or(false)
}

/// Begin the step of [`fea_step_step`] on the mesh that is being built, with a clock: go on with [`fea_step_timed_resume`],
/// which takes the first reading. The step holds the mesh until its end. False, with nothing changed, without a mesh and
/// for a mesh of a system, whose step holds it.
#[no_mangle]
pub extern "C" fn fea_step_timed_begin(dt: f64) -> bool {
    if TARGET.get().is_some() {
        return false;
    }
    let step = MESH.with_borrow_mut(Option::take).map(|m| m.timed_step(dt));
    let begun = step.is_some();
    if begun {
        TIMED.set(step);
    }
    begun
}

/// Go on with the step at `now`, ns: 0 when it reads its clock again, 1 at the end of an accepted step, -1 for a refused
/// one, which leaves the mesh unchanged, or none begun.
#[no_mangle]
pub extern "C" fn fea_step_timed_resume(now: u64) -> i32 {
    let Some(mut step) = TIMED.take() else {
        return -1;
    };
    match step.resume(now) {
        None => {
            TIMED.set(Some(step));
            0
        }
        Some((mesh, result)) => {
            MESH.set(Some(mesh));
            if matches!(result, Some(Ok(()))) {
                1
            } else {
                -1
            }
        }
    }
}

/// End a step before its end: the mesh is as before it. False without one.
#[no_mangle]
pub extern "C" fn fea_step_timed_cancel() -> bool {
    let mesh = TIMED.take().and_then(TimedStep::cancel);
    let cancelled = mesh.is_some();
    if cancelled {
        MESH.set(mesh);
    }
    cancelled
}

/// `IsCollisionEnabled` (0 or 1), `GetTimeInternalForces` and `GetTimeJacobianLoad`, s.
#[no_mangle]
pub extern "C" fn fea_step_diagnostics() -> usize {
    read_target(|mesh| {
        let enabled = f64::from(u8::from(mesh.is_collision_enabled()));
        let (forces, matrices) = (mesh.time_internal_forces(), mesh.time_jacobian_load());
        Ok(publish([enabled, forces, matrices]))
    })
    .unwrap_or(0)
}

/// The position and rotation (seven values) of the collision model of each node of a contact surface after
/// `SyncCollisionModels`.
#[no_mangle]
pub extern "C" fn fea_step_collision_models(surface: usize) -> usize {
    read_target(|mesh| {
        let synced = mesh.synced_contact_surface(surface);
        let synced = synced.ok_or(Error::InvalidInput)?;
        let mut values = Vec::new();
        let mut i = 0;
        while let Some(node) = synced.contactable(i) {
            let frame = node.collision_model_frame();
            let (p, q) = (frame.position, frame.rotation);
            values.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
            i += 1;
        }
        Ok(publish(values))
    })
    .unwrap_or(0)
}

/// The time, then the position-level and velocity-level coordinates of a node.
#[no_mangle]
pub extern "C" fn fea_step_state(node: u32) -> usize {
    read_target(|mesh| {
        let (x, v) = mesh.node(index(node)).ok_or(Error::InvalidInput)?;
        Ok(publish(
            std::iter::once(mesh.time())
                .chain(x.iter().copied())
                .chain(v.iter().copied()),
        ))
    })
    .unwrap_or(0)
}

/// The generalized forces of the free coordinates at the current state (`Mesh::residual_forces`), node after node.
#[no_mangle]
pub extern "C" fn fea_step_residual() -> usize {
    read_target(|mesh| Ok(publish(mesh.residual_forces()?))).unwrap_or(0)
}

/// Write a vector of the state functions of `ChMesh` and return its length, 0 for a refusal. `kind`: 0 the numbers of
/// position and velocity coordinates, nodes, elements, contact surfaces, force calls, matrix calls and whether a
/// checkpoint can hold the state; 1 the positions and then the velocities; 2 the accelerations; 3 the applied forces times `c`; 4 `c M w` for the input `w`; 5 `c` times
/// the lumped mass, then the lumping error; 6 the mass, its center and its inertia; 7 the positions of the input moved
/// by the increment behind them; 8 the increment to the first positions of the input from the second ones; 9 the entries of
/// the block of the internal state (`SaveInternalState`).
#[no_mangle]
pub extern "C" fn fea_step_vector(kind: u32, c: f64) -> usize {
    let input = input();
    read_target(|mesh| {
        let (nx, nv) = mesh.coordinate_counts();
        let split = |at: usize, len: usize| {
            if input.len() == len {
                Ok(input.split_at(at))
            } else {
                Err(Error::InvalidInput)
            }
        };
        Ok(publish(match kind {
            0 => {
                let (forces, matrices) = mesh.call_counts();
                let nodes = mesh.node_count();
                let surfaces = mesh.contact_surface_count();
                [
                    nx,
                    nv,
                    nodes,
                    mesh.element_count(),
                    surfaces,
                    forces,
                    matrices,
                    usize::from(mesh.supports_checkpoint()),
                ]
                .map(|n| n as f64)
                .to_vec()
            }
            1 => {
                let (mut x, v) = mesh.state();
                x.extend(v);
                x
            }
            2 => mesh.accelerations(),
            3 if c.is_finite() => mesh.applied_forces(c),
            4 => mesh.mass_product(&input, c)?,
            5 => {
                let (mut mass, error) = mesh.lumped_mass(c)?;
                mass.push(error);
                mass
            }
            6 => {
                let p = mesh.mass_properties()?;
                let inertia = p.inertia.into_iter().flatten();
                [p.mass]
                    .into_iter()
                    .chain(p.center)
                    .chain(inertia)
                    .collect()
            }
            7 => {
                let (x, d) = split(nx, nx + nv)?;
                mesh.increment_state(x, d)?
            }
            8 => {
                let (to, x) = split(nx, 2 * nx)?;
                mesh.state_increment(to, x)?
            }
            9 => {
                let mut writer = CheckpointWriter::default();
                let saved = mesh.save_internal_state(&mut writer);
                saved.ok_or(Error::NumericalFailure)?;
                let number = |e: &CheckpointEntry| match e {
                    CheckpointEntry::Number(v) => Ok(*v),
                    CheckpointEntry::Bytes(_) => Err(Error::NumericalFailure),
                };
                writer
                    .entries()
                    .iter()
                    .map(number)
                    .collect::<Result<_, _>>()?
            }
            _ => return Err(Error::InvalidInput),
        }))
    })
    .unwrap_or(0)
}

/// Set the positions and velocities of all free nodes from the input (`kind` 0), their accelerations (1), or the internal
/// state of the mesh from the entries of its block (2, `LoadInternalState`).
#[no_mangle]
pub extern "C" fn fea_step_scatter(kind: u32) -> bool {
    let values = input();
    with_target(|mesh| match kind {
        0 => {
            let (nx, nv) = mesh.coordinate_counts();
            if values.len() != nx + nv {
                return Err(Error::InvalidInput);
            }
            mesh.set_state(&values[..nx], &values[nx..])
        }
        1 => mesh.set_accelerations(&values),
        2 => {
            let entries = values.iter().map(|&v| CheckpointEntry::Number(v)).collect();
            let mut reader = CheckpointReader::new(entries);
            mesh.load_internal_state(&mut reader)
                .map_err(|_| Error::InvalidInput)
        }
        _ => Err(Error::InvalidInput),
    })
    .is_ok()
}

/// The gravity (m/s²) on the elements and the node masses; zero is `SetAutomaticGravity(false)`. A mesh of a system takes
/// the gravity of the system at each step.
#[no_mangle]
pub extern "C" fn fea_step_set_gravity(x: f64, y: f64, z: f64) -> bool {
    with_target(|mesh| mesh.set_gravity([x, y, z])).is_ok()
}

/// The sum of `count` over the mesh of `fea_step_new` and the meshes of the system.
fn held(count: fn(&Mesh) -> usize) -> usize {
    let own = MESH.with_borrow(|mesh| mesh.as_ref().map_or(0, count));
    WORLD.with_borrow(|world| {
        let ids = world.mesh_ids().into_iter();
        own + ids.filter_map(|i| world.mesh(i)).map(count).sum::<usize>()
    })
}

/// Add one force accumulator to each node and return the number of published indices, one for each node with -1 for
/// `NO_ACCUMULATOR`; 0 for a refusal. All meshes of the instance together hold at most [MAX_ACCUMULATORS] of them.
#[no_mangle]
pub extern "C" fn fea_step_add_accumulators() -> usize {
    let used = held(Mesh::accumulator_count);
    with_target(|mesh| {
        if used + mesh.node_count() > MAX_ACCUMULATORS {
            return Err(Error::InvalidInput);
        }
        let index = |i: Option<usize>| i.map_or(-1., |i| i as f64);
        let indices = mesh.add_accumulators()?;
        Ok(publish(indices.into_iter().map(index)))
    })
    .unwrap_or(0)
}

/// Add one force accumulator to a node and return its index, within the budget of `fea_step_add_accumulators`.
#[no_mangle]
pub extern "C" fn fea_step_add_accumulator(node: usize) -> i32 {
    if held(Mesh::accumulator_count) >= MAX_ACCUMULATORS {
        return -code(Error::InvalidInput);
    }
    id_result(with_target(|mesh| mesh.add_accumulator(node)))
}

/// Set the accumulators whose indices are the input, one for each node and -1 for none, to zero.
#[no_mangle]
pub extern "C" fn fea_step_empty_accumulators() -> bool {
    let index = |v: &f64| {
        let whole = *v >= -1. && *v <= u32::MAX as f64 && v.fract() == 0.;
        whole.then(|| (*v >= 0.).then_some(*v as usize))
    };
    let indices: Option<Vec<Option<usize>>> = input().iter().map(index).collect();
    with_target(|mesh| mesh.empty_accumulators(&indices.ok_or(Error::InvalidInput)?)).is_ok()
}

/// Add the input, a world force (N) and a torque in the axes of the node (N m), to an accumulator of a node.
#[no_mangle]
pub extern "C" fn fea_step_accumulate(node: usize, index: usize) -> bool {
    let input = input();
    with_target(|mesh| match input[..] {
        [fx, fy, fz, tx, ty, tz] => mesh.accumulate(node, index, [fx, fy, fz], [tx, ty, tz]),
        _ => Err(Error::InvalidInput),
    })
    .is_ok()
}

/// Add a mesh surface from the input: the number of faces, three values for each (kind 0 tetrahedron, 1 hexahedron or 2
/// shell, element, face) and, with `node_set`, the nodes of `AddFacesFromNodeSet`. Returns its index. All meshes of the instance together hold at most
/// [MAX_FACES] faces.
#[no_mangle]
pub extern "C" fn fea_step_add_mesh_surface(node_set: bool) -> i32 {
    let whole = |v: &f64| (*v >= 0. && *v < 4294967296. && v.fract() == 0.).then_some(*v as usize);
    let values: Option<Vec<usize>> = input().iter().map(whole).collect();
    let used = held(Mesh::surface_face_count);
    id_result(with_target(|mesh| {
        let values = values.ok_or(Error::InvalidInput)?;
        let (&count, rest) = values.split_first().ok_or(Error::InvalidInput)?;
        let length = count.checked_mul(3).ok_or(Error::InvalidInput)?;
        let (faces, nodes) = rest.split_at_checked(length).ok_or(Error::InvalidInput)?;
        if !node_set && !nodes.is_empty() {
            return Err(Error::InvalidInput);
        }
        let face = |f: &[usize; 3]| match *f {
            [0, element, face] => Ok(MeshFace::Tetrahedron { element, face }),
            [1, element, face] => Ok(MeshFace::Hexahedron { element, face }),
            [2, element, 0] => Ok(MeshFace::Shell { element }),
            _ => Err(Error::InvalidInput),
        };
        let faces: Vec<MeshFace> = faces
            .as_chunks::<3>()
            .0
            .iter()
            .map(face)
            .collect::<Result<_, _>>()?;
        mesh.add_surface_within(
            &faces,
            node_set.then_some(nodes),
            MAX_FACES.saturating_sub(used),
        )
    }))
}

/// `GetNumMeshSurfaces`.
#[no_mangle]
pub extern "C" fn fea_step_mesh_surface_count() -> usize {
    read_target(|mesh| Ok(mesh.mesh_surfaces().len())).unwrap_or(0)
}

/// Write the number of surfaces of a kind and one of them: for `kind` 0 the faces of the mesh surface `id`, three values
/// each; for 1 the point radius (m), friction, restitution, Young's modulus (Pa) and Poisson's ratio of the contact surface
/// `id`, then its nodes. Returns the number of values, 0 for an absent surface.
#[no_mangle]
pub extern "C" fn fea_step_surface(kind: u32, id: usize) -> usize {
    read_target(|mesh| {
        let mut out = Vec::new();
        match kind {
            0 => {
                out.push(mesh.mesh_surfaces().len() as f64);
                for face in mesh.mesh_surface(id).ok_or(Error::InvalidInput)? {
                    let (kind, face_id) = match *face {
                        MeshFace::Tetrahedron { face, .. } => (0., face),
                        MeshFace::Hexahedron { face, .. } => (1., face),
                        MeshFace::Shell { .. } => (2., 0),
                    };
                    out.extend([kind, face.element() as f64, face_id as f64]);
                }
            }
            1 => {
                let (nodes, radius, m) = mesh.contact_surface(id).ok_or(Error::InvalidInput)?;
                let (material, hertz) = (m.material, m.hertz);
                out.extend([mesh.contact_surface_count() as f64, radius]);
                out.extend([material.friction, material.restitution].map(|c| c.unwrap_or(-1.)));
                out.extend([hertz.young, hertz.poisson]);
                out.extend(nodes.iter().map(|&n| n as f64));
            }
            _ => return Err(Error::InvalidInput),
        }
        Ok(publish(out))
    })
    .unwrap_or(0)
}

/// Remove the elements (`kind` 0), the nodes with all that uses them (1) or the contact surfaces (2) of the mesh, set its
/// call counts to zero (3) or remove its mesh surfaces (4).
#[no_mangle]
pub extern "C" fn fea_step_clear(kind: u32) -> bool {
    let done = with_target(|mesh| {
        match kind {
            0 => mesh.clear_elements(),
            1 => mesh.clear_nodes(),
            2 => mesh.clear_contact_surfaces(),
            3 => mesh.reset_call_counts(),
            4 => mesh.clear_mesh_surfaces(),
            5 => mesh.reset_timers(),
            6 => return mesh.reset_initialization(),
            _ => return Err(Error::InvalidInput),
        }
        Ok(())
    })
    .is_ok();
    // The mesh that is being built gives its budget back.
    if done && kind < 2 && TARGET.get().is_none() {
        LAYERS.set(0);
        if kind == 1 {
            TABLE_POINTS.set(0);
            LOAD_POINTS.with_borrow_mut(Vec::clear);
        }
    }
    done
}

/// `GetReactionOnNode` of a link after the last step (three values): the force in the link frame of a frame link,
/// the torque of a slope link.
#[no_mangle]
pub extern "C" fn fea_step_reaction(link: u32) -> usize {
    read_target(|mesh| {
        let r = mesh
            .reaction_on_node(index(link))
            .ok_or(Error::InvalidInput)?;
        Ok(publish(r))
    })
    .unwrap_or(0)
}

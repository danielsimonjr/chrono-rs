//! Deformable FEA tires (`ANCFTire`, `ReissnerTire`, the toroidal tires and
//! the HMMWV tire classes): one specification and one mesh per instance.
//! A JSON file is read from the text input; results go to the output buffer.
use super::geometry::{DATA, INPUT};
use crate::math::{Quat, Vec3};
use crate::tire_fea::{analysis, NodeKind, Region, TireMesh, TireNode, TireSpec, WheelFrame};
use std::cell::RefCell;

thread_local! {
    static SPEC: RefCell<Option<TireSpec>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<TireMesh>> = const { RefCell::new(None) };
}

/// Values per node of `tire_fea_nodes` and per element of `tire_fea_elements`.
const NODE_STRIDE: usize = 26;
const ELEMENT_STRIDE: usize = 13;

fn write(values: impl FnOnce(&mut Vec<f64>) -> Option<()>) -> usize {
    DATA.with_borrow_mut(|data| {
        data.clear();
        match values(data) {
            Some(()) => data.len(),
            None => {
                data.clear();
                0
            }
        }
    })
}

/// Select a tire: 0 reads an `ANCFTire` or `ReissnerTire` JSON file from the
/// text input, 1 `ANCFToroidalTire`, 2 `ReissnerToroidalTire`, 3 and 4
/// `HMMWV_ANCFTire` with 4 and 8 nodes, 5 `HMMWV_ANCF4LumpedTire`, 6
/// `HMMWV_ReissnerTire`. Clears the mesh. False leaves the instance unchanged.
#[no_mangle]
pub extern "C" fn tire_fea_load(kind: u32) -> bool {
    let spec = match kind {
        0 => INPUT.with_borrow(|bytes| {
            let text = std::str::from_utf8(bytes).ok()?;
            TireSpec::from_json(text).ok()
        }),
        1 => Some(TireSpec::ancf_toroidal()),
        2 => Some(TireSpec::reissner_toroidal()),
        3 => Some(TireSpec::hmmwv_ancf(false)),
        4 => Some(TireSpec::hmmwv_ancf(true)),
        5 => Some(TireSpec::hmmwv_ancf4_lumped(40, 1, 2, 2)),
        6 => Some(TireSpec::hmmwv_reissner()),
        _ => None,
    };
    let Some(spec) = spec else {
        return false;
    };
    SPEC.with(|s| s.replace(Some(spec)));
    MESH.with(|m| m.replace(None));
    true
}

/// `tire_radius, rim_radius, width, default_pressure, shell (0 ANCF 4, 1 ANCF 8, 2 Reissner),
/// divisions across the width`.
#[no_mangle]
pub extern "C" fn tire_fea_spec() -> usize {
    SPEC.with_borrow(|spec| {
        let s = spec.as_ref()?;
        let shell = match s.shell {
            crate::tire_fea::Shell::Ancf4 => 0.,
            crate::tire_fea::Shell::Ancf8 => 1.,
            crate::tire_fea::Shell::Reissner => 2.,
        };
        Some(write(|d| {
            d.extend([
                s.tire_radius,
                s.rim_radius,
                s.width,
                s.default_pressure,
                shell,
                s.divisions_width() as f64,
            ]);
            Some(())
        }))
    })
    .unwrap_or(0)
}

fn with_spec(change: impl FnOnce(&mut TireSpec) -> bool) -> bool {
    let changed = SPEC.with_borrow_mut(|spec| spec.as_mut().is_some_and(change));
    if changed {
        MESH.with(|m| m.replace(None));
    }
    changed
}

/// `set_divisions` of a profile tire. Clears the mesh on success.
#[no_mangle]
pub extern "C" fn tire_fea_set_divisions(
    circumference: u32,
    bead: u32,
    sidewall: u32,
    tread: u32,
) -> bool {
    with_spec(|s| {
        s.set_divisions(
            circumference as usize,
            bead as usize,
            sidewall as usize,
            tread as usize,
        )
        .is_ok()
    })
}

/// `set_toroidal` of a toroidal tire. Clears the mesh on success.
#[no_mangle]
pub extern "C" fn tire_fea_set_toroidal(
    rim_radius: f64,
    height: f64,
    thickness: f64,
    circumference: u32,
    width: u32,
) -> bool {
    with_spec(|s| {
        s.set_toroidal(
            rim_radius,
            height,
            thickness,
            circumference as usize,
            width as usize,
        )
        .is_ok()
    })
}

/// Number of lug copies of a `ReissnerTire` that has lugs (at least one).
#[no_mangle]
pub extern "C" fn tire_fea_set_lug_copies(copies: u32) -> bool {
    with_spec(|s| {
        let mut next = s.clone();
        match next.lugs.as_mut() {
            Some(lugs) if copies > 0 => lugs.copies = copies as usize,
            _ => return false,
        }
        // Validation runs in build; check it here so a refused count leaves the tire unchanged.
        if next.build(&WheelFrame::default(), true).is_err() {
            return false;
        }
        *s = next;
        true
    })
}

/// Create the mesh in the wheel frame (position, rotation wxyz, velocity,
/// angular velocity). Returns the node count, 0 when refused (the previous
/// mesh is kept).
#[no_mangle]
#[allow(clippy::too_many_arguments)]
pub extern "C" fn tire_fea_build(
    px: f64,
    py: f64,
    pz: f64,
    qw: f64,
    qx: f64,
    qy: f64,
    qz: f64,
    vx: f64,
    vy: f64,
    vz: f64,
    wx: f64,
    wy: f64,
    wz: f64,
    compiled_quirks: bool,
) -> usize {
    let frame = WheelFrame {
        position: Vec3::new(px, py, pz),
        rotation: Quat::new(qw, qx, qy, qz),
        velocity: Vec3::new(vx, vy, vz),
        angular_velocity: Vec3::new(wx, wy, wz),
    };
    let Some(mesh) = SPEC.with_borrow(|s| {
        s.as_ref()
            .and_then(|s| s.build(&frame, compiled_quirks).ok())
    }) else {
        return 0;
    };
    let count = mesh.nodes.len();
    MESH.with(|m| m.replace(Some(mesh)));
    count
}

fn kind_code(kind: NodeKind) -> f64 {
    match kind {
        NodeKind::Slope => 0.,
        NodeKind::SlopeCurvature => 1.,
        NodeKind::Frame => 2.,
        NodeKind::Point => 3.,
    }
}

/// Per node: kind (0 xyzD, 1 xyzDD, 2 xyzrot, 3 xyz), position, slope,
/// curvature, rotation wxyz, velocity, slope rate, curvature rate, angular
/// velocity in the node frame (26 values).
#[no_mangle]
pub extern "C" fn tire_fea_nodes() -> usize {
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        Some(write(|d| {
            d.try_reserve_exact(NODE_STRIDE * mesh.nodes.len()).ok()?;
            for n in &mesh.nodes {
                d.push(kind_code(n.kind));
                for v in [n.position, n.slope, n.curvature] {
                    d.extend([v.x, v.y, v.z]);
                }
                d.extend([n.rotation.w, n.rotation.x, n.rotation.y, n.rotation.z]);
                for v in [
                    n.velocity,
                    n.slope_velocity,
                    n.curvature_velocity,
                    n.angular_velocity,
                ] {
                    d.extend([v.x, v.y, v.z]);
                }
            }
            Some(())
        }))
    })
    .unwrap_or(0)
}

/// Per element: region (0 bead, 1 sidewall, 2 tread, 3 torus, 4 lug), node
/// count, eight node indices (-1 when unused), the two lengths and the layer count.
#[no_mangle]
pub extern "C" fn tire_fea_elements() -> usize {
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        Some(write(|d| {
            d.try_reserve_exact(ELEMENT_STRIDE * mesh.elements.len())
                .ok()?;
            for e in &mesh.elements {
                d.push(match e.region {
                    Region::Bead => 0.,
                    Region::Sidewall => 1.,
                    Region::Tread => 2.,
                    Region::Torus => 3.,
                    Region::Lug => 4.,
                });
                d.push(e.nodes.len() as f64);
                for k in 0..8 {
                    d.push(e.nodes.get(k).map_or(-1., |&n| n as f64));
                }
                d.extend([e.lengths[0], e.lengths[1], e.layers.len() as f64]);
            }
            Some(())
        }))
    })
    .unwrap_or(0)
}

/// The rim nodes, then for each lug link the lug node and its three shell nodes.
/// The first value is the number of rim nodes.
#[no_mangle]
pub extern "C" fn tire_fea_links() -> usize {
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        Some(write(|d| {
            d.try_reserve_exact(1 + mesh.rim_nodes.len() + 4 * mesh.lug_links.len())
                .ok()?;
            d.push(mesh.rim_nodes.len() as f64);
            d.extend(mesh.rim_nodes.iter().map(|&n| n as f64));
            for (n, tri) in &mesh.lug_links {
                d.push(*n as f64);
                d.extend(tri.iter().map(|&t| t as f64));
            }
            Some(())
        }))
    })
    .unwrap_or(0)
}

/// `ComputeMassProperties`: mass, COM, inertia (row-major), then the node masses.
#[no_mangle]
pub extern "C" fn tire_fea_mass(compiled_quirks: bool) -> usize {
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        let mp = analysis::mass_properties(mesh, compiled_quirks).ok()?;
        Some(write(|d| {
            d.try_reserve_exact(13 + mp.node_masses.len()).ok()?;
            d.extend([mp.mass, mp.com.x, mp.com.y, mp.com.z]);
            d.extend(mp.inertia.iter().flatten());
            d.extend(&mp.node_masses);
            Some(())
        }))
    })
    .unwrap_or(0)
}

/// Generalised pressure load of the mesh in its reference state, node by node.
#[no_mangle]
pub extern "C" fn tire_fea_pressure(pressure: f64) -> usize {
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        let q = analysis::pressure_forces(mesh, &mesh.nodes, pressure).ok()?;
        Some(write(|d| {
            d.try_reserve_exact(q.len()).ok()?;
            d.extend(q);
            Some(())
        }))
    })
    .unwrap_or(0)
}

/// Bytes of the state buffer of `tire_fea_internal`: `NODE_STRIDE` values per node
/// as `tire_fea_nodes` writes them. Returns null without a mesh.
#[no_mangle]
pub extern "C" fn tire_fea_state(len: usize) -> *mut f64 {
    let expected = MESH.with_borrow(|m| m.as_ref().map(|m| m.nodes.len() * NODE_STRIDE));
    if expected != Some(len) {
        return std::ptr::null_mut();
    }
    DATA.with_borrow_mut(|values| {
        values.clear();
        if values.try_reserve_exact(len).is_err() {
            return std::ptr::null_mut();
        }
        values.resize(len, 0.);
        values.as_mut_ptr()
    })
}

/// Internal forces of the shells for the state in the buffer of
/// `tire_fea_state` (the kind column must match the mesh).
#[no_mangle]
pub extern "C" fn tire_fea_internal(compiled_quirks: bool) -> usize {
    let state = DATA.with_borrow(|values| {
        MESH.with_borrow(|mesh| {
            let mesh = mesh.as_ref()?;
            if values.len() != NODE_STRIDE * mesh.nodes.len() {
                return None;
            }
            let mut state: Vec<TireNode> = mesh.nodes.clone();
            let (chunks, _) = values.as_chunks::<NODE_STRIDE>();
            for (n, v) in state.iter_mut().zip(chunks) {
                if v[0] != kind_code(n.kind) {
                    return None;
                }
                let at = |k: usize| Vec3::new(v[k], v[k + 1], v[k + 2]);
                n.position = at(1);
                n.slope = at(4);
                n.curvature = at(7);
                n.rotation = Quat::new(v[10], v[11], v[12], v[13]);
                n.velocity = at(14);
                n.slope_velocity = at(17);
                n.curvature_velocity = at(20);
                n.angular_velocity = at(23);
            }
            Some(state)
        })
    });
    let Some(state) = state else {
        return 0;
    };
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        let f = analysis::internal_forces(mesh, &state, compiled_quirks).ok()?;
        Some(write(|d| {
            d.try_reserve_exact(f.len()).ok()?;
            d.extend(f);
            Some(())
        }))
    })
    .unwrap_or(0)
}

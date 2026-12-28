//! Deformable FEA tires (`ANCFTire`, `ReissnerTire`, the toroidal tires and
//! the HMMWV tire classes): one specification and one mesh per instance.
//! A JSON file is read from the text input; results go to the output buffer.
use super::geometry::{DATA, INPUT};
use crate::math::{Quat, Vec3};
use crate::tire_fea::{
    analysis,
    links::{
        self, ContactSettings, ContactSurface, ContactSurfaceType, RimConnection, TireOptions,
    },
    NodeKind, Region, TireMesh, TireNode, TireSpec, WheelFrame,
};
use std::cell::RefCell;

thread_local! {
    static SPEC: RefCell<Option<TireSpec>> = const { RefCell::new(None) };
    static MESH: RefCell<Option<TireMesh>> = const { RefCell::new(None) };
    static RIM: RefCell<Vec<RimConnection>> = const { RefCell::new(Vec::new()) };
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
/// divisions across the width, template (0 ANCFTire, 1 ReissnerTire), added mass, added inertia xyz`.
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
                f64::from(u8::from(s.template_name() == "ReissnerTire")),
                s.added_mass(),
            ]);
            let inertia = s.added_inertia();
            d.extend([inertia.x, inertia.y, inertia.z]);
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

/// Return the same fourteen coefficients as contact_material_default(SMC).
#[no_mangle]
pub extern "C" fn tire_fea_contact_material() -> usize {
    use crate::physics::contact_material::ContactMaterial;
    write(|out| {
        let m = SPEC.with_borrow(|s| s.as_ref()?.contact_material())?;
        let values = super::contact_material::material_values(&ContactMaterial::Smc(m));
        out.extend(values.into_iter().map(f64::from));
        Some(())
    })
}

/// Read the SMC fields from mesh_values. A successful edit invalidates the mesh.
#[no_mangle]
pub extern "C" fn tire_fea_set_contact_material() -> bool {
    let m = DATA.with_borrow(|v| super::contact_material::smc(v));
    m.is_some_and(|m| with_spec(|s| s.set_contact_material(m)))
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
    RIM.take();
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
    tire_mass(None, compiled_quirks)
}

/// Tire-local COM and centroidal inertia for the spindle frame and signed
/// wheel offset in DATA. Output layout as in `tire_fea_mass`.
#[no_mangle]
pub extern "C" fn tire_fea_wheel_mass(compiled_quirks: bool) -> usize {
    let input = DATA.take();
    let Some((frame, [offset])) = wheel_frame(&input) else {
        return 0;
    };
    tire_mass(Some((frame, *offset)), compiled_quirks)
}

fn tire_mass(wheel: Option<(WheelFrame, f64)>, compiled_quirks: bool) -> usize {
    MESH.with_borrow(|mesh| {
        let mesh = mesh.as_ref()?;
        let mp = match wheel {
            Some((frame, offset)) => {
                analysis::wheel_mass_properties(mesh, &frame, offset, compiled_quirks)
            }
            None => analysis::mass_properties(mesh, compiled_quirks),
        }
        .ok()?;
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

fn node_states(mesh: &TireMesh, values: &[f64]) -> Option<Vec<TireNode>> {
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
}

/// Internal forces of the shells for the state in the buffer of
/// `tire_fea_state` (the kind column must match the mesh).
#[no_mangle]
pub extern "C" fn tire_fea_internal(compiled_quirks: bool) -> usize {
    let state = DATA.with_borrow(|v| MESH.with_borrow(|m| node_states(m.as_ref()?, v)));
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

/// `TireSpec::assemble` with the values of
/// DATA: position, rotation wxyz, velocity, angular velocity,
/// the wheel offset (m), the pressure (Pa, a negative value disables it), the
/// contact surface (0 none, 1 node cloud, 2 triangles), its size (m), its
/// family and the rim switch. Replaces the mesh and the connections. DATA
/// receives the pressure (-1 disabled), the triangle count, the connection
/// count, then per triangle three nodes and per connection the node, the
/// point, the rotation wxyz and the fixed flag. Returns the count, 0 when
/// refused (the previous mesh is kept).
#[no_mangle]
pub extern "C" fn tire_fea_assemble(compiled_quirks: bool) -> usize {
    let input = DATA.take();
    let Some((frame, rest)) = wheel_frame(&input) else {
        return 0;
    };
    let &[offset, pressure, surface, size, family, rim] = rest else {
        return 0;
    };
    let surface = match surface {
        0. => None,
        1. => Some(ContactSurfaceType::NodeCloud),
        2. => Some(ContactSurfaceType::TriangleMesh),
        _ => return 0,
    };
    if !(0. ..=15.).contains(&family) || family.fract() != 0. {
        return 0;
    }
    let options = TireOptions {
        pressure: (pressure >= 0.).then_some(pressure),
        contact: surface.map(|surface| ContactSettings {
            surface,
            size,
            family: family as u8,
        }),
        rim: rim != 0.,
    };
    let built = SPEC.with_borrow(|s| {
        s.as_ref()?
            .assemble(&frame, offset, &options, compiled_quirks)
            .ok()
    });
    let Some(tire) = built else {
        return 0;
    };
    let faces = match &tire.contact {
        Some(ContactSurface::Faces(faces, _)) => faces.as_slice(),
        _ => &[],
    };
    let mut out = vec![
        tire.pressure.unwrap_or(-1.),
        faces.len() as f64,
        tire.rim.len() as f64,
    ];
    out.extend(faces.iter().flatten().map(|&n| n as f64));
    for c in &tire.rim {
        let (p, q) = (c.point, c.rotation);
        out.extend([c.node as f64, p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
        out.push(f64::from(u8::from(c.fixed)));
    }
    MESH.set(Some(tire.mesh));
    RIM.set(tire.rim);
    let size = out.len();
    DATA.set(out);
    size
}

fn wheel_frame(d: &[f64]) -> Option<(WheelFrame, &[f64])> {
    let (f, rest) = d.split_at_checked(13)?;
    let v = |i: usize| Vec3::new(f[i], f[i + 1], f[i + 2]);
    let frame = WheelFrame {
        position: v(0),
        rotation: Quat::new(f[3], f[4], f[5], f[6]),
        velocity: v(7),
        angular_velocity: v(10),
    };
    Some((frame, rest))
}

/// `TireMesh::surface_faces`: three nodes per triangle. Returns the count, 0
/// without a mesh.
#[no_mangle]
pub extern "C" fn tire_fea_faces() -> usize {
    MESH.with_borrow(|mesh| {
        mesh.as_ref().map_or(0, |mesh| {
            let faces = mesh.surface_faces();
            DATA.set(faces.iter().flatten().map(|&n| n as f64).collect());
            3 * faces.len()
        })
    })
}

/// `TireMesh::rim_violation` of every connection: DATA holds the wheel frame
/// (13 values) and then either nothing, for the states of the mesh, or the node
/// states as `tire_fea_nodes` writes them. DATA receives six values per
/// connection. Returns the count, or 0.
#[no_mangle]
pub extern "C" fn tire_fea_rim_violations() -> usize {
    let input = DATA.take();
    let Some((frame, states)) = wheel_frame(&input) else {
        return 0;
    };
    let out = MESH.with_borrow(|mesh| {
        let mut mesh = mesh.clone()?;
        if !states.is_empty() {
            mesh.nodes = node_states(&mesh, states)?;
        }
        RIM.with_borrow(|rim| {
            let violation = |c| mesh.rim_violation(c, &frame);
            rim.iter().map(violation).collect::<Option<Vec<_>>>()
        })
    });
    put_vectors(out.unwrap_or_default().into_iter().flatten())
}

/// `links::rim_force` for the wheel frame, the offset and six reaction values
/// per connection in DATA: point, force and moment. Returns 9, or 0.
#[no_mangle]
pub extern "C" fn tire_fea_rim_force() -> usize {
    let input = DATA.take();
    let Some((frame, [offset, rest @ ..])) = wheel_frame(&input) else {
        return 0;
    };
    let (rows, []) = rest.as_chunks::<6>() else {
        return 0;
    };
    let reactions: Vec<_> = rows
        .iter()
        .map(|r| [Vec3::new(r[0], r[1], r[2]), Vec3::new(r[3], r[4], r[5])])
        .collect();
    match RIM.with_borrow(|rim| links::rim_force(rim, &reactions, &frame, *offset)) {
        Some(f) => put_vectors([f.point, f.force, f.moment].into_iter()),
        None => 0,
    }
}

fn put_vectors(values: impl Iterator<Item = Vec3>) -> usize {
    let out: Vec<f64> = values.flat_map(|v| [v.x, v.y, v.z]).collect();
    let size = out.len();
    DATA.set(out);
    size
}

/// The ten display settings of visual_fea_add followed by shell resolution and wireframe.
#[no_mangle]
pub extern "C" fn tire_fea_request_shape() -> i32 {
    use crate::assets::record::FeaShape;
    let shape = DATA.with_borrow(|v| {
        if v.len() != 12
            || v[10].fract() != 0.
            || !(2. ..=i32::MAX as f64).contains(&v[10])
            || !matches!(v[11], 0. | 1.)
        {
            return None;
        }
        let s = super::display::fea_settings(v)?;
        Some(FeaShape {
            data: s.data,
            colormap: s.colormap,
            mesh_color: s.color,
            range: s.range,
            smooth_faces: s.smooth,
            shrink_elements: s.shrink.is_some(),
            shrink_factor: s.shrink.unwrap_or(0.9),
            undeformed_reference: s.undeformed,
            shell_resolution: v[10] as i32,
            wireframe: v[11] != 0.,
            ..Default::default()
        })
    });
    SPEC.with_borrow_mut(|spec| spec.as_mut()?.add_visual_shape_fea(shape?.into()))
        .map_or(-1, |i| i as i32)
}

#[no_mangle]
pub extern "C" fn tire_fea_attach_shapes(enabled: bool) -> i32 {
    SPEC.with_borrow(|spec| {
        MESH.with_borrow_mut(|mesh| {
            spec.as_ref()?
                .add_visualization_assets(mesh.as_mut()?, enabled)
        })
    })
    .map_or(-1, |n| n as i32)
}

#[no_mangle]
pub extern "C" fn tire_fea_clear_shapes() {
    MESH.with_borrow_mut(|mesh| {
        if let Some(mesh) = mesh {
            mesh.remove_visualization_assets();
        }
    });
}

#[no_mangle]
pub extern "C" fn tire_fea_shapes() -> usize {
    write(|out| {
        MESH.with_borrow(|mesh| {
            for shape in &mesh.as_ref()?.visual_shapes {
                out.extend(super::assets::fea_values(shape.settings()));
                out.extend([
                    f64::from(shape.shell_resolution),
                    f64::from(shape.wireframe),
                ]);
            }
            Some(())
        })
    })
}

/// SolidFEATire. INPUT is JSON, a zero byte and the Abaqus text. DATA gives the
/// moving frame, pressure (negative disables, zero selects default), contact kind
/// (0 none, 1 cloud, 2 triangles), cloud radius and rim switch. Return the size
/// of the geometry, node sets and connection records in DATA or zero.
#[no_mangle]
pub extern "C" fn solid_tire_build(compiled_quirks: bool) -> usize {
    use crate::{
        ancf_core::Link,
        fea::contact::{mesh_surface::MeshFace, surface::SurfaceKind},
        physics::contact_material::ContactMethod,
        tire_fea::{solid::SolidTireSpec, solid_loads},
    };
    let input = DATA.take();
    let Some((frame, &[pressure, surface, radius, rim])) = wheel_frame(&input) else {
        return 0;
    };
    if !pressure.is_finite() || !radius.is_finite() || radius < 0. || !matches!(rim, 0. | 1.) {
        return 0;
    }
    let built = INPUT.with_borrow(|bytes| {
        let (json, inp) = std::str::from_utf8(bytes).ok()?.split_once('\0')?;
        let spec = SolidTireSpec::from_json(json).ok()?;
        let tire = spec.build_with(&frame, inp, compiled_quirks).ok()?;
        Some((spec, tire))
    });
    let Some((spec, tire)) = built else {
        return 0;
    };
    write(|out| {
        let mut mesh = tire.mesh;
        let pressure = if pressure == 0. {
            spec.default_pressure
        } else {
            pressure
        };
        if pressure >= 0. {
            mesh = solid_loads::pressure_loads(mesh, &tire.internal, pressure, compiled_quirks)
                .ok()?;
        }
        let material = spec.contact.create_material(ContactMethod::Smc)?;
        let contact = match surface {
            0. => None,
            1. | 2. => {
                let kind = if surface == 1. {
                    SurfaceKind::NodeCloud
                } else {
                    SurfaceKind::Mesh
                };
                Some(
                    solid_loads::contact_surface(&mesh, kind, radius, material, compiled_quirks)
                        .ok()?,
                )
            }
            _ => return None,
        };
        let faces = mesh.mesh_surface(0).unwrap_or_default();
        let proxies = contact.as_ref().map_or(&[][..], |s| s.proxies());
        let m = spec.contact;
        out.extend([
            spec.tire_radius,
            spec.rim_radius,
            spec.width,
            spec.default_pressure,
            pressure,
            spec.young,
            spec.poisson,
            spec.damping,
            spec.density,
        ]);
        out.extend([m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt].map(f64::from));
        out.extend(
            [
                mesh.node_count(),
                mesh.element_count(),
                tire.internal.len(),
                tire.connected.len(),
                faces.len(),
                proxies.len(),
            ]
            .map(|x| x as f64),
        );
        for i in 0..mesh.node_count() {
            let (x, v) = mesh.node(i)?;
            out.extend_from_slice(x);
            out.extend_from_slice(v);
        }
        for i in 0..mesh.element_count() {
            out.extend(mesh.element(i)?.0.iter().map(|&id| id as f64));
        }
        out.extend(
            tire.internal
                .iter()
                .chain(&tire.connected)
                .map(|&id| id as f64),
        );
        for face in faces {
            let MeshFace::Tetrahedron { element, face } = *face else {
                return None;
            };
            out.extend([element as f64, face as f64]);
        }
        for proxy in proxies {
            out.extend(
                proxy.nodes[..if surface == 1. { 1 } else { 3 }]
                    .iter()
                    .map(|&id| id as f64),
            );
        }
        if rim == 1. {
            let xyz = |p: Vec3| [p.x, p.y, p.z];
            let q = frame.rotation;
            let spindle = mesh
                .add_rotation_node(
                    xyz(frame.position),
                    [q.w, q.x, q.y, q.z],
                    xyz(frame.velocity),
                    xyz(q.conjugate().rotate(frame.angular_velocity)),
                    true,
                )
                .ok()?;
            mesh = solid_loads::rim_connections(mesh, spindle, &tire.connected).ok()?;
            for i in 0..tire.connected.len() {
                let Link::NodeFrame { node, position, .. } = mesh.link(i)? else {
                    return None;
                };
                out.push(*node as f64);
                out.extend_from_slice(position);
            }
        }
        Some(())
    })
}

//! Bodies and faces of STEP shapes and bodies of extruded profiles (`crate::step`).
use super::geometry::{read_surface, surface_data, surface_data_with_normals, DATA, INPUT};
use super::mesh_io::text;
use crate::composite::MassProperties;
use crate::geometry::CollisionMesh;
use crate::line_path::{Element, LinePath, Piece};
use crate::math::{Frame, Quat, Vec3};
use crate::step::{self, FaceMeshes, Profile, ProfileBody, ProfileError, StepBody, Triangulate};
use crate::surface::TriangleMesh;
use std::cell::RefCell;

thread_local! {
    static BODY: RefCell<Option<StepBody>> = const { RefCell::new(None) };
    static FACES: RefCell<Option<FaceMeshes>> = const { RefCell::new(None) };
    static PROFILES: RefCell<ProfileBody> = RefCell::new(ProfileBody::new(false));
    static ERROR: RefCell<Option<ProfileError>> = const { RefCell::new(None) };
}

fn write_properties(out: &mut Vec<f64>, p: &MassProperties) {
    out.extend([p.mass, p.com.x, p.com.y, p.com.z]);
    out.extend_from_slice(p.inertia.as_flattened());
}

fn write_frame(out: &mut Vec<f64>, f: &Frame) {
    let (p, q) = (f.position, f.rotation);
    out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
}

/// The index of root shape `num`, counted from 1, of the STEP text in INPUT; -1 when there is none, -2 for malformed text.
#[no_mangle]
pub extern "C" fn step_root(num: usize) -> i32 {
    let shapes = INPUT.with_borrow(|bytes| step::parse_tree(std::str::from_utf8(bytes).ok()?));
    shapes.map_or(-2, |s| step::root(&s, num).map_or(-1, |i| i as i32))
}

/// Build the body of a shape of the STEP text in INPUT: the shape at the index `shape`, or with `named` the shape with the
/// name in the first `shape` bytes. DATA is the mass, center (3), inertia (9), reference frame (7) and two flags for the
/// visual and collision mesh, or the single number 0 when no shape has the name. Zero for input that is refused.
#[no_mangle]
pub extern "C" fn step_body(
    named: bool,
    shape: usize,
    density: f64,
    visual: bool,
    deflection: f64,
    relative: bool,
    angular: f64,
    collide: bool,
    compiled_quirks: bool,
) -> usize {
    let Some(settings) = Triangulate::new(deflection, relative, angular) else {
        return 0;
    };
    let settings = visual.then_some(&settings);
    let found = INPUT.with_borrow(|bytes| {
        let (name, text) = bytes.split_at_checked(if named { shape } else { 0 })?;
        let (name, text) = (
            std::str::from_utf8(name).ok()?,
            std::str::from_utf8(text).ok()?,
        );
        match named {
            true => StepBody::named(text, name, density, settings, collide, compiled_quirks),
            false => {
                StepBody::new(text, shape, density, settings, collide, compiled_quirks).map(Some)
            }
        }
    });
    let Some(found) = found else {
        return 0;
    };
    DATA.with_borrow_mut(|out| {
        out.clear();
        match &found {
            None => out.push(0.),
            Some(body) => {
                write_properties(out, &body.properties);
                write_frame(out, &body.reference);
                out.extend(
                    [&body.visual, &body.collision].map(|m| f64::from(u8::from(m.is_some()))),
                );
            }
        }
        BODY.set(found);
        out.len()
    })
}

/// The visual (0) or collision (1) mesh of the last [step_body] in the layout of `parse_obj`, or 0.
#[no_mangle]
pub extern "C" fn step_body_mesh(kind: usize) -> usize {
    BODY.with_borrow(|body| {
        let body = body.as_ref()?;
        let mesh = [&body.visual, &body.collision].into_iter().nth(kind)?;
        mesh.as_ref().map(surface_data)
    })
    .unwrap_or(0)
}

/// Mesh each face of the shape at `index` of the STEP text in INPUT, in the world with `world`. The number of faces, or 0.
#[no_mangle]
pub extern "C" fn step_faces(
    index: usize,
    deflection: f64,
    relative: bool,
    angular: f64,
    world: bool,
) -> usize {
    let faces = INPUT.with_borrow(|bytes| {
        let settings = Triangulate::new(deflection, relative, angular)?;
        let text = std::str::from_utf8(bytes).ok()?;
        let faces = step::tessellate_faces(text, index, &settings)?;
        if world {
            return faces.placed(step::parse_tree(text)?.get(index)?.frame);
        }
        Some(faces)
    });
    let Some(faces) = faces else { return 0 };
    let count = faces.len();
    FACES.set(Some(faces));
    count
}

/// The mesh of one face of the last [step_faces] in the layout of `parse_obj`, or 0.
#[no_mangle]
pub extern "C" fn step_face(face: usize, compiled_quirks: bool) -> usize {
    FACES
        .with_borrow(|faces| {
            let face = faces.as_ref()?.face(face, compiled_quirks)?;
            let mesh = TriangleMesh::new(face.vertices, face.triangles).ok()?;
            Some(surface_data_with_normals(&mesh, &face.normals))
        })
        .unwrap_or(0)
}

/// The OBJ text of the last [step_faces] in INPUT: its length, or 0.
#[no_mangle]
pub extern "C" fn step_wavefront(compiled_quirks: bool) -> i32 {
    FACES
        .with_borrow(|faces| faces.as_ref()?.wavefront(compiled_quirks))
        .map_or(0, text)
}

/// Start a body without profiles.
#[no_mangle]
pub extern "C" fn profile_body_new(compiled_quirks: bool) {
    PROFILES.set(ProfileBody::new(compiled_quirks));
    ERROR.set(None);
}

fn read_profile(data: &[f64]) -> Option<Profile> {
    let (&[wires, holes, thickness, density, visual, deflection, relative, angular, collide], rest) =
        data.split_first_chunk::<9>()?;
    let flag = |x: f64| (x == 0. || x == 1.).then_some(x == 1.);
    let count = |x: f64| (x.fract() == 0. && (0. ..=100_000.).contains(&x)).then_some(x as usize);
    let settings = Triangulate::new(deflection, flag(relative)?, angular)?;
    let (wires, holes) = (count(wires)?, count(holes)?);
    let (lengths, mut data) = rest.split_at_checked(wires + holes)?;
    let mut paths = Vec::new();
    for &n in lengths {
        let n = count(n)?;
        if n > data.len() / 13 {
            return None;
        }
        let pieces = (0..n).map(|_| super::line_path::element(&mut data));
        paths.push(LinePath::from_elements(
            pieces.collect::<Option<_>>()?,
            false,
        )?);
    }
    let holes = paths.split_off(wires);
    data.is_empty().then_some(Profile {
        wires: paths,
        holes,
        thickness,
        density,
        triangulate: flag(visual)?.then_some(settings),
        collide: flag(collide)?,
    })
}

/// Add the profile in DATA, or with `i` >= 0 replace profile `i`. DATA is the number of outer paths and holes, thickness,
/// density, visual flag, deflection, relative flag, angular deflection, collision flag, the number of pieces of each path
/// and the pieces as for `line_path_new`. 1, or 0 with the reason in [profile_body_error] and the body unchanged.
#[no_mangle]
pub extern "C" fn profile_body_set(i: i32) -> i32 {
    let result = DATA
        .with_borrow(|data| read_profile(data))
        .ok_or(ProfileError::Invalid)
        .and_then(|profile| {
            PROFILES.with_borrow_mut(|body| match usize::try_from(i) {
                Ok(i) => body.replace_profile(i, profile),
                Err(_) => body.add_profile(profile),
            })
        });
    ERROR.set(result.err());
    result.is_ok().into()
}

/// The message of the last refused profile in INPUT: its length, or 0.
#[no_mangle]
pub extern "C" fn profile_body_error() -> i32 {
    ERROR.take().map_or(0, |e| text(e.to_string()))
}

#[no_mangle]
pub extern "C" fn profile_body_clear() {
    PROFILES.with_borrow_mut(ProfileBody::clear_profiles);
}

/// The number of profiles, visual meshes and collision shapes and the collision flag, then with a profile the mass, center
/// (3) and inertia (9).
#[no_mangle]
pub extern "C" fn profile_body_info() -> usize {
    PROFILES.with_borrow(|body| {
        DATA.with_borrow_mut(|out| {
            out.clear();
            let counts = [
                body.profiles().len(),
                body.visuals().len(),
                body.collisions().len(),
            ];
            out.extend(counts.map(|n| n as f64));
            out.push(u8::from(body.is_collision_enabled()).into());
            if let Some(p) = body.properties() {
                write_properties(out, p);
            }
            out.len()
        })
    })
}

/// Visual mesh `k` in the layout of `parse_obj`, or 0.
#[no_mangle]
pub extern "C" fn profile_body_mesh(k: usize) -> usize {
    PROFILES.with_borrow(|body| body.visuals().get(k).map_or(0, |m| surface_data(m)))
}

/// Collision shape `k`: the sweep radius, the position (3) and the pieces of the path, 13 numbers each; or 0.
#[no_mangle]
pub extern "C" fn profile_body_path(k: usize) -> usize {
    PROFILES.with_borrow(|body| {
        let shapes = body.collisions();
        let Some(shape) = shapes.get(k) else {
            return 0;
        };
        DATA.with_borrow_mut(|out| {
            out.clear();
            let p = shape.frame.position;
            out.extend([shape.sweep_radius, p.x, p.y, p.z]);
            for (element, duration) in shape.path.elements() {
                match *element {
                    Element::Primitive(Piece::Segment { start: a, end: b }) => {
                        out.extend([0., *duration, a.x, a.y, a.z, b.x, b.y, b.z]);
                        out.extend([0.; 5]);
                    }
                    Element::Primitive(Piece::Arc {
                        origin,
                        radius,
                        angle1,
                        angle2,
                        counterclockwise,
                    }) => {
                        out.extend([1., *duration]);
                        write_frame(out, &origin);
                        out.extend([radius, angle1, angle2, u8::from(counterclockwise).into()]);
                    }
                    Element::Spline(_) => return 0,
                }
            }
            out.len()
        })
    })
}

/// Add a body to the system from DATA: the mass, center (3), inertia (9), reference frame (7) and the collision mesh of `nv`
/// vertices and `nt` triangles, none with both 0. The body index, or -1.
#[no_mangle]
pub extern "C" fn add_reference_body(nv: usize, nt: usize, fixed: bool) -> i32 {
    let body = DATA.with_borrow(|data| {
        let (v, mut data) = data.split_first_chunk::<20>()?;
        let inertia: [[f64; 3]; 3] =
            std::array::from_fn(|i| std::array::from_fn(|k| v[4 + 3 * i + k]));
        let symmetric = (0..3).all(|i| (0..i).all(|k| inertia[i][k] == inertia[k][i]));
        let rotation = Quat::from_scalar_vector(v[16], Vec3::new(v[17], v[18], v[19]));
        if !symmetric || !rotation.norm().is_normal() {
            return None;
        }
        let mesh = match (nv, nt) {
            (0, 0) => None,
            _ => Some(read_surface(
                &mut data,
                nv,
                nt,
                CollisionMesh::MAX_ELEMENTS,
            )?),
        };
        let properties = MassProperties {
            mass: v[0],
            com: Vec3::new(v[1], v[2], v[3]),
            inertia,
        };
        let reference = Frame::new(Vec3::new(v[13], v[14], v[15]), rotation.normalized());
        let body = step::reference_body(&properties, reference, mesh.as_ref())?;
        data.is_empty().then_some(body)
    });
    body.map_or(-1, |mut body| {
        body.fixed = fixed;
        super::WORLD.with_borrow_mut(|w| w.add_body(body) as i32)
    })
}

//! ChParserURDF for JavaScript: the parsers of the robots of one world, numbered from 0. Text goes both ways through the
//! INPUT buffer and numbers through DATA. A function that can refuse returns the length of its text or 0, or the negative
//! length of the error text.
use super::{error, pose as push_pose, DATA, INPUT};
use crate::{
    collision::{model::CollisionShapeInstance, CollisionModel, CollisionShape},
    json::Value,
    loads::Modulation,
    math::{Frame, Quat, Vec3},
    physics::{
        contact_material::{ContactMaterial, ContactMaterialData},
        System,
    },
    surface::TriangleMesh,
    urdf::{
        ActuationType, MeshCollisionType, Model, Parser, PopulatedBody, Population, Shape,
        XmlContent, XmlDocument, XmlElement, MAX_MESH_BYTES,
    },
    utils::body_geometry::BodyGeometry,
    wasm::{collision_model::write_model, collision_shape::write_state, WORLD},
};
use std::{cell::RefCell, fmt::Write};

/// Largest number of parsers in one instance.
const MAX_PARSERS: usize = 16;
/// Largest size in bytes of the URDF texts of all of them.
const MAX_TEXT: usize = 8 * 1024 * 1024;
/// Largest number of links of all of them. A link takes about 5 KiB for its model, body, joint and motor.
const MAX_LINKS: usize = 1_000;

struct Slot {
    parser: Parser,
    /// Number of the world that the parser has populated.
    world: u64,
    custom: Option<Custom>,
}

/// A custom processing that is under way.
struct Custom {
    document: XmlDocument,
    /// Places of the elements to process in the content of the root.
    found: Vec<usize>,
    /// What is left of `XmlDocument::room` for the next changes.
    room: [usize; 2],
}

thread_local! {
    static PARSERS: RefCell<Vec<Slot>> = const { RefCell::new(Vec::new()) };
}

type Result<T> = std::result::Result<T, String>;

fn slot<T>(id: usize, run: impl FnOnce(&mut Slot) -> Result<T>) -> Result<T> {
    PARSERS.with_borrow_mut(|slots| run(slots.get_mut(id).ok_or("missing parser")?))
}

fn with<T>(id: usize, run: impl FnOnce(&mut Parser) -> Result<T>) -> Result<T> {
    slot(id, |slot| run(&mut slot.parser))
}

/// Run on a parser whose system is still the world of this instance.
fn built<T>(id: usize, run: impl FnOnce(&Parser, &mut System) -> Result<T>) -> Result<T> {
    slot(id, |slot| {
        if slot.parser.population().is_none() {
            return Err("the system is not populated".into());
        }
        if slot.world != crate::wasm::world_source() {
            return Err("the system of the parser has been replaced".into());
        }
        WORLD.with_borrow_mut(|world| run(&slot.parser, world))
    })
}

fn input<T>(read: impl FnOnce(&str) -> Result<T>) -> Result<T> {
    INPUT.with_borrow(|bytes| read(std::str::from_utf8(bytes).map_err(|_| "invalid UTF-8")?))
}

fn text(result: Result<String>) -> i32 {
    match result {
        Ok(text) => {
            let size = text.len();
            INPUT.with(|slot| slot.replace(text.into_bytes()));
            i32::try_from(size).unwrap_or(0)
        }
        Err(e) => error(e),
    }
}

fn done(result: Result<()>) -> i32 {
    result.map_or_else(error, |()| 0)
}

fn quote(out: &mut String, text: &str) {
    Value::Str(text.to_owned()).write(out);
}

/// A JSON array; the exponent form keeps a huge number short.
fn numbers(out: &mut String, values: impl IntoIterator<Item = f64>) {
    out.push('[');
    for (i, v) in values.into_iter().enumerate() {
        let comma = if i == 0 { "" } else { "," };
        let _ = write!(out, "{comma}{v:e}");
    }
    out.push(']');
}

fn pose(f: Frame) -> [f64; 7] {
    let (p, q) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z]
}

fn list<T>(out: &mut String, items: impl IntoIterator<Item = T>, f: impl Fn(&mut String, T)) {
    out.push('[');
    for (i, item) in items.into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        f(out, item);
    }
    out.push(']');
}

fn optional(out: &mut String, value: Option<f64>) {
    match value {
        Some(v) => {
            let _ = write!(out, "{v:e}");
        }
        None => out.push_str("null"),
    }
}

/// `[kind, pose, dimensions, file]`.
fn shape(out: &mut String, origin: Frame, shape: &Shape) {
    let (kind, dims, file) = match shape {
        Shape::Sphere { radius } => (0, vec![*radius], ""),
        Shape::Box { size } => (1, vec![size.x, size.y, size.z], ""),
        Shape::Cylinder { radius, length } => (2, vec![*radius, *length], ""),
        Shape::Mesh {
            filename, scale, ..
        } => (3, vec![scale.x, scale.y, scale.z], filename.as_str()),
        Shape::Unsupported => (-1, Vec::new(), ""),
    };
    let _ = write!(out, "[{kind},");
    numbers(out, pose(origin));
    out.push(',');
    numbers(out, dims);
    out.push(',');
    quote(out, file);
    out.push(']');
}

/// GetModelTree as JSON, links and joints in the order of their names; `urdfModelTree` of chrono.mjs names the fields.
fn tree(m: &Model) -> String {
    let mut out = String::from("{\"name\":");
    quote(&mut out, &m.name);
    out.push_str(",\"root\":");
    quote(&mut out, &m.links[m.root].name);
    out.push_str(",\"materials\":");
    list(&mut out, &m.materials, |out, x| {
        out.push('[');
        quote(out, &x.name);
        out.push(',');
        numbers(out, x.color.map(f64::from));
        out.push(',');
        quote(out, &x.texture);
        out.push(']');
    });
    out.push_str(",\"links\":");
    list(&mut out, m.links_by_name(), |out, l| {
        out.push('[');
        quote(out, &l.name);
        out.push(',');
        match l.inertial {
            Some(i) => {
                let entries = i.inertia.into_iter().flatten();
                numbers(
                    out,
                    [i.mass].into_iter().chain(pose(i.origin)).chain(entries),
                );
            }
            None => out.push_str("null"),
        }
        out.push(',');
        list(out, &l.visuals, |out, v| {
            out.push('[');
            shape(out, v.origin, &v.shape);
            let _ = write!(out, ",{}]", v.material.map_or(-1, |i| i as i64));
        });
        out.push(',');
        list(out, &l.collisions, |out, c| shape(out, c.origin, &c.shape));
        let _ = write!(out, ",{}]", u8::from(l.is_discarded()));
    });
    out.push_str(",\"joints\":");
    list(&mut out, m.joints_by_name(), |out, j| {
        out.push('[');
        for text in [&j.name, j.kind.name(), &m.links[j.parent].name] {
            quote(out, text);
            out.push(',');
        }
        quote(out, &m.links[j.child].name);
        out.push(',');
        numbers(out, pose(j.origin));
        out.push(',');
        numbers(out, [j.axis.x, j.axis.y, j.axis.z]);
        // A record is an array of its values, an omitted value or record null.
        for record in [
            j.limits
                .map(|l| vec![Some(l.range()[0]), Some(l.range()[1]), l.effort, l.velocity]),
            j.safety.map(|s| {
                let gains = [s.k_position, s.k_velocity];
                let limits = [s.soft_lower_limit, s.soft_upper_limit];
                limits.into_iter().chain(gains).map(Some).collect()
            }),
            j.calibration.map(|c| vec![c.rising, c.falling]),
            j.dynamics
                .map(|d| [d.damping, d.friction].map(|v| v.or(Some(0.))).to_vec()),
        ] {
            out.push(',');
            match record {
                Some(values) => list(out, values, optional),
                None => out.push_str("null"),
            }
        }
        out.push(',');
        match &j.mimic {
            Some(x) => {
                out.push('[');
                quote(out, &x.joint);
                let _ = write!(out, ",{:e},{:e}]", x.multiplier, x.offset);
            }
            None => out.push_str("null"),
        }
        out.push(']');
    });
    out.push('}');
    out
}

/// Add a parser made from INPUT: a file name of `name` bytes, then the URDF text. The text of the result is the model tree
/// as JSON.
#[no_mangle]
pub extern "C" fn urdf_parser_new(name: usize) -> i32 {
    let made = input(|text| {
        let parts = text.split_at_checked(name).ok_or("invalid file name")?;
        let held = PARSERS.with_borrow(|slots| {
            (slots.len() < MAX_PARSERS).then(|| {
                slots.iter().fold([0; 2], |[size, links], s| {
                    let model = s.parser.model();
                    [
                        size + s.parser.xml_string().len(),
                        links + model.links.len(),
                    ]
                })
            })
        });
        let [held, links] = held.ok_or_else(|| format!("more than {MAX_PARSERS} parsers"))?;
        if held + parts.1.len() > MAX_TEXT {
            return Err(format!("the URDF texts exceed {MAX_TEXT} bytes"));
        }
        let parser = Parser::new(parts.0, parts.1)?;
        if links + parser.model().links.len() > MAX_LINKS {
            return Err(format!("the robots have more than {MAX_LINKS} links"));
        }
        Ok(parser)
    });
    text(made.map(|parser| {
        let text = tree(parser.model());
        PARSERS.with_borrow_mut(|slots| {
            slots.push(Slot {
                parser,
                world: 0,
                custom: None,
            });
        });
        text
    }))
}

/// Take back the last parser.
#[no_mangle]
pub extern "C" fn urdf_parser_drop() -> bool {
    PARSERS.with_borrow_mut(|slots| slots.pop().is_some())
}

/// A text of the parser: 0 GetXMLstring, 1 PrintModelBodyTree, 2 PrintModelBodies, 3 PrintModelJoints, 4
/// PrintChronoBodies, 5 PrintChronoJoints.
#[no_mangle]
pub extern "C" fn urdf_parser_print(id: usize, kind: i32) -> i32 {
    text(if kind == 4 || kind == 5 {
        built(id, |p, world| {
            Ok(if kind == 4 {
                p.print_chrono_bodies(world)
            } else {
                p.print_chrono_joints()
            })
        })
    } else {
        with(id, |p| {
            Ok(match kind {
                0 => p.xml_string().to_owned(),
                1 => p.print_model_body_tree(),
                2 => p.print_model_bodies(),
                3 => p.print_model_joints(),
                _ => return Err("unknown text".into()),
            })
        })
    })
}

fn actuation(kind: i32) -> Result<ActuationType> {
    Ok(match kind {
        0 => ActuationType::Position,
        1 => ActuationType::Speed,
        2 => ActuationType::Force,
        _ => return Err("unknown actuation type".into()),
    })
}

fn mesh_type(kind: i32) -> Result<MeshCollisionType> {
    Ok(match kind {
        0 => MeshCollisionType::TriangleMesh,
        1 => MeshCollisionType::ConvexHull,
        2 => MeshCollisionType::NodeCloud,
        _ => return Err("unknown mesh collision type".into()),
    })
}

/// A setting before the build: 0 SetJointActuationType of the joint named in INPUT, 1 SetAllJointsActuationType (`value`
/// 0 position, 1 speed, 2 force), 2 SetBodyMeshCollisionType of the body named in INPUT, 3 SetAllBodiesMeshCollisionType
/// (0 triangle mesh, 1 convex hull, 2 node cloud), 4 EnableCollisionVisualization, 5 the compiled quirks on or off.
#[no_mangle]
pub extern "C" fn urdf_parser_set(id: usize, setting: i32, value: i32) -> i32 {
    done(with(id, |p| match setting {
        0 => input(|name| p.set_joint_actuation_type(name, actuation(value)?)),
        1 => p.set_all_joints_actuation_type(actuation(value)?),
        2 => input(|name| p.set_body_mesh_collision_type(name, mesh_type(value)?)),
        3 => p.set_all_bodies_mesh_collision_type(mesh_type(value)?),
        4 => p.enable_collision_visualization(),
        5 => p.set_compiled_quirks(value != 0),
        _ => Err("unknown setting".into()),
    }))
}

/// SetRootInitPose with the position in m and the quaternion w, x, y, z.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn urdf_parser_root_pose(
    id: usize,
    x: f64,
    y: f64,
    z: f64,
    e0: f64,
    e1: f64,
    e2: f64,
    e3: f64,
) -> i32 {
    let pose = Frame {
        position: Vec3::new(x, y, z),
        rotation: Quat::new(e0, e1, e2, e3),
    };
    done(with(id, |p| p.set_root_init_pose(pose)))
}

/// SetDefaultContactMaterial for `all`, else SetBodyContactMaterial of the body named in INPUT.
#[allow(clippy::too_many_arguments)]
#[no_mangle]
pub extern "C" fn urdf_parser_material(
    id: usize,
    all: bool,
    mu: f32,
    cr: f32,
    young: f32,
    poisson: f32,
    kn: f32,
    gn: f32,
    kt: f32,
    gt: f32,
) -> i32 {
    let data = ContactMaterialData {
        mu,
        cr,
        young,
        poisson,
        kn,
        gn,
        kt,
        gt,
    };
    done(with(id, |p| {
        if all {
            p.set_default_contact_material(data)
        } else {
            input(|name| p.set_body_contact_material(name, data))
        }
    }))
}

/// Give a mesh file: INPUT holds its name of `name` bytes, then its contents.
#[no_mangle]
pub extern "C" fn urdf_parser_mesh(id: usize, name: usize) -> i32 {
    // The parser has its own copy, so INPUT is empty in the build.
    let bytes = INPUT.take();
    let run = || {
        let (name, contents) = bytes.split_at_checked(name).ok_or("invalid file name")?;
        let name = std::str::from_utf8(name).map_err(|_| "invalid UTF-8")?;
        let held: usize = PARSERS.with_borrow(|slots| {
            let other = |(i, slot): (usize, &Slot)| {
                let replaced = if i == id { name } else { "" };
                slot.parser.mesh_bytes(replaced)
            };
            slots.iter().enumerate().map(other).sum()
        });
        if held + contents.len() > MAX_MESH_BYTES {
            return Err(format!("the mesh files exceed {MAX_MESH_BYTES} bytes"));
        }
        with(id, |p| p.add_mesh(name, contents))
    };
    done(run())
}

/// `[id, name, [visual shapes]]` for each body.
fn populated(out: &mut String, model: &Model, bodies: &[PopulatedBody]) {
    list(out, bodies, |out, b| {
        let _ = write!(out, "[{},", b.id);
        quote(out, &model.links[b.link].name);
        out.push(',');
        list(out, &b.visuals, |out, v| {
            out.push('[');
            shape(out, v.frame, &v.shape);
            out.push(',');
            match v.color {
                Some(color) => numbers(out, color.map(f64::from)),
                None => out.push_str("null"),
            }
            out.push(',');
            match &v.texture {
                Some(name) => quote(out, name),
                None => out.push_str("null"),
            }
            out.push(']');
        });
        out.push(']');
    });
}

/// What PopulateSystem has made, as JSON; `populate` of chrono.mjs names the fields.
fn population(model: &Model, made: &Population) -> String {
    let mut out = String::from("{\"bodies\":");
    populated(&mut out, model, &made.bodies);
    out.push_str(",\"merged\":");
    populated(&mut out, model, &made.merged);
    out.push_str(",\"joints\":");
    list(&mut out, &made.joints, |out, j| {
        out.push('[');
        quote(out, &model.joints[j.joint].name);
        let [a, b] = j.bodies;
        let _ = write!(out, ",[{a},{b}],");
        numbers(out, pose(j.frame));
        let kind = j.actuation.map_or(-1, |kind| kind as i32);
        let _ = write!(out, ",{kind},[{},{}]]", j.rows.start, j.rows.end);
    });
    out.push_str(",\"boxes\":");
    list(
        &mut out,
        [made.visualization_box, made.collision_box],
        |out, b| {
            let (lo, hi) = (b.min, b.max);
            numbers(out, [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z]);
        },
    );
    out.push_str(",\"warnings\":");
    list(&mut out, &made.warnings, |out, line| quote(out, line));
    out.push('}');
    out
}

/// PopulateSystem: add the robot to the world of this instance, or with `fresh` to a new world with this gravity in
/// m/s^2 and NSC or SMC contacts with their default values. The world stays as it is when the model is refused. The text
/// is that of `population`.
#[no_mangle]
pub extern "C" fn urdf_parser_populate(
    id: usize,
    fresh: bool,
    smc: bool,
    x: f64,
    y: f64,
    z: f64,
) -> i32 {
    let run = |world: &mut System| {
        PARSERS.with_borrow_mut(|slots| {
            let mut used = [0; 4];
            for made in slots.iter().filter_map(|s| s.parser.population()) {
                for (sum, n) in used.iter_mut().zip(made.used) {
                    *sum += n;
                }
            }
            let slot = slots.get_mut(id).ok_or("missing parser")?;
            slot.parser.populate_after(used, world)?;
            slot.world = crate::wasm::world_source();
            let made = slot.parser.population().ok_or("missing population")?;
            Ok(population(slot.parser.model(), made))
        })
    };
    text(if fresh {
        let gravity = Vec3::new(x, y, z);
        let mut world = System::new(gravity);
        let ready = gravity.is_finite()
            && if smc {
                world.set_smc(Some(Default::default()))
            } else {
                world.set_nsc(Some(Default::default()))
            };
        if ready {
            run(&mut world).inspect(|_| {
                let world = crate::wasm::install_world(world);
                let _ = slot(id, |slot| {
                    slot.world = world;
                    Ok(())
                });
            })
        } else {
            Err("invalid gravity".into())
        }
    } else {
        WORLD.with_borrow_mut(run)
    })
}

/// A query by the name in INPUT: 0 GetRootChBody, 1 GetChBody, both the index of a body in the world, 2 GetChLink, 3
/// GetChMotor, both the place of a joint in the list of `population`. -1 for none.
#[no_mangle]
pub extern "C" fn urdf_parser_find(id: usize, kind: i32) -> i32 {
    let found = built(id, |p, world| {
        input(|name| {
            let made = p.population().ok_or("missing population")?;
            let place = |joint: usize| made.joints.iter().position(|j| j.joint == joint);
            Ok(match kind {
                0 => p.root_body().filter(|&id| world.body(id).is_some()),
                1 => p.body(name, world),
                2 => p.link(name).and_then(|j| place(j.joint)),
                3 => p.motor(name).and_then(|j| place(j.joint)),
                _ => None,
            })
        })
    });
    found.ok().flatten().map_or(-1, |i| i as i32)
}

/// SetMotorFunction of the joint named in INPUT with a law of `Modulation::unpack`.
#[no_mangle]
pub extern "C" fn urdf_parser_motor(id: usize, kind: f64, a: f64, b: f64, c: f64, d: f64) -> i32 {
    done(built(id, |p, world| {
        let law = Modulation::unpack(kind, [a, b, c, d]).ok_or("invalid motor function")?;
        input(|name| p.set_motor_function(name, law, world))
    }))
}

fn material(out: &mut Vec<f64>, m: &ContactMaterialData) {
    out.extend([m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt].map(f64::from));
}

fn shape_material(out: &mut Vec<f64>, shape: &CollisionShape) {
    match shape.material() {
        Some(ContactMaterial::Nsc(m)) => {
            let f = &m.friction;
            out.extend([f.static_friction, f.restitution].map(f64::from));
            out.extend([0.; 6]);
        }
        Some(ContactMaterial::Smc(m)) => {
            let f = &m.friction;
            out.extend([f.static_friction, f.restitution, m.young_modulus].map(f64::from));
            out.extend([m.poisson_ratio, m.kn, m.gn, m.kt, m.gt].map(f64::from));
        }
        None => out.extend([0.; 8]),
    }
}

/// The 19 values of a collision model, then for each shape its frame, the eight values of its material as in
/// ChContactMaterialData (those that an NSC material does not have are 0), and its state after the length.
fn collision(out: &mut Vec<f64>, model: &CollisionModel) {
    let record = |s: &CollisionShapeInstance, out: &mut Vec<f64>| {
        push_pose(out, s.frame);
        shape_material(out, &s.shape);
        let at = out.len();
        out.push(0.);
        write_state(&s.shape, out);
        out[at] = (out.len() - at - 1) as f64;
    };
    write_model(model, out);
    // One allocation: a large model must not grow by doubling.
    let mut one = Vec::new();
    let sizes = model.shape_instances().iter().map(|s| {
        one.clear();
        record(s, &mut one);
        one.len()
    });
    let size = sizes.sum();
    drop(one);
    out.reserve_exact(size);
    for s in model.shape_instances() {
        record(s, out);
    }
}

fn mesh(out: &mut Vec<f64>, mesh: &TriangleMesh) {
    out.extend([mesh.vertices().len(), mesh.faces().len()].map(|n| n as f64));
    out.extend(mesh.vertices().iter().flat_map(|p| [p.x, p.y, p.z]));
    out.extend(mesh.faces().iter().flatten().map(|&i| i as f64));
}

/// The numbers of materials, boxes, cylinders, spheres and meshes, then these records.
fn geometry(out: &mut Vec<f64>, g: &BodyGeometry) {
    let counts = [
        g.materials.len(),
        g.coll_boxes.len(),
        g.coll_cylinders.len(),
        g.coll_spheres.len(),
        g.coll_meshes.len(),
    ];
    out.extend(counts.map(|n| n as f64));
    g.materials.iter().for_each(|m| material(out, m));
    for s in &g.coll_boxes {
        push_pose(out, Frame::new(s.pos, s.rot));
        out.extend([s.dims.x, s.dims.y, s.dims.z]);
    }
    for s in &g.coll_cylinders {
        push_pose(out, Frame::new(s.pos, s.rot));
        out.extend([s.radius, s.length]);
    }
    for s in &g.coll_spheres {
        out.extend([s.pos.x, s.pos.y, s.pos.z, s.radius]);
    }
    for s in &g.coll_meshes {
        out.push(s.radius);
        mesh(out, &s.mesh.mesh);
    }
}

/// The shapes of the body named in INPUT, as numbers in DATA. `kind`: 0 the collision model, 1 GetCollisionGeometry, 2
/// the collision model of `Population::merged`. Returns the length, 0 for a body without them.
#[no_mangle]
pub extern "C" fn urdf_parser_shapes(id: usize, kind: i32) -> usize {
    // The room of the last query serves this one.
    let mut out = DATA.take();
    out.clear();
    let _ = built(id, |p, _| {
        input(|name| {
            let link = p.model().link(name);
            let body = match kind {
                1 => {
                    if let Some(g) = p.collision_geometry(name) {
                        geometry(&mut out, g);
                    }
                    None
                }
                2 => {
                    let merged = p.population().map_or(&[][..], |made| &made.merged);
                    merged.iter().find(|b| Some(b.link) == link)
                }
                _ => p.populated_body(name),
            };
            if let Some(model) = body.and_then(|b| b.collision.as_ref()) {
                collision(&mut out, model);
            }
            Ok(())
        })
    });
    let n = out.len();
    DATA.with(|slot| slot.replace(out));
    n
}

/// Start CustomProcess for the elements named in INPUT and return their number, or the negative length of an error text.
/// One runs at a time: each holds a document that can grow to the largest text.
#[no_mangle]
pub extern "C" fn urdf_parser_custom_begin(id: usize) -> i32 {
    let run = || {
        built(id, |_, _| Ok(()))?;
        if PARSERS.with_borrow(|slots| slots.iter().any(|slot| slot.custom.is_some())) {
            return Err("a custom processing is under way".into());
        }
        // The numbers of an earlier query are read; the document needs their room.
        DATA.with(|slot| slot.take());
        slot(id, |slot| {
            let document = slot.parser.document()?;
            let found = input(|key| {
                let named =
                    |item: &XmlContent| matches!(item, XmlContent::Element(e) if e.name == key);
                let items = document.root.content.iter().enumerate();
                Ok(items
                    .filter(|(_, item)| named(item))
                    .map(|(i, _)| i)
                    .collect::<Vec<_>>())
            })?;
            let n = found.len();
            let room = document.room(&found);
            slot.custom = Some(Custom {
                document,
                found,
                room,
            });
            Ok(n)
        })
    };
    run().map_or_else(error, |n| n as i32)
}

/// Element `i` of `urdf_parser_custom_begin` as the JSON of `XmlElement::to_json`, or with `write` the change of it to
/// the element in INPUT.
#[no_mangle]
pub extern "C" fn urdf_parser_custom_element(id: usize, i: usize, write: bool) -> i32 {
    text(slot(id, |slot| {
        let custom = slot.custom.as_mut().ok_or("no custom processing")?;
        let place = *custom.found.get(i).ok_or("missing element")?;
        let Some(XmlContent::Element(element)) = custom.document.root.content.get_mut(place) else {
            return Err("missing element".into());
        };
        if write {
            let bytes = INPUT.take();
            let text = std::str::from_utf8(&bytes).map_err(|_| "invalid UTF-8")?;
            *element = XmlElement::from_json(text, &mut custom.room)?;
            return Ok(String::new());
        }
        Ok(element.to_json())
    }))
}

/// End the custom processing. With `keep` the result is the text of the changed document.
#[no_mangle]
pub extern "C" fn urdf_parser_custom_end(id: usize, keep: bool) -> i32 {
    text(slot(id, |slot| {
        let Custom { document, .. } = slot.custom.take().ok_or("no custom processing")?;
        if !keep {
            return Ok(String::new());
        }
        document.check()?;
        Ok(document.print())
    }))
}

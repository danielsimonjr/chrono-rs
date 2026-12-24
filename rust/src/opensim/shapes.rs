//! Contact, collision and visualization settings of ChParserOpenSim, the
//! shapes that its `initShapes` stage puts on the bodies, and the text of
//! `Report::Print` and of the console.
//!
//! [Settings] holds the parser options with the C++ defaults. [shapes]
//! gives, for each body, the collision cylinders, collision family,
//! contact material and visual shapes that ChParserOpenSim.cpp:695 builds
//! after the bodies and joints. Lengths are in metres; the contact
//! coefficients are `float` values, as in the C++ members.
use super::Model;
use crate::basis::Basis3;
use crate::cxx_text;
use crate::math::{Frame, Quat, Vec3};
use crate::physics::contact_material::ContactMethod;
use std::collections::BTreeMap;

/// `ChParserOpenSim::VisType`: primitive shapes (a sphere at each center of
/// mass and cylinders along the links), the mesh files of each
/// `VisibleObject`, or no visual shapes (the default).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VisType {
    Primitives,
    Mesh,
    None,
}

/// The options of ChParserOpenSim, with the defaults of its constructor
/// (ChParserOpenSim.cpp:60).
#[derive(Clone, Debug, PartialEq)]
pub struct Settings {
    /// `m_friction`, 0.6.
    pub friction: f32,
    /// `m_restitution`, 0.4.
    pub restitution: f32,
    /// `m_young_modulus` in Pa, 2e5.
    pub young_modulus: f32,
    /// `m_poisson_ratio`, 0.3.
    pub poisson_ratio: f32,
    /// `m_kn`, `m_gn`, `m_kt` and `m_gt`: normal and tangential stiffness
    /// (N/m) and damping (N s/m) of SMC contact, 2e5, 40, 2e5 and 20.
    pub coefficients: [f32; 4],
    /// `m_collide`, false: whether the bodies with mass get collision shapes.
    pub collide: bool,
    /// `m_family_1` and `m_family_2`, 1 and 2.
    pub families: (i32, i32),
    /// `m_visType`, [VisType::None].
    pub vis: VisType,
    /// `m_verbose`, false.
    pub verbose: bool,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            friction: 0.6,
            restitution: 0.4,
            young_modulus: 2e5,
            poisson_ratio: 0.3,
            coefficients: [2e5, 40., 2e5, 20.],
            collide: false,
            families: (1, 2),
            vis: VisType::None,
            verbose: false,
        }
    }
}

impl Settings {
    /// `SetContactFrictionCoefficient`. A negative or non-finite value is
    /// refused and changes nothing.
    pub fn set_contact_friction_coefficient(&mut self, value: f32) -> bool {
        let ok = value.is_finite() && value >= 0.;
        if ok {
            self.friction = value;
        }
        ok
    }

    /// `SetContactRestitutionCoefficient`. A value outside [0, 1] is refused
    /// and changes nothing.
    pub fn set_contact_restitution_coefficient(&mut self, value: f32) -> bool {
        let ok = (0. ..=1.).contains(&value);
        if ok {
            self.restitution = value;
        }
        ok
    }

    /// `SetContactMaterialProperties`: Young modulus (Pa) and Poisson ratio
    /// of SMC contact. A modulus that is not positive and finite or a ratio
    /// outside [0, 0.5) is refused and changes nothing.
    pub fn set_contact_material_properties(
        &mut self,
        young_modulus: f32,
        poisson_ratio: f32,
    ) -> bool {
        let ok =
            young_modulus.is_finite() && young_modulus > 0. && (0. ..0.5).contains(&poisson_ratio);
        if ok {
            self.young_modulus = young_modulus;
            self.poisson_ratio = poisson_ratio;
        }
        ok
    }

    /// `SetContactMaterialCoefficients(kn, gn, kt, gt)`. A negative or
    /// non-finite value is refused and changes nothing.
    pub fn set_contact_material_coefficients(
        &mut self,
        kn: f32,
        gn: f32,
        kt: f32,
        gt: f32,
    ) -> bool {
        let values = [kn, gn, kt, gt];
        let ok = values.iter().all(|v| v.is_finite() && *v >= 0.);
        if ok {
            self.coefficients = values;
        }
        ok
    }

    /// `EnableCollision`.
    pub fn enable_collision(&mut self, value: bool) {
        self.collide = value;
    }

    /// `SetCollisionFamilies`: also enables collision, as in C++. Families
    /// outside 0..=15 or two equal families (the asserts of
    /// ChParserOpenSim.cpp:84) are refused and change nothing.
    pub fn set_collision_families(&mut self, family_1: i32, family_2: i32) -> bool {
        let ok =
            family_1 != family_2 && (0..=15).contains(&family_1) && (0..=15).contains(&family_2);
        if ok {
            self.families = (family_1, family_2);
            self.collide = true;
        }
        ok
    }

    /// `SetVisualizationType`.
    pub fn set_visualization_type(&mut self, vis: VisType) {
        self.vis = vis;
    }

    /// `SetVerbose`: [console] then includes the verbose lines.
    pub fn set_verbose(&mut self, value: bool) {
        self.verbose = value;
    }

    /// The contact material that ChParserOpenSim.cpp:815 shares among the
    /// shapes of one body.
    pub fn material(&self, method: ContactMethod) -> Material {
        Material {
            friction: self.friction,
            restitution: self.restitution,
            smc: (method == ContactMethod::Smc).then_some(SmcMaterial {
                young_modulus: self.young_modulus,
                poisson_ratio: self.poisson_ratio,
                kn: self.coefficients[0],
                gn: self.coefficients[1],
                kt: self.coefficients[2],
                gt: self.coefficients[3],
            }),
        }
    }
}

/// The SMC values of a [Material].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SmcMaterial {
    pub young_modulus: f32,
    pub poisson_ratio: f32,
    pub kn: f32,
    pub gn: f32,
    pub kt: f32,
    pub gt: f32,
}

/// A ChContactMaterialNSC (friction and restitution) or, with `smc`, a
/// ChContactMaterialSMC.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    pub friction: f32,
    pub restitution: f32,
    pub smc: Option<SmcMaterial>,
}

/// A cylinder of radius and height in metres, its axis the Z axis of
/// `frame`, which is relative to the body reference frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    pub radius: f64,
    pub height: f64,
    pub frame: Frame,
}

/// A visual shape of a body, relative to its reference frame.
#[derive(Clone, Debug, PartialEq)]
pub enum VisualShape {
    /// ChVisualShapeModelFile with the file name of the mesh.
    Mesh(String),
    /// ChVisualShapeSphere of radius 0.1 at the center of mass, colored by
    /// the depth of the body in the tree (RGB).
    Sphere {
        radius: f64,
        frame: Frame,
        color: [f32; 3],
    },
    /// ChVisualShapeCylinder along a link, with the color of the sphere.
    Cylinder { cylinder: Cylinder, color: [f32; 3] },
}

/// The shapes of one body.
#[derive(Clone, Debug, PartialEq)]
pub struct BodyShapes {
    /// Collision enabled: [Settings::collide] and a nonzero mass.
    pub collide: bool,
    /// `(family, family_mask_nocollide)` when the body collides and has a
    /// collision cylinder.
    pub family: Option<(i32, i32)>,
    pub collision: Vec<Cylinder>,
    /// The material of the collision shapes.
    pub material: Option<Material>,
    pub visual: Vec<VisualShape>,
}

/// The folder of the mesh files of a document named `filename`: its folder
/// followed by its stem and `/`, as ChParserOpenSim.cpp:114 documents
/// ("opensim/Rajagopal2015.osim" reads "opensim/Rajagopal2015/"). The
/// compiled class joins `parent_path()`, `/`, `stem()` and `/`
/// (ChParserOpenSim.cpp:122), so a name without a folder gives a folder in
/// the root of the file system (`/model/`) and a name in the root `//x/`;
/// `compiled_quirks` gives these names. A name with a NUL, a line break or
/// a repeated separator, or longer than 1024 bytes, is refused.
pub fn data_path(filename: &str, compiled_quirks: bool) -> Option<String> {
    if filename.len() > 1024
        || filename.contains("//")
        || filename.chars().any(|c| matches!(c, '\0' | '\n' | '\r'))
    {
        return None;
    }
    let (parent, file) = match filename.rfind('/') {
        Some(0) => ("/", &filename[1..]),
        Some(i) => (&filename[..i], &filename[i + 1..]),
        None => ("", filename),
    };
    let stem = match file.rfind('.') {
        _ if file == "." || file == ".." => file,
        Some(0) | None => file,
        Some(i) => &file[..i],
    };
    Some(match parent {
        _ if compiled_quirks => format!("{parent}/{stem}/"),
        "" => format!("{stem}/"),
        "/" => format!("/{stem}/"),
        _ => format!("{parent}/{stem}/"),
    })
}

/// `ostream << value` at the default precision 6, with `-0` for negative zero.
pub fn stream(value: f64) -> String {
    if value == 0. && value.is_sign_negative() {
        "-0".into()
    } else {
        cxx_text::stream(value)
    }
}

/// The cylinder that ChParserOpenSim.cpp:742 builds between two points of
/// a body, given in its reference frame: radius 0.02 and half length `hlen`,
/// centred at `pos`, its axis along the segment.
#[derive(Clone, Copy, Debug)]
struct Link {
    hlen: f64,
    pos: Vec3,
    rot: Quat,
}

// SetFromAxisX(axis) then GetQuaternion, times QuatFromAngleY(-pi/2).
fn link(axis: Vec3, hlen: f64, pos: Vec3) -> Option<Link> {
    let half = -std::f64::consts::FRAC_PI_4;
    let y = Quat {
        w: half.cos(),
        x: 0.,
        y: half.sin(),
        z: 0.,
    };
    Some(Link {
        hlen,
        pos,
        rot: Basis3::from_axis_x(axis, None)?.quaternion() * y,
    })
}

#[derive(Clone, Debug, Default)]
struct Info {
    links: Vec<Link>,
    family: i32,
    mask: i32,
    level: i32,
}

/// The shapes of each body of `model`, in body order, as ChParserOpenSim
/// builds them with `settings` and `method` for a document named
/// `filename` (the mesh files are in [data_path] of it). `None` with
/// [VisType::Mesh] for a body whose `meshes` is `None`.
///
/// ChParserOpenSim.cpp:742 documents the cylinder of a link as "halfway
/// between" the joint and the center of mass and computes its half length.
/// By default the shape is centred at that midpoint, in the body reference
/// frame of the shape, and both the collision and the visual cylinder are
/// as long as the segment. With [Model::compiled_quirks] the center is half
/// the difference of the two points, which is the midpoint only for a
/// center of mass at the reference origin, and the collision cylinder is
/// half as long, because `utils::AddCylinderGeometry` takes the half length
/// as the height (ChParserOpenSim.cpp:839, ChUtilsCreators.cpp:139).
/// A colliding body of a joint whose two points coincide, so that it gets no
/// cylinder, keeps the default family; with compiled_quirks the result is
/// `None`, as the C++ crashes there.
pub fn shapes(
    model: &Model,
    settings: &Settings,
    method: ContactMethod,
    filename: &str,
) -> Option<Vec<BodyShapes>> {
    let quirks = model.compiled_quirks;
    let folder = data_path(filename, quirks)?;
    let collides = |i: usize| settings.collide && model.bodies[i].mass != 0.;
    let mut out = Vec::with_capacity(model.bodies.len());
    for b in &model.bodies {
        let mut visual = vec![];
        if settings.vis == VisType::Mesh {
            for m in b.meshes.as_ref()? {
                visual.push(VisualShape::Mesh(format!("{folder}{m}")));
            }
        }
        out.push(BodyShapes {
            collide: settings.collide && b.mass != 0.,
            family: None,
            collision: vec![],
            material: None,
            visual,
        });
    }
    // Keyed by body name, as the std::map of ChParserOpenSim.cpp:693.
    let mut info: BTreeMap<&str, (usize, Info)> = BTreeMap::new();
    let mut max_depth = 0;
    let (f1, f2) = settings.families;
    for j in &model.joints {
        let (p, c) = (j.parent, j.child);
        let (pb, cb) = (&model.bodies[p], &model.bodies[c]);
        info.entry(&pb.name).or_insert((p, Info::default()));
        info.entry(&cb.name).or_insert((c, Info::default()));
        let at = j.frame.position;
        if pb.mass == 0. {
            info.get_mut(pb.name.as_str())?.1.level = 0;
        }
        let level = info[pb.name.as_str()].1.level + 1;
        max_depth = max_depth.max(level);
        info.get_mut(cb.name.as_str())?.1.level = level;
        // ChFrame::TransformPointParentToLocal: the transposed rotation matrix.
        let local = |f: Frame| {
            if quirks {
                super::chrono_rotate(f.rotation.conjugate(), at - f.position)
            } else {
                f.inverse().transform_point(at)
            }
        };
        // Parent: from the center of mass to the joint.
        let (p1, p2) = (pb.mass_center, local(pb.reference));
        if (p2 - p1).norm() > 1e-5 {
            let pos = if quirks {
                (p2 - p1) / 2.
            } else {
                (p1 + p2) / 2.
            };
            let l = link(p1 - p2, (p1 - p2).norm() / 2., pos)?;
            info.get_mut(pb.name.as_str())?.1.links.push(l);
        }
        // Child: from the joint to the center of mass.
        let (p1, p2) = (local(cb.reference), cb.mass_center);
        if (p2 - p1).norm() > 1e-5 {
            let pos = if quirks {
                (p1 - p2) / 2.
            } else {
                (p1 + p2) / 2.
            };
            let l = link(p2 - p1, (p2 - p1).norm() / 2., pos)?;
            info.get_mut(cb.name.as_str())?.1.links.push(l);
        }
        let parent_family = info[pb.name.as_str()].1.family;
        let child = &mut info.get_mut(cb.name.as_str())?.1;
        (child.family, child.mask) = if !collides(p) || parent_family == f2 {
            (f1, f2)
        } else {
            (f2, f1)
        };
    }
    let material = settings.material(method);
    for (i, data) in info.values() {
        let shapes = &mut out[*i];
        if settings.vis == VisType::Primitives {
            let v = data.level as f32 / max_depth as f32;
            let color = [v, 1. - v, 0.];
            shapes.visual.push(VisualShape::Sphere {
                radius: 0.1,
                frame: Frame::new(model.bodies[*i].mass_center, Quat::IDENTITY),
                color,
            });
            for l in &data.links {
                shapes.visual.push(VisualShape::Cylinder {
                    cylinder: Cylinder {
                        radius: 0.02,
                        height: 2. * l.hlen,
                        frame: Frame::new(l.pos, l.rot),
                    },
                    color,
                });
            }
        }
        if shapes.collide && data.links.is_empty() {
            // No shape, so no collision model: ChParserOpenSim.cpp:843 calls
            // SetFamily through the null model of such a body and crashes.
            if quirks {
                return None;
            }
        } else if shapes.collide {
            for l in &data.links {
                shapes.collision.push(Cylinder {
                    radius: 0.02,
                    height: if quirks { l.hlen } else { 2. * l.hlen },
                    frame: Frame::new(l.pos, l.rot),
                });
            }
            shapes.material = Some(material);
            shapes.family = Some((data.family, data.mask));
        }
    }
    Some(out)
}

/// The text of `Report::Print`. The report maps are unordered in C++, so
/// the entry lines of each section are sorted here; the report keeps the
/// first of joints that share a name.
pub fn report(model: &Model) -> String {
    let mut out = String::new();
    let mut section = |title: &str, mut lines: Vec<String>| {
        lines.sort();
        out.push_str(&format!("Parsed {} {title}:\n", lines.len()));
        for l in lines {
            out.push_str(&l);
            out.push('\n');
        }
    };
    section(
        "bodies",
        model
            .bodies
            .iter()
            .map(|b| format!("   name: \"{}\"", b.name))
            .collect(),
    );
    let mut seen = std::collections::BTreeSet::new();
    let joints = model
        .joints
        .iter()
        .filter(|j| seen.insert(j.name.as_str()))
        .map(|j| {
            let standin = if j.standin { "yes" } else { "no" };
            format!(
                "   name: \"{}\", type: \"{}\", standin: {standin}",
                j.name, j.type_name
            )
        })
        .collect();
    section("joints", joints);
    let forces = model
        .actuators
        .iter()
        .map(|a| {
            let kind = match a.load {
                super::ActuatorLoad::Point { .. } => "PointActuator",
                super::ActuatorLoad::Torque { .. } => "TorqueActuator",
            };
            format!("   name: \"{}\", type: \"{kind}\"", a.name)
        })
        .collect();
    section("forces", forces);
    out
}

/// The console text of `Parse` with `settings` (verbose lines only with
/// [Settings::verbose]), the lines of the shape stage included.
pub fn console(model: &Model, settings: &Settings) -> String {
    let mut out = String::new();
    let mut put = |verbose: bool, line: &str| {
        if settings.verbose || !verbose {
            out.push_str(line);
            out.push('\n');
        }
    };
    for (verbose, line) in &model.log {
        put(*verbose, line);
    }
    put(true, "Creating collision and visualization shapes ");
    let (f1, f2) = settings.families;
    let mut family: BTreeMap<&str, i32> = BTreeMap::new();
    for j in &model.joints {
        let (pb, cb) = (&model.bodies[j.parent], &model.bodies[j.child]);
        let pf = *family.entry(&pb.name).or_insert(0);
        family.entry(&cb.name).or_insert(0);
        put(true, &format!("{} family is {pf}", pb.name));
        let collides = settings.collide && pb.mass != 0.;
        let f = if !collides || pf == f2 { f1 } else { f2 };
        family.insert(&cb.name, f);
        put(true, &format!("Setting {} to family {f}", cb.name));
    }
    out
}

/// Bytes of the text that [run_program] returns at most.
pub const MAX_PROGRAM_OUTPUT: usize = 8 << 20;

/// Largest settings program before the `deck` line, in bytes (1 MiB).
pub const MAX_PROGRAM_LENGTH: usize = 1 << 20;

fn g17(v: f64) -> String {
    cxx_text::general(v, 17)
}

fn frame_text(f: Frame) -> String {
    let (p, q) = (f.position, f.rotation);
    [p.x, p.y, p.z, q.w, q.x, q.y, q.z].map(g17).join(",")
}

fn color_text(c: [f32; 3]) -> String {
    c.map(|v| g17(v as f64)).join(",")
}

/// The rows of [shapes] for each body, as the generator prints them.
pub fn shape_rows(shapes: &[BodyShapes]) -> String {
    let mut out = String::new();
    for (i, s) in shapes.iter().enumerate() {
        let (group, mask) = match s.family {
            // ChCollisionModel stores both as a short int.
            Some((f, n)) => ((1i32 << f) as i16, (0x7fff & !(1i32 << n)) as i16),
            None => (1, 0x7fff),
        };
        out.push_str(&format!("body,{i},{},{group},{mask}\n", s.collide as u8));
        for c in &s.collision {
            out.push_str(&format!(
                "collision,{i},{},{},{}\n",
                g17(c.radius),
                g17(c.height),
                frame_text(c.frame)
            ));
        }
        if let Some(m) = s.material {
            out.push_str(&format!(
                "material,{i},{},{}",
                g17(m.friction as f64),
                g17(m.restitution as f64)
            ));
            if let Some(smc) = m.smc {
                for v in [
                    smc.young_modulus,
                    smc.poisson_ratio,
                    smc.kn,
                    smc.gn,
                    smc.kt,
                    smc.gt,
                ] {
                    out.push_str(&format!(",{}", g17(v as f64)));
                }
            }
            out.push('\n');
        }
        for v in &s.visual {
            out.push_str(&match v {
                VisualShape::Mesh(name) => format!("mesh,{i},{name}\n"),
                VisualShape::Sphere {
                    radius,
                    frame,
                    color,
                } => {
                    format!(
                        "sphere,{i},{},{},{}\n",
                        g17(*radius),
                        frame_text(*frame),
                        color_text(*color)
                    )
                }
                VisualShape::Cylinder { cylinder, color } => format!(
                    "cylinder,{i},{},{},{},{}\n",
                    g17(cylinder.radius),
                    g17(cylinder.height),
                    frame_text(cylinder.frame),
                    color_text(*color)
                ),
            });
        }
    }
    out
}

/// Run a settings program on a document: lines `friction,v`,
/// `restitution,v`, `properties,young,poisson`, `coefficients,kn,gn,kt,gt`,
/// `collision,0|1`, `families,a,b`, `visualization,none|primitives|mesh`,
/// `verbose,0|1`, `method,nsc|smc`, `file,name`, `quirks,0|1` (the last
/// one holds for the whole program), then
/// `shapes`, `report` or `console` to print, and a line `deck` followed by
/// the OpenSim document. A refused setter prints `reject,LINE` and changes
/// nothing. Returns the printed text, or an error for a malformed line, a
/// document that does not parse, a program longer than
/// [MAX_PROGRAM_LENGTH] or text longer than [MAX_PROGRAM_OUTPUT].
pub fn run_program(text: &str) -> Result<String, String> {
    let (program, deck) = text.split_once("\ndeck\n").ok_or("missing deck line")?;
    if program.len() > MAX_PROGRAM_LENGTH {
        return Err("program too long".into());
    }
    // The model is parsed once, so the last `quirks` line holds for the whole program.
    let quirks = program.lines().rfind(|l| l.starts_with("quirks,")) == Some("quirks,1");
    let model = Model::parse_with(deck, quirks).ok_or("document refused")?;
    let mut settings = Settings::default();
    let (mut method, mut file) = (ContactMethod::Nsc, "model.osim".to_owned());
    let mut out = String::new();
    for line in program.lines() {
        let f: Vec<&str> = line.split(',').collect();
        let num = |i: usize| -> Result<f32, String> {
            f.get(i)
                .and_then(|v| v.parse::<f32>().ok())
                .ok_or_else(|| format!("bad number in {line}"))
        };
        let flag = |i: usize| match f.get(i) {
            Some(&"0") => Ok(false),
            Some(&"1") => Ok(true),
            _ => Err(format!("bad flag in {line}")),
        };
        let ok = match (f[0], f.len()) {
            ("friction", 2) => settings.set_contact_friction_coefficient(num(1)?),
            ("restitution", 2) => settings.set_contact_restitution_coefficient(num(1)?),
            ("properties", 3) => settings.set_contact_material_properties(num(1)?, num(2)?),
            ("coefficients", 5) => {
                settings.set_contact_material_coefficients(num(1)?, num(2)?, num(3)?, num(4)?)
            }
            ("collision", 2) => {
                settings.enable_collision(flag(1)?);
                true
            }
            ("families", 3) => {
                let int = |i: usize| {
                    f[i].parse::<i32>()
                        .map_err(|_| format!("bad family in {line}"))
                };
                settings.set_collision_families(int(1)?, int(2)?)
            }
            ("visualization", 2) => {
                settings.set_visualization_type(match f[1] {
                    "none" => VisType::None,
                    "primitives" => VisType::Primitives,
                    "mesh" => VisType::Mesh,
                    _ => return Err(format!("bad type in {line}")),
                });
                true
            }
            ("verbose", 2) => {
                settings.set_verbose(flag(1)?);
                true
            }
            ("method", 2) => {
                method = match f[1] {
                    "nsc" => ContactMethod::Nsc,
                    "smc" => ContactMethod::Smc,
                    _ => return Err(format!("bad method in {line}")),
                };
                true
            }
            ("file", _) => {
                let name = line
                    .strip_prefix("file,")
                    .ok_or_else(|| format!("bad file in {line}"))?;
                data_path(name, false).is_some() && {
                    file = name.to_owned();
                    true
                }
            }
            ("quirks", 2) => {
                flag(1)?;
                true
            }
            ("shapes", 1) => {
                let s = shapes(&model, &settings, method, &file).ok_or("shapes refused")?;
                out.push_str(&shape_rows(&s));
                true
            }
            ("report", 1) => {
                for l in report(&model).lines() {
                    out.push_str(&format!("report,{l}\n"));
                }
                true
            }
            ("console", 1) => {
                for l in console(&model, &settings).lines() {
                    out.push_str(&format!("console,{l}\n"));
                }
                true
            }
            _ => return Err(format!("unknown line {line}")),
        };
        if !ok {
            out.push_str(&format!("reject,{line}\n"));
        }
        if out.len() > MAX_PROGRAM_OUTPUT {
            return Err("output too long".into());
        }
    }
    Ok(out)
}

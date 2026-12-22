//! Bounded STEP import for mapped assemblies of analytic manifold solids.
//!
//! Supports one ASCII Part 21 DATA section, product-linked shape representations
//! and rigid MAPPED_ITEM instances. Unsupported topology or placement rejects
//! the import. Mass properties are independent of optional tessellation.
use crate::math::{Frame, Quat, Vec3};
use std::collections::{BTreeMap, BTreeSet};

mod lookup;
pub use lookup::{dump, find_named, local_frame, root, wildcard_match, MAX_PATTERN};
pub use reader::MAX_TEXT;
mod flux;
mod geometry;
mod moments;
use moments::{Solid, Sym};
mod reader;
mod solid;
use reader::{Document, Value};

#[derive(Clone, Debug, PartialEq)]
pub struct Shape {
    /// Product-name path. Repeated instances can share a path.
    pub path: String,
    /// Parent index in the pre-order result, or None for a root.
    pub parent: Option<usize>,
    /// World placement of the representation, in metres.
    pub frame: Frame,
    /// Sum over all contained solid instances in cubic metres.
    pub volume: f64,
    /// World centre of volume, in metres.
    pub center: Vec3,
    local_center: Vec3,
    local_second: Sym,
    representation: u32,
}

struct Representation {
    name: String,
    local: Solid,
    children: Vec<(u32, Frame)>,
}

impl Document<'_> {
    fn vector(&self, id: u32, kind: &str) -> Option<Vec3> {
        let [Value::Text(_), Value::List(items)] = self.entity(id, kind)? else {
            return None;
        };
        let [x, y, z] = items.as_slice() else {
            return None;
        };
        let point = Vec3::new(x.number()?, y.number()?, z.number()?);
        (point.norm() <= 1e12).then_some(point)
    }
    fn point(&self, v: &Value) -> Option<Vec3> {
        self.vector(v.id()?, "CARTESIAN_POINT")
    }
    fn direction(&self, v: &Value) -> Option<Vec3> {
        let d = self.vector(v.id()?, "DIRECTION")?;
        (d.norm() > 1e-20).then(|| d.normalized())
    }
    fn frame(&self, v: &Value) -> Option<Frame> {
        let [Value::Text(_), p, a, b] = self.entity(v.id()?, "AXIS2_PLACEMENT_3D")? else {
            return None;
        };
        let z = if matches!(a, Value::Token("$")) {
            Vec3::Z
        } else {
            self.direction(a)?
        };
        let x = if matches!(b, Value::Token("$")) {
            if z.x.abs() > 0.999999 {
                Vec3::Y
            } else {
                Vec3::X
            }
        } else {
            self.direction(b)?
        };
        let y = z.cross(x);
        if y.norm() < 1e-12 {
            return None;
        }
        let y = y.normalized();
        Some(Frame::new(
            self.point(p)?,
            Quat::from_axes(y.cross(z), y, z),
        ))
    }
    // Derived SI dimensions (*) are conventional. Explicit dimensions
    // must agree with the selected unit, including conversion chains.
    fn dimensions(&self, id: u32, length: f64) -> Option<()> {
        // Exactly one dimensional type plus NAMED_UNIT and either
        // SI_UNIT or CONVERSION_BASED_UNIT.
        if self.0.get(&id)?.len() != 3 {
            return None;
        }
        let [d] = self.component(id, "NAMED_UNIT")? else {
            return None;
        };
        if matches!(d, Value::Token("*")) {
            return Some(());
        }
        let [l, rest @ ..] = self.entity(d.id()?, "DIMENSIONAL_EXPONENTS")? else {
            return None;
        };
        (l.number()? == length && rest.len() == 6 && rest.iter().all(|v| v.number() == Some(0.)))
            .then_some(())
    }
    fn metres(&self, id: u32, depth: usize) -> Option<f64> {
        if depth > 4 {
            return None;
        }
        self.dimensions(id, 1.)?;
        if !self.component(id, "LENGTH_UNIT")?.is_empty() {
            return None;
        }
        if let Some([prefix, Value::Token(".METRE.")]) = self.component(id, "SI_UNIT") {
            return match prefix {
                Value::Token("$") => Some(1.),
                Value::Token(".MILLI.") => Some(1e-3),
                Value::Token(".CENTI.") => Some(1e-2),
                Value::Token(".MICRO.") => Some(1e-6),
                _ => None,
            };
        }
        let [Value::Text(_), measure] = self.component(id, "CONVERSION_BASED_UNIT")? else {
            return None;
        };
        let [Value::Typed("LENGTH_MEASURE", scale), unit] =
            self.entity(measure.id()?, "LENGTH_MEASURE_WITH_UNIT")?
        else {
            return None;
        };
        let [x] = scale.as_slice() else {
            return None;
        };
        let result = x.number()? * self.metres(unit.id()?, depth + 1)?;
        (result.is_finite() && result > 0.).then_some(result)
    }
    fn scale(&self, context: u32) -> Option<f64> {
        let [Value::List(units)] = self.component(context, "GLOBAL_UNIT_ASSIGNED_CONTEXT")? else {
            return None;
        };
        if units.len() > 16
            || !matches!(
                self.component(context, "GEOMETRIC_REPRESENTATION_CONTEXT")?,
                [Value::Number(3.)]
            )
        {
            return None;
        }
        let mut radians = false;
        let mut steradians = false;
        let mut result = None;
        for v in units {
            let id = v.id()?;
            if self.component(id, "LENGTH_UNIT").is_some() {
                if result.is_some() {
                    return None;
                }
                result = Some(self.metres(id, 0)?);
            } else if self.component(id, "PLANE_ANGLE_UNIT").is_some() {
                self.dimensions(id, 0.)?;
                if radians
                    || !matches!(
                        self.component(id, "SI_UNIT")?,
                        [Value::Token("$"), Value::Token(".RADIAN.")]
                    )
                {
                    return None;
                }
                radians = true;
            } else if self.component(id, "SOLID_ANGLE_UNIT").is_some() {
                self.dimensions(id, 0.)?;
                if steradians
                    || !matches!(
                        self.component(id, "SI_UNIT")?,
                        [Value::Token("$"), Value::Token(".STERADIAN.")]
                    )
                {
                    return None;
                }
                steradians = true;
            } else {
                return None;
            }
        }
        if !radians {
            return None;
        }
        result
    }
    fn product(&self, pds: u32) -> Option<&str> {
        let [_, _, d] = self.entity(pds, "PRODUCT_DEFINITION_SHAPE")? else {
            return None;
        };
        let [_, _, f, _] = self.entity(d.id()?, "PRODUCT_DEFINITION")? else {
            return None;
        };
        let formation = self.call(f.id()?)?;
        if !matches!(
            formation.name,
            "PRODUCT_DEFINITION_FORMATION" | "PRODUCT_DEFINITION_FORMATION_WITH_SPECIFIED_SOURCE"
        ) {
            return None;
        }
        let product = self.entity(formation.args.get(2)?.id()?, "PRODUCT")?;
        let name = product.get(1)?.text()?;
        if name.is_empty() {
            product.first()?.text()
        } else {
            Some(name)
        }
    }
}

// Measure flag: false reads only names and placements (parse_tree).
#[allow(clippy::too_many_arguments)]
fn visit(
    id: u32,
    representations: &BTreeMap<u32, Representation>,
    shapes: &mut Vec<Shape>,
    seen: &mut BTreeSet<u32>,
    parent: Option<usize>,
    frame: Frame,
    depth: usize,
    measure: bool,
) -> Option<Solid> {
    if depth > 32 || shapes.len() >= 4096 || !frame.position.is_finite() {
        return None;
    }
    seen.insert(id);
    let item = representations.get(&id)?;
    let path = if let Some(index) = parent {
        format!("{}/{}", shapes[index].path, item.name)
    } else {
        item.name.clone()
    };
    if path.len() > 1024 {
        return None;
    }
    let index = shapes.len();
    shapes.push(Shape {
        path,
        parent,
        frame,
        volume: 0.,
        center: Vec3::ZERO,
        local_center: Vec3::ZERO,
        local_second: Sym::default(),
        representation: id,
    });
    let mut total = item.local;
    for &(child, local) in &item.children {
        total.add(
            visit(
                child,
                representations,
                shapes,
                seen,
                Some(index),
                frame * local,
                depth + 1,
                measure,
            )?
            .placed(local),
        );
    }
    if !measure {
        shapes[index].volume = f64::NAN;
        shapes[index].center = Vec3::new(f64::NAN, f64::NAN, f64::NAN);
        return Some(total);
    }
    let center = frame.transform_point(total.center);
    if total.volume <= 0. || !total.volume.is_finite() || !center.is_finite() {
        return None;
    }
    shapes[index].volume = total.volume;
    shapes[index].center = center;
    shapes[index].local_center = total.center;
    shapes[index].local_second = total.central;
    Some(total)
}

/// Read rigid mapped assembly instances and their analytic volume properties.
/// Assemblies add their components without boolean union. Returns None on
/// malformed input, unsupported geometry, or resource limits.
pub fn parse(text: &str) -> Option<Vec<Shape>> {
    parse_document(&reader::read(text)?, true)
}

/// Read only the product tree and placements, as ChCascadeDoc's label
/// hierarchy, for [find_named] and [dump]. Solid items, including
/// BREP_WITH_VOIDS, are accepted without reading their geometry, so
/// `volume` and `center` are NaN.
pub fn parse_tree(text: &str) -> Option<Vec<Shape>> {
    parse_document(&reader::read(text)?, false)
}

/// Tessellate one leaf instance selected by its index in [parse]. Output
/// uses local metres. Apply the shape frame to place it in world space.
/// Set segments per full circle in `8..=256`. Uses signed planar loops,
/// chords and ruled strips. Limits are 65,536 vertices and triangles each,
/// with a shared planar work budget. Unsupported trims, non-closed topology
/// and budget exhaustion return None. Closedness does not rule out global
/// self-intersection or guarantee clearance at a chosen chord resolution.
pub fn tessellate(
    text: &str,
    index: usize,
    segments: usize,
) -> Option<crate::surface::TriangleMesh> {
    if !(8..=256).contains(&segments) {
        return None;
    }
    let doc = reader::read(text)?;
    let rep = parse_document(&doc, true)?.get(index)?.representation;
    let [_, Value::List(items), context] = doc.call(rep)?.args.as_slice() else {
        return None;
    };
    let mut mesh = solid::Builder::new(segments);
    let mut budget = 100_000usize;
    for item in items {
        let entity = doc.call(item.id()?)?;
        match (entity.name, entity.args.as_slice()) {
            ("MANIFOLD_SOLID_BREP", [_, shell]) => {
                doc.solid(
                    shell.id()?,
                    &mut budget,
                    &mut flux::BUDGET.clone(),
                    false,
                    doc.scale(context.id()?)?,
                    Some(&mut mesh),
                )?;
            }
            ("AXIS2_PLACEMENT_3D", _) => {}
            _ => return None,
        }
    }
    mesh.finish(doc.scale(context.id()?)?)
}

fn parse_document(doc: &Document<'_>, measure: bool) -> Option<Vec<Shape>> {
    let mut representations = BTreeMap::new();
    let mut mapped = BTreeSet::new();
    let mut geometry = BTreeSet::new();
    let mut budget = 1_000_000usize;
    let mut work = flux::BUDGET;
    for calls in doc.0.values() {
        if calls.iter().any(|c| {
            matches!(
                c.name,
                "NEXT_ASSEMBLY_USAGE_OCCURRENCE"
                    | "REPRESENTATION_RELATIONSHIP"
                    | "SHAPE_REPRESENTATION_RELATIONSHIP"
            )
        }) {
            return None;
        }
        let [definition] = calls.as_slice() else {
            continue;
        };
        if definition.name != "SHAPE_DEFINITION_REPRESENTATION" {
            continue;
        }
        let [pds, rep] = definition.args.as_slice() else {
            return None;
        };
        let name = doc.product(pds.id()?)?;
        if name.trim().is_empty()
            || name.len() > 255
            || name.contains(['/', '\\'])
            || name.chars().any(char::is_control)
        {
            return None;
        }
        let id = rep.id()?;
        if representations.contains_key(&id) {
            return None;
        }
        let c = doc.call(id)?;
        if !matches!(
            c.name,
            "SHAPE_REPRESENTATION" | "ADVANCED_BREP_SHAPE_REPRESENTATION"
        ) {
            return None;
        }
        let [Value::Text(_), Value::List(items), context] = c.args.as_slice() else {
            return None;
        };
        let scale = doc.scale(context.id()?)?;
        let mut local = Solid::default();
        let mut children = Vec::new();
        let mut unique = BTreeSet::new();
        for item in items {
            // representation.items is a SET. Repeated occurrences require
            // distinct mapped items, even when they share a source shape.
            if !unique.insert(item.id()?) {
                return None;
            }
            geometry.insert(item.id()?);
            let entity = doc.call(item.id()?)?;
            match (entity.name, entity.args.as_slice()) {
                ("MAPPED_ITEM", [Value::Text(_), map, target]) => {
                    let [origin, source] = doc.entity(map.id()?, "REPRESENTATION_MAP")? else {
                        return None;
                    };
                    let source = source.id()?;
                    let [_, _, source_context] = doc.call(source)?.args.as_slice() else {
                        return None;
                    };
                    if doc.scale(source_context.id()?)? != scale {
                        return None;
                    }
                    let mut frame = doc.frame(target)? * doc.frame(origin)?.inverse();
                    frame.position *= scale;
                    mapped.insert(source);
                    children.push((source, frame));
                }
                ("MANIFOLD_SOLID_BREP", [Value::Text(_), shell]) => {
                    if measure {
                        local.add(doc.solid(
                            shell.id()?,
                            &mut budget,
                            &mut work,
                            false,
                            scale,
                            None,
                        )?)
                    }
                }
                ("BREP_WITH_VOIDS", [Value::Text(_), shell, Value::List(voids)]) => {
                    if measure {
                        local.add(doc.solid(
                            shell.id()?,
                            &mut budget,
                            &mut work,
                            false,
                            scale,
                            None,
                        )?);
                        if voids.is_empty() || voids.len() > 64 {
                            return None;
                        }
                        // Each cavity is removed whatever the orientation of its shell.
                        for v in voids {
                            let [Value::Text(_), Value::Token("*"), inner, sense] =
                                doc.entity(v.id()?, "ORIENTED_CLOSED_SHELL")?
                            else {
                                return None;
                            };
                            sense.flag()?;
                            local.add(
                                doc.solid(inner.id()?, &mut budget, &mut work, true, scale, None)?
                                    .negated(),
                            );
                        }
                    }
                }
                ("AXIS2_PLACEMENT_3D", _) => {
                    doc.frame(item)?;
                }
                _ => return None,
            }
        }
        local.volume *= scale.powi(3);
        local.center *= scale;
        local.central = local.central * scale.powi(5);
        representations.insert(
            id,
            Representation {
                name: name.replace("''", "'"),
                local,
                children,
            },
        );
    }
    // A detached child must not silently disappear or become another
    // free shape when its assembly relation was not understood.
    for (id, calls) in &doc.0 {
        for c in calls {
            match c.name {
                "MAPPED_ITEM" | "MANIFOLD_SOLID_BREP" | "BREP_WITH_VOIDS"
                    if !geometry.contains(id) =>
                {
                    return None
                }
                name if name.ends_with("SHAPE_REPRESENTATION")
                    && !representations.contains_key(id) =>
                {
                    return None
                }
                "FACETED_BREP" | "BOOLEAN_RESULT" | "SHELL_BASED_SURFACE_MODEL" => return None,
                name if name.ends_with("_SOLID") => return None,
                _ => {}
            }
        }
    }
    let mut shapes = Vec::new();
    let mut seen = BTreeSet::new();
    for &id in representations.keys() {
        if !mapped.contains(&id) {
            visit(
                id,
                &representations,
                &mut shapes,
                &mut seen,
                None,
                Frame::IDENTITY,
                0,
                measure,
            )?;
        }
    }
    (!shapes.is_empty() && seen.len() == representations.len()).then_some(shapes)
}

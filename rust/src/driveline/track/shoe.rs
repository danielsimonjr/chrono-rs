//! JSON readers of ChTrackShoeSinglePin (TrackShoeSinglePin) and
//! ChTrackShoeDoublePin (TrackShoeDoublePin). Lengths are in metres, mass in kg,
//! inertia in kg·m² and shape frames are in the shoe reference frame.
//!
//! A description lists the contact materials and the collision shapes of the
//! shoe body. Each shape refers to a material by index, and a shape that sets
//! `Ground Contact` also belongs to the ground contact geometry. The
//! visualisation section is read for its primitives only. Chrono ignores a shape of unknown type;
//! this reader rejects it. Chrono does not check the range of a material index
//! in a release build; this reader does.
use super::band::BandShoe;
use super::{DoublePinShoe, DoublePinTopology};
use crate::{
    chassis::contact_material,
    math::{Quat, Vec3},
    physics::Material,
    vehicle_json::Object,
};

pub(super) fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.
}

/// A non-negative integer below 2^31, the range of a Chrono `GetInt` field.
pub(super) fn index(value: f64) -> Option<usize> {
    (value.is_finite() && value >= 0. && value.fract() == 0. && value <= f64::from(i32::MAX))
        .then_some(value as usize)
}

fn positive_vector(v: Vec3) -> bool {
    [v.x, v.y, v.z].into_iter().all(positive)
}

/// The geometry of one collision shape.
#[derive(Clone, Debug, PartialEq)]
pub enum ShapeKind {
    Sphere {
        center: Vec3,
        radius: f64,
    },
    /// Box with full side lengths `size` along the axes of the rotated frame.
    Box {
        center: Vec3,
        rotation: Quat,
        size: Vec3,
    },
    /// Cylinder with its axis along `axis`, as read, and the full `length`.
    Cylinder {
        center: Vec3,
        axis: Vec3,
        radius: f64,
        length: f64,
    },
    /// Convex hulls stored in a file.
    Hull {
        file: String,
    },
    /// Triangle mesh stored in a file, with a contact radius.
    Mesh {
        file: String,
        center: Vec3,
        radius: f64,
    },
}

/// A collision shape of the shoe body.
#[derive(Clone, Debug, PartialEq)]
pub struct ShoeShape {
    pub kind: ShapeKind,
    /// Index into [ShoeContact::materials].
    pub material: usize,
    /// True when the shape also takes part in the contact with the ground.
    pub ground: bool,
}

impl ShoeShape {
    fn from_object(shape: &Object, materials: usize) -> Option<Self> {
        let material = index(shape.number("Material Index")?).filter(|&m| m < materials)?;
        let ground = if shape.contains("Ground Contact") {
            shape.boolean("Ground Contact")?
        } else {
            false
        };
        Some(Self {
            kind: ShapeKind::from_object(shape)?,
            material,
            ground,
        })
    }
}

impl ShapeKind {
    fn from_object(shape: &Object) -> Option<Self> {
        let kind = match shape.string("Type")? {
            "SPHERE" => ShapeKind::Sphere {
                center: shape.vector("Location")?,
                radius: shape.number("Radius").filter(|&r| positive(r))?,
            },
            "BOX" => {
                let &[w, x, y, z] = shape.numbers("Orientation")? else {
                    return None;
                };
                let rotation = Quat::new(w, x, y, z);
                let size = shape.vector("Dimensions")?;
                if !rotation.is_finite() || rotation.norm() == 0. || !positive_vector(size) {
                    return None;
                }
                ShapeKind::Box {
                    center: shape.vector("Location")?,
                    rotation,
                    size,
                }
            }
            "CYLINDER" => {
                let axis = shape.vector("Axis")?;
                if !axis.is_finite() || axis.norm() == 0. {
                    return None;
                }
                ShapeKind::Cylinder {
                    center: shape.vector("Location")?,
                    axis,
                    radius: shape.number("Radius").filter(|&r| positive(r))?,
                    length: shape.number("Length").filter(|&l| positive(l))?,
                }
            }
            "HULL" => ShapeKind::Hull {
                file: shape.string("Filename")?.to_owned(),
            },
            "MESH" => ShapeKind::Mesh {
                file: shape.string("Filename")?.to_owned(),
                center: shape.vector("Location")?,
                radius: shape.number("Contact Radius").filter(|r| r.is_finite())?,
            },
            _ => return None,
        };
        let finite = match &kind {
            ShapeKind::Sphere { center, .. }
            | ShapeKind::Box { center, .. }
            | ShapeKind::Cylinder { center, .. }
            | ShapeKind::Mesh { center, .. } => center.is_finite(),
            ShapeKind::Hull { .. } => true,
        };
        finite.then_some(kind)
    }

    /// The shapes that draw a pin shoe: the `Primitives` of the `Visualization` block of its
    /// file, or without that block the collision boxes and cylinders of `contact`. As in
    /// Chrono, only spheres, boxes and cylinders are primitives and other types are ignored.
    pub(super) fn visual_primitives(text: &str, contact: &ShoeContact) -> Option<Vec<Self>> {
        let fields = Object::parse_vehicle(text)?;
        if !fields.contains("Visualization") {
            let kinds = contact.shapes.iter().map(|s| &s.kind);
            let solid = |k: &&Self| matches!(k, Self::Box { .. } | Self::Cylinder { .. });
            return Some(kinds.filter(solid).cloned().collect());
        }
        let block = fields.object("Visualization")?;
        if !block.contains("Primitives") {
            return Some(Vec::new());
        }
        let drawn =
            |s: &&Object| matches!(s.string("Type"), Some("SPHERE" | "BOX" | "CYLINDER") | None);
        let shapes = block.objects("Primitives")?.iter();
        shapes.filter(drawn).map(Self::from_object).collect()
    }
}

/// Contact materials and collision shapes of a shoe body.
#[derive(Clone, Debug, PartialEq)]
pub struct ShoeContact {
    pub materials: Vec<Material>,
    pub shapes: Vec<ShoeShape>,
}

impl ShoeContact {
    /// The shapes of the ground contact geometry.
    pub fn ground_shapes(&self) -> impl Iterator<Item = &ShoeShape> {
        self.shapes.iter().filter(|s| s.ground)
    }

    fn from_object(contact: &Object) -> Option<Self> {
        let materials = contact
            .objects("Shoe Materials")?
            .iter()
            .map(contact_material)
            .collect::<Option<Vec<_>>>()?;
        let shapes = contact
            .objects("Shoe Shapes")?
            .iter()
            .map(|shape| ShoeShape::from_object(shape, materials.len()))
            .collect::<Option<Vec<_>>>()?;
        (!materials.is_empty() && !shapes.is_empty()).then_some(Self { materials, shapes })
    }
}

/// Parameters of a single-pin shoe: one shoe body of the length of the pitch,
/// with two contact cylinders for the sprocket teeth.
#[derive(Clone, Debug, PartialEq)]
pub struct SinglePinShoe {
    pub height: f64,
    /// Distance between the pins in m. It agrees with the sprocket pitch.
    pub pitch: f64,
    pub mass: f64,
    pub inertia: Vec3,
    /// Centre of the guide pin in the shoe frame, for the detracking contact.
    pub guide_pin: Vec3,
    /// Material of the cylinders that touch the sprocket.
    pub cylinder_material: Material,
    pub cylinder_radius: f64,
    /// X position of the front sprocket cylinders in the shoe frame.
    pub front_offset: f64,
    /// X position of the rear sprocket cylinders in the shoe frame.
    pub rear_offset: f64,
    pub contact: ShoeContact,
}

impl SinglePinShoe {
    pub fn valid(&self) -> bool {
        [self.height, self.pitch, self.mass, self.cylinder_radius]
            .into_iter()
            .all(positive)
            && positive_vector(self.inertia)
            && self.guide_pin.is_finite()
            && self.front_offset.is_finite()
            && self.rear_offset.is_finite()
            && self.cylinder_material.valid()
    }

    /// Read a Chrono TrackShoeSinglePin description.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_vehicle(text)?;
        if fields.part()? != ("TrackShoe", "TrackShoeSinglePin") {
            return None;
        }
        let shoe = fields.object("Shoe")?;
        let contact = fields.object("Contact")?;
        let cylinder = contact.object("Cylinder Shape")?;
        let result = Self {
            height: shoe.number("Height")?,
            pitch: shoe.number("Pitch")?,
            mass: shoe.number("Mass")?,
            inertia: shoe.vector("Inertia")?,
            guide_pin: fields.vector("Guide Pin Center")?,
            cylinder_material: contact_material(contact.object("Cylinder Material")?)?,
            cylinder_radius: cylinder.number("Radius")?,
            front_offset: cylinder.number("Front Offset")?,
            rear_offset: cylinder.number("Rear Offset")?,
            contact: ShoeContact::from_object(contact)?,
        };
        result.valid().then_some(result)
    }
}

/// Parameters of a double-pin shoe: a shoe body between one or two connector
/// bodies.
#[derive(Clone, Debug, PartialEq)]
pub struct DoublePinShoeSpec {
    /// Topology, shoe width, connector length and radius and guide pin.
    pub shoe: DoublePinShoe,
    /// Distance between the pins of the shoe body (GetShoeLength) in m.
    pub length: f64,
    pub height: f64,
    pub mass: f64,
    pub inertia: Vec3,
    pub connector_mass: f64,
    pub connector_inertia: Vec3,
    /// Width of a connector body, used for drawing only, in m.
    pub connector_width: f64,
    /// Material of the connector caps that touch the sprocket.
    pub connector_material: Material,
    pub contact: ShoeContact,
}

impl DoublePinShoeSpec {
    /// Mass in kg and principal inertia in kg·m² of one connector body
    /// (`ChTrackShoeDoublePin::Construct`). The one body of a one-connector shoe stands for two
    /// connectors half a shoe width from its centre along Y: twice the mass and inertia, plus
    /// the parallel-axis term `2 m (w/2)²` about X and Z. With `compiled_quirks` the term is
    /// about Y instead, as the compiled code adds it (ChTrackShoeDoublePin.cpp:127), although
    /// an offset along Y does not change the moment about Y.
    pub fn connector_body(&self, compiled_quirks: bool) -> (f64, Vec3) {
        let (m, j) = (self.connector_mass, self.connector_inertia);
        if self.shoe.topology == DoublePinTopology::TwoConnectors {
            return (m, j);
        }
        let half = 0.5 * self.shoe.width;
        let offset = 2. * m * half * half;
        let mut inertia = 2. * j;
        if compiled_quirks {
            inertia.y += offset;
        } else {
            inertia.x += offset;
            inertia.z += offset;
        }
        (2. * m, inertia)
    }

    pub fn valid(&self) -> bool {
        self.shoe.valid()
            && self.shoe.width > 0.
            && [
                self.length,
                self.height,
                self.mass,
                self.connector_mass,
                self.connector_width,
            ]
            .into_iter()
            .all(positive)
            && positive_vector(self.inertia)
            && positive_vector(self.connector_inertia)
            && self.connector_material.valid()
    }

    /// Read a Chrono TrackShoeDoublePin description. Without a `Topology`
    /// field the shoe has two connectors. `Topology` must be `One Connector` or
    /// `Two Connectors`; Chrono takes two connectors for any other text.
    pub fn from_json(text: &str) -> Option<Self> {
        let fields = Object::parse_vehicle(text)?;
        if fields.part()? != ("TrackShoe", "TrackShoeDoublePin") {
            return None;
        }
        let topology = if fields.contains("Topology") {
            match fields.string("Topology")? {
                "One Connector" => DoublePinTopology::OneConnector,
                "Two Connectors" => DoublePinTopology::TwoConnectors,
                _ => return None,
            }
        } else {
            DoublePinTopology::TwoConnectors
        };
        let shoe = fields.object("Shoe")?;
        let connector = fields.object("Connector")?;
        let contact = fields.object("Contact")?;
        let result = Self {
            shoe: DoublePinShoe {
                topology,
                width: shoe.number("Width")?,
                connector_length: connector.number("Length")?,
                connector_radius: connector.number("Radius")?,
                guide_pin: fields.vector("Guide Pin Center")?,
            },
            length: shoe.number("Length")?,
            height: shoe.number("Height")?,
            mass: shoe.number("Mass")?,
            inertia: shoe.vector("Inertia")?,
            connector_mass: connector.number("Mass")?,
            connector_inertia: connector.vector("Inertia")?,
            connector_width: connector.number("Width")?,
            connector_material: contact_material(contact.object("Connector Material")?)?,
            contact: ShoeContact::from_object(contact)?,
        };
        result.valid().then_some(result)
    }
}

/// The four coefficients of a material as Chrono stores them: friction,
/// restitution, normal stiffness and normal damping, rounded to `f32` like the
/// fields of ChContactMaterialData.
pub(super) fn material_numbers(material: &Material) -> [f64; 4] {
    let single = |v: Option<f64>| f64::from(v.unwrap_or(0.) as f32);
    [
        single(material.friction),
        single(material.restitution),
        single(material.stiffness),
        single(material.damping),
    ]
}

impl ShoeContact {
    /// The materials and the shapes as numbers: the material count, four numbers
    /// per material, the shape count and thirteen numbers per shape. The shapes
    /// come grouped by type in the order sphere, box, cylinder, hull and mesh, as
    /// Chrono keeps them, and in file order within a type. A shape row holds the
    /// type (0 to 4), the material index, the ground flag, the centre, four
    /// numbers for the rotation (w, x, y, z) of a box or the axis of a cylinder,
    /// and three size numbers: the box size, the sphere radius, the cylinder
    /// radius and length, or the mesh contact radius.
    pub fn to_numbers(&self) -> Vec<f64> {
        let mut out = vec![self.materials.len() as f64];
        for m in &self.materials {
            out.extend(material_numbers(m));
        }
        let rank = |s: &ShoeShape| match s.kind {
            ShapeKind::Sphere { .. } => 0,
            ShapeKind::Box { .. } => 1,
            ShapeKind::Cylinder { .. } => 2,
            ShapeKind::Hull { .. } => 3,
            ShapeKind::Mesh { .. } => 4,
        };
        let mut shapes: Vec<&ShoeShape> = self.shapes.iter().collect();
        shapes.sort_by_key(|s| rank(s));
        out.push(shapes.len() as f64);
        for s in shapes {
            let (center, rotation, size) = match &s.kind {
                ShapeKind::Sphere { center, radius } => (*center, [0.; 4], [*radius, 0., 0.]),
                ShapeKind::Box {
                    center,
                    rotation,
                    size,
                } => (
                    *center,
                    [rotation.w, rotation.x, rotation.y, rotation.z],
                    [size.x, size.y, size.z],
                ),
                ShapeKind::Cylinder {
                    center,
                    axis,
                    radius,
                    length,
                } => (
                    *center,
                    [axis.x, axis.y, axis.z, 0.],
                    [*radius, *length, 0.],
                ),
                ShapeKind::Hull { .. } => (Vec3::new(0., 0., 0.), [0.; 4], [0.; 3]),
                ShapeKind::Mesh { center, radius, .. } => (*center, [0.; 4], [*radius, 0., 0.]),
            };
            out.extend([rank(s) as f64, s.material as f64, f64::from(s.ground)]);
            out.extend([center.x, center.y, center.z]);
            out.extend(rotation);
            out.extend(size);
        }
        out
    }
}

/// A shoe of either pin layout.
#[derive(Clone, Debug, PartialEq)]
pub enum TrackShoe {
    SinglePin(SinglePinShoe),
    DoublePin(DoublePinShoeSpec),
    /// A band shoe. Only a band assembly builds this variant: [TrackShoe::from_json]
    /// reads the two pin layouts.
    Band(Box<BandShoe>),
}

impl TrackShoe {
    /// `GetTemplateName` of ChTrackShoeSinglePin, ChTrackShoeDoublePin,
    /// ChTrackShoeBandBushing and ChTrackShoeBandANCF.
    pub fn template_name(&self) -> &'static str {
        match self {
            Self::SinglePin(_) => "TrackShoeSinglePin",
            Self::DoublePin(_) => "TrackShoeDoublePin",
            Self::Band(s) => s.template_name(),
        }
    }

    /// Read a TrackShoeSinglePin or TrackShoeDoublePin description.
    pub fn from_json(text: &str) -> Option<Self> {
        match Object::parse_vehicle(text)?.part()? {
            ("TrackShoe", "TrackShoeSinglePin") => {
                SinglePinShoe::from_json(text).map(Self::SinglePin)
            }
            ("TrackShoe", "TrackShoeDoublePin") => {
                DoublePinShoeSpec::from_json(text).map(Self::DoublePin)
            }
            _ => None,
        }
    }

    pub fn height(&self) -> f64 {
        match self {
            Self::SinglePin(s) => s.height,
            Self::DoublePin(s) => s.height,
            Self::Band(s) => s.shoe_height,
        }
    }

    pub fn mass(&self) -> f64 {
        match self {
            Self::SinglePin(s) => s.mass,
            Self::DoublePin(s) => s.mass,
            Self::Band(s) => s.tread_mass + s.web_mass,
        }
    }

    /// The contact shapes of a pin shoe. A band shoe has none: its contact boxes come
    /// from [BandShoe::contact_boxes].
    pub fn contact(&self) -> Option<&ShoeContact> {
        match self {
            Self::SinglePin(s) => Some(&s.contact),
            Self::DoublePin(s) => Some(&s.contact),
            Self::Band(_) => None,
        }
    }

    /// The parameters as numbers. The head is the kind (0 single pin, 1 double
    /// pin), height, mass, inertia (3) and guide pin (3). A single pin follows
    /// with the pitch, cylinder radius, front and rear offsets and the cylinder
    /// material (4). A double pin follows with the topology (0 one connector, 1
    /// two), shoe width, shoe length, connector length, radius, width, mass,
    /// connector inertia (3) and the connector material (4). The contact numbers
    /// of [ShoeContact::to_numbers] come last. A band shoe is the kind 2 followed by
    /// the numbers of [BandShoe::to_numbers].
    pub fn to_numbers(&self) -> Vec<f64> {
        let v3 = |v: Vec3| [v.x, v.y, v.z];
        let mut out = Vec::new();
        match self {
            Self::Band(s) => {
                out.push(2.);
                out.extend(s.to_numbers());
                return out;
            }
            Self::SinglePin(s) => {
                out.extend([0., s.height, s.mass]);
                out.extend(v3(s.inertia));
                out.extend(v3(s.guide_pin));
                out.extend([s.pitch, s.cylinder_radius, s.front_offset, s.rear_offset]);
                out.extend(material_numbers(&s.cylinder_material));
            }
            Self::DoublePin(s) => {
                out.extend([1., s.height, s.mass]);
                out.extend(v3(s.inertia));
                out.extend(v3(s.shoe.guide_pin));
                out.extend([
                    f64::from(s.shoe.topology == DoublePinTopology::TwoConnectors),
                    s.shoe.width,
                    s.length,
                    s.shoe.connector_length,
                    s.shoe.connector_radius,
                    s.connector_width,
                    s.connector_mass,
                ]);
                out.extend(v3(s.connector_inertia));
                out.extend(material_numbers(&s.connector_material));
            }
        }
        out.extend(self.contact().into_iter().flat_map(ShoeContact::to_numbers));
        out
    }
}

//! The web of a continuous band track as a mesh of ANCF shells: ChTrackShoeBandANCF
//! (TrackShoeBandANCF) and ChTrackAssemblyBandANCF (TrackAssemblyBandANCF).
//!
//! [AncfWeb] holds the element type and the divisions of one web, [AncfLayers] the rubber
//! and steel layers and the contact material of all webs. [AncfBelt] is the belt as
//! `ChTrackAssembly::Initialize` leaves it: the tread frames, one mesh of the webs of all
//! shoes, the links that hold the two edges of a web to its tread and to the next one, and
//! the contact surface. [AncfMotion] steps a belt as treads and shells that
//! [crate::ancf_core::Mesh] solves together.
//!
//! Units: metres, kilograms, seconds, pascals and radians.
//!
//! Chrono defects that are corrected by default (`compiled_quirks` gives the compiled
//! result). The steel-layer quirk reproduces C++ before #953. The inertia and tension
//! quirks reproduce C++ before #990.
//! - Before #953, `TrackAssemblyBandANCF::Create` passed the steel data of the file to
//!   `SetRubberLayerMaterial`, so the steel layer kept the defaults of the constructor. The
//!   C++ now gives them to the steel layer. See [AncfLayers::compiled].
//! - `ChTrackShoeBandANCF::UpdateInertiaProperties` added the mesh of the whole
//!   belt to every shoe, and took its inertia, which `ChMesh.h:189` documents about the
//!   origin of the absolute frame, as the inertia about its centre of mass. The C++ now adds
//!   the nodes of the web of the shoe. See [AncfBelt::inertias].
//! - `ChTrackShoeBandANCF::GetTension` returned the force of the first corner node, while
//!   `ChTrackShoeBandANCF.h:63` documents the force due to the connections of the shoe. The
//!   C++ now returns the sum over the edge. See [AncfMotion::tension].
//!
//! `ChTrackAssemblyBandANCF::Assemble` ends in a null pointer for a contact surface in a
//! system without a collision system, and `Initialize` reads the first shoe of an assembly
//! without shoes. Neither state exists here.
use super::{
    band::{BandShoe, BandWeb},
    inertia::PartInertia,
    shoe::material_numbers,
    TrackAssemblyParts, TrackShoe,
};
use crate::{
    ancf_core::{solid::Solid, Element, Mesh},
    chassis::contact_material,
    composite::{self, Component},
    math::{Frame, Quat, Vec3},
    mbs_yaml::utils::VisualizationType,
    physics::Material,
    render::fea,
    shell_ancf,
    tire_fea::{
        analysis::{self, ShellElement},
        links::{ContactSurface, RimConnection},
        Layer, LayerMaterial, NodeKind, Region, Shell, TireElement, TireMesh, TireNode, WheelFrame,
    },
    vehicle_json::Object,
};

/// The largest number of elements along or across a web.
pub const MAX_ANCF_ELEMENTS: usize = 64;
/// The largest number of nodes of the mesh of a belt.
pub const MAX_BELT_NODES: usize = 1 << 16;

/// `ChTrackShoeBandANCF::ElementType`: the shell element of the web.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AncfElementType {
    /// `ChElementShellANCF_3423`, 4 nodes with a slope.
    Ancf4,
    /// `ChElementShellANCF_3833`, 8 nodes with a slope and a curvature.
    Ancf8,
}

/// The mesh of one web.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AncfWeb {
    pub element: AncfElementType,
    /// Elements along the length of the web and across the belt.
    pub elements: [usize; 2],
    /// Thickness in m of the steel layer between two equal rubber layers.
    pub steel_thickness: f64,
    /// Hold the curvature of the edge nodes (8-node elements only).
    pub constrain_curvature: bool,
}

impl AncfWeb {
    pub fn valid(&self) -> bool {
        self.elements
            .iter()
            .all(|n| (1..=MAX_ANCF_ELEMENTS).contains(n))
            && self.steel_thickness.is_finite()
            && self.steel_thickness > 0.
    }

    /// The element type (0 for 4 nodes, 1 for 8), the elements along and across the web, the
    /// thickness of the steel layer and the curvature flag.
    pub fn to_numbers(&self) -> [f64; 5] {
        [
            f64::from(self.element == AncfElementType::Ancf8),
            self.elements[0] as f64,
            self.elements[1] as f64,
            self.steel_thickness,
            f64::from(self.constrain_curvature),
        ]
    }

    // Half steps between two nodes along an element side.
    fn order(&self) -> usize {
        match self.element {
            AncfElementType::Ancf4 => 1,
            AncfElementType::Ancf8 => 2,
        }
    }

    // Nodes across an edge of the web.
    fn edge(&self) -> usize {
        self.order() * self.elements[1] + 1
    }

    /// The number of nodes of one web.
    pub fn node_count(&self) -> usize {
        let [nx, ny] = self.elements;
        match self.element {
            AncfElementType::Ancf4 => (nx + 1) * (ny + 1),
            AncfElementType::Ancf8 => (nx + 1) * self.edge() + nx * (ny + 1),
        }
    }

    // The nodes of element (x, y) of a web in the order of SetNodes.
    fn element_nodes(&self, x: usize, y: usize) -> Vec<usize> {
        let edge = self.edge();
        match self.element {
            AncfElementType::Ancf4 => vec![
                y + x * edge,
                y + (x + 1) * edge,
                y + 1 + (x + 1) * edge,
                y + 1 + x * edge,
            ],
            AncfElementType::Ancf8 => {
                let row = edge + self.elements[1] + 1;
                let (near, far) = (2 * y + x * row, 2 * y + (x + 1) * row);
                let middle = x * row + edge + y;
                vec![
                    near,
                    far,
                    far + 2,
                    near + 2,
                    middle,
                    far + 1,
                    middle + 1,
                    near + 1,
                ]
            }
        }
    }
}

/// An orthotropic layer material: density in kg/m³, Young moduli, Poisson ratios and shear
/// moduli as `ChMaterialShellANCF` takes them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AncfMaterial {
    pub density: f64,
    pub young: Vec3,
    pub poisson: Vec3,
    pub shear: Vec3,
}

impl AncfMaterial {
    /// Equal moduli in all directions, with the shear modulus `E / 2 / (1 + nu)`.
    pub fn isotropic(density: f64, young: f64, poisson: f64) -> Self {
        let all = |v: f64| Vec3::new(v, v, v);
        Self {
            density,
            young: all(young),
            poisson: all(poisson),
            shear: all(0.5 * young / (1. + poisson)),
        }
    }

    fn from_object(o: &Object) -> Option<Self> {
        Some(Self {
            density: o.number("Density")?,
            young: o.vector("E")?,
            poisson: o.vector("nu")?,
            shear: o.vector("G")?,
        })
    }

    fn shell(&self) -> Option<shell_ancf::Material> {
        let a = |v: Vec3| [v.x, v.y, v.z];
        shell_ancf::Material::orthotropic(
            self.density,
            a(self.young),
            a(self.poisson),
            a(self.shear),
        )
        .ok()
    }

    fn to_numbers(self) -> [f64; 10] {
        let Self {
            density,
            young: e,
            poisson: n,
            shear: g,
        } = self;
        [density, e.x, e.y, e.z, n.x, n.y, n.z, g.x, g.y, g.z]
    }
}

/// The layers of the webs of a belt and their contact material.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AncfLayers {
    /// `SetRubberLayerMaterial`.
    pub rubber: AncfMaterial,
    /// `SetSteelLayerMaterial`.
    pub steel: AncfMaterial,
    /// `SetLayerFiberAngles`: the outer rubber, the steel and the inner rubber layer in rad.
    pub angles: [f64; 3],
    /// `SetElementStructuralDamping`.
    pub damping: f64,
    /// `CreateContactMaterial` of the web mesh.
    pub contact: Material,
}

impl Default for AncfLayers {
    /// The values of the constructor of `ChTrackAssemblyBandANCF`, and the default contact
    /// material.
    fn default() -> Self {
        Self {
            rubber: AncfMaterial::isotropic(1100., 1e7, 0.49),
            steel: AncfMaterial::isotropic(7900., 210e9, 0.3),
            angles: [0.; 3],
            damping: 0.05,
            contact: Material::default(),
        }
    }
}

impl AncfLayers {
    pub fn valid(&self) -> bool {
        self.rubber.shell().is_some()
            && self.steel.shell().is_some()
            && self.angles.iter().all(|a| a.is_finite())
            && self.damping.is_finite()
            && self.damping >= 0.
            && self.contact.valid()
    }

    /// The `Layer Materials` and the `Mesh Contact Material` of a TrackAssemblyBandANCF file.
    pub(super) fn from_object(fields: &Object) -> Option<Self> {
        let layers = fields.object("Layer Materials")?;
        let angles = layers.vector("Ply Angles")?;
        let result = Self {
            rubber: AncfMaterial::from_object(layers.object("Rubber")?)?,
            steel: AncfMaterial::from_object(layers.object("Steel")?)?,
            angles: [angles.x, angles.y, angles.z],
            damping: layers.number("Structural Damping Coefficient")?,
            contact: contact_material(fields.object("Mesh Contact Material")?)?,
        };
        result.valid().then_some(result)
    }

    /// The layers that the compiled `TrackAssemblyBandANCF::Create` left before #953: the steel
    /// layer of the file is lost (see the module documentation).
    pub fn compiled(self) -> Self {
        Self {
            steel: Self::default().steel,
            ..self
        }
    }

    /// The rubber and the steel layer (density, E, nu and G, 10 numbers each), the three
    /// angles, the damping and the contact material (4).
    pub fn to_numbers(&self) -> Vec<f64> {
        let mut out = self.rubber.to_numbers().to_vec();
        out.extend(self.steel.to_numbers());
        out.extend(self.angles);
        out.push(self.damping);
        out.extend(material_numbers(&self.contact));
        out
    }
}

/// `ChTrackAssemblyBandANCF::ContactSurfaceType`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum AncfContact {
    None,
    NodeCloud,
    #[default]
    TriangleMesh,
}

/// The two links of an edge node of a web with a tread: a `ChLinkNodeFrame` at `point` and a
/// `ChLinkNodeSlopeFrame` that keeps the slope along the X axis of `rotation`, both in the
/// tread frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AncfConnection {
    pub node: usize,
    /// The shoe whose tread holds the node.
    pub tread: usize,
    pub point: Vec3,
    pub rotation: Quat,
    /// `SetSlope2Fixed`: the curvature of the node does not change.
    pub fixed_curvature: bool,
}

/// A shape that `ChTrackAssemblyBandANCF::AddVisualizationAssets` adds to the mesh.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeltShape {
    /// The colored surface. None for a shape with glyphs only.
    pub surface: Option<fea::Settings>,
    pub wireframe: bool,
    /// The size in m of a dot at each node (`NODE_DOT_POS`).
    pub node_dots: Option<f64>,
}

/// A belt of band shoes with ANCF webs, closed in a loop.
#[derive(Clone, Debug, PartialEq)]
pub struct AncfBelt {
    shoe: BandShoe,
    web: AncfWeb,
    treads: Vec<Frame>,
    mesh: TireMesh,
    nodes: Vec<TireNode>,
    // From the axes of each web as placed to those in which its elements were made.
    turns: Vec<Quat>,
    connections: Vec<AncfConnection>,
    contact: Option<ContactSurface>,
}

fn wheel_frame(f: Frame) -> WheelFrame {
    WheelFrame {
        position: f.position,
        rotation: f.rotation,
        ..WheelFrame::default()
    }
}

fn unit(q: Quat) -> bool {
    q.is_finite() && (q.norm() - 1.).abs() <= 1e-9
}

impl AncfBelt {
    fn reference_mesh(&self) -> TireMesh {
        let mut reference = self.mesh.clone();
        if self.web.element == AncfElementType::Ancf4 {
            let webs = reference.nodes.chunks_exact_mut(self.web.node_count());
            for (web, turn) in webs.zip(&self.turns) {
                for n in web {
                    n.position = turn.rotate(n.position);
                    n.slope = turn.rotate(n.slope);
                }
            }
        }
        reference
    }

    /// Add the connected nodes at their actual poses, preserving each element's
    /// flat reference configuration. Both the slope and the position constraints
    /// enter the same descriptor as the rigid joints and axle shafts.
    pub(super) fn install_mesh(
        &self,
        world: &mut crate::physics::System,
        treads: &[usize],
        compiled_quirks: bool,
    ) -> Option<usize> {
        use crate::fea::step::{Element, Mesh};
        let mut mesh = Mesh::new_mixed([0.; 3]).ok()?;
        mesh.set_compiled_quirks(compiled_quirks);
        for node in self.nodes() {
            let p = node.position;
            let d = node.slope;
            mesh.add_node(&[p.x, p.y, p.z, d.x, d.y, d.z], &[0.; 6], false)
                .ok()?;
        }
        let stock = self.web.elements == [3, 4];
        let reference = self.reference_mesh();
        for e in &reference.elements {
            let ShellElement::Ancf4(shell) =
                analysis::shell(&reference, e, &reference.materials).ok()?
            else {
                return None;
            };
            let element = Element::ShellAncf(shell);
            if stock {
                mesh.add_element_within(&e.nodes, element, 106 * 12).ok()?;
            } else {
                mesh.add_element(&e.nodes, element).ok()?;
            }
        }
        let id = if stock {
            world.add_stock_belt(mesh, treads.len())?
        } else {
            world.add_mesh(mesh)?
        };
        for c in self.connections() {
            let body = *treads.get(c.tread)?;
            let point = world.node_frame_link(id, c.node, body, None)?;
            let slope = world.node_slope_frame_link(id, c.node, body, None)?;
            world.add_mesh_link(id, point)?;
            world.add_mesh_link(id, slope)?;
        }
        Some(id)
    }

    /// Refresh the part frames and web positions from the installed system.
    pub(super) fn live_inertias(
        &self,
        world: &crate::physics::System,
        mesh_id: usize,
        treads: &[usize],
        compiled_quirks: bool,
    ) -> Option<Vec<PartInertia>> {
        let mesh = world.mesh(mesh_id)?;
        let mut belt = self.clone();
        for (frame, &id) in belt.treads.iter_mut().zip(treads) {
            let b = world.body(id)?;
            *frame = Frame::new(b.position, b.orientation);
        }
        for (i, node) in belt.mesh.nodes.iter_mut().enumerate() {
            let (q, _) = mesh.node(i)?;
            node.position = Vec3::new(q[0], q[1], q[2]);
            node.slope = Vec3::new(q[3], q[4], q[5]);
        }
        belt.inertias(compiled_quirks)
    }

    /// `ChTrackAssemblyBandANCF::Initialize` for an assembly at `location` in the chassis
    /// frame `chassis`: the belt around the sprocket, the idler and the road wheels. `None`
    /// for another kind of assembly, for wheels that the belt cannot wrap and for a mesh of
    /// more than [MAX_BELT_NODES] nodes.
    pub fn assemble(
        parts: &TrackAssemblyParts,
        chassis: Frame,
        location: Vec3,
        contact: AncfContact,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let layers = parts.description.web?;
        let TrackShoe::Band(shoe) = &parts.shoe else {
            return None;
        };
        if !unit(chassis.rotation) {
            return None;
        }
        // The layout needs time before the mesh is refused.
        Self::fits(shoe, parts.description.shoes.count)?;
        let layers = if compiled_quirks {
            layers.compiled()
        } else {
            layers
        };
        let layout = parts.band_spec(location)?.assemble()?;
        let frames: Option<Vec<_>> = layout
            .shoes
            .iter()
            .map(|f| Some([chassis * *f.first()?, chassis * *f.get(1)?]))
            .collect();
        Self::new(shoe, &layers, contact, chassis.rotation, &frames?)
    }

    fn fits(shoe: &BandShoe, count: usize) -> Option<()> {
        let web = shoe.ancf()?;
        let nodes = web.valid().then(|| web.node_count().checked_mul(count))??;
        (count >= 2 && nodes <= MAX_BELT_NODES).then_some(())
    }

    /// A belt of shoes at given world frames of the tread and of the centre of the web, each
    /// web joined to its own tread and to the next, the last web to the first tread
    /// (`ChTrackShoeBandANCF::Initialize` and `Connect`). `chassis` gives the axes in which
    /// `Construct` makes the webs. The 4-node elements keep them as their reference, which
    /// changes the stiffness matrix of a web that is turned against them (not its force):
    /// ChElementShellANCF_3423.cpp:923 joins the stress of the element axes with gradients in
    /// the reference axes. `None` for fewer than two shoes.
    pub fn new(
        shoe: &BandShoe,
        layers: &AncfLayers,
        contact: AncfContact,
        chassis: Quat,
        frames: &[[Frame; 2]],
    ) -> Option<Self> {
        Self::fits(shoe, frames.len())?;
        let BandWeb::Ancf(web) = shoe.web else {
            return None;
        };
        let good = |f: &Frame| f.position.is_finite() && unit(f.rotation);
        if !unit(chassis) || !shoe.valid() || !layers.valid() || !frames.iter().flatten().all(good)
        {
            return None;
        }
        let treads: Vec<Frame> = frames.iter().map(|f| f[0]).collect();
        let mut mesh = TireMesh {
            visual_shapes: Vec::new(),
            shell: match web.element {
                AncfElementType::Ancf4 => Shell::Ancf4,
                AncfElementType::Ancf8 => Shell::Ancf8,
            },
            nodes: Vec::new(),
            elements: Vec::new(),
            rim_nodes: Vec::new(),
            lug_links: Vec::new(),
            materials: [layers.rubber, layers.steel]
                .iter()
                .map(|m| Some(LayerMaterial::Ancf(Box::new(m.shell()?))))
                .collect::<Option<_>>()?,
            alpha: layers.damping,
            lug_material: None,
        };
        for f in frames {
            add_web(&mut mesh, shoe, &web, layers, f[1]);
        }
        let mut belt = Self {
            nodes: mesh.nodes.clone(),
            shoe: shoe.clone(),
            web,
            treads,
            turns: frames
                .iter()
                .map(|f| chassis * f[1].rotation.conjugate())
                .collect(),
            mesh,
            connections: Vec::new(),
            contact: None,
        };
        belt.connect()?;
        // ChElementShellANCF_3423::SetNodes keeps the flat web of Construct as its reference,
        // ChElementShellANCF_3833::SetupInitial takes the nodes as Connect leaves them.
        if web.element == AncfElementType::Ancf8 {
            belt.mesh.nodes.clone_from(&belt.nodes);
        }
        belt.contact = match contact {
            AncfContact::None => None,
            AncfContact::NodeCloud => Some(ContactSurface::Nodes(shoe.web_thickness / 2.)),
            AncfContact::TriangleMesh => Some(ContactSurface::Faces(
                belt.mesh.surface_faces(),
                shoe.web_thickness / 2.,
            )),
        };
        Some(belt)
    }

    // ChTrackShoeBandANCF::Connect of every shoe: the edge nodes take the Z axis of the tread
    // as slope, then the links fix them where they are.
    fn connect(&mut self) -> Option<()> {
        let (count, edge) = (self.web.node_count(), self.web.edge());
        for s in 0..self.treads.len() {
            for (tread, first) in [
                (s, s * count),
                ((s + 1) % self.treads.len(), (s + 1) * count - edge),
            ] {
                let frame = self.treads[tread];
                for node in first..first + edge {
                    self.nodes[node].slope = frame.transform_direction(Vec3::Z);
                    let RimConnection {
                        point, rotation, ..
                    } = RimConnection::new(node, &self.nodes[node], false, &wheel_frame(frame))
                        .ok()?;
                    self.connections.push(AncfConnection {
                        node,
                        tread,
                        point,
                        rotation,
                        fixed_curvature: self.web.constrain_curvature
                            && self.web.element == AncfElementType::Ancf8,
                    });
                }
            }
        }
        Some(())
    }

    /// `GetNumTrackShoes`.
    pub fn shoe_count(&self) -> usize {
        self.treads.len()
    }

    /// `GetTrackShoe`: the shoe that every place of the belt has.
    pub fn shoe(&self) -> &BandShoe {
        &self.shoe
    }

    /// The world frame of the tread of each shoe.
    pub fn treads(&self) -> &[Frame] {
        &self.treads
    }

    /// `GetMesh`: the webs of all shoes in shoe order, each with [AncfWeb::node_count] nodes.
    /// Its nodes are the unstressed shape. For 4-node elements every web is flat, as
    /// `Construct` gives it to the elements, and `Connect` then bends the edges
    /// ([Self::nodes]). For 8-node elements it is the bent shape, which the elements read
    /// when they are set up.
    pub fn mesh(&self) -> &TireMesh {
        &self.mesh
    }

    /// The nodes of the mesh as `Connect` leaves them: the slopes of the two edges of a web are
    /// the Z axes of the treads that hold them.
    pub fn nodes(&self) -> &[TireNode] {
        &self.nodes
    }

    /// The links of the webs: for each shoe the nodes of the edge at its own tread, then
    /// those at the next tread.
    pub fn connections(&self) -> &[AncfConnection] {
        &self.connections
    }

    /// The contact surface with the radius of half the web thickness.
    pub fn contact(&self) -> Option<&ContactSurface> {
        self.contact.as_ref()
    }

    /// The numbers printed by `Initialize`: elements, nodes, stored position-level
    /// coordinates and link rows. Shared nodes count once, including constrained curvature.
    pub fn counts(&self) -> [usize; 4] {
        // For ANCF slope and curvature nodes the position and velocity sizes coincide.
        let coordinates = self.mesh.nodes.iter().map(|n| n.kind.coordinates()).sum();
        [
            self.mesh.elements.len(),
            self.mesh.nodes.len(),
            coordinates,
            5 * self.connections.len(),
        ]
    }

    /// Sum of the element-local coordinates (the former third entry of [Self::counts]).
    /// A shared node contributes once for every shell incident on it.
    pub fn element_coordinates(&self) -> usize {
        let per_element = match self.web.element {
            AncfElementType::Ancf4 => 24,
            AncfElementType::Ancf8 => 72,
        };
        self.mesh.elements.len() * per_element
    }

    // The mesh of the web of shoe `s` alone.
    fn web_mesh(&self, s: usize) -> TireMesh {
        let nodes = self.web.node_count();
        let elements = self.web.elements[0] * self.web.elements[1];
        let first = s * nodes;
        TireMesh {
            visual_shapes: Vec::new(),
            nodes: self.mesh.nodes[first..first + nodes].to_vec(),
            elements: self.mesh.elements[s * elements..(s + 1) * elements]
                .iter()
                .map(|e| TireElement {
                    nodes: e.nodes.iter().map(|n| n - first).collect(),
                    ..e.clone()
                })
                .collect(),
            rim_nodes: Vec::new(),
            lug_links: Vec::new(),
            materials: self.mesh.materials.clone(),
            ..self.mesh
        }
    }

    /// `InitializeInertiaProperties` and `UpdateInertiaProperties` of every shoe: the mass of
    /// the tread and of the web of the description, and the centre of mass and the inertia of
    /// the tread with its web mesh. With `compiled_quirks` each shoe gets the mesh of the
    /// whole belt and its inertia about the world origin (see the module documentation).
    pub fn inertias(&self, compiled_quirks: bool) -> Option<Vec<PartInertia>> {
        let component = |mesh: &TireMesh| {
            let p = analysis::mass_properties(mesh, false).ok()?;
            let mut inertia = p.inertia;
            if !compiled_quirks {
                let steiner = composite::shift(p.mass, p.com);
                for (row, s) in inertia.iter_mut().zip(steiner) {
                    for (v, s) in row.iter_mut().zip(s) {
                        *v -= s;
                    }
                }
            }
            Some(Component {
                frame: Frame::new(p.com, Quat::IDENTITY),
                mass: p.mass,
                inertia,
                is_void: false,
            })
        };
        let whole = if compiled_quirks {
            Some(component(&self.mesh)?)
        } else {
            None
        };
        let one = |(s, &tread): (usize, &Frame)| {
            let web = match whole {
                Some(c) => c,
                None => component(&self.web_mesh(s))?,
            };
            let mass = self.shoe.tread_mass + self.shoe.web_mass;
            PartInertia::shoe(
                mass,
                tread,
                self.shoe.tread_mass,
                self.shoe.tread_inertia,
                web,
            )
        };
        self.treads.iter().enumerate().map(one).collect()
    }

    /// `ChTrackAssemblyBandANCF::AddVisualizationAssets`: the node speeds as colors on shrunk
    /// elements, the undeformed mesh as a wire frame, and dots at the nodes. Empty for
    /// `VisualizationType::NONE`, as after `RemoveVisualizationAssets`.
    pub fn visual_shapes(vis: VisualizationType) -> Vec<BeltShape> {
        if vis == VisualizationType::None {
            return Vec::new();
        }
        vec![
            BeltShape {
                surface: Some(fea::Settings {
                    data: fea::DataType::SpeedNorm,
                    range: [0., 5.5],
                    shrink: Some(0.85),
                    smooth: true,
                    ..fea::Settings::default()
                }),
                wireframe: false,
                node_dots: None,
            },
            BeltShape {
                surface: Some(fea::Settings {
                    undeformed: true,
                    ..fea::Settings::default()
                }),
                wireframe: true,
                node_dots: None,
            },
            BeltShape {
                surface: None,
                wireframe: false,
                node_dots: Some(0.004),
            },
        ]
    }
}

// ChTrackShoeBandANCF::Construct with the node positions of Initialize: `frame` is the centre
// of the web with X along the belt and Z through the layers.
fn add_web(mesh: &mut TireMesh, shoe: &BandShoe, web: &AncfWeb, layers: &AncfLayers, frame: Frame) {
    let base = mesh.nodes.len();
    let [nx, ny] = web.elements;
    let order = web.order();
    let [x, y, z] = [Vec3::X, Vec3::Y, Vec3::Z].map(|a| frame.transform_direction(a));
    let corner = frame.position - 0.5 * shoe.web_length * x - 0.5 * shoe.belt_width * y;
    let dx = shoe.web_length / (order * nx) as f64;
    let dy = shoe.belt_width / (order * ny) as f64;
    for i in 0..=order * nx {
        for j in 0..=order * ny {
            // An 8-node element has no node at its centre.
            if order == 2 && i % 2 == 1 && j % 2 == 1 {
                continue;
            }
            mesh.nodes.push(TireNode {
                kind: match web.element {
                    AncfElementType::Ancf4 => NodeKind::Slope,
                    AncfElementType::Ancf8 => NodeKind::SlopeCurvature,
                },
                position: corner + i as f64 * dx * x + j as f64 * dy * y,
                slope: z,
                curvature: Vec3::ZERO,
                rotation: Quat::IDENTITY,
                velocity: Vec3::ZERO,
                slope_velocity: Vec3::ZERO,
                curvature_velocity: Vec3::ZERO,
                angular_velocity: Vec3::ZERO,
            });
        }
    }
    let rubber = (shoe.web_thickness - web.steel_thickness) / 2.;
    let layer = |thickness, angle: f64, material| Layer {
        thickness,
        angle_deg: angle.to_degrees(),
        material,
    };
    let stack = vec![
        layer(rubber, layers.angles[0], 0),
        layer(web.steel_thickness, layers.angles[1], 1),
        layer(rubber, layers.angles[2], 0),
    ];
    for i in 0..nx {
        for j in 0..ny {
            mesh.elements.push(TireElement {
                nodes: web
                    .element_nodes(i, j)
                    .into_iter()
                    .map(|n| base + n)
                    .collect(),
                region: Region::Tread,
                lengths: [order as f64 * dx, order as f64 * dy],
                layers: stack.clone(),
            });
        }
    }
}

#[derive(Clone, Debug)]
enum Webs {
    Four(Mesh<shell_ancf::Element>),
    Eight(Mesh<Solid>),
}

macro_rules! webs {
    ($webs:expr, $mesh:ident => $body:expr) => {
        match $webs {
            Webs::Four($mesh) => $body,
            Webs::Eight($mesh) => $body,
        }
    };
}

/// A belt in motion: the treads as rigid bodies and the webs as shells, joined by the links of
/// [AncfBelt::connections], without wheels and contacts.
#[derive(Clone, Debug)]
pub struct AncfMotion {
    webs: Webs,
    /// The body of tread 0; the others follow.
    first_tread: usize,
    treads: usize,
    /// Connections of a web edge.
    edge: usize,
    compiled_quirks: bool,
}

impl AncfMotion {
    /// The belt at rest in its shape after `Connect`, with the stress of the bent webs
    /// (4-node elements), under `gravity` in m/s². A tread with its flag in `fixed` does not move. `None` for a
    /// belt with fixed edge curvatures, which the mesh solver does not hold, for a wrong
    /// number of flags and for a belt that is too large for the solver.
    pub fn new(
        belt: &AncfBelt,
        gravity: Vec3,
        fixed: &[bool],
        compiled_quirks: bool,
    ) -> Option<Self> {
        if fixed.len() != belt.treads.len()
            || !gravity.is_finite()
            || belt.connections.iter().any(|c| c.fixed_curvature)
        {
            return None;
        }
        let webs = match belt.web.element {
            AncfElementType::Ancf4 => Webs::Four(solver(belt, gravity, fixed, |e| match e {
                ShellElement::Ancf4(e) => Some(*e),
                _ => None,
            })?),
            AncfElementType::Ancf8 => Webs::Eight(solver(belt, gravity, fixed, |e| match e {
                ShellElement::Ancf8(e) => Some(*e),
                _ => None,
            })?),
        };
        let mut motion = Self {
            webs,
            first_tread: belt.mesh.nodes.len(),
            treads: belt.treads.len(),
            edge: belt.web.edge(),
            compiled_quirks,
        };
        webs!(&mut motion.webs, m => m.set_compiled_quirks(compiled_quirks));
        Some(motion)
    }

    /// One step of `ChTimestepperEulerImplicitLinearized` with a direct solver. False, with
    /// the belt unchanged, when the step fails.
    pub fn step(&mut self, dt: f64) -> bool {
        webs!(&mut self.webs, m => m.step_chrono_implicit(dt).is_ok())
    }

    /// The time in s.
    pub fn time(&self) -> f64 {
        webs!(&self.webs, m => m.time())
    }

    /// The world frame of the tread of shoe `s`.
    pub fn tread(&self, s: usize) -> Option<Frame> {
        let id = (s < self.treads).then_some(self.first_tread + s)?;
        let (x, _) = webs!(&self.webs, m => m.node(id))?;
        let &[px, py, pz, w, i, j, k] = x else {
            return None;
        };
        Some(Frame::new(Vec3::new(px, py, pz), Quat::new(w, i, j, k)))
    }

    /// The coordinates of a web node: position, slope and, for 8-node elements, curvature.
    pub fn node(&self, n: usize) -> Option<&[f64]> {
        let id = (n < self.first_tread).then_some(n)?;
        Some(webs!(&self.webs, m => m.node(id))?.0)
    }

    /// `ChTrackShoeBandANCF::GetTension`: the force in N that the web of shoe `s` applies to
    /// its tread, in the tread frame: the sum over the nodes of that edge, or with
    /// `compiled_quirks` the force of the first node alone.
    pub fn tension(&self, s: usize) -> Option<Vec3> {
        if s >= self.treads {
            return None;
        }
        let nodes = if self.compiled_quirks { 1 } else { self.edge };
        // Two links for each node, and two edges for each web.
        let first = 4 * self.edge * s;
        let mut force = Vec3::ZERO;
        for k in 0..nodes {
            let &[x, y, z] = webs!(&self.webs, m => m.reactions(first + 2 * k))? else {
                return None;
            };
            force -= Vec3::new(x, y, z);
        }
        Some(force)
    }
}

// The mesh of the web nodes and the treads, in that order, with the shells and the links.
fn solver<E: Element>(
    belt: &AncfBelt,
    gravity: Vec3,
    fixed: &[bool],
    pick: impl Fn(ShellElement) -> Option<E>,
) -> Option<Mesh<E>> {
    let a = |v: Vec3| [v.x, v.y, v.z];
    let mut mesh = Mesh::new_mixed(a(gravity)).ok()?;
    for n in &belt.nodes {
        let x = [n.position, n.slope, n.curvature].map(a);
        let x = &x.as_flattened()[..n.kind.coordinates()];
        mesh.add_node(x, &vec![0.; x.len()], false).ok()?;
    }
    let first = belt.mesh.nodes.len();
    let j = belt.shoe.tread_inertia;
    for (f, &fixed) in belt.treads.iter().zip(fixed) {
        let q = f.rotation;
        let id = mesh
            .add_rotation_node(a(f.position), [q.w, q.x, q.y, q.z], [0.; 3], [0.; 3], fixed)
            .ok()?;
        let inertia = [[j.x, 0., 0.], [0., j.y, 0.], [0., 0., j.z]];
        mesh.set_node_mass(id, belt.shoe.tread_mass, inertia).ok()?;
    }
    let reference = belt.reference_mesh();
    for e in &reference.elements {
        let shell = analysis::shell(&reference, e, &reference.materials).ok()?;
        mesh.add_element(&e.nodes, pick(shell)?).ok()?;
    }
    for c in &belt.connections {
        let body = first + c.tread;
        let position = mesh.node_frame_link(c.node, body, None).ok()?;
        mesh.add_link(position).ok()?;
        let slope = mesh.node_slope_frame_link(c.node, body, None).ok()?;
        mesh.add_link(slope).ok()?;
    }
    Some(mesh)
}

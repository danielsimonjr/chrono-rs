//! The primitive visualization shapes of a track assembly: what the `AddVisualizationAssets` of
//! `ChSprocket`, `ChDoubleTrackWheel`, `ChSingleTrackWheel`, `ChTranslationalIdler`,
//! `ChDistanceIdler`, `ChTranslationalDamperSuspension`, `ChRotationalDamperSuspension`,
//! `ChTrackShoeSegmented`, `ChTrackShoeDoublePin`, `ChTrackShoeBand` and `ChTrackShoeBandBushing`
//! add to the bodies and links with `VisualizationType::PRIMITIVES`.
//!
//! The shapes are values in the axes of their body, for any renderer. A drawing without them is a
//! drawing of another value, so the `RemoveVisualizationAssets` of C++ has no counterpart. The mesh
//! files of `VisualizationType::MESH` stay with the caller, who names and reads them. Lengths are in m.
use super::{
    damper::Shock, idler::Tensioner, shoe::ShapeKind, BandShoe, DoublePinShoeSpec, ShockLink,
    SprocketProfile, TensionerLink, TrackAssembly, TrackAssemblyParts, TrackShoe, TrackSprocket,
    TrackWheel,
};
use crate::{
    chrono_io::utils::{write_mesh_povray, PovMesh},
    color::Color,
    math::{Frame, Quat, Vec3},
    surface::{ConnectedAsset, TriangleMesh},
};
use core::f64::consts::FRAC_PI_2;

/// A diffuse color: red, green and blue in [0, 1], as the `float` values of `ChColor`.
pub type Rgb = [f32; 3];

/// Two points of a cylinder nearer than this squared distance (m²) draw nothing.
const THRESHOLD: f64 = 1e-6;

/// The shape of a [VisualPart], in the axes of its body.
#[derive(Clone, Debug, PartialEq)]
pub enum VisualShape {
    Sphere {
        center: Vec3,
        radius: f64,
    },
    /// A box with its edge lengths.
    Box {
        frame: Frame,
        size: Vec3,
    },
    /// A cylinder between the centres of its two end faces.
    Cylinder {
        ends: [Vec3; 2],
        radius: f64,
    },
    /// The outline of a sprocket in the XY plane of the frame, as a path of `pieces` segments
    /// and arcs ([super::DoublePinSprocket::profile], [TrackSprocket::band_profile]).
    Outline {
        frame: Frame,
        pieces: usize,
    },
    /// A triangle mesh.
    Mesh {
        vertices: Vec<Vec3>,
        faces: Vec<[usize; 3]>,
    },
}

/// A shape of a body, with its color where Chrono sets one.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualPart {
    /// Body index of the system.
    pub body: usize,
    pub shape: VisualShape,
    pub color: Option<Rgb>,
}

/// The drawing of a link between its two points.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum VisualLink {
    /// A line (`ChVisualShapeSegment`).
    Segment,
    /// A coil (`ChVisualShapeSpring`).
    Spring {
        radius: f64,
        resolution: usize,
        turns: f64,
    },
}

/// The parts to draw (`ChTrackAssembly::SetSprocketVisualizationType` and its siblings, with
/// `true` for `PRIMITIVES` and `false` for `NONE`). The default draws nothing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct VisualSelection {
    pub sprocket: bool,
    pub idler: bool,
    pub suspension: bool,
    pub idler_wheel: bool,
    pub road_wheel: bool,
    pub roller: bool,
    pub shoe: bool,
}

impl VisualSelection {
    /// Every part.
    pub const ALL: Self = Self {
        sprocket: true,
        idler: true,
        suspension: true,
        idler_wheel: true,
        road_wheel: true,
        roller: true,
        shoe: true,
    };
}

/// The drawing of a track assembly.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TrackVisuals {
    /// The body shapes in body order, and in the order of Chrono for one body.
    pub parts: Vec<VisualPart>,
    /// The drawing of the idler tensioner.
    pub tensioner: Option<VisualLink>,
    /// The drawing of the shock of each suspension.
    pub shocks: Vec<Option<VisualLink>>,
}

fn cylinder(a: Vec3, b: Vec3, radius: f64) -> VisualShape {
    VisualShape::Cylinder {
        ends: [a, b],
        radius,
    }
}

/// A cylinder between two points unless they coincide.
fn rod(a: Vec3, b: Vec3, radius: f64) -> Option<VisualShape> {
    let d = a - b;
    (d.dot(d) > THRESHOLD).then(|| cylinder(a, b, radius))
}

fn plain_box(center: Vec3, size: Vec3) -> VisualShape {
    VisualShape::Box {
        frame: Frame::new(center, Quat::IDENTITY),
        size,
    }
}

impl TrackSprocket {
    /// `ChSprocket::AddVisualizationAssets`: the outline of both gears.
    pub fn visual_shapes(&self) -> [VisualShape; 2] {
        let per_tooth = match self.profile {
            SprocketProfile::SinglePin { .. } => 3,
            SprocketProfile::DoublePin { .. } => 7,
            SprocketProfile::Band { .. } => 4,
        };
        [0.5, -0.5].map(|side| VisualShape::Outline {
            frame: Frame::new(
                Vec3::new(0., side * self.separation, 0.),
                Quat::from_axis_angle(Vec3::X, FRAC_PI_2),
            ),
            pieces: per_tooth * self.teeth,
        })
    }
}

impl TrackWheel {
    /// `AddVisualizationAssets` of `ChDoubleTrackWheel` (two rims) and `ChSingleTrackWheel`.
    pub fn visual_shapes(&self) -> Vec<VisualShape> {
        let at = |y: f64| Vec3::new(0., y / 2., 0.);
        if self.double {
            [1., -1.]
                .map(|s| cylinder(at(s * self.width), at(s * self.gap), self.radius))
                .to_vec()
        } else {
            vec![cylinder(at(self.width), at(-self.width), self.radius)]
        }
    }
}

impl super::Idler {
    /// `AddVisualizationAssets` of `ChTranslationalIdler` and `ChDistanceIdler`: the shapes of
    /// the carrier with their color.
    pub fn visual_shapes(&self) -> Vec<(VisualShape, Option<Rgb>)> {
        let r = self.carrier_vis_radius;
        // The carrier frame is the idler frame at the centre of mass.
        let local = |p: Vec3| p - self.carrier_com;
        let (wheel, pin) = (local(self.carrier_wheel), local(self.carrier_chassis));
        match self.tensioner {
            Tensioner::Spring { .. } => {
                let mut out = Vec::new();
                out.extend(rod(wheel, Vec3::ZERO, r));
                out.extend(rod(Vec3::ZERO, pin, r));
                out.push(VisualShape::Box {
                    frame: Frame::new(pin, Quat::from_axis_angle(Vec3::Y, self.pitch_angle)),
                    size: Vec3::new(6. * r, 2. * r, 2. * r),
                });
                out.into_iter().map(|s| (s, None)).collect()
            }
            Tensioner::Distance { carrier, .. } => {
                let motor = local(carrier);
                let across = |p: Vec3, scale: f64| {
                    let [a, b] = [-r, r].map(|y| Vec3::new(p.x, y, p.z));
                    cylinder(a, b, scale * r)
                };
                let middle = |p: Vec3| Vec3::new(p.x, 0., p.z);
                [
                    across(pin, 3.),
                    across(wheel, 2.),
                    cylinder(middle(pin), middle(wheel), r),
                    cylinder(middle(wheel), middle(motor), r),
                ]
                .map(|s| (s, Some([0.6, 0.2, 0.6])))
                .to_vec()
            }
        }
    }

    /// The drawing of the tensioner: a coil for the spring, a line for the actuator.
    pub fn visual_link(&self) -> VisualLink {
        match self.tensioner {
            Tensioner::Spring { .. } => VisualLink::Spring {
                radius: 0.06,
                resolution: 150,
                turns: 15.,
            },
            Tensioner::Distance { .. } => VisualLink::Segment,
        }
    }
}

impl super::DamperSuspension {
    /// `AddVisualizationAssets` of `ChTranslationalDamperSuspension` and
    /// `ChRotationalDamperSuspension`: the shapes of the arm.
    pub fn visual_shapes(&self) -> Option<Vec<VisualShape>> {
        let r = self.arm_radius;
        let pose = self.arm_pose(Frame::IDENTITY, Vec3::ZERO)?;
        let local = |p: Vec3| pose.arm.inverse_transform_point(p);
        let (origin, arm) = (local(Vec3::ZERO), local(self.arm_com));
        let (wheel, pin) = (local(self.arm_wheel), local(self.arm_chassis));
        let across = pose.arm.rotation.conjugate().rotate(Vec3::Y) * r;
        let mut out = Vec::new();
        out.extend(rod(arm, wheel, r));
        out.extend(rod(arm, pin, r));
        if let Shock::Translational { arm: shock, .. } = self.shock {
            out.extend(rod(arm, local(shock), 0.75 * r));
        }
        out.push(cylinder(pin - across, pin + across, 1.5 * r));
        // The spindle ends one radius beyond the wheel pin.
        let spindle = wheel - origin;
        if spindle.dot(spindle) > THRESHOLD {
            let end = wheel + spindle * (r / spindle.norm());
            out.push(cylinder(origin, end, r));
        }
        Some(out)
    }
}

/// The colors of the boxes and of the spheres and cylinders of segmented shoe `index`
/// (`ChTrackShoeSegmented::AddVisualizationAssets`).
fn shoe_colors(index: usize) -> [Rgb; 2] {
    match index {
        0 => [[0.6, 0.3, 0.3], [0.4, 0.1, 0.1]],
        i if i % 2 == 0 => [[0.3, 0.6, 0.3], [0.1, 0.4, 0.1]],
        _ => [[0.3, 0.3, 0.6], [0.1, 0.1, 0.4]],
    }
}

/// The primitives of a shoe description as shapes, spheres first, then boxes, then cylinders.
/// Hulls and meshes are not primitives.
fn primitives(list: &[ShapeKind], index: usize) -> Vec<(VisualShape, Rgb)> {
    let [boxes, round] = shoe_colors(index);
    let mut out = [Vec::new(), Vec::new(), Vec::new()];
    for kind in list {
        match *kind {
            ShapeKind::Sphere { center, radius } => {
                out[0].push((VisualShape::Sphere { center, radius }, round));
            }
            ShapeKind::Box {
                center,
                rotation,
                size,
            } => {
                let frame = Frame::new(center, rotation);
                out[1].push((VisualShape::Box { frame, size }, boxes));
            }
            ShapeKind::Cylinder {
                center,
                axis,
                radius,
                length,
            } => {
                let half = axis.normalized() * (length / 2.);
                out[2].push((cylinder(center - half, center + half, radius), round));
            }
            ShapeKind::Hull { .. } | ShapeKind::Mesh { .. } => {}
        }
    }
    out.concat()
}

impl super::TrackShoe {
    /// The shapes of the bodies of the pin shoe file `text`, which `self` was read from: the shoe,
    /// then its connectors (`ChTrackShoeSegmented::AddVisualizationAssets`,
    /// `ChTrackShoeDoublePin::AddVisualizationAssets`). With `collision` the shoe has the shapes
    /// of its contact, else the primitives of the file. `None` for a band shoe.
    pub(crate) fn pin_shoe_visuals(
        &self,
        text: &str,
        collision: bool,
    ) -> Option<Vec<Vec<VisualShape>>> {
        let (contact, connectors) = match self {
            Self::SinglePin(shoe) => (&shoe.contact, Vec::new()),
            Self::DoublePin(spec) => {
                let (shapes, _) = spec.connector_visual_shapes();
                let two = spec.shoe.topology == super::DoublePinTopology::TwoConnectors;
                (&spec.contact, vec![shapes; 1 + usize::from(two)])
            }
            Self::Band(_) => return None,
        };
        let drawn = if collision {
            contact.shapes.iter().map(|s| s.kind.clone()).collect()
        } else {
            ShapeKind::visual_primitives(text, contact)?
        };
        let shoe = primitives(&drawn, 0).into_iter().map(|(shape, _)| shape);
        let mut out = vec![shoe.collect()];
        out.extend(connectors);
        Some(out)
    }
}

impl DoublePinShoeSpec {
    /// `AddConnectorVisualization1` and `AddConnectorVisualization2`: the shapes of one connector
    /// body, two end caps and a box per connector, and their color.
    pub fn connector_visual_shapes(&self) -> (Vec<VisualShape>, Option<Rgb>) {
        let two = self.shoe.topology == super::DoublePinTopology::TwoConnectors;
        let (length, radius) = (self.shoe.connector_length, self.shoe.connector_radius);
        let half = self.connector_width / 2.;
        let mut out = Vec::new();
        for side in if two { &[0.][..] } else { &[0.5, -0.5] } {
            let y = side * self.shoe.width;
            for x in [-length / 2., length / 2.] {
                let [a, b] = [y - half, y + half].map(|y| Vec3::new(x, y, 0.));
                out.push(cylinder(a, b, radius));
            }
            let size = Vec3::new(length, self.connector_width, 2. * radius);
            out.push(plain_box(Vec3::new(0., y, 0.), size));
        }
        (out, (!two).then_some([1., 0.68, 0.2]))
    }
}

impl BandShoe {
    /// `ChTrackShoeBand::AddShoeVisualization`: the guide pin, the main box and the pad of the
    /// tread, its hinge, and the two teeth ([Self::tooth_mesh]).
    pub fn visual_shapes(&self) -> Option<Vec<VisualShape>> {
        let mut out: Vec<_> = self
            .contact_boxes()
            .iter()
            .map(|b| plain_box(b.center, b.size))
            .collect();
        out.push(self.hinge(self.tooth_base_length / 2.));
        let y = self.belt_width / 2. - self.tooth_width / 2.;
        out.push(self.tooth_mesh(y)?);
        out.push(self.tooth_mesh(-y)?);
        Some(out)
    }

    /// `ChTrackShoeBandBushing::AddWebVisualization`: the box of a web segment and its hinge.
    pub fn web_visual_shapes(&self) -> [VisualShape; 2] {
        let web = self.web_contact_box();
        [plain_box(web.center, web.size), self.hinge(web.size.x / 2.)]
    }

    /// `ChTrackShoeBand::GetColor`: the color of shoe `index`.
    pub fn color(index: usize) -> Rgb {
        match index {
            0 => [0.7, 0.4, 0.4],
            i if i % 2 == 0 => [0.4, 0.7, 0.4],
            _ => [0.4, 0.4, 0.7],
        }
    }

    /// The two teeth of the tread as meshes with the normals of `ToothMesh`: +Y and -Y for the faces, and those of the
    /// profile points for the tooth surface. `None` when the tooth has no profile.
    pub fn tread_meshes(&self) -> Option<[ConnectedAsset; 2]> {
        let (_, profile) = self.profile_points()?;
        let n = profile.len();
        let mut normals = vec![Vec3::Y, Vec3::new(0., -1., 0.)];
        normals.extend(profile.iter().map(|p| Vec3::new(p[0], 0., p[1])));
        let mut indices = vec![[Some(0); 3]; n - 1];
        indices.resize(2 * (n - 1), [Some(1); 3]);
        for i in 2..=n {
            indices.push([i, i, i + 1].map(Some));
            indices.push([i, i + 1, i + 1].map(Some));
        }
        let tooth = |y: f64| {
            let VisualShape::Mesh { vertices, faces } = self.tooth_mesh(y)? else {
                return None;
            };
            let mut mesh = ConnectedAsset::from_mesh(TriangleMesh::new(vertices, faces).ok()?);
            (mesh.normals, mesh.normal_indices) = (normals.clone(), indices.clone());
            Some(mesh)
        };
        let y = self.belt_width / 2. - self.tooth_width / 2.;
        Some([tooth(y)?, tooth(-y)?])
    }

    /// `WriteTreadVisualizationMesh`: the text of the Wavefront file of the tread, which C++ names after
    /// `GetTreadVisualizationMeshName`.
    pub fn tread_wavefront(&self) -> Option<String> {
        ConnectedAsset::write_wavefront(&self.tread_meshes()?)
    }

    /// `ExportTreadVisualizationMeshPovray`: the text of the PovRay include file of the tread, in white. `None` for a
    /// mesh name that is not an identifier, as the names with spaces of the JSON files: C++ writes those too, but
    /// PovRay cannot read the file.
    pub fn tread_povray(&self, name: &str) -> Option<String> {
        let mesh = ConnectedAsset::merge(&self.tread_meshes()?)?;
        let mesh = PovMesh {
            vertices: mesh.mesh.vertices(),
            normals: &mesh.normals,
            faces: mesh.mesh.faces(),
        };
        let white = Color::new(1., 1., 1.);
        write_mesh_povray(&mesh, name, white, Vec3::ZERO, Quat::IDENTITY, false)
    }

    /// A rod across the belt at `x`, a quarter of the web thickness in radius, that stands out by
    /// its diameter on each side.
    fn hinge(&self, x: f64) -> VisualShape {
        let r = self.web_thickness / 4.;
        let y = self.belt_width / 2. + 2. * r;
        cylinder(Vec3::new(x, -y, 0.), Vec3::new(x, y, 0.), r)
    }

    /// `ChTrackShoeBand::ToothMesh`: a tooth of the tooth width centred at `y`. The vertices are
    /// the middle of the base and the profile points of the +Y face, then of the -Y face; the
    /// triangles are those of the two faces, then of the tooth surface. `None` when the tooth
    /// has no profile.
    pub fn tooth_mesh(&self, y: f64) -> Option<VisualShape> {
        let (points, _) = self.profile_points()?;
        let n = points.len();
        let mut vertices = Vec::with_capacity(2 * (n + 1));
        for side in [0.5, -0.5] {
            let y = y + side * self.tooth_width;
            vertices.push(Vec3::new(0., y, self.web_thickness / 2.));
            vertices.extend(points.iter().map(|p| Vec3::new(p[0], y, p[1])));
        }
        let other = n + 1;
        let mut faces = Vec::with_capacity(4 * (n - 1));
        for start in [0, other] {
            faces.extend((1..n).map(|i| [start, start + i, start + i + 1]));
        }
        for i in 1..n {
            faces.push([i, i + other, i + 1 + other]);
            faces.push([i, i + 1 + other, i + 1]);
        }
        Some(VisualShape::Mesh { vertices, faces })
    }
}

impl TrackAssembly {
    /// The shapes of the selected parts of this assembly, built from `parts`. `None` when
    /// `parts` does not describe it.
    pub fn visuals(
        &self,
        parts: &TrackAssemblyParts,
        select: VisualSelection,
    ) -> Option<TrackVisuals> {
        if parts.suspensions.len() != self.arms.len() || parts.rollers.len() != self.rollers.len() {
            return None;
        }
        let mut out = TrackVisuals {
            shocks: vec![None; self.arms.len()],
            ..TrackVisuals::default()
        };
        let mut add = |body: usize, shape: VisualShape, color: Option<Rgb>| {
            out.parts.push(VisualPart { body, shape, color });
        };
        if select.sprocket {
            for shape in parts.sprocket.visual_shapes() {
                add(self.sprocket, shape, Some([1., 0., 0.]));
            }
        }
        for (i, p) in parts.suspensions.iter().enumerate() {
            if select.suspension {
                for shape in p.suspension.visual_shapes()? {
                    add(self.arms[i], shape, None);
                }
                if let Some(ShockLink::Spring(_)) = self.shocks[i] {
                    out.shocks[i] = Some(VisualLink::Segment);
                }
            }
            if select.road_wheel {
                for shape in p.wheel.visual_shapes() {
                    add(self.road_wheels[i], shape, None);
                }
            }
        }
        if select.idler {
            for (shape, color) in parts.idler.visual_shapes() {
                add(self.carrier, shape, color);
            }
            let spring = matches!(self.tensioner, TensionerLink::Spring(_));
            let link = parts.idler.visual_link();
            if spring != matches!(link, VisualLink::Spring { .. }) {
                return None;
            }
            out.tensioner = Some(link);
        }
        if select.idler_wheel {
            for shape in parts.idler_wheel.visual_shapes() {
                add(self.idler_wheel, shape, None);
            }
        }
        if select.roller {
            for (&body, wheel) in self.rollers.iter().zip(&parts.rollers) {
                for shape in wheel.visual_shapes() {
                    add(body, shape, None);
                }
            }
        }
        if select.shoe {
            for (i, (&shoe, links)) in self.shoes.iter().zip(&self.connectors).enumerate() {
                match &parts.shoe {
                    TrackShoe::SinglePin(_) | TrackShoe::DoublePin(_) => {
                        for (shape, color) in primitives(&parts.shoe_primitives, i) {
                            add(shoe, shape, Some(color));
                        }
                        if let TrackShoe::DoublePin(spec) = &parts.shoe {
                            let (shapes, color) = spec.connector_visual_shapes();
                            for &body in links {
                                for shape in &shapes {
                                    add(body, shape.clone(), color);
                                }
                            }
                        }
                    }
                    TrackShoe::Band(band) => {
                        for shape in band.visual_shapes()? {
                            add(shoe, shape, None);
                        }
                        for &body in links {
                            for shape in band.web_visual_shapes() {
                                add(body, shape, None);
                            }
                        }
                    }
                }
            }
        }
        Some(out)
    }
}

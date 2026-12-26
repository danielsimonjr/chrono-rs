// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChExtruderBeamEuler` and `ChExtruderBeamIGA` of `ChBuilderBeam.h`: the
//! nodes, elements, motor frames and contact nodes of a beam that grows out
//! of an outlet with a prescribed speed.
mod mesh;
use crate::math::{Quat, Vec3};
pub use mesh::{ExtrudedSection, MeshExtruder};

/// The most nodes of one extruder.
pub const MAX_NODES: usize = 1 << 16;
/// The highest order of an IGA extruder.
pub const MAX_ORDER: usize = 10;

/// A node of the extruded beam as the extruder last set it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExtrudedNode {
    /// Position, m.
    pub position: Vec3,
    pub rotation: Quat,
    /// The extrusion velocity along the axis of the outlet, m/s.
    pub velocity: Vec3,
    /// The position of the reference frame `GetX0`, m. Its rotation is the
    /// identity: the reference beam lies along the z axis.
    pub reference: Vec3,
}

/// An element of the extruded beam.
#[derive(Clone, Debug, PartialEq)]
pub struct ExtrudedElement {
    /// Nodes A and B of a `ChElementBeamEuler`, or the `order + 1` control
    /// nodes of a `ChElementBeamIGA`. The first is the newest.
    pub nodes: Vec<usize>,
    /// The `2 order + 2` knots of `GetKnotSequence`; none for Euler beams.
    pub knots: Vec<f64>,
}

/// The `ChLinkMotorLinearSpeed` between the newest node and the ground. It
/// locks every other motion of the node.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExtruderMotor {
    /// The driven node.
    pub node: usize,
    /// The origin (m) and rotation of both frames of the motor at its last
    /// `Initialize`; the z axis is the axis of the motor.
    pub position: Vec3,
    pub rotation: Quat,
    /// `GetMotionOffset`, m.
    pub offset: f64,
    /// The value of the constant speed function, m/s.
    pub speed: f64,
}

/// What an `Update` added and changed.
#[derive(Clone, Debug, PartialEq)]
pub struct Extrusion {
    /// The new node.
    pub node: usize,
    /// The new element. The first IGA element needs `order + 1` nodes.
    pub element: Option<usize>,
    /// Nodes that the first IGA element puts in a straight row, at the
    /// positions of [`BeamExtruder::nodes`]. The new node leads.
    pub moved: Vec<usize>,
    /// Older elements with new knots, which need another `SetupInitial`.
    pub changed: Vec<usize>,
}

/// `ChExtruderBeamEuler` and `ChExtruderBeamIGA`.
///
/// Like the other builders, the extruder returns the layout and leaves the
/// mesh to its owner, which is [`MeshExtruder`] or your own: insert the first node and the motor after
/// [`BeamExtruder::euler`] or [`BeamExtruder::iga`], call [`BeamExtruder::update`] with the position of
/// the newest node after every step, then insert what [`Extrusion`] names and
/// move the motor.
///
/// With `compiled_quirks` it follows two defects of ChBuilderBeam.cpp:
/// - a new node lies at the outlet position plus its place in the world
///   (lines 749 and 863), which counts the outlet position twice. The default
///   puts it on the axis of the outlet;
/// - the nodes of an IGA beam before its first element get no contact node
///   (line 955), except the one of `SetContact`. The default adds every node.
#[derive(Clone, Debug, PartialEq)]
pub struct BeamExtruder {
    order: usize,
    length: f64,
    speed: f64,
    outlet: (Vec3, Quat),
    compiled_quirks: bool,
    nodes: Vec<ExtrudedNode>,
    elements: Vec<ExtrudedElement>,
    motor: ExtruderMotor,
    contact: Option<(f64, Vec<usize>)>,
}

impl BeamExtruder {
    /// An extruder of Euler beams of `length` (m) at an outlet, whose z axis
    /// is the direction of the extrusion, with `speed` in m/s. `None` for a
    /// length that is not positive, a rotation that is not a unit quaternion
    /// (to 1e-9) or numbers that are not finite.
    pub fn euler(
        length: f64,
        outlet: (Vec3, Quat),
        speed: f64,
        compiled_quirks: bool,
    ) -> Option<Self> {
        Self::new(0, length, outlet, speed, compiled_quirks)
    }

    /// An extruder of IGA beams with an order of 1 to [`MAX_ORDER`].
    pub fn iga(
        order: usize,
        length: f64,
        outlet: (Vec3, Quat),
        speed: f64,
        compiled_quirks: bool,
    ) -> Option<Self> {
        (1..=MAX_ORDER).contains(&order).then_some(())?;
        Self::new(order, length, outlet, speed, compiled_quirks)
    }

    // Order 0 stands for the Euler beams.
    fn new(
        order: usize,
        length: f64,
        outlet: (Vec3, Quat),
        speed: f64,
        compiled_quirks: bool,
    ) -> Option<Self> {
        let (position, rotation) = outlet;
        (length > 0. && length.is_finite() && speed.is_finite()).then_some(())?;
        (position.is_finite() && rotation.is_finite()).then_some(())?;
        ((rotation.norm() - 1.).abs() <= 1e-9).then_some(())?;
        let velocity = rotation.rotate(Vec3::Z * speed);
        velocity.is_finite().then_some(())?;
        Some(Self {
            order,
            length,
            speed,
            outlet,
            compiled_quirks,
            nodes: vec![ExtrudedNode {
                position,
                rotation,
                velocity,
                reference: Vec3::ZERO,
            }],
            elements: Vec::new(),
            motor: ExtruderMotor {
                node: 0,
                position,
                rotation,
                offset: length,
                speed,
            },
            contact: None,
        })
    }

    /// `SetContact`: start a contact node cloud with the newest node. Later
    /// nodes join it. `radius` is the one of the spheres in m; the material
    /// belongs to the `ChContactSurfaceNodeCloud` of the owner. A second call
    /// starts another cloud. `None`, with nothing changed, for a radius that
    /// is not positive and finite.
    pub fn set_contact(&mut self, radius: f64) -> Option<()> {
        (radius > 0. && radius.is_finite()).then_some(())?;
        self.contact = Some((radius, vec![self.nodes.len() - 1]));
        Some(())
    }

    /// `Update`: `newest` is the present position of the newest node, m. When
    /// it reached the outlet, a node follows one element length behind it,
    /// with an element between them (an IGA element over the last
    /// `order + 1` nodes). `Ok(None)` before that. `Err(())` with nothing
    /// changed for a position that is not finite or beyond [`MAX_NODES`].
    #[allow(clippy::result_unit_err)]
    pub fn update(&mut self, newest: Vec3) -> Result<Option<Extrusion>, ()> {
        let (origin, rotation) = self.outlet;
        let reached = rotation.rotate_back(newest - origin).z;
        if !reached.is_finite() {
            return Err(());
        }
        if reached < 0. {
            return Ok(None);
        }
        let mut position = origin + rotation.rotate(Vec3::Z * (reached - self.length));
        if self.compiled_quirks {
            position = origin + position;
        }
        let node = self.nodes.len();
        if node >= MAX_NODES || !position.is_finite() {
            return Err(());
        }
        // The first IGA element puts its nodes in a row.
        let first_row = self.order > 0 && node == self.order;
        let row: Vec<Vec3> = (0..=self.order)
            .filter(|_| first_row)
            .map(|i| position + rotation.rotate(Vec3::Z * self.length * i as f64))
            .collect();
        if !row.iter().all(|p| p.is_finite()) {
            return Err(());
        }
        let last = self.nodes[node - 1];
        self.nodes.push(ExtrudedNode {
            position,
            reference: last.reference - Vec3::Z * self.length,
            ..last
        });
        self.motor = ExtruderMotor {
            node,
            position,
            offset: self.motor.offset - self.length,
            ..self.motor
        };
        for (i, p) in row.iter().enumerate() {
            self.nodes[node - i].position = *p;
        }
        let mut changed = Vec::new();
        let element = if self.order == 0 {
            self.elements.push(ExtrudedElement {
                nodes: vec![node, node - 1],
                knots: Vec::new(),
            });
            true
        } else if node >= self.order {
            let count = self.elements.len();
            for back in 1..=count.min(self.order + 1) {
                self.elements[count - back].knots = self.knots(back);
                changed.push(count - back);
            }
            self.elements.push(ExtrudedElement {
                nodes: (0..=self.order).map(|i| node - i).collect(),
                knots: self.knots(0),
            });
            true
        } else {
            false
        };
        if let Some((_, nodes)) = &mut self.contact {
            if element || !self.compiled_quirks {
                nodes.push(node);
            }
        }
        Ok(Some(Extrusion {
            node,
            element: element.then(|| self.elements.len() - 1),
            moved: (0..row.len()).map(|i| node - i).collect(),
            changed,
        }))
    }

    // The knots of the element `back` elements behind the newest. The knot
    // vector of the beam starts with order + 1 knots 101, falls by one with
    // every node, and has its last order + 1 knots equal.
    fn knots(&self, back: usize) -> Vec<f64> {
        let (p, count) = (self.order, self.order + 1 + self.nodes.len());
        let knot = |i: usize| 101. - i.min(count - p - 1).saturating_sub(p) as f64;
        (0..2 * p + 2).map(|i| knot(count - 1 - back - i)).collect()
    }

    /// `GetLastBeamNodes`, the oldest first. The positions are those that the
    /// extruder set, not the ones of a later step.
    pub fn nodes(&self) -> &[ExtrudedNode] {
        &self.nodes
    }

    /// `GetLastBeamElements`, the oldest first.
    pub fn elements(&self) -> &[ExtrudedElement] {
        &self.elements
    }

    /// The motor that drives the newest node.
    pub fn motor(&self) -> &ExtruderMotor {
        &self.motor
    }

    /// The radius (m) and the nodes of the contact cloud, `None` before
    /// [`BeamExtruder::set_contact`].
    pub fn contact(&self) -> Option<(f64, &[usize])> {
        self.contact.as_ref().map(|(r, n)| (*r, &n[..]))
    }
}

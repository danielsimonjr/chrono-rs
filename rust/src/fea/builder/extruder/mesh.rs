//! `ChExtruderBeamEuler` and `ChExtruderBeamIGA` on a [`Mesh`] that steps: the owner of the layout of a [`BeamExtruder`].
use super::{BeamExtruder, Extrusion};
use crate::{
    ancf_core::{Error, Link},
    beam::{
        cosserat::{
            iga::{MeshIga, Options},
            Iga, Inertia, Section,
        },
        euler::{EulerBeam, MemberSection},
    },
    fea::step::{Element, Mesh},
    math::{Frame, Quat, Vec3},
};

/// The section of the extruded elements.
#[derive(Clone, Debug)]
pub enum ExtrudedSection {
    /// `ChBeamSectionEuler` of a [`BeamExtruder::euler`].
    Euler(MemberSection),
    /// `ChBeamSectionCosserat` of a [`BeamExtruder::iga`].
    Iga(Box<(Section, Inertia, Options)>),
}

/// An extruder with the nodes, the elements and the motor that it put in a mesh. The ground is one more fixed
/// `ChNodeFEAxyzrot`. The contact nodes ([`BeamExtruder::contact`]) stay with the owner of the mesh.
///
/// With the `compiled_quirks` of the extruder it follows two more defects. The motor measures from the place of each new
/// node, but its offset falls by the element length and not by the way since the last node (ChBuilderBeam.cpp:762 and
/// :878), so it pushes the beam ahead by the overshoot of the last node at the outlet; by default its error is zero
/// at every new node. An Euler element keeps the identity for `GetNodeAreferenceRot` and
/// `GetNodeBreferenceRot` (ChBuilderBeam.cpp:768-776 sets neither), so the element, whose X axis is the axis of the
/// outlet, starts with both nodes a quarter turn off and its bending moments throw the beam about. By default the
/// element is free of load at its reference frames.
#[derive(Clone, Debug)]
pub struct MeshExtruder {
    extruder: BeamExtruder,
    section: ExtrudedSection,
    nodes: Vec<usize>,
    elements: Vec<usize>,
    ground: usize,
    motor: usize,
}

fn frame(p: Vec3, q: Quat) -> ([f64; 3], [f64; 4]) {
    ([p.x, p.y, p.z], [q.w, q.x, q.y, q.z])
}

impl MeshExtruder {
    /// Put the ground, the first node and the motor in `mesh`. Refused, with the mesh unchanged, for an extruder that
    /// has already made nodes, for the section of the other element and at the limits of the mesh.
    pub fn new(
        mesh: &mut Mesh,
        extruder: BeamExtruder,
        section: ExtrudedSection,
    ) -> Result<Self, Error> {
        let euler = matches!(section, ExtrudedSection::Euler(_));
        if extruder.nodes().len() != 1 || euler != (extruder.order == 0) {
            return Err(Error::InvalidInput);
        }
        let mut next = mesh.clone();
        let unit = [1., 0., 0., 0.];
        let ground = next.add_rotation_node([0.; 3], unit, [0.; 3], [0.; 3], true)?;
        let mut made = Self {
            extruder,
            section,
            nodes: Vec::new(),
            elements: Vec::new(),
            ground,
            motor: 0,
        };
        // A section that no element accepts is refused here and not after the first steps.
        let place = |i: usize| Vec3::Z * made.extruder.length * i as f64;
        let nodes = 0..=made.extruder.order.max(1);
        let trial: Vec<Frame> = nodes
            .map(|i| Frame::new(place(i), Quat::IDENTITY))
            .collect();
        made.element_at(&trial, None)?;
        made.add_node(&mut next, 0)?;
        made.motor = next.add_link(made.motor_link(0.))?;
        *mesh = next;
        Ok(made)
    }

    /// The layout.
    pub fn extruder(&self) -> &BeamExtruder {
        &self.extruder
    }

    /// The nodes of the mesh for [`BeamExtruder::nodes`].
    pub fn nodes(&self) -> &[usize] {
        &self.nodes
    }

    /// The elements of the mesh for [`BeamExtruder::elements`].
    pub fn elements(&self) -> &[usize] {
        &self.elements
    }

    /// The fixed node of the ground and the link of the motor.
    pub fn support(&self) -> (usize, usize) {
        (self.ground, self.motor)
    }

    /// `SetContact` of the layout.
    pub fn set_contact(&mut self, radius: f64) -> Option<()> {
        self.extruder.set_contact(radius)
    }

    /// `Update` after a step: [`BeamExtruder::update`] at the place of the newest node, then its nodes, elements and
    /// motor in the mesh. An error leaves the extruder and the mesh unchanged.
    pub fn update(&mut self, mesh: &mut Mesh) -> Result<Option<Extrusion>, Error> {
        let (x, _) = (self.nodes.last())
            .and_then(|&n| mesh.node(n))
            .ok_or(Error::InvalidInput)?;
        let newest = Vec3::new(x[0], x[1], x[2]);
        let mut next = self.clone();
        let step = (next.extruder.update(newest)).map_err(|()| Error::InvalidInput)?;
        let Some(step) = step else { return Ok(None) };
        let Some(&Link::SpeedMotor { travel, .. }) = mesh.link(self.motor) else {
            return Err(Error::InvalidInput);
        };
        let mut changed = mesh.clone();
        next.add_node(&mut changed, step.node)?;
        // A node of an IGA beam before its first element has neither a mass nor a load. The compiled solver stops it, so
        // it waits as a fixed node.
        let before = next.nodes[step.node - 1];
        let waits = step.element.is_none();
        if waits {
            let x = changed.node(before).ok_or(Error::InvalidInput)?.0.to_vec();
            changed.set_node_state(before, &x, &[0.; 6], &[0.; 6])?;
            changed.set_node_fixed(before, true);
        }
        changed.set_link(next.motor, next.motor_link(travel))?;
        for &node in step.moved.iter().skip(1) {
            let id = next.nodes[node];
            let (x, v) = changed.node(id).ok_or(Error::InvalidInput)?;
            let (mut x, v) = (x.to_vec(), v.to_vec());
            let p = next.extruder.nodes()[node].position;
            x[..3].copy_from_slice(&[p.x, p.y, p.z]);
            let a = changed.node_acceleration(id).unwrap_or(vec![0.; 6]);
            changed.set_node_state(id, &x, &v, &a)?;
            changed.set_node_fixed(id, false);
        }
        for &element in &step.changed {
            changed.set_element(next.elements[element], next.element(element)?)?;
        }
        if let Some(element) = step.element {
            let nodes = &next.extruder.elements()[element].nodes;
            let ids: Vec<usize> = nodes.iter().map(|&n| next.nodes[n]).collect();
            next.elements
                .push(changed.add_element(&ids, next.element(element)?)?);
        }
        (*self, *mesh) = (next, changed);
        Ok(Some(step))
    }

    fn add_node(&mut self, mesh: &mut Mesh, node: usize) -> Result<(), Error> {
        let n = self.extruder.nodes()[node];
        let v = n.velocity;
        let (position, rotation) = frame(n.position, n.rotation);
        let id = mesh.add_rotation_node(position, rotation, [v.x, v.y, v.z], [0.; 3], false)?;
        self.nodes.push(id);
        Ok(())
    }

    /// The motor between the newest node and the ground after `travel` (m).
    fn motor_link(&self, travel: f64) -> Link {
        let m = self.extruder.motor();
        let (position, rotation) = frame(m.position, m.rotation);
        let offset = if self.extruder.compiled_quirks {
            m.offset
        } else {
            -travel
        };
        Link::SpeedMotor {
            node: self.nodes[m.node],
            body: self.ground,
            position,
            rotation,
            speed: m.speed,
            offset,
            travel,
        }
    }

    /// `SetupInitial` of an element of the layout at the reference frames of its nodes.
    fn element(&self, element: usize) -> Result<Element, Error> {
        let layout = &self.extruder.elements()[element];
        let frame = |n: &usize| Frame::new(self.extruder.nodes()[*n].reference, Quat::IDENTITY);
        let frames: Vec<Frame> = layout.nodes.iter().map(frame).collect();
        self.element_at(&frames, Some(layout.knots.clone()))
    }

    fn element_at(&self, frames: &[Frame], knots: Option<Vec<f64>>) -> Result<Element, Error> {
        match &self.section {
            ExtrudedSection::Euler(section) => {
                let ends = [frames[0], frames[1]];
                let beam = EulerBeam::new(ends, Vec3::Y, *section)?;
                let beam = if self.extruder.compiled_quirks {
                    beam.with_node_rotations([Quat::IDENTITY; 2])
                        .ok_or(Error::InvalidInput)?
                } else {
                    beam
                };
                Ok(Element::Euler(Box::new(beam)))
            }
            ExtrudedSection::Iga(s) => {
                let (section, inertia, options) = (**s).clone();
                let beam = Iga::new(frames, knots, section, inertia, options);
                let beam = beam.ok_or(Error::InvalidMaterial)?;
                Ok(Element::Iga(Box::new(MeshIga::new(beam))))
            }
        }
    }
}

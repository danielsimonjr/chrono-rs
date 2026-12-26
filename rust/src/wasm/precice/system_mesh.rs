//! The finite element meshes of the system in [super::precice_mbs_trace].
use super::{Script, Trace};
use crate::{
    beam::{
        euler::{EulerBeam, MemberSection, Section, Shape},
        Section as Placement,
    },
    fea::{
        builder::{frame_segment, End},
        step::{AxialBar, Element, Mesh},
    },
    math::{Frame, Vec3},
    physics::System,
    precice::{Error, Mbs},
};

/// Most meshes of one trace and most elements of one mesh, together the
/// limit of a system in WebAssembly.
const MAX_MESHES: usize = 4;
const MAX_ELEMENTS: usize = 256;

/// A straight mesh: 0 `ChElementBeamEuler` on `ChNodeFEAxyzrot` nodes or 1
/// `ChElementBar` on `ChNodeFEAxyz` nodes, the element count, the ends A and
/// B (m) and the Y direction, then seven numbers: the widths (m), density
/// (kg/m³), Young's and shear modulus (Pa) and the Rayleigh alpha and beta,
/// for bars the area (m²), 0, density, Young's modulus, 0, 0 and the damping
/// ratio (s); then the count and numbers of the fixed nodes, and the count
/// of the `ChLinkMateFix` links with the node and the body of each.
struct Item {
    mesh: Mesh,
    beam: bool,
    links: Vec<[usize; 2]>,
}

/// The scale of the forces, 1 for edges, the meshes and the numbers of the
/// coupled ones in the order of `AddCouplingFEAMesh`.
pub(super) struct Meshes {
    scale: f64,
    edges: bool,
    items: Vec<Item>,
    coupled: Vec<usize>,
}

struct Words(std::vec::IntoIter<f64>);

impl Words {
    fn take<const N: usize>(&mut self) -> Option<[f64; N]> {
        let mut out = [0.; N];
        for x in &mut out {
            *x = self.0.next()?;
        }
        Some(out)
    }

    fn vector(&mut self) -> Option<Vec3> {
        self.take().map(|[x, y, z]| Vec3::new(x, y, z))
    }

    /// An integer from 0 to `max`.
    fn index(&mut self, max: usize) -> Option<usize> {
        let v = self.0.next()?;
        ((0. ..=max as f64).contains(&v) && v.fract() == 0.).then_some(v as usize)
    }
}

fn item(words: &mut Words) -> Option<Item> {
    let beam = words.index(1)? == 0;
    let count = words.index(MAX_ELEMENTS)?;
    let (a, b, up) = (words.vector()?, words.vector()?, words.vector()?);
    let [y, z, density, young, shear, alpha, beta] = words.take()?;
    let fixed: Option<Vec<usize>> = (0..words.index(count + 1)?)
        .map(|_| words.index(count))
        .collect();
    let fixed = fixed?;
    let segment = frame_segment(count, End::Point(a), End::Point(b), up)?;
    let mut mesh = Mesh::new_mixed([0.; 3]).ok()?;
    mesh.set_compiled_quirks(true);
    for (i, node) in segment.nodes.iter().enumerate() {
        let (p, q, held) = (node.position, node.rotation, fixed.contains(&i));
        let position = [p.x, p.y, p.z];
        if beam {
            let turn = [q.w, q.x, q.y, q.z];
            mesh.add_rotation_node(position, turn, [0.; 3], [0.; 3], held)
        } else {
            mesh.add_node(&position, &[0.; 3], held)
        }
        .ok()?;
    }
    for ends in &segment.elements {
        let [p, q] = ends.map(|i| segment.nodes[i]);
        let element = if beam {
            let section = Section {
                shape: Shape::Rectangular {
                    width_y: y,
                    width_z: z,
                },
                density,
                young,
                shear,
                alpha,
                beta,
            };
            let section = MemberSection::Homogeneous(section, Placement::default());
            let frames = [p, q].map(|n| Frame::new(n.position, n.rotation));
            Element::Euler(Box::new(EulerBeam::new(frames, up, section).ok()?))
        } else {
            let bar = AxialBar::new([p.position, q.position], y, density, young, beta);
            Element::Bar(Box::new(bar.ok()?))
        };
        mesh.add_element(ends, element).ok()?;
    }
    let mut links = Vec::new();
    for _ in 0..words.index(count + 1)? {
        links.push([words.index(count)?, words.index(super::MAX_MBS_BODIES)?]);
    }
    Some(Item { mesh, beam, links })
}

impl Meshes {
    pub fn parse(text: &str) -> Option<Self> {
        let numbers: Option<Vec<f64>> = text
            .split_whitespace()
            .map(|w| w.parse::<f64>().ok().filter(|v| v.is_finite()))
            .collect();
        let mut words = Words(numbers?.into_iter());
        let [scale] = words.take()?;
        let edges = words.index(1)? == 1;
        let count = words.index(MAX_MESHES)?;
        let items: Option<Vec<Item>> = (0..count).map(|_| item(&mut words)).collect();
        let last = count.checked_sub(1)?;
        let coupled: Option<Vec<usize>> = (0..words.index(MAX_MESHES)?)
            .map(|_| words.index(last))
            .collect();
        words.0.next().is_none().then_some(Self {
            scale,
            edges,
            items: items?,
            coupled: coupled?,
        })
    }

    /// Nodes of the coupled meshes, and of the beams for the rows 18.
    pub fn node_counts(&self) -> (usize, usize) {
        let coupled = self
            .coupled
            .iter()
            .map(|&i| self.items[i].mesh.node_count());
        let beams = self.items.iter().filter(|i| i.beam);
        (coupled.sum(), beams.map(|i| i.mesh.node_count()).sum())
    }

    /// Put the meshes and their links in the system.
    pub fn add_to(&self, system: &mut System) -> Option<()> {
        for item in &self.items {
            let id = system.add_mesh(item.mesh.clone())?;
            for &[node, body] in &item.links {
                let link = system.mate_fix_link(id, node, body)?;
                system.add_mesh_link(id, link)?;
            }
        }
        Some(())
    }

    pub fn configure(&self, script: &mut Script) {
        script.scale = self.scale;
        script.connectivity = self.edges;
    }

    /// Couple the meshes. After each step the row [18, time] gets the
    /// quaternion and the local angular velocity (rad/s) of each beam node.
    pub fn couple(&self, mbs: &mut Mbs) -> Result<(), Error> {
        self.coupled
            .iter()
            .try_for_each(|&i| mbs.add_coupling_system_mesh(i))
    }

    pub fn beam_row(&self) -> impl Fn(&System, f64, &Trace) {
        let beams: Vec<usize> = (0..self.items.len())
            .filter(|&i| self.items[i].beam)
            .collect();
        move |system, time, trace| {
            let mut row = vec![18., time];
            for mesh in beams.iter().filter_map(|&i| system.mesh(i)) {
                for (x, v) in (0..mesh.node_count()).filter_map(|i| mesh.node(i)) {
                    row.extend(&x[3..]);
                    row.extend(&v[3..]);
                }
            }
            trace.borrow_mut().push(row);
        }
    }
}

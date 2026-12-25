//! `ChVehicleCosimBaseNode::SendGeometry` and `RecvGeometry`: the contact
//! geometry of a tire or a track shoe as a sequence of messages. The shapes
//! reuse the `ChBodyGeometry` types of [crate::mbs_yaml::utils]. Lengths are in
//! meters; material properties are in single precision as Chrono stores them.

use super::message::{Count, Datatype, Message, Want};
use super::{CosimError, Rank};
use crate::geometry::Aabb;
use crate::math::{Quat, Vec3};
use crate::mbs_yaml::utils::{BoxShape, ContactMaterial, CylinderShape, SphereShape};
use crate::utils::body_geometry::BodyGeometry;

/// `ChBodyGeometry::TrimeshShape` with its connected triangle mesh in memory.
/// Indices are zero-based. The shape sits at the body origin with unit scale.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CosimMesh {
    pub vertices: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub face_vertices: Vec<[i32; 3]>,
    pub face_normals: Vec<[i32; 3]>,
    pub material: i32,
}

/// The part of `ChBodyGeometry` that the co-simulation exchanges. Convex hulls
/// are counted but carry no data, as in Chrono.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CosimGeometry {
    pub materials: Vec<ContactMaterial>,
    pub boxes: Vec<BoxShape>,
    pub spheres: Vec<SphereShape>,
    pub cylinders: Vec<CylinderShape>,
    pub hulls: usize,
    pub meshes: Vec<CosimMesh>,
}

fn quat(d: &[f64]) -> Quat {
    Quat::new(d[0], d[1], d[2], d[3])
}

fn count(n: usize) -> Result<i32, CosimError> {
    i32::try_from(n).map_err(|_| CosimError::Invalid("geometry count exceeds an MPI int"))
}

impl CosimGeometry {
    /// `ChBodyGeometry::CalculateAABB`: the box of the shapes in the axes of
    /// the object. `None` without a shape that is sent.
    pub fn bounds(&self) -> Option<Aabb> {
        let shapes = BodyGeometry {
            coll_boxes: self.boxes.clone(),
            coll_spheres: self.spheres.clone(),
            coll_cylinders: self.cylinders.clone(),
            ..BodyGeometry::default()
        };
        let mut b = shapes.calculate_aabb(false);
        for &v in self.meshes.iter().flat_map(|m| &m.vertices) {
            b.include(v);
        }
        (b.min.is_finite() && b.max.is_finite()).then_some(b)
    }

    /// `SendGeometry(geom, dest)` at tag 0. Chrono sends the mesh arrays to
    /// `TERRAIN_NODE_RANK` rather than to `dest`; every caller passes the
    /// terrain rank, so the two agree.
    pub fn encode(&self, source: Rank, dest: Rank) -> Result<Vec<Message>, CosimError> {
        let dims = [
            count(self.materials.len())?,
            count(self.boxes.len())?,
            count(self.spheres.len())?,
            count(self.cylinders.len())?,
            count(self.hulls)?,
            count(self.meshes.len())?,
        ];
        let mut out = vec![Message::ints(source, dest, 0, &dims)];
        for m in &self.materials {
            let props = [m.mu, m.cr, m.young, m.poisson, m.kn, m.gn, m.kt, m.gt];
            out.push(Message::floats(source, dest, 0, &props));
        }
        for b in &self.boxes {
            let (p, q, d) = (b.pos, b.rot, b.dims);
            let data = [
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                d.x,
                d.y,
                d.z,
                f64::from(b.material),
            ];
            out.push(Message::doubles(source, dest, 0, &data));
        }
        for s in &self.spheres {
            let p = s.pos;
            let data = [p.x, p.y, p.z, s.radius, f64::from(s.material)];
            out.push(Message::doubles(source, dest, 0, &data));
        }
        for c in &self.cylinders {
            let (p, q) = (c.pos, c.rot);
            let data = [
                p.x,
                p.y,
                p.z,
                q.w,
                q.x,
                q.y,
                q.z,
                c.radius,
                c.length,
                f64::from(c.material),
            ];
            out.push(Message::doubles(source, dest, 0, &data));
        }
        for m in &self.meshes {
            if m.face_normals.len() != m.face_vertices.len() {
                return Err(CosimError::Invalid("mesh needs one normal triple per face"));
            }
            let props = [
                count(m.vertices.len())?,
                count(m.normals.len())?,
                count(m.face_vertices.len())?,
                m.material,
            ];
            out.push(Message::ints(source, dest, 0, &props));
            let mut v = Vec::with_capacity(3 * (m.vertices.len() + m.normals.len()));
            for p in m.vertices.iter().chain(&m.normals) {
                v.extend([p.x, p.y, p.z]);
            }
            let mut t = Vec::with_capacity(6 * m.face_vertices.len());
            for (a, b) in m.face_vertices.iter().zip(&m.face_normals) {
                t.extend(a);
                t.extend(b);
            }
            out.push(Message::doubles(source, dest, 0, &v));
            out.push(Message::ints(source, dest, 0, &t));
        }
        Ok(out)
    }
    /// The geometry as one list of numbers, the form of the WebAssembly
    /// interface: the six counts of `SendGeometry`, then the values of its
    /// messages in their order.
    pub fn to_numbers(&self) -> Result<Vec<f64>, CosimError> {
        let mut out = Vec::new();
        for m in self.encode(0, 0)? {
            match m.datatype {
                Datatype::Int => out.extend(
                    m.as_ints()
                        .unwrap_or_default()
                        .iter()
                        .map(|&v| f64::from(v)),
                ),
                Datatype::Float => out.extend(
                    m.as_floats()
                        .unwrap_or_default()
                        .iter()
                        .map(|&v| f64::from(v)),
                ),
                _ => out.extend(m.as_doubles().unwrap_or_default()),
            }
        }
        Ok(out)
    }

    /// The geometry of a list of [Self::to_numbers] and the numbers after it.
    /// Counts and indices must be whole numbers.
    pub fn from_numbers(numbers: &[f64]) -> Result<(Self, &[f64]), CosimError> {
        let bad = CosimError::Invalid("geometry list");
        let mut reader = GeometryReader::new(0);
        let mut rest = numbers;
        while let Some(want) = reader.want() {
            let Count::Exact(n) = want.count else {
                return Err(bad);
            };
            let (head, tail) = rest.split_at_checked(n).ok_or(bad.clone())?;
            let m = match want.datatype {
                Datatype::Int => {
                    let whole = |v: &f64| (f64::from(*v as i32) == *v).then_some(*v as i32);
                    let v: Option<Vec<i32>> = head.iter().map(whole).collect();
                    Message::ints(0, 0, 0, &v.ok_or(bad.clone())?)
                }
                Datatype::Float => {
                    let v: Vec<f32> = head.iter().map(|&v| v as f32).collect();
                    Message::floats(0, 0, 0, &v)
                }
                _ => Message::doubles(0, 0, 0, head),
            };
            reader.accept(&m)?;
            rest = tail;
        }
        Ok((reader.finish().ok_or(bad)?, rest))
    }
}

#[derive(Clone, Copy, Debug)]
enum Part {
    Dims,
    Material,
    Box,
    Sphere,
    Cylinder,
    MeshProps,
    MeshVertices,
    MeshFaces,
    Done,
}

/// `RecvGeometry`, one message at a time. [GeometryReader::want] gives the
/// next receive to post.
#[derive(Clone, Debug)]
pub struct GeometryReader {
    source: Rank,
    part: Part,
    left: [usize; 6],
    mesh: [usize; 3],
    geometry: CosimGeometry,
}

/// More elements than a message can carry with 32-bit counts.
const LIMIT: usize = i32::MAX as usize;

impl GeometryReader {
    pub fn new(source: Rank) -> Self {
        Self {
            source,
            part: Part::Dims,
            left: [0; 6],
            mesh: [0; 3],
            geometry: CosimGeometry::default(),
        }
    }

    /// The receive to post next, `None` once the geometry is complete.
    pub fn want(&self) -> Option<Want> {
        let w = |t, n| Some(Want::new(self.source, 0, t, n));
        let [nv, nn, nt] = self.mesh;
        match self.part {
            Part::Dims => w(Datatype::Int, 6),
            Part::Material => w(Datatype::Float, 8),
            Part::Box => w(Datatype::Double, 11),
            Part::Sphere => w(Datatype::Double, 5),
            Part::Cylinder => w(Datatype::Double, 10),
            Part::MeshProps => w(Datatype::Int, 4),
            Part::MeshVertices => w(Datatype::Double, 3 * nv + 3 * nn),
            Part::MeshFaces => w(Datatype::Int, 6 * nt),
            Part::Done => None,
        }
    }

    // Move to the first kind of record that still has entries. Hulls carry no
    // data.
    fn next_part(&mut self) {
        let [mats, boxes, spheres, cylinders, _, meshes] = self.left;
        self.part = if mats > 0 {
            Part::Material
        } else if boxes > 0 {
            Part::Box
        } else if spheres > 0 {
            Part::Sphere
        } else if cylinders > 0 {
            Part::Cylinder
        } else if meshes > 0 {
            Part::MeshProps
        } else {
            Part::Done
        };
    }

    /// Accept the message for the receive given by [GeometryReader::want].
    /// On error the reader is unchanged.
    pub fn accept(&mut self, m: &Message) -> Result<(), CosimError> {
        let want = self
            .want()
            .ok_or(CosimError::Invalid("geometry already complete"))?;
        want.check(m)?;
        let bad = |what| Err(CosimError::Invalid(what));
        let g = &mut self.geometry;
        match self.part {
            Part::Dims => {
                let d = m.as_ints().unwrap_or_default();
                if d.iter().any(|&n| n < 0) {
                    return bad("negative geometry count");
                }
                self.left = [0, 1, 2, 3, 4, 5].map(|i| d[i] as usize);
                g.hulls = self.left[4];
            }
            Part::Material => {
                let p = m.as_floats().unwrap_or_default();
                g.materials.push(ContactMaterial {
                    mu: p[0],
                    cr: p[1],
                    young: p[2],
                    poisson: p[3],
                    kn: p[4],
                    gn: p[5],
                    kt: p[6],
                    gt: p[7],
                });
                self.left[0] -= 1;
            }
            Part::Box => {
                let d = m.as_doubles().unwrap_or_default();
                g.boxes.push(BoxShape {
                    pos: Vec3::new(d[0], d[1], d[2]),
                    rot: quat(&d[3..7]),
                    dims: Vec3::new(d[7], d[8], d[9]),
                    material: d[10] as i32,
                    color: None,
                });
                self.left[1] -= 1;
            }
            Part::Sphere => {
                let d = m.as_doubles().unwrap_or_default();
                g.spheres.push(SphereShape {
                    pos: Vec3::new(d[0], d[1], d[2]),
                    radius: d[3],
                    material: d[4] as i32,
                    color: None,
                });
                self.left[2] -= 1;
            }
            Part::Cylinder => {
                let d = m.as_doubles().unwrap_or_default();
                g.cylinders.push(CylinderShape {
                    pos: Vec3::new(d[0], d[1], d[2]),
                    rot: quat(&d[3..7]),
                    radius: d[7],
                    length: d[8],
                    material: d[9] as i32,
                    color: None,
                });
                self.left[3] -= 1;
            }
            Part::MeshProps => {
                let p = m.as_ints().unwrap_or_default();
                let too_big = |n: i32| (n as usize).checked_mul(6).is_none_or(|x| x > LIMIT);
                if p[..3].iter().any(|&n| n < 0 || too_big(n)) {
                    return bad("invalid mesh size");
                }
                self.mesh = [p[0] as usize, p[1] as usize, p[2] as usize];
                g.meshes.push(CosimMesh {
                    material: p[3],
                    ..CosimMesh::default()
                });
                self.part = Part::MeshVertices;
                return Ok(());
            }
            Part::MeshVertices => {
                let d = m.as_doubles().unwrap_or_default();
                let mesh = g.meshes.last_mut().ok_or(CosimError::Invalid("no mesh"))?;
                let v: Vec<Vec3> = d
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|c| Vec3::new(c[0], c[1], c[2]))
                    .collect();
                let (a, b) = v.split_at(self.mesh[0]);
                mesh.vertices = a.to_vec();
                mesh.normals = b.to_vec();
                self.part = Part::MeshFaces;
                return Ok(());
            }
            Part::MeshFaces => {
                let t = m.as_ints().unwrap_or_default();
                let mesh = g.meshes.last_mut().ok_or(CosimError::Invalid("no mesh"))?;
                for c in t.as_chunks::<6>().0 {
                    mesh.face_vertices.push([c[0], c[1], c[2]]);
                    mesh.face_normals.push([c[3], c[4], c[5]]);
                }
                self.left[5] -= 1;
            }
            Part::Done => return bad("geometry already complete"),
        }
        self.next_part();
        Ok(())
    }

    pub fn done(&self) -> bool {
        matches!(self.part, Part::Done)
    }

    /// The received geometry once [GeometryReader::done].
    pub fn finish(self) -> Option<CosimGeometry> {
        self.done().then_some(self.geometry)
    }
}

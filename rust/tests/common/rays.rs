//! Scenes and images of the C++ shaders, from the tables of `optix-*.sh`.
//! The format is described in `src/tests/rust/optix-host/scene.h`.
use chrono_rs::{
    assets::VisualChannels,
    math::{Frame, Quat, Vec3},
    rays::{Geometry, Material, Mesh, Object, Scene, Shot},
    surface::TriangleMesh,
};
use std::sync::Arc;

pub struct Run {
    /// The number that the generator gives to the sensor.
    pub sensor: usize,
    pub width: usize,
    pub height: usize,
    pub shot: Shot,
    pub parameters: Vec<f64>,
    pub rows: Vec<Vec<f64>>,
}

pub struct World {
    pub scene: Scene,
    /// Times of the motion keys after the padding of the C++ program.
    #[allow(dead_code)] // Not all users move the objects.
    pub keys: [f64; 2],
    pub runs: Vec<Run>,
}

fn vector(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn frame(v: &[f64]) -> Frame {
    Frame::new(vector(v), Quat::new(v[3], v[4], v[5], v[6]))
}

fn triple(v: &[f64]) -> [usize; 3] {
    [v[0] as usize, v[1] as usize, v[2] as usize]
}

/// `material` reads one `m` row, from the indices of its world and of the row. Without `offsets`, every face of a mesh has the
/// first material of its object. This is what the lidar, radar, shadow and
/// segmentation shaders see: material_shaders.cu reads the material before
/// GetTriangleData adds the offset of the face.
pub fn read(
    text: &str,
    offsets: bool,
    material: impl Fn([usize; 2], &[f64]) -> Material,
) -> Vec<World> {
    let mut worlds = Vec::new();
    for (index, part) in text.split("w,").skip(1).enumerate() {
        let rows: Vec<(&str, Vec<f64>)> = part
            .lines()
            .skip(1)
            .map(|line| {
                let (tag, rest) = line.split_once(',').unwrap();
                (tag, rest.split(',').map(|v| v.parse().unwrap()).collect())
            })
            .collect();
        let of = |tag: &'static str| {
            let all = rows.iter().filter(move |r| r.0 == tag);
            all.map(|r| r.1.as_slice())
        };
        let faces = |at: usize| of("f").map(|v| triple(&v[at..])).collect::<Vec<_>>();
        let surface = TriangleMesh::new(of("v").map(vector).collect(), faces(0)).unwrap();
        let channels = VisualChannels {
            uv: of("t").map(|v| [v[0], v[1]]).collect(),
            uv_indices: faces(6),
            normals: of("n").map(vector).collect(),
            normal_indices: faces(3),
        };
        let materials = of("f").filter(|_| offsets).map(|v| v[9] as usize);
        let mesh = Arc::new(Mesh::with_channels(&surface, channels, materials.collect()).unwrap());
        let mut objects: Vec<Object> = of("o")
            .map(|v| {
                let size = vector(&v[1..]);
                let start = frame(&v[4..]);
                Object {
                    geometry: match v[0] as usize {
                        0 => Geometry::Box { half: size * 0.5 },
                        1 => Geometry::Sphere { radius: size.x },
                        2 => Geometry::Cylinder {
                            radius: size.x,
                            half_height: size.z * 0.5,
                        },
                        _ => Geometry::Mesh {
                            mesh: mesh.clone(),
                            scale: size,
                        },
                    },
                    start,
                    end: frame(&v[11..]),
                    material: v[18] as usize,
                    blended: 1,
                    velocity: vector(&v[19..]),
                    spin: vector(&v[22..]),
                    body: Some(v[25] as usize),
                    center: Vec3::ZERO,
                }
            })
            .collect();
        let mut count = 0;
        for (tag, v) in &rows {
            match *tag {
                "o" => count += 1,
                // The number of blended materials of the object before it.
                "q" => objects[count - 1].blended = v[0] as usize,
                _ => {}
            }
        }
        let time = |row: &[f64]| [row[17], row[18]];
        // The scene pads the times of the sensor itself.
        let window = of("s").next().map(time).unwrap();
        let scene = Scene::new(
            objects,
            of("m")
                .enumerate()
                .map(|(i, v)| material([index, i], v))
                .collect(),
            window,
        )
        .unwrap();
        let keys = of("k").next().map(|v| [v[0], v[1]]).unwrap();
        let mut runs: Vec<Run> = Vec::new();
        for (tag, v) in &rows {
            match *tag {
                "s" => runs.push(Run {
                    sensor: v[0] as usize,
                    width: v[1] as usize,
                    height: v[2] as usize,
                    shot: Shot {
                        start: frame(&v[3..]),
                        end: frame(&v[10..]),
                        time: time(v),
                        ignore: None,
                    },
                    parameters: v[19..].to_vec(),
                    rows: Vec::new(),
                }),
                "r" => runs.last_mut().unwrap().rows.push(v.clone()),
                _ => {}
            }
        }
        worlds.push(World { scene, keys, runs });
    }
    worlds
}

/// The shot itself, then shots with the sensor turned by `angle` radians about
/// each axis in both directions. A ray that passes an edge within this angle
/// can hit either side of the edge.
pub fn turned(shot: &Shot, angle: f64) -> Vec<Shot> {
    let mut shots = vec![*shot];
    for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
        for sign in [-1., 1.] {
            let turn = Quat::from_axis_angle(axis, sign * angle);
            let pose = |f: Frame| Frame::new(f.position, f.rotation * turn);
            shots.push(Shot {
                start: pose(shot.start),
                end: pose(shot.end),
                ..*shot
            });
        }
    }
    shots
}

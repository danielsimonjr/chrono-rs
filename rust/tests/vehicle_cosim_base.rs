//! The functions that every co-simulation node inherits from
//! ChVehicleCosimBaseNode, with the bypass tire and the tire type readers,
//! against src/tests/rust/vehicle-cosim-base.sh (vehicle-cosim-base.csv).
//! Every value is text, an integer or a copied number: the comparison is exact.
use chrono_rs::math::{Quat, Vec3};
use chrono_rs::mbs_yaml::utils::{BoxShape, ContactMaterial, CylinderShape, SphereShape};
use chrono_rs::vehicle_cosim::base_node::{MAX_BAR_WIDTH, MAX_NAME_BYTES, MAX_RANKS};
use chrono_rs::vehicle_cosim::*;

fn rows(kind: &str) -> Vec<Vec<&'static str>> {
    let rows: Vec<Vec<&str>> = include_str!("vehicle-cosim-base.csv")
        .lines()
        .map(|l| l.split(',').collect::<Vec<_>>())
        .filter(|r| r[0] == kind)
        .collect();
    assert!(!rows.is_empty(), "no {kind} rows");
    rows
}

fn num<T: std::str::FromStr>(t: &str) -> T {
    t.parse()
        .unwrap_or_else(|_| panic!("{t:?} is not a number"))
}

const NODE_TYPES: [NodeType; 4] = [
    NodeType::MbsWheeled,
    NodeType::MbsTracked,
    NodeType::Terrain,
    NodeType::Tire,
];

#[test]
fn node_types_and_the_nodes_of_the_infrastructure() {
    let rows_t = rows("T");
    assert_eq!(rows_t.len(), 4);
    for r in rows_t {
        let t = NODE_TYPES[num::<usize>(r[1])];
        assert_eq!(t.code().to_string(), r[1]);
        assert_eq!(NodeType::as_str(t), r[2]);
    }
    let all = rows("C");
    assert_eq!(all.len(), 15);
    for run in all.chunks(5) {
        let types: Vec<i32> = run.iter().map(|r| num(r[3])).collect();
        let census = Census::new(&types).unwrap();
        for r in run {
            let kind = NODE_TYPES[num::<usize>(r[3])];
            assert_eq!(
                census.is_cosim_node(num(r[2]), kind),
                r[4] == "1",
                "Census::is_cosim_node {r:?}"
            );
        }
    }
}

#[test]
fn terrain_ranks_are_those_of_the_communicator() {
    for r in rows("R") {
        let [world, tires, rank]: [u32; 3] = [num(r[1]), num(r[2]), num(r[3])];
        let group = TerrainGroup::new(world, tires);
        assert_eq!(group.is_some(), r[4] == "1", "{r:?}");
        let Some(g) = group else { continue };
        // The compiled function is false on the ranks outside the communicator;
        // the header documents true once the framework is initialized.
        assert_eq!(g.is_initialized(rank, true), r[5] == "1", "{r:?}");
        assert!(g.is_initialized(rank, false));
        let at = g.ranks().iter().position(|&k| k == rank);
        assert_eq!(at.map_or(-1, |k| k as i32), num::<i32>(r[6]), "{r:?}");
        if at.is_some() {
            assert_eq!(g.ranks().len(), num::<usize>(r[7]));
        }
    }
    assert!(TerrainGroup::new(3, 2).is_none());
    assert!(TerrainGroup::new(MAX_RANKS, MAX_RANKS - 2).is_some());
    assert!(TerrainGroup::new(MAX_RANKS + 1, 0).is_none());
    assert!(TerrainGroup::new(u32::MAX, u32::MAX).is_none());
}

#[test]
fn output_paths() {
    for r in rows("O") {
        let (frame, digits) = (num::<i32>(r[1]), num::<usize>(r[2]));
        let name = |quirks| output_filename("out/dir", "vis", "dat", frame, digits, quirks);
        assert_eq!(name(true), r[3]);
        // Documented: "%0{digits}d", with the sign in front of the padding.
        if frame >= 0 {
            assert_eq!(name(false), r[3]);
        } else {
            let want = format!("out/dir/vis_{frame:0digits$}.dat");
            assert_eq!(name(false), want);
        }
    }
    for r in rows("D") {
        let f = NodeFolders::new(r[1], "probe", r[2]).unwrap();
        assert_eq!(f.node, r[3]);
        assert_eq!(&r[4..], ["1"; 4], "folders of SetOutDir");
        assert_eq!(f.simulation, format!("{}/simulation", r[3]));
        assert_eq!(f.visualization, format!("{}/visualization", r[3]));
        assert_eq!(f.images, format!("{}/images", r[3]));
        assert_eq!(f.results, format!("{}/results.dat", r[3]));
    }
    let long = "x".repeat(MAX_NAME_BYTES);
    assert!(NodeFolders::new(&long, "MBS", "").is_some());
    assert!(NodeFolders::new(&(long + "x"), "MBS", "").is_none());
}

#[test]
fn progress_bar_text() {
    for r in rows("P") {
        let text = progress_bar(num(r[1]), num(r[2]), num(r[3])).unwrap();
        assert_eq!(text.replace('\r', "|"), r[4], "{r:?}");
    }
    assert!(progress_bar(1, 0, 50).is_none() && progress_bar(0, 0, 50).is_none());
    assert!(progress_bar(8, 7, 50).is_none());
    assert_eq!(
        progress_bar(1, 1, MAX_BAR_WIDTH).unwrap().len(),
        MAX_BAR_WIDTH as usize + 8
    );
    assert!(progress_bar(1, 1, MAX_BAR_WIDTH + 1).is_none());
}

#[test]
fn render_clock_frames() {
    let all = rows("W");
    for case in ["0", "1", "2", "3", "4"] {
        let run: Vec<_> = all.iter().filter(|r| r[1] == case).collect();
        assert!(run.len() > 10);
        let mut clock = RenderClock::default();
        let mut frames = 0;
        let enable = |clock: &mut RenderClock, fps: f64| {
            if fps > -100. {
                assert!(clock.enable(fps, false));
            }
        };
        enable(&mut clock, num(run[0][3]));
        for (i, r) in run.iter().enumerate() {
            if i == run.len() / 2 {
                enable(&mut clock, num(r[4]));
            }
            frames += i32::from(clock.render(num(r[5])).unwrap());
            assert_eq!(frames, num::<i32>(r[6]), "{r:?}");
        }
    }
    let mut clock = RenderClock::default();
    assert!(clock.enable(10., true) && clock.writes_images());
    clock.render(0.01).unwrap();
    let before = clock;
    for bad in [f64::NAN, f64::INFINITY, 5e-324] {
        assert!(!clock.enable(bad, false));
    }
    for bad in [f64::NAN, -1e-3, f64::INFINITY] {
        assert!(clock.render(bad).is_none());
    }
    assert_eq!(clock, before);
}

#[test]
fn tire_types_and_the_bypass_tire() {
    let types = [
        TireType::Rigid,
        TireType::Flexible,
        TireType::Bypass,
        TireType::Unknown,
    ];
    for r in rows("Y") {
        let t = types[num::<usize>(r[1])];
        assert_eq!(TireType::as_str(t, true), r[2]);
        // The compiled functions do not know the name of the bypass tire.
        let name = if t == TireType::Bypass {
            "BYPASS"
        } else {
            r[2]
        };
        assert_eq!(TireType::as_str(t, false), name);
        assert_eq!(TireType::from_name(name, false), t);
    }
    for r in rows("Z") {
        assert_eq!(TireType::from_name(r[1], true), types[num::<usize>(r[2])]);
    }
    for r in rows("S") {
        let path = format!("{}/../data/vehicle/{}", env!("CARGO_MANIFEST_DIR"), r[1]);
        let text = std::fs::read_to_string(path).unwrap();
        assert_eq!(
            TireType::from_spec(&text),
            types[num::<usize>(r[2])],
            "{r:?}"
        );
    }
    for r in rows("B") {
        let v: Vec<f64> = r[2..].iter().map(|t| num(t)).collect();
        let tire = BypassTire::new(v[0], v[1], v[2]).unwrap();
        assert_eq!(tire.interface() == InterfaceType::Mesh, v[3] == 1.);
        assert_eq!([tire.mass(), tire.radius(), tire.width()], v[4..7]);
        let g = tire.geometry();
        assert_eq!((g.cylinders.len(), g.materials.len()), (1, 1));
        assert_eq!([g.cylinders[0].radius, g.cylinders[0].length], v[1..3]);
        let node = TireNode::new(tire, num(r[1])).unwrap();
        assert_eq!(node.rank(), 2 + num::<u32>(r[1]));
    }
    assert!(BypassTire::new(f64::NAN, 0.5, 0.2).is_none());
}

fn mesh(s: f64, material: i32) -> CosimMesh {
    CosimMesh {
        vertices: vec![
            Vec3::new(0., 0., s),
            Vec3::new(s, 0., 0.1),
            Vec3::new(0., s, 0.2),
            Vec3::new(s, s, -0.3),
        ],
        normals: vec![Vec3::new(0., 0., 1.), Vec3::new(0.6, 0., 0.8)],
        face_vertices: vec![[0, 1, 2], [2, 1, 3]],
        face_normals: vec![[0, 0, 1], [1, 1, 0]],
        material,
    }
}

fn geometry() -> CosimGeometry {
    let (color, half) = (None, 0.2f64);
    let sphere = |pos, radius, material| SphereShape {
        pos,
        radius,
        material,
        color,
    };
    CosimGeometry {
        materials: vec![
            ContactMaterial {
                mu: 0.7,
                cr: 0.1,
                young: 2e6,
                poisson: 0.25,
                kn: 1e5,
                gn: 30.,
                kt: 2e5,
                gt: 15.,
            },
            ContactMaterial::default(),
        ],
        boxes: vec![BoxShape {
            pos: Vec3::new(1., 2., 3.),
            rot: Quat::new(half.cos(), 0., 0., half.sin()),
            dims: Vec3::new(0.1, 0.2, 0.3),
            material: 1,
            color,
        }],
        spheres: vec![
            sphere(Vec3::new(-1., 0.5, 0.25), 0.35, 0),
            sphere(Vec3::new(3., 0., 0.), 0.05, 1),
        ],
        cylinders: vec![CylinderShape {
            pos: Vec3::new(0., -1., 0.5),
            rot: Quat::new((0.35f64).cos(), -(0.35f64).sin(), 0., 0.),
            radius: 0.4,
            length: 0.9,
            material: 1,
            color,
        }],
        hulls: 0,
        meshes: vec![mesh(1.5, 1), mesh(-0.5, 0)],
    }
}

#[test]
fn geometry_messages() {
    let g = geometry();
    let sent = g.encode(1, 1).unwrap();
    let want = rows("G");
    assert_eq!(sent.len(), want.len());
    let mut reader = GeometryReader::new(1);
    for (m, r) in sent.iter().zip(&want) {
        assert_eq!(m.datatype.code().to_string(), r[2], "{r:?}");
        assert_eq!(m.count().to_string(), r[3]);
        let got: Vec<f64> = match m.datatype {
            Datatype::Int => m.as_ints().unwrap().iter().map(|&v| f64::from(v)).collect(),
            Datatype::Float => m
                .as_floats()
                .unwrap()
                .iter()
                .map(|&v| f64::from(v))
                .collect(),
            _ => m.as_doubles().unwrap(),
        };
        for (k, (a, t)) in got.iter().zip(&r[4..]).enumerate() {
            let b: f64 = if m.datatype == Datatype::Float {
                f64::from(num::<f32>(t))
            } else {
                num(t)
            };
            // The sines of the two rotations may differ in the last bit.
            assert!((a - b).abs() <= 1.2e-16 * b.abs(), "{r:?} value {k}: {a}");
        }
        reader.accept(m).unwrap();
    }
    // RecvGeometry of the compiled messages gives the numbers of row H.
    let received = reader.finish().unwrap();
    assert_eq!(received, g);
    let numbers = received.to_numbers().unwrap();
    let h: Vec<f64> = rows("H")[0][1..].iter().map(|t| num(t)).collect();
    assert_eq!(numbers.len(), h.len());
    for (a, b) in numbers.iter().zip(&h) {
        assert!((a - b).abs() <= 1.2e-16 * b.abs(), "{a} {b}");
    }
    let (again, rest) = CosimGeometry::from_numbers(&numbers).unwrap();
    assert!(again == g && rest.is_empty());
    let mut more = numbers.clone();
    more.push(5.);
    assert_eq!(CosimGeometry::from_numbers(&more).unwrap().1, [5.]);
    for bad in [&numbers[..numbers.len() - 1], &[1.5; 6], &[-1.; 6], &[]] {
        assert!(CosimGeometry::from_numbers(bad).is_err());
    }
}

//! SolidFEATire::ProcessJSON and CreateMesh against the supplied HMMWV tire
//! and a single cell with sparse labels, displaced and spun about world Z.
use chrono_rs::{
    fea::contact::surface::SurfaceKind,
    math::Vec3,
    physics::contact_material::ContactMethod,
    tire_fea::{solid::SolidTireSpec, solid_loads, WheelFrame},
};

const JSON: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_SolidFEATire.json");
const INP: &str = include_str!("../../data/vehicle/hmmwv/tire/HMMWV_lugged_coarse.inp");
const SMALL: &str = "*NODE
30,0,1,0
10,0,0,0
40,0,0,1
20,1,0,0
*ELEMENT,TYPE=C3D4
1,10,20,30,40
*NSET,NSET=BC_INT
10,20,30
*NSET,NSET=BC_CONN
40,20";

#[test]
fn moving_frame_and_rim_order() {
    let spec = SolidTireSpec::from_json(JSON).unwrap();
    assert_eq!(spec.template_name(), "SolidFEATire");
    assert_eq!(spec.input_file, "hmmwv/tire/HMMWV_lugged_coarse.inp");
    assert_eq!(
        [spec.tire_radius, spec.rim_radius, spec.width],
        [0.7, 0.4, 0.3]
    );
    assert_eq!(
        [spec.young, spec.poisson, spec.damping, spec.density],
        [16e6, 0.4, 0.004, 1000.]
    );
    let frame = WheelFrame {
        position: Vec3::new(1., 2., 3.),
        velocity: Vec3::new(4., 5., 6.),
        angular_velocity: Vec3::Z * 2.,
        ..WheelFrame::default()
    };
    let tire = spec.build(&frame, SMALL).unwrap();
    assert_eq!(tire.internal, [0, 1, 2]);
    assert_eq!(tire.connected, [3, 1]);
    assert_eq!(tire.mesh.element(0).unwrap().0, &[3, 1, 2, 0]);
    let (x, v) = tire.mesh.node(1).unwrap();
    assert_eq!(x, &[1., 3., 3.]);
    assert_eq!(v, &[2., 5., 6.]);
    let mut mesh = tire.mesh;
    let spindle = mesh
        .add_rotation_node([1., 2., 3.], [1., 0., 0., 0.], [0.; 3], [0.; 3], true)
        .unwrap();
    let mesh = solid_loads::rim_connections(mesh, spindle, &tire.connected).unwrap();
    assert!(matches!(
        mesh.link(1),
        Some(chrono_rs::ancf_core::Link::NodeFrame {
            node: 1,
            position: [0., 1., 0.],
            ..
        })
    ));
    for field in ["BC_CONN", "BC_INT"] {
        assert!(spec.build(&frame, &SMALL.replace(field, "OTHER")).is_err());
    }
    assert!(SolidTireSpec::from_json(&JSON.replace("SolidFEATire", "ANCFTire")).is_err());
    assert!(SolidTireSpec::from_json(&JSON.replace("0.016e9", "-1")).is_err());
}

#[test]
fn hmmwv_lugged_coarse() {
    let spec = SolidTireSpec::from_json(JSON).unwrap();
    let frame = WheelFrame::default();
    for quirks in [false, true] {
        let tire = spec.build_with(&frame, INP, quirks).unwrap();
        let sizes = [
            tire.mesh.node_count(),
            tire.internal.len(),
            tire.connected.len(),
        ];
        assert_eq!(
            sizes,
            if quirks {
                [4499, 1130, 151]
            } else {
                [3548, 291, 39]
            }
        );
        assert_eq!(tire.mesh.element_count(), 11171);
        assert_eq!(tire.mesh.element(0).unwrap().0, &[1515, 3093, 267, 3092]);
        let mesh =
            solid_loads::pressure_loads(tire.mesh, &tire.internal, spec.default_pressure, quirks)
                .unwrap();
        assert_eq!(mesh.mesh_surface(0).unwrap().len(), 548);
        let material = spec.contact.create_material(ContactMethod::Smc).unwrap();
        let surface =
            solid_loads::contact_surface(&mesh, SurfaceKind::Mesh, 0., material, quirks).unwrap();
        assert_eq!(surface.num_triangles(), 6184);
    }
}

// The same reduced C3D10 as the native vehicle regression. The extra named
// node is unrelated to the pressure or rim sets.
const REDUCED: &str = "*NODE
1,0,0,0
2,1,0,0
3,0,1,0
4,0,0,1
5,.5,0,0
6,.5,.5,0
7,0,.5,0
8,0,0,.5
9,.5,0,.5
10,0,.5,.5
11,2,2,2
*ELEMENT,TYPE=C3D10,ELSET=TEST
1,1,2,3,4,5,6,7,8,9,10
*NSET,NSET=BC_INT
1,2,3,5,6
*NSET,NSET=BC_CONN
2,3,4,8,9,10
*NSET,NSET=OTHER
7,11";

#[test]
fn reduced_tetrahedron_uses_supported_nodes() {
    let spec = SolidTireSpec::from_json(JSON).unwrap();
    for quirks in [false, true] {
        let tire = spec
            .build_with(&WheelFrame::default(), REDUCED, quirks)
            .unwrap();
        assert_eq!(
            [
                tire.mesh.node_count(),
                tire.internal.len(),
                tire.connected.len()
            ],
            if quirks { [11, 5, 6] } else { [4, 3, 3] }
        );
        assert_eq!(tire.mesh.element(0).unwrap().0, &[3, 1, 2, 0]);
        assert_eq!(&tire.internal[..3], &[0, 1, 2]);
        assert_eq!(&tire.connected[..3], &[1, 2, 3]);
        let mesh =
            solid_loads::pressure_loads(tire.mesh, &tire.internal, spec.default_pressure, quirks)
                .unwrap();
        assert_eq!(mesh.mesh_surface(0).unwrap().len(), 1);
    }
}

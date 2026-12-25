//! Replay ChContactSurfaceSegmentSet::AddAllSegments, the node cloud additions
//! of ChContactSurfaceNodeCloud and ChContactSurfaceMesh::ConstructFromTrimesh
//! with OutputSimpleMesh against src/tests/rust/fea-contact-surfaces.sh.
use chrono_rs::fea::contact::{
    surface::{
        BeamElement, ContactSurface, SurfaceError, SurfaceKind, DEFAULT_POINT_RADIUS, MAX_PROXIES,
    },
    ContactNode, NodeKind,
};
use chrono_rs::math::Vec3;

// Positions are copied and compared as stored: exact.
const TOL: f64 = 0.;

fn rows() -> Vec<Vec<f64>> {
    include_str!("fea-contact-surfaces.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

fn of(rows: &[Vec<f64>], kind: f64) -> Vec<&Vec<f64>> {
    rows.iter().filter(|r| r[0] == kind && r[1] >= 0.).collect()
}

fn summary(rows: &[Vec<f64>], kind: f64) -> &[f64] {
    rows.iter().find(|r| r[0] == kind && r[1] == -1.).unwrap()
}

fn near(a: &[f64], e: &[f64], what: &str) {
    assert_eq!(a.len(), e.len(), "{what}");
    for (i, (x, y)) in a.iter().zip(e).enumerate() {
        assert!((x - y).abs() <= TOL, "{what}[{i}]: {x} vs {y}");
    }
}

fn surface(kind: SurfaceKind, rows: &[Vec<f64>]) -> ContactSurface {
    let mut s = ContactSurface::new(kind, None, Some(0));
    for r in of(rows, 0.) {
        let k = if r[2] == 1. {
            NodeKind::XyzRot
        } else {
            NodeKind::Xyz
        };
        let mut n = ContactNode::new(k, Vec3::new(r[3], r[4], r[5]));
        n.pos_dt = Vec3::new(r[6], r[7], r[8]);
        s.add_node(n).unwrap();
    }
    s
}

const ELEMENTS: [BeamElement; 7] = [
    BeamElement::Cable([3, 4]),
    BeamElement::Euler([11, 12]),
    BeamElement::Ancf3333([6, 7, 8]),
    BeamElement::Cable([4, 5]),
    BeamElement::Ancf3243([9, 10]),
    BeamElement::Euler([12, 13]),
    BeamElement::Cable([5, 3]),
];

fn aabb(s: &ContactSurface) -> [f64; 6] {
    let b = s.aabb();
    [b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z]
}

#[test]
fn segments_match_add_all_segments() {
    let rows = rows();
    let mut s = surface(SurfaceKind::SegmentSet, &rows);
    s.add_all_segments(&ELEMENTS, 0.015).unwrap();
    let mut list = s.segments_xyz();
    list.extend(s.segments_xyz_rot());
    let expected = of(&rows, 1.);
    assert_eq!(list.len(), expected.len());
    for (&i, r) in list.iter().zip(expected) {
        let c = s.contactable(i).unwrap();
        let rot = (c.proxy().kind == NodeKind::XyzRot) as u8 as f64;
        let got = [
            rot,
            c.node(0).unwrap() as f64,
            c.node(1).unwrap() as f64,
            c.owns_node(0).unwrap() as u8 as f64,
            c.owns_node(1).unwrap() as u8 as f64,
            s.radius(i).unwrap(),
        ];
        near(&got, &r[2..8], "segment");
    }
    let sum = summary(&rows, 1.);
    assert_eq!(s.num_segments() as f64, sum[2]);
    near(&aabb(&s), &sum[3..9], "segment AABB");
    // A node of the wrong kind rejects the whole call.
    let before = s.proxies().len();
    let bad = [BeamElement::Cable([0, 1]), BeamElement::Euler([0, 1])];
    assert_eq!(s.add_all_segments(&bad, 0.), Err(SurfaceError::Node));
    assert_eq!(s.proxies().len(), before);
}

#[test]
fn cloud_matches_add_nodes() {
    let rows = rows();
    let mut s = surface(SurfaceKind::NodeCloud, &rows);
    s.add_cloud_node(1, 0.01).unwrap();
    s.disable_self_collisions(3).unwrap();
    s.add_all_nodes(0.02).unwrap();
    s.add_nodes_from_node_set(&[2, 12, 6], 0.03).unwrap();
    let mut list = s.cloud_nodes();
    list.extend(s.cloud_nodes_rot());
    let expected = of(&rows, 2.);
    assert_eq!(list.len(), expected.len());
    for (&i, r) in list.iter().zip(expected) {
        let c = s.contactable(i).unwrap();
        let model = s.collision_model(i).unwrap();
        let got = [
            (c.proxy().kind == NodeKind::XyzRot) as u8 as f64,
            c.node(0).unwrap() as f64,
            s.radius(i).unwrap(),
            model.family_group() as f64,
            model.family_mask() as f64,
        ];
        near(&got, &r[2..7], "cloud node");
    }
    let sum = summary(&rows, 2.);
    assert_eq!(
        [s.num_cloud_nodes() as f64, s.num_cloud_nodes_rot() as f64],
        [sum[2], sum[3]]
    );
    assert_eq!(s.cloud_node(1), Some(1));
    assert_eq!(s.cloud_node_rot(0), Some(12));
    assert_eq!(s.cloud_node_rot(9), None);
    assert!(s.cloud_nodes_field().is_empty());
    // The default point radius of AddNode.
    let extra = s.add_cloud_node(0, DEFAULT_POINT_RADIUS).unwrap();
    assert_eq!(s.radius(extra), Some(0.001));
    s.set_contact_surface(extra, false).unwrap();
    near(&aabb(&s), &sum[4..10], "cloud AABB");
    assert!(!s.self_collide());
    assert_eq!(s.collision_family(), 3);
    // Rejections leave the surface unchanged.
    let before = s.proxies().len();
    assert_eq!(
        s.add_nodes_from_node_set(&[2, 99], 0.),
        Err(SurfaceError::Node)
    );
    assert_eq!(s.disable_self_collisions(15), Err(SurfaceError::Value));
    assert_eq!(
        s.add_face([0, 1, 2], [None; 3], [true; 3], [true; 3], 0.),
        Err(SurfaceError::Kind)
    );
    assert_eq!(s.proxies().len(), before);
    assert_eq!(s.collision_family(), 3);
    assert_eq!(s.num_cloud_nodes() as f64, sum[2] + 1.);
}

#[test]
fn mesh_matches_construct_from_trimesh() {
    let rows = rows();
    let mut s = ContactSurface::new(SurfaceKind::Mesh, None, None);
    let v = |p: [f64; 3]| Vec3::new(p[0], p[1], p[2]);
    let first = [
        [0., 0., 0.],
        [1., 0., 0.],
        [0., 1., 0.],
        [1., 1., 0.2],
        [2., 0.5, 0.],
        [0.5, 1.5, 0.3],
    ]
    .map(v);
    let second = [[0., 0., 2.], [1., 0., 2.], [0., 1., 2.], [1., 1., 2.5]].map(v);
    s.construct_from_trimesh(
        &first,
        &[
            [0, 1, 2],
            [2, 1, 3],
            [3, 1, 4],
            [2, 3, 5],
            [1, 2, 5],
            [4, 3, 5],
        ],
        0.01,
    )
    .unwrap();
    s.disable_self_collisions(2).unwrap();
    s.construct_from_trimesh(&second, &[[0, 1, 2], [1, 3, 2]], 0.05)
        .unwrap();
    let list = s.triangles_xyz();
    let expected = of(&rows, 3.);
    assert_eq!(list.len(), expected.len());
    for (&i, r) in list.iter().zip(expected) {
        let c = s.contactable(i).unwrap();
        let mut got: Vec<f64> = (0..3).map(|k| c.node(k).unwrap() as f64).collect();
        got.extend((0..3).map(|k| c.owns_node(k).unwrap() as u8 as f64));
        got.extend((0..3).map(|k| c.owns_edge(k).unwrap() as u8 as f64));
        got.extend(s.wing_nodes(i).unwrap().map(|k| k as f64));
        got.push(s.radius(i).unwrap());
        got.push(s.collision_model(i).unwrap().family_group() as f64);
        near(&got, &r[2..16], "face");
    }
    let sum = summary(&rows, 3.);
    assert_eq!(
        [s.num_triangles() as f64, s.num_vertices() as f64],
        [sum[2], sum[3]]
    );
    near(&aabb(&s), &sum[4..10], "mesh AABB");
    let m = s.output_simple_mesh();
    for (k, r) in of(&rows, 4.).iter().enumerate() {
        let (p, w) = (m.vert_pos[k], m.vert_vel[k]);
        near(&[p.x, p.y, p.z, w.x, w.y, w.z], &r[2..8], "simple vertex");
    }
    assert_eq!(m.vert_pos.len(), of(&rows, 4.).len());
    for (k, r) in of(&rows, 5.).iter().enumerate() {
        let mut got: Vec<f64> = m.triangles[k].map(|x| x as f64).to_vec();
        got.extend(m.owns_node[k].map(|b| b as u8 as f64));
        got.extend(m.owns_edge[k].map(|b| b as u8 as f64));
        near(&got, &r[2..11], "simple face");
    }
    assert!(s.triangles_xyz_rot().is_empty() && s.triangles_field().is_empty());
    // A face index past the vertices rejects the whole call.
    let before = (s.nodes().len(), s.proxies().len());
    assert_eq!(
        s.construct_from_trimesh(&first, &[[0, 1, 6]], 0.),
        Err(SurfaceError::Node)
    );
    assert_eq!(
        s.construct_from_trimesh(&first, &[[0, 1, 2]], -1.),
        Err(SurfaceError::Value)
    );
    assert_eq!((s.nodes().len(), s.proxies().len()), before);
    // The same triangles through AddFacesFromTripletsXYZ.
    let mut t = ContactSurface::new(SurfaceKind::Mesh, None, None);
    for p in first {
        t.add_node(ContactNode::new(NodeKind::Xyz, p)).unwrap();
    }
    t.add_faces_from_triplets(
        &[
            [0, 1, 2],
            [2, 1, 3],
            [3, 1, 4],
            [2, 3, 5],
            [1, 2, 5],
            [4, 3, 5],
        ],
        0.01,
    )
    .unwrap();
    for i in 0..6 {
        assert_eq!(t.wing_nodes(i), s.wing_nodes(i));
        assert_eq!(t.proxies()[i].owns_edge, s.proxies()[i].owns_edge);
    }
}

#[test]
fn collision_models_and_physics_item() {
    let rows = rows();
    let mut s = surface(SurfaceKind::Mesh, &rows);
    s.add_face([0, 1, 2], [None; 3], [true; 3], [true; 3], 0.02)
        .unwrap();
    s.add_face([11, 12, 13], [None; 3], [true, false, true], [false; 3], 0.)
        .unwrap();
    // AddFace without wing nodes points at the first vertex of each edge (ChContactSurfaceMesh.cpp:897-899).
    assert_eq!(s.wing_nodes(1), Some([11, 12, 13]));
    assert_eq!(s.num_triangles(), 2);
    assert_eq!(s.collision_models().len(), 2);
    let b = s.collision_model(0).unwrap().bounding_box(true);
    // ChCollisionShapeConnectedTriangle::GetBoundingBox spans the vertices.
    assert_eq!([b.min.x, b.max.x, b.max.y], [0., 1., 1.]);
    assert_eq!(s.physics_item(), Some(0));
    s.set_physics_item(Some(5));
    assert_eq!(s.contactable(1).unwrap().physics_item(), Some(5));
    s.set_physics_item(None);
    assert_eq!(s.contactable(1).unwrap().physics_item(), None);
    assert!(s.material().is_none());
    // The largest proxy count is enforced before anything is added.
    let mut big = ContactSurface::new(SurfaceKind::NodeCloud, None, None);
    big.add_node(ContactNode::new(NodeKind::Xyz, Vec3::ZERO))
        .unwrap();
    let ids = vec![0; MAX_PROXIES + 1];
    assert_eq!(
        big.add_nodes_from_node_set(&ids, 0.),
        Err(SurfaceError::Limit)
    );
    assert!(big.proxies().is_empty());
    big.add_nodes_from_node_set(&ids[1..], 0.).unwrap();
    assert_eq!(big.proxies().len(), MAX_PROXIES);
    assert_eq!(big.add_cloud_node(0, 0.), Err(SurfaceError::Limit));
}

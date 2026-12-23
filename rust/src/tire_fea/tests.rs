use super::*;
use crate::math::{Quat, Vec3};

fn moving_frame() -> WheelFrame {
    WheelFrame {
        position: Vec3::new(0.3, -0.2, 0.6),
        rotation: Quat::from_axis_angle(Vec3::new(1., 2., 3.).normalized(), 0.4),
        velocity: Vec3::new(1.5, -0.25, 0.1),
        angular_velocity: Vec3::new(0.2, 7.0, -0.3),
    }
}

fn small_reissner() -> TireSpec {
    let mut s = TireSpec::hmmwv_reissner();
    s.set_divisions(6, 1, 1, 1).unwrap();
    s
}

#[test]
fn rejected_changes_leave_the_specification_unchanged() {
    let mut s = TireSpec::hmmwv_ancf(false);
    let before = s.clone();
    assert_eq!(s.set_divisions(2, 1, 1, 1), Err(Error::InvalidInput));
    assert_eq!(
        s.set_divisions(MAX_DIVISIONS_CIRCUMFERENCE + 1, 1, 1, 1),
        Err(Error::TooLarge)
    );
    assert_eq!(
        s.set_divisions(4, MAX_DIVISIONS_WIDTH, 1, 1),
        Err(Error::TooLarge)
    );
    assert_eq!(
        s.set_toroidal(0.3, 0.1, 0.01, 6, 4),
        Err(Error::InvalidInput)
    );
    assert_eq!(s, before);
    let mut t = TireSpec::ancf_toroidal();
    let before = t.clone();
    assert_eq!(
        t.set_toroidal(0.3, -0.1, 0.01, 6, 4),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        t.set_toroidal(0.3, 0.1, 0., 6, 4),
        Err(Error::InvalidSection)
    );
    assert_eq!(
        t.set_toroidal(0.3, 0.1, 0.01, 6, 0),
        Err(Error::InvalidInput)
    );
    assert_eq!(t, before);
    // The largest accepted mesh and one division more.
    let mut big = TireSpec::ancf_toroidal();
    assert!(big
        .set_toroidal(0.3, 0.1, 0.01, 77, MAX_DIVISIONS_WIDTH)
        .is_ok());
    assert_eq!(
        big.set_toroidal(0.3, 0.1, 0.01, 78, MAX_DIVISIONS_WIDTH),
        Err(Error::TooLarge)
    );
}

#[test]
fn invalid_input_is_refused() {
    let s = TireSpec::ancf_toroidal();
    let mut frame = WheelFrame::default();
    frame.position.x = f64::NAN;
    assert_eq!(s.build(&frame, false), Err(Error::InvalidInput));
    frame = WheelFrame {
        rotation: Quat::new(2., 0., 0., 0.),
        ..WheelFrame::default()
    };
    assert_eq!(s.build(&frame, false), Err(Error::InvalidInput));
    assert_eq!(TireSpec::from_json("{"), Err(Error::InvalidInput));
    assert_eq!(
        TireSpec::from_json(&" ".repeat(MAX_JSON_BYTES + 1)),
        Err(Error::TooLarge)
    );
    let text = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_ANCF4Tire.json");
    let bad_id = text.replacen("[ 2 , 1 , 1 , 0 ]", "[ 2 , 1 , 3 , 0 ]", 1);
    assert_ne!(bad_id, text);
    assert_eq!(
        TireSpec::from_ancf_json(&bad_id),
        Err(Error::InvalidSection)
    );
    assert_eq!(TireSpec::from_reissner_json(text), Err(Error::InvalidInput));
    let mesh = s.build(&WheelFrame::default(), false).unwrap();
    assert_eq!(
        analysis::pressure_forces(&mesh, &mesh.nodes[1..], 1e5),
        Err(Error::InvalidInput)
    );
    let mut state = mesh.nodes.clone();
    state[3].velocity.y = f64::INFINITY;
    assert_eq!(
        analysis::internal_forces(&mesh, &state, false),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        analysis::pressure_forces(&mesh, &mesh.nodes, f64::NAN),
        Err(Error::InvalidInput)
    );
}

#[test]
fn reissner_node_frames_follow_the_wheel_by_default() {
    let frame = moving_frame();
    let s = small_reissner();
    let compiled = s.build(&frame, true).unwrap();
    let fixed = s.build(&frame, false).unwrap();
    let identity = s.build(&WheelFrame::default(), false).unwrap();
    let mut largest = 0f64;
    for k in 0..compiled.nodes.len() {
        // The compiled frame ignores the wheel rotation: it equals the frame of
        // a wheel at rest at the origin.
        let (a, b) = (compiled.nodes[k].rotation, identity.nodes[k].rotation);
        assert!((a.w - b.w).abs() + (a.vector() - b.vector()).norm() < 1e-15);
        let want = frame.rotation * b;
        let got = fixed.nodes[k].rotation;
        assert!((got.w - want.w).abs() + (got.vector() - want.vector()).norm() < 1e-14);
        // The X axis of the node is the profile tangent, which the positions confirm.
        largest = largest.max((a.w - got.w).abs());
    }
    assert!(largest > 1e-3, "the rotated wheel must change the frames");
}

#[test]
fn reissner_mass_is_lumped_by_default_and_zero_as_compiled() {
    let mut reissner = TireSpec::reissner_toroidal();
    reissner.set_toroidal(0.3, 0.15, 0.012, 24, 8).unwrap();
    let mut ancf = TireSpec::ancf_toroidal();
    ancf.set_toroidal(0.3, 0.15, 0.012, 24, 8).unwrap();
    let frame = moving_frame();
    let r = reissner.build(&frame, false).unwrap();
    let a = ancf.build(&frame, false).unwrap();
    let compiled = analysis::mass_properties(&r, true).unwrap();
    assert_eq!(compiled.mass, 0.);
    let lumped = analysis::mass_properties(&r, false).unwrap();
    let exact = analysis::mass_properties(&a, false).unwrap();
    // The toroidal mesh covers the outer half of the torus, of area
    // 2 pi r (pi R + 2 r). The bilinear facets are inscribed, so the lumped
    // Reissner mass is a little below rho t A; the ANCF mass integrates the
    // same facets through the thickness and agrees within a few percent.
    let (big, small) = (0.3, 0.15);
    let half = 2.
        * std::f64::consts::PI
        * small
        * (std::f64::consts::PI * big + 2. * small)
        * 500.
        * 0.012;
    assert!(
        lumped.mass < half && lumped.mass > 0.98 * half,
        "{} vs {half}",
        lumped.mass
    );
    assert!((lumped.mass - exact.mass).abs() < 0.03 * exact.mass);
    // The centre of mass is the wheel centre for a full ring.
    assert!((lumped.com - frame.position).norm() < 1e-12);
}

#[test]
fn shared_reissner_damping_differs_from_per_layer_damping() {
    let frame = moving_frame();
    let mesh = small_reissner().build(&frame, false).unwrap();
    let mut state = mesh.nodes.clone();
    for (k, n) in state.iter_mut().enumerate() {
        n.velocity += Vec3::new(0.01 * k as f64, -0.02, 0.03);
        n.angular_velocity = Vec3::new(0.1, -0.2 * k as f64, 0.05);
    }
    let own = analysis::internal_forces(&mesh, &state, false).unwrap();
    let shared = analysis::internal_forces(&mesh, &state, true).unwrap();
    let diff = own
        .iter()
        .zip(&shared)
        .fold(0f64, |m, (a, b)| m.max((a - b).abs()));
    assert!(
        diff > 1e-6,
        "layers of a shared material have their own damping"
    );
    // A single-material, single-layer tire has nothing to share.
    let toroidal = TireSpec::reissner_toroidal().build(&frame, false).unwrap();
    let mut state = toroidal.nodes.clone();
    for n in &mut state {
        n.velocity += Vec3::new(0.1, 0.2, -0.1);
    }
    assert_eq!(
        analysis::internal_forces(&toroidal, &state, false).unwrap(),
        analysis::internal_forces(&toroidal, &state, true).unwrap()
    );
}

#[test]
fn rim_nodes_and_pressure_resultant() {
    let s = TireSpec::hmmwv_ancf4_lumped(8, 1, 1, 2);
    let mesh = s.build(&WheelFrame::default(), false).unwrap();
    // The first and the last node of every ring.
    assert_eq!(mesh.rim_nodes.len(), 16);
    for (k, &n) in mesh.rim_nodes.iter().enumerate() {
        let ring = k / 2;
        assert_eq!(n, ring * 9 + if k % 2 == 0 { 0 } else { 8 });
    }
    // A pressure on a closed ring of shells has no net force along the axis
    // when the profile is symmetric, and none in the wheel plane.
    let q = analysis::pressure_forces(&mesh, &mesh.nodes, 2e5).unwrap();
    let (offsets, _) = mesh.offsets();
    let mut net = Vec3::ZERO;
    for &o in &offsets {
        net += Vec3::new(q[o], q[o + 1], q[o + 2]);
    }
    let scale = q.iter().fold(0f64, |m, v| m.max(v.abs()));
    assert!(net.norm() < 1e-9 * scale, "net pressure force {net:?}");
}

#[test]
fn default_reissner_mass_includes_the_lugs() {
    // ChDeformableTire::GetTireMass documents the tire mass; the lugs of
    // ReissnerTire are part of the tire. The lumped mass of a
    // ChElementHexaCorot_8 is V rho / 8 on each node.
    let text = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
    let mut s = TireSpec::from_reissner_json(text).unwrap();
    s.set_divisions(6, 2, 4, 2).unwrap();
    s.lugs.as_mut().unwrap().copies = 2;
    let mesh = s.build(&moving_frame(), false).unwrap();
    let mut without = mesh.clone();
    without.elements.retain(|e| e.region != Region::Lug);
    let shells = analysis::mass_properties(&without, false).unwrap().mass;
    let [young, poisson, density, _] = mesh.lug_material.unwrap();
    let material = crate::hexa::Material::new(young, poisson, density).unwrap();
    let mut lugs = 0.;
    for e in mesh.elements.iter().filter(|e| e.region == Region::Lug) {
        let p: Vec<Vec3> = e.nodes.iter().map(|&n| mesh.nodes[n].position).collect();
        let hexa = crate::hexa::Element::new(crate::hexa::Kind::Hexa8, &p, material, None)
            .expect("lug hexahedron");
        assert!(hexa.volume() > 0.);
        lugs += hexa.mass();
    }
    assert!(lugs > 0.);
    let all = analysis::mass_properties(&mesh, false).unwrap();
    assert!(
        (all.mass - (shells + lugs)).abs() < 1e-12 * all.mass,
        "{} vs {} + {}",
        all.mass,
        shells,
        lugs
    );
    assert_eq!(all.element_masses.len(), mesh.elements.len());
    // As compiled, neither the shells nor the lugs lump a mass.
    let compiled = analysis::mass_properties(&mesh, true).unwrap();
    assert_eq!(compiled.mass, 0.);
    assert_eq!(compiled.element_masses.len(), mesh.elements.len());
}

#[test]
fn empty_lug_ribbons_count_against_the_lug_limit() {
    // Empty ribbons add no nodes, but build still visits every copy of every
    // ribbon: 4096 copies of 330000 empty ribbons pass the point limits and
    // take seconds in one call.
    let text = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
    let mut s = TireSpec::from_reissner_json(text).unwrap();
    s.set_divisions(3, 1, 0, 0).unwrap();
    let before = s.clone();
    let lugs = s.lugs.as_mut().unwrap();
    lugs.ribbons = vec![Vec::new(); MAX_LUG_POINTS + 1];
    lugs.copies = 1;
    assert_eq!(s.build(&WheelFrame::default(), false), Err(Error::TooLarge));
    let lugs = s.lugs.as_mut().unwrap();
    lugs.ribbons = vec![Vec::new(); 2];
    lugs.copies = MAX_LUG_POINTS;
    assert_eq!(s.build(&WheelFrame::default(), false), Err(Error::TooLarge));
    s.lugs.as_mut().unwrap().copies = MAX_LUG_POINTS / 2;
    assert!(s.build(&WheelFrame::default(), false).is_ok());
    // The JSON reader refuses the same table.
    let hostile = text.replacen(
        "\"Number Lugs Copies\"",
        "\"Number Lugs Copies\": 4096, \"Unused\"",
        1,
    );
    let ribbons = format!("\"Lugs\": [{}],", vec!["[]"; 5000].join(","));
    let hostile = hostile.replacen("\"Lugs\"", &format!("{ribbons} \"Unused Lugs\""), 1);
    assert_eq!(TireSpec::from_reissner_json(&hostile), Err(Error::TooLarge));
    assert_eq!(
        before.build(&WheelFrame::default(), false).map(|_| ()),
        Ok(())
    );
}

#[test]
fn a_flat_lug_has_no_default_mass() {
    // Lugs of zero height have zero volume: the default mass refuses them,
    // the compiled mass (zero for every Reissner tire) does not look at them.
    let text = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
    let mut s = TireSpec::from_reissner_json(text).unwrap();
    s.set_divisions(6, 2, 4, 2).unwrap();
    let lugs = s.lugs.as_mut().unwrap();
    lugs.copies = 2;
    for p in lugs.ribbons.iter_mut().flatten() {
        p.ha = 0.;
        p.hb = 0.;
    }
    let mesh = s.build(&WheelFrame::default(), false).unwrap();
    assert_eq!(
        analysis::mass_properties(&mesh, false).map(|m| m.mass),
        Err(Error::Element)
    );
    assert_eq!(
        analysis::mass_properties(&mesh, true).map(|m| m.mass),
        Ok(0.)
    );
}

#[test]
fn pressure_falls_back_to_the_default_when_not_positive() {
    // ChDeformableTire::Initialize: m_pressure <= 0 takes GetDefaultPressure.
    let s = TireSpec::hmmwv_ancf4_lumped(40, 1, 2, 2);
    assert_eq!(s.default_pressure, 300e3);
    assert_eq!(s.effective_pressure(0.), 300e3);
    assert_eq!(s.effective_pressure(-1.), 300e3);
    assert_eq!(s.effective_pressure(1e-3), 1e-3);
    assert_eq!(s.effective_pressure(2e5), 2e5);
}

#[test]
fn json_contact_and_isotropic_materials_are_read() {
    // ReadMaterialInfoJSON: friction, restitution, normal stiffness and
    // damping of the HMMWV file (0.9, 0.1, 2e6, 13).
    let ancf = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_ANCF4Tire.json");
    let s = TireSpec::from_ancf_json(ancf).unwrap();
    let c = s.contact.unwrap();
    assert_eq!(
        (c.friction, c.restitution, c.stiffness, c.damping),
        (Some(0.9), Some(0.1), Some(2e6), Some(13.))
    );
    // The HMMWV class constants are single precision.
    let h = TireSpec::hmmwv_reissner().contact.unwrap();
    assert_eq!(
        (h.friction, h.restitution, h.stiffness, h.damping),
        (
            Some(0.9f32 as f64),
            Some(0.1f32 as f64),
            Some(2e6),
            Some(13.)
        )
    );
    assert_eq!(TireSpec::hmmwv_ancf(true).contact, Some(h));
    // "Isotropic" layer materials: ChMaterialShellANCF(rho, E, nu) and
    // ChMaterialShellReissnerIsothropic(rho, E, nu) with the shear factor 1
    // and the torque factor 0.1 of its defaults.
    let iso = "{ \"Type\": \"Isotropic\", \"Density\": 1200.0, \"E\": 5.0e7, \"nu\": 0.35 }";
    let text = replace_first_material(ancf, iso);
    let s = TireSpec::from_ancf_json(&text).unwrap();
    let want = crate::shell_ancf::Material::isotropic(1200., 5.0e7, 0.35).unwrap();
    assert_eq!(s.materials[0], LayerMaterial::Ancf(Box::new(want)));
    let reissner = include_str!("../../../data/vehicle/hmmwv/tire/HMMWV_ReissnerTire.json");
    let iso = "{ \"Type\": \"Isotropic\", \"Density\": 1200.0, \"E\": 5.0e7, \"nu\": 0.35 }";
    let text = replace_first_material(reissner, iso);
    let s = TireSpec::from_reissner_json(&text).unwrap();
    let e = Elasticity::isotropic(5.0e7, 0.35, 1.0, 0.1).unwrap();
    let want = ReissnerMaterial::new(1200., e, Some(s.alpha)).unwrap();
    assert_eq!(s.materials[0], LayerMaterial::Reissner(Box::new(want)));
}

/// The text with the first object of its "Materials" array replaced.
fn replace_first_material(text: &str, material: &str) -> String {
    let start = text.find("\"Materials\"").unwrap();
    let open = start + text[start..].find('{').unwrap();
    let close = open + text[open..].find('}').unwrap();
    format!("{}{}{}", &text[..open], material, &text[close + 1..])
}

#[test]
fn a_toroidal_spec_without_layers_is_refused() {
    let mut s = TireSpec::ancf_toroidal();
    if let Geometry::Toroidal { section, .. } = &mut s.geometry {
        section.layers.clear();
    }
    let before = s.clone();
    assert_eq!(
        s.set_toroidal(0.3, 0.15, 0.012, 6, 4),
        Err(Error::InvalidSection)
    );
    assert_eq!(s, before);
}

#[test]
fn a_malformed_mesh_is_refused_by_the_analysis() {
    let s = TireSpec::hmmwv_ancf4_lumped(5, 1, 1, 2);
    let mesh = s.build(&WheelFrame::default(), false).unwrap();
    let mut bad = mesh.clone();
    bad.elements[0].nodes[2] = bad.nodes.len();
    assert_eq!(
        analysis::mass_properties(&bad, false).map(|m| m.mass),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        analysis::pressure_forces(&bad, &bad.nodes, 1e5),
        Err(Error::InvalidInput)
    );
    assert_eq!(
        analysis::internal_forces(&bad, &bad.nodes, false),
        Err(Error::InvalidInput)
    );
    let mut short = mesh.clone();
    short.elements[1].nodes.pop();
    assert_eq!(
        analysis::internal_forces(&short, &short.nodes, false),
        Err(Error::InvalidInput)
    );
    let mut layer = mesh.clone();
    layer.elements[0].layers[0].material = 99;
    assert_eq!(
        analysis::mass_properties(&layer, false).map(|m| m.mass),
        Err(Error::InvalidMaterial)
    );
}

#[test]
fn an_overflowing_pressure_load_is_refused() {
    // Positions of 1e160 m give element areas beyond the f64 range.
    let s = TireSpec::hmmwv_ancf4_lumped(5, 1, 1, 2);
    let mesh = s.build(&WheelFrame::default(), false).unwrap();
    let mut state = mesh.nodes.clone();
    for n in &mut state {
        n.position = n.position * 1e160;
    }
    assert_eq!(
        analysis::pressure_forces(&mesh, &state, 1e5).map(|q| q.len()),
        Err(Error::Element)
    );
}

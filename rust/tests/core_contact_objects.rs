//! `NscContact`, `SmcContact` and `ContactContainer` against ChContactNSC, ChContactNSCrolling, ChContactSMC and the two
//! containers, and the contact hooks of a system in its steps. The table mixes historical compatibility fields
//! from `47d2a9b0d1` with current Q, K, R and stiff steps. See src/tests/rust/check-contact-stiffness.py.
use chrono_rs::{
    descriptor::SystemDescriptor,
    fea::contact::ContactError,
    geometry::Contact,
    math::{Frame, Quat, Vec3},
    multicore_contact::contacts::AddContactCallback,
    physics::{
        contact_material::{
            CompositeNsc, CompositeSmc, ContactMaterial, ContactMaterialNsc, ContactMaterialSmc,
            SurfaceFriction,
        },
        Body, CompiledQuirks, Composite, ContactCompliance, ContactContainer, ContactResistance,
        HertzMaterial, Hit, Nsc, NscContact, ReportedContact, Smc, SmcAdhesion, SmcContact,
        SmcMaterial, SmcModel, System,
    },
};

const TABLE: &str = include_str!("core-contact-objects.csv");

fn table(kind: usize) -> impl Iterator<Item = Vec<f64>> {
    TABLE.lines().filter_map(move |line| {
        let mut values = line.split(',').map(|x| x.parse::<f64>().unwrap());
        (values.next()? == kind as f64).then(|| values.collect())
    })
}

/// Reads a row from left to right.
struct Reader<'a>(&'a [f64]);

impl<'a> Reader<'a> {
    fn take(&mut self, n: usize) -> &'a [f64] {
        let (head, rest) = self.0.split_at(n);
        self.0 = rest;
        head
    }
    fn one(&mut self) -> f64 {
        self.take(1)[0]
    }
    fn count(&mut self) -> usize {
        self.one() as usize
    }
    fn flag(&mut self) -> bool {
        self.one() != 0.
    }
    fn vec(&mut self) -> Vec3 {
        xyz(self.take(3))
    }
    fn floats<const N: usize>(&mut self) -> [f32; N] {
        let v = self.take(N);
        std::array::from_fn(|i| v[i] as f32)
    }
    fn hit(&mut self) -> Hit {
        let (a, b) = (self.count(), self.count());
        let (point_a, point_b, normal) = (self.vec(), self.vec(), self.vec());
        Hit {
            a,
            b,
            contact: Contact {
                point_a,
                point_b,
                normal,
                depth: self.one(),
                effective_radius: self.one(),
            },
        }
    }
}

const fn v(x: f64, y: f64, z: f64) -> Vec3 {
    Vec3::new(x, y, z)
}
fn xyz(d: &[f64]) -> Vec3 {
    v(d[0], d[1], d[2])
}
fn list(p: Vec3) -> [f64; 3] {
    [p.x, p.y, p.z]
}
fn quat(q: Quat) -> [f64; 4] {
    [q.w, q.x, q.y, q.z]
}
fn turn(angle: f64, axis: Vec3) -> Quat {
    let (s, c) = (0.5 * angle).sin_cos();
    let a = axis.normalized() * s;
    Quat::new(c, a.x, a.y, a.z)
}

/// The largest difference, relative to max(scale, |expected|).
fn error(actual: &[f64], expected: &[f64], scale: f64) -> f64 {
    assert_eq!(actual.len(), expected.len());
    let pairs = actual.iter().zip(expected);
    let worst = pairs.map(|(a, e)| (a - e).abs() / e.abs().max(scale));
    worst.fold(0., |m, e| if e.is_nan() { f64::INFINITY } else { e.max(m) })
}

fn check(name: &str, worst: &mut f64, actual: &[f64], expected: &[f64], scale: f64, bound: f64) {
    let e = error(actual, expected, scale);
    assert!(e <= bound, "{name}: {e:e}\n{actual:?}\n{expected:?}");
    *worst = worst.max(e);
}

/// The five bodies of the generator: position, rotation angle and axis, velocity, angular velocity in body axes, mass.
fn world() -> System {
    let bodies = [
        (
            v(0.4, -1.1, 0.2),
            0.7,
            v(1., 2., -1.),
            v(0.3, 0., -0.1),
            v(0., 0.2, 0.4),
            5.,
        ),
        (
            v(-0.6, 0.9, 1.3),
            2.1,
            v(-2., 1., 3.),
            v(1.5, -0.7, 0.2),
            v(0.8, -1.9, 2.6),
            2.5,
        ),
        (
            v(0.1, 0.2, -0.3),
            -1.3,
            v(0., 1., 1.),
            v(-0.4, 0.6, 0.9),
            v(-3.1, 0.5, 1.2),
            0.75,
        ),
        (v(2., -3., 4.), 0.4, Vec3::X, Vec3::ZERO, Vec3::ZERO, 1.),
        (Vec3::ZERO, 0., Vec3::Z, Vec3::Y, Vec3::X, 3.),
    ];
    let mut world = System::default();
    for (k, (position, angle, axis, velocity, omega, mass)) in bodies.into_iter().enumerate() {
        let mut body = Body::new(mass, position).unwrap();
        body.orientation = turn(angle, axis);
        body.velocity = velocity;
        body.angular_velocity = body.orientation.rotate(omega);
        body.fixed = k == 0;
        body.sleep.asleep = k == 3;
        if k == 2 {
            body.reference_to_com =
                Frame::new(v(0.2, -0.1, 0.35), turn(0.6, v(1., -1., 2.))).inverse();
        }
        world.add_body(body);
    }
    world
}

fn composite_nsc(m: [f32; 11]) -> CompositeNsc {
    CompositeNsc {
        static_friction: m[0],
        sliding_friction: m[1],
        rolling_friction: m[2],
        spinning_friction: m[3],
        restitution: m[4],
        cohesion: m[5],
        dampingf: m[6],
        compliance: m[7],
        compliance_t: m[8],
        compliance_rolling: m[9],
        compliance_spinning: m[10],
    }
}

fn composite_smc(m: [f32; 13]) -> CompositeSmc {
    CompositeSmc {
        e_eff: m[0],
        g_eff: m[1],
        mu_eff: m[2],
        mu_roll_eff: m[3],
        mu_spin_eff: m[4],
        cr_eff: m[5],
        adhesion_eff: m[6],
        adhesion_mult_dmt_eff: m[7],
        adhesion_s_perko_eff: m[8],
        kn: m[9],
        kt: m[10],
        gn: m[11],
        gt: m[12],
    }
}

fn friction(m: &[f32]) -> SurfaceFriction {
    SurfaceFriction {
        static_friction: m[0],
        sliding_friction: m[1],
        rolling_friction: m[2],
        spinning_friction: m[3],
        restitution: m[4],
    }
}

fn surface_nsc(m: [f32; 11]) -> ContactMaterialNsc {
    ContactMaterialNsc {
        friction: friction(&m),
        cohesion: m[5],
        dampingf: m[6],
        compliance: m[7],
        compliance_t: m[8],
        compliance_rolling: m[9],
        compliance_spinning: m[10],
    }
}

fn surface_smc(m: [f32; 14]) -> ContactMaterialSmc {
    ContactMaterialSmc {
        friction: friction(&m),
        young_modulus: m[5],
        poisson_ratio: m[6],
        constant_adhesion: m[7],
        adhesion_mult_dmt: m[8],
        adhesion_s_perko: m[9],
        kn: m[10],
        kt: m[11],
        gn: m[12],
        gt: m[13],
    }
}

fn coat(body: &mut Body, material: ContactMaterial) {
    let friction = match &material {
        ContactMaterial::Nsc(m) => {
            body.resistance = ContactResistance {
                rolling: m.friction.rolling_friction.into(),
                spinning: m.friction.spinning_friction.into(),
            };
            body.cohesion_impulse = m.cohesion.into();
            body.compliance = ContactCompliance {
                normal: m.compliance.into(),
                tangential: m.compliance_t.into(),
                rolling: m.compliance_rolling.into(),
                spinning: m.compliance_spinning.into(),
                damping: m.dampingf.into(),
            };
            m.friction
        }
        ContactMaterial::Smc(m) => {
            body.hertz_material = HertzMaterial {
                young: m.young_modulus.into(),
                poisson: m.poisson_ratio.into(),
            };
            body.smc_material = SmcMaterial {
                kn: m.kn.into(),
                kt: m.kt.into(),
                gn: m.gn.into(),
                gt: m.gt.into(),
                adhesion: m.constant_adhesion.into(),
                adhesion_dmt: m.adhesion_mult_dmt.into(),
            };
            m.friction
        }
    };
    body.material.friction = Some(friction.static_friction.into());
    body.material.restitution = Some(friction.restitution.into());
}

fn pattern(n: usize, scale: f64) -> Vec<f64> {
    (0..n)
        .map(|i| scale * (0.7 * (i + 1) as f64 - 2.))
        .collect()
}

fn jacobians(c: &NscContact) -> Vec<f64> {
    c.rows().iter().flat_map(|r| r.jacobian.concat()).collect()
}
fn biases(c: &NscContact) -> Vec<f64> {
    c.rows().iter().map(|r| r.bias).collect()
}
fn compliances(c: &NscContact) -> Vec<f64> {
    c.rows().iter().map(|r| r.flags.compliance()).collect()
}

/// Closed forms. The largest relative difference is 6.7e-16.
const TOLERANCE: f64 = 5e-15;

#[test]
fn nsc_contacts_match_chrono() {
    let world = world();
    let mut worst = 0.;
    let mut count = 0;
    let mut fresh = Vec::new();
    for row in table(0) {
        let mut d = Reader(&row);
        let hit = d.hit();
        let composite = composite_nsc(d.floats());
        let stale = d.flag();
        let (h, c, clamp, recovery) = (d.one(), d.one(), d.flag(), d.one());
        let cached = d.flag();
        let cache: [f32; 3] = d.floats();
        let expected = d.0;
        let n = expected[0] as usize;
        let run = |quirks: bool| -> Vec<f64> {
            let start = if stale {
                CompositeNsc {
                    static_friction: 0.3,
                    sliding_friction: 0.3,
                    rolling_friction: 0.02,
                    spinning_friction: 0.01,
                    dampingf: 0.01,
                    compliance: 2e-4,
                    compliance_t: 3e-4,
                    compliance_rolling: 5e-4,
                    compliance_spinning: 7e-4,
                    ..CompositeNsc::default()
                }
            } else {
                composite
            };
            let cache = cached.then_some(cache);
            let mut o = NscContact::new(&world, hit, &start, cache).unwrap();
            o.set_compiled_quirks(quirks);
            if stale {
                // The object of a contact with 6 rows, of which the next contact uses the first n.
                let m = o.rows().len();
                let mut qc = vec![0.; m];
                o.load_constraint_c(&world, h, 0, &mut qc, c, clamp, recovery)
                    .unwrap();
                o.to_descriptor(0, &pattern(m, 1.), &qc).unwrap();
                o.reset(&world, hit, &composite, cache).unwrap();
            }
            let mut out = vec![n as f64];
            assert_eq!(o.rows().len(), n);
            assert_eq!(o.is_rolling(), n == 6);
            out.extend(o.hit().contact_plane().into_iter().flat_map(list));
            let coords = o.hit().contact_coords();
            out.extend(list(coords.position));
            out.extend(quat(coords.rotation));
            out.extend(jacobians(&o));
            out.extend(list(o.contact_force()));
            out.extend(list(o.contact_torque()));
            out.extend([
                o.friction(),
                o.rolling_friction().into(),
                o.spinning_friction().into(),
            ]);
            out.extend(biases(&o));
            let mut qc = vec![0.25; n + 2];
            o.load_constraint_c(&world, h, 1, &mut qc, c, clamp, recovery)
                .unwrap();
            assert_eq!([qc[0], qc[n + 1]], [0.25; 2]);
            out.extend(&qc[1..=n]);
            out.extend(compliances(&o));
            let mut r = vec![0.5; 18];
            o.load_residual_cql(1, &mut r, &pattern(n + 1, 3.), 1.5)
                .unwrap();
            out.extend(r);
            o.scatter_reactions(1, &pattern(n + 1, 2.)).unwrap();
            let mut l = vec![0.; n];
            o.gather_reactions(0, &mut l).unwrap();
            out.extend(&l);
            assert_eq!(o.reaction_cache().is_some(), cached);
            out.extend(
                o.reaction_cache()
                    .unwrap_or([1.5, -0.25, 0.75])
                    .map(f64::from),
            );
            o.bi_reset();
            o.bi_load_c(&world, h, c, recovery, clamp).unwrap();
            out.extend(biases(&o));
            o.to_descriptor(1, &pattern(n + 1, 5.), &qc).unwrap();
            o.fetch_react(2.5).unwrap();
            o.from_descriptor(0, &mut l).unwrap();
            assert_eq!(l, &pattern(n + 1, 5.)[1..]);
            out.extend(list(o.contact_force()));
            out.extend(list(o.contact_torque()));
            out
        };
        if stale {
            // Before #493, Reset kept the terms of the old contact; the default gives the contact of the row before.
            // The generator's first object has the row count of the new contact, so both have the same rows.
            check("stale", &mut worst, &run(true), expected, 1., TOLERANCE);
            assert!(error(&run(false), expected, 1.) > 1e-3);
            check("fresh", &mut worst, &run(false), &fresh, 1., TOLERANCE);
        } else {
            check("contact", &mut worst, &run(false), expected, 1., TOLERANCE);
            fresh = expected.to_vec();
        }
        count += 1;
    }
    assert_eq!(count, 78);
    println!("nsc contacts: {worst:e}");
}

fn smc_settings(model: usize, props: bool, adhesion: usize, tangential: usize) -> Smc {
    Smc {
        model: [
            SmcModel::Hooke,
            SmcModel::Hertz,
            SmcModel::PlainCoulomb,
            SmcModel::Flores,
        ][model],
        use_material_properties: props,
        adhesion: [SmcAdhesion::Constant, SmcAdhesion::Dmt, SmcAdhesion::Perko][adhesion],
        one_step: tangential == 1,
        ..Smc::default()
    }
}

#[test]
fn shallow_contact_has_only_normal_stiffness() {
    let mut world = System::default();
    for _ in 0..2 {
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    }
    assert!(world.set_smc(Some(smc_settings(0, false, 0, 0))));
    world.set_contact_stiff(true);
    let pair = composite_smc([5e5, 2e5, 0., 0., 0., 0.5, 0., 0., 0., 1000., 0., 0., 0.]);
    let hit = Hit {
        a: 0,
        b: 1,
        contact: Contact {
            point_a: Vec3::X,
            point_b: v(1. - 1e-6, 0., 0.),
            normal: Vec3::X,
            depth: -1e-6,
            effective_radius: 0.5,
        },
    };
    let o = SmcContact::new(&world, 0.001, hit, &pair).unwrap();
    let k = o.jacobian_k().unwrap();
    for i in [0, 6] {
        assert!((k[12 * i + i] - 1000.).abs() < 1e-5);
        assert!((k[12 * i + 6 - i] + 1000.).abs() < 1e-5);
        assert!(k[13 * (i + 1)].abs() < 1e-9);
        assert!(k[13 * (i + 2)].abs() < 1e-9);
    }
}

#[test]
fn smc_contacts_match_chrono() {
    let (mut worst, mut worst_k, mut count) = (0., 0., 0);
    for row in table(1) {
        let mut d = Reader(&row);
        let hit = d.hit();
        let composite = composite_smc(d.floats());
        let settings = smc_settings(d.count(), d.flag(), d.count(), d.count());
        let h = d.one();
        let (dx, dw) = (d.take(12), d.take(12));
        let mut world = world();
        assert!(world.set_smc(Some(settings)));
        world.set_contact_stiff(true);
        assert!(world.contact_stiff());
        let mut o = SmcContact::new(&world, h, hit, &composite).unwrap();
        let mut out = vec![o.contact_penetration()];
        for w in [
            o.contact_force(),
            o.contact_torque(),
            o.contact_force_abs(),
            o.contact_torque_abs(),
        ] {
            out.extend(list(w));
        }
        let mut r = vec![0.5; 18];
        o.load_residual_f(&world, &mut r, 1.5).unwrap();
        out.extend(r);
        check("force", &mut worst, &out, d.take(31), 1., 1e-12);
        let bodies = [hit.a, hit.b].map(|i| world.contactable(i).unwrap());
        let state = |i: usize| {
            let x = bodies[i].increment_state(&bodies[i].state_block_pos(), &dx[6 * i..6 * i + 6]);
            let mut w = bodies[i].state_block_vel();
            w.iter_mut().zip(&dw[6 * i..]).for_each(|(w, d)| *w += d);
            (x.unwrap(), w)
        };
        let ((xa, wa), (xb, wb)) = (state(0), state(1));
        let q = |o: &SmcContact| o.calculate_q(&world, h, [&xa, &xb], [&wa, &wb]).unwrap();
        let mut compiled = o.clone();
        compiled.set_compiled_quirks(true);
        check(
            "compiled Q",
            &mut worst,
            &q(&compiled),
            d.take(12),
            1.,
            1e-11,
        );
        check("Q", &mut worst, &q(&o), d.take(12), 1., 1e-11);
        // A difference of forces with a relative error of 1e-15 divided by 1e-5: relative to the force as well. The
        // largest is 1.5e-8, and 4.3e-12 for Q.
        let force = o.contact_force_abs().norm();
        let mut both = |name: &str, k: &[f64], r: &[f64], d: &mut Reader| {
            let k0 = d.take(144);
            let r0 = d.take(144);
            let scale = |m: &[f64]| m.iter().fold(force, |s: f64, v| s.max(v.abs()));
            check(name, &mut worst_k, k, k0, scale(k0), 1e-7);
            check(name, &mut worst_k, r, r0, scale(r0), 1e-7);
        };
        let j = compiled.calculate_jacobians(&world, h).unwrap();
        both("compiled K, R", &j.k, &j.r, &mut d);
        both(
            "K, R",
            o.jacobian_k().unwrap(),
            o.jacobian_r().unwrap(),
            &mut d,
        );
        // The block of the class is that of its own K and R.
        assert!(o.jacobian_krm().unwrap().matrix.iter().all(|v| *v == 0.));
        o.load_krm(0.3, 0.7).unwrap();
        let block = o.jacobian_krm().unwrap();
        assert_eq!(block.variables, [hit.a, hit.b]);
        let expected = d.take(144);
        let sum: Vec<f64> =
            j.k.iter()
                .zip(&j.r)
                .map(|(k, r)| 0.3 * k + 0.7 * r)
                .collect();
        let scale = expected.iter().fold(force, |s: f64, v| s.max(v.abs()));
        check("block", &mut worst_k, &sum, expected, scale, 1e-7);
        let own = o.jacobian_k().unwrap().iter().zip(o.jacobian_r().unwrap());
        let own: Vec<f64> = own.map(|(k, r)| k * 0.3 + r * 0.7).collect();
        assert_eq!(block.matrix, own);
        let mut descriptor = SystemDescriptor::default();
        let mut insertion = descriptor.begin_insertion();
        o.inject_krm(&mut insertion);
        assert_eq!(insertion.blocks_mut().len(), 1);
        assert_eq!(insertion.blocks_mut()[0].matrix, own);
        assert!(d.0.is_empty());
        // Before #479, a stiff contact had no Jacobian.
        compiled.reset(&world, h, hit, &composite).unwrap();
        let null = compiled.jacobian_k().is_none()
            && compiled.jacobian_r().is_none()
            && compiled.jacobian_krm().is_none();
        assert_eq!(table(5).next().unwrap(), [f64::from(u8::from(null))]);
        compiled.load_krm(1., 1.).unwrap();
        count += 1;
    }
    assert_eq!(count, 24);
    println!("smc contacts: {worst:e}, Jacobians {worst_k:e}");
}

/// The callback of the generator's containers.
fn change(hit: &Hit, material: &mut Composite) {
    let has = |id| hit.a == id || hit.b == id;
    match material {
        Composite::Nsc(m) => {
            if has(1) {
                m.static_friction *= 1.25;
            }
            if has(4) {
                m.rolling_friction = 0.0625;
                m.compliance = 1e-4;
            }
        }
        Composite::Smc(m) => {
            if has(1) {
                m.mu_eff *= 1.25;
            }
            if has(4) {
                m.cr_eff = 0.125;
            }
        }
    }
}

fn report(r: &ReportedContact) -> Vec<f64> {
    let c = &r.hit.contact;
    let mut out = vec![r.hit.a as f64, r.hit.b as f64];
    out.extend(list(c.point_a));
    out.extend(list(c.point_b));
    out.extend(r.plane.into_iter().flat_map(list));
    out.extend([c.depth, c.effective_radius]);
    out.extend(list(r.force));
    out.extend(list(r.torque));
    out.push(r.constraint_offset.into());
    out
}

fn material(method: usize, d: &mut Reader) -> ContactMaterial {
    if method == 0 {
        ContactMaterial::Nsc(surface_nsc(d.floats()))
    } else {
        ContactMaterial::Smc(surface_smc(d.floats()))
    }
}

fn coated(method: usize) -> System {
    let mut world = world();
    if method == 0 {
        assert!(world.set_nsc(Some(Nsc::default())));
    } else {
        assert!(world.set_smc(Some(Smc::default())));
    }
    for row in table(2).filter(|r| r[0] == method as f64) {
        let mut d = Reader(&row[1..]);
        let body = d.count();
        let m = material(method, &mut d);
        coat(world.body_mut(body).unwrap(), m);
    }
    world
}

#[test]
fn containers_match_chrono() {
    // The largest relative difference is 7.2e-15.
    let mut worst = 0.;
    for method in 0..2 {
        let mut world = coated(method);
        let mut container = ContactContainer::new(&world).unwrap();
        // The generator compares the compiled report and the reused objects.
        container.set_compiled_quirks(true);
        for pass in 0..3 {
            if pass == 2 {
                assert!(world.add_contact_callback().is_none());
                world.register_add_contact_callback(Some(AddContactCallback::new(change)));
                assert!(world.add_contact_callback().is_some());
            }
            let of_pass = |kind, at: usize| {
                table(kind).filter(move |r| r[0] == method as f64 && r[at] == pass as f64)
            };
            container.begin_add_contact();
            assert_eq!(container.num_contacts(), 0);
            for row in of_pass(3, 15) {
                let mut d = Reader(&row[1..]);
                let hit = d.hit();
                let own = d.flag();
                d.one();
                let materials = [material(method, &mut d), material(method, &mut d)];
                container
                    .add_contact(&world, 0.01, hit, own.then_some(materials))
                    .unwrap();
                let counts = [
                    container.num_contacts() as f64,
                    container.num_constraints_unilateral() as f64,
                ];
                assert_eq!(counts, d.0);
            }
            container.end_add_contact();
            let n = container.num_constraints();
            let row = of_pass(6, 1).next().unwrap();
            let (h, c) = (row[2], row[3]);
            let mut r = vec![0.5; 18];
            let mut out = Vec::new();
            if method == 0 {
                let mut qc = vec![0.25; n + 1];
                container
                    .load_constraint_c(&world, h, 1, &mut qc, c, true, 0.2)
                    .unwrap();
                out.extend(&qc);
                container
                    .load_residual_cql(1, &mut r, &pattern(n + 1, 0.3), 1.5)
                    .unwrap();
                out.extend(r);
                container.bi_reset();
                container.bi_load_c(&world, h, c, 0.2, true).unwrap();
                let mut descriptor = SystemDescriptor::default();
                let mut insertion = descriptor.begin_insertion();
                container.inject_constraints(&mut insertion);
                for row in insertion.constraints_mut().iter() {
                    out.extend([row.bias, row.flags.compliance()]);
                }
                container
                    .to_descriptor(1, &pattern(n + 1, 0.4), &qc)
                    .unwrap();
                let mut l = vec![0.; n];
                container.from_descriptor(0, &mut l).unwrap();
                out.extend(&l);
                container.fetch_react(2.5).unwrap();
                container.gather_reactions(0, &mut l).unwrap();
                out.extend(&l);
                container
                    .scatter_reactions(1, &pattern(n + 1, 0.6))
                    .unwrap();
            } else {
                container.load_residual_f(&world, &mut r, 1.5).unwrap();
                out.extend(r);
            }
            check("container", &mut worst, &out, &row[4..], 1., 5e-14);
            for row in of_pass(4, 2) {
                let stop = row[1] as usize;
                let mut out = vec![0.];
                container.report_all_contacts(|r| {
                    out.extend(report(r));
                    out[0] += 1.;
                    out[0] != stop as f64
                });
                check("report", &mut worst, &out, &row[3..], 1., 5e-14);
                // Documented: false stops the scan.
                let mut documented = container.clone();
                documented.set_compiled_quirks(false);
                let mut seen = 0;
                documented.report_all_contacts(|_| {
                    seen += 1;
                    seen != stop
                });
                let all = container.num_contacts();
                assert_eq!(seen, if stop == 0 { all } else { stop.min(all) });
            }
            container.compute_contact_forces(&world).unwrap();
            let forces: Vec<f64> = (0..5)
                .flat_map(|b| {
                    let (f, t) = (
                        container.contactable_force(b),
                        container.contactable_torque(b),
                    );
                    [list(f), list(t)].concat()
                })
                .collect();
            let row = of_pass(7, 1).next().unwrap();
            check("forces", &mut worst, &forces, &row[2..], 1., 5e-14);
        }
        assert!(container.nsc_contacts().count() + container.smc_contacts().len() > 3);
        container.remove_all_contacts();
        assert_eq!(container.num_contacts(), 0);
        container.report_all_contacts(|_| panic!("empty"));
    }
    println!("containers: {worst:e}");
}

/// A container of stiff contacts loads and injects one block for each contact, and none in pre-#479 compatibility mode.
#[test]
fn a_container_injects_the_blocks_of_its_stiff_contacts() {
    let mut world = coated(1);
    world.set_contact_stiff(true);
    for quirks in [false, true] {
        let mut container = ContactContainer::new(&world).unwrap();
        container.set_compiled_quirks(quirks);
        for row in table(3).filter(|r| r[0] == 1. && r[15] == 0.) {
            let hit = Reader(&row[1..]).hit();
            container.add_contact(&world, 0.01, hit, None).unwrap();
        }
        container.end_add_contact();
        container.load_krm(0.3, 0.7).unwrap();
        let mut descriptor = SystemDescriptor::default();
        let mut insertion = descriptor.begin_insertion();
        container.inject_krm(&mut insertion);
        let blocks = insertion.blocks_mut();
        assert!(container.num_contacts() > 2);
        if quirks {
            assert!(blocks.is_empty());
            continue;
        }
        assert_eq!(blocks.len(), container.num_contacts());
        let mut blocks_with_force = 0;
        for (block, contact) in blocks.iter().zip(container.smc_contacts()) {
            assert_eq!(block.variables, [contact.hit().a, contact.hit().b]);
            let k = contact.jacobian_k().unwrap();
            let r = contact.jacobian_r().unwrap();
            let sum: Vec<f64> = k.iter().zip(r).map(|(k, r)| k * 0.3 + r * 0.7).collect();
            // A contact that separates fast enough has no force, and then no stiffness.
            let loaded = contact.contact_force() != Vec3::ZERO;
            assert_eq!(sum.iter().any(|v| *v != 0.), loaded);
            blocks_with_force += usize::from(loaded);
            assert_eq!(block.matrix, sum);
        }
        assert!(blocks_with_force > 0);
    }
}

fn ball(k: usize, z: f64, method: usize, material: ContactMaterial) -> Body {
    let mut body = Body::new(1.5, v(k as f64, 0., z)).unwrap();
    body.inertia = v(0.04, 0.05, 0.06);
    assert_eq!(material.method() as usize, method);
    coat(&mut body, material);
    body
}

fn floor_hit(world: &System, k: usize) -> Option<Hit> {
    let p = world.bodies()[k].position;
    let gap = p.z - 0.25;
    (gap <= 0.01).then_some(Hit {
        a: 0,
        b: k,
        contact: Contact {
            point_a: v(p.x, p.y, 0.),
            point_b: v(p.x, p.y, gap),
            normal: Vec3::Z,
            depth: gap,
            effective_radius: 0.25,
        },
    })
}

#[test]
fn rebound_clears_compliance_even_without_reset() {
    let mut world = System::new(Vec3::ZERO);
    world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    world.add_body(Body::new(1., v(0., 0., 0.2499)).unwrap());
    let material = CompositeNsc {
        compliance: 1e-4,
        compliance_t: 2e-4,
        restitution: 1.,
        ..Default::default()
    };
    let mut contact =
        NscContact::new(&world, floor_hit(&world, 1).unwrap(), &material, None).unwrap();
    contact
        .load_constraint_c(&world, 0.01, 0, &mut [0.; 3], 100., false, 0.)
        .unwrap();
    assert!(compliances(&contact).iter().all(|&x| x > 0.));
    world.body_mut(1).unwrap().velocity = -Vec3::Z;
    contact.bi_load_c(&world, 0.01, 100., 0., false).unwrap();
    assert_eq!(compliances(&contact), [0.; 3]);
}

#[test]
fn steps_with_contact_hooks_match_chrono() {
    let own = [
        ContactMaterial::Nsc(surface_nsc([
            0.5, 0.5, 0.03, 0.02, 0.7, 0., 0.01, 0., 0., 1e-4, 2e-4,
        ])),
        ContactMaterial::Smc(surface_smc([
            0.4, 0.3, 0., 0., 0.5, 1e6, 0.3, 0.5, 2., 1., 3e5, 1e5, 50., 30.,
        ])),
    ];
    let body = [
        ContactMaterial::Nsc(surface_nsc([0.6, 0.6, 0., 0., 0., 0., 0., 0., 0., 0., 0.])),
        ContactMaterial::Smc(surface_smc([
            0.2, 0.2, 0., 0., 0.8, 4e5, 0.2, 0., 0., 0., 2e5, 2e5, 40., 20.,
        ])),
    ];
    for scene in 0..2 {
        let mut world = System::new(v(0., 0., -9.81));
        if scene == 1 {
            assert!(world.set_smc(Some(Smc::default())));
        }
        for k in 0..3 {
            let z = [0., 0.3, 0.2499][k];
            let mut b = ball(k, z, scene, body[scene]);
            b.fixed = k == 0;
            if k > 0 {
                b.velocity = v(0.5, 0.2 * k as f64, if k == 1 { -1. } else { 0. });
                b.angular_velocity = v(1., -2., 3.);
            }
            world.add_body(b);
        }
        world.register_add_contact_callback(Some(AddContactCallback::new(
            |_: &Hit, material: &mut Composite| match material {
                Composite::Nsc(m) => {
                    m.static_friction = 0.5;
                    m.spinning_friction = 0.03125;
                    m.rolling_friction = 0.0078125;
                }
                Composite::Smc(m) => {
                    m.mu_eff = 0.5;
                    m.cr_eff = 0.25;
                }
            },
        )));
        // The largest relative differences are 3.5e-14 (NSC) and 5.8e-14 (SMC).
        let mut worst = 0.;
        let mut steps = 0;
        for row in table(8).filter(|r| r[0] == scene as f64) {
            for k in 1..3 {
                if let Some(hit) = floor_hit(&world, k) {
                    let materials = (k == 1).then_some([own[scene]; 2]);
                    assert!(world.add_contact(hit, materials));
                }
            }
            world.step(row[2]).unwrap();
            let mut out = Vec::new();
            for b in &world.bodies()[1..] {
                out.extend(list(b.position));
                out.extend(quat(b.orientation));
                out.extend(list(b.velocity));
                out.extend(list(b.angular_velocity));
            }
            let at = out.len();
            out.push(0.);
            world.report_all_contacts(0, |r| {
                out.extend(report(r));
                out[at] += 1.;
                true
            });
            check("step", &mut worst, &out, &row[3..], 1., 5e-13);
            steps += 1;
        }
        assert_eq!(steps, 80);
        println!("steps {scene}: {worst:e}");
    }
}

#[test]
fn stiff_contacts_match_the_implicit_step_reference() {
    let mut worst = 0.;
    for row in table(9) {
        let mut d = Reader(&row);
        let material = ContactMaterial::Smc(surface_smc(d.floats()));
        let h = d.one();
        let (velocity, omega) = (d.vec(), d.vec());
        let run = |stiff: bool| {
            let mut world = System::new(v(0., 0., -9.81));
            assert!(world.set_smc(Some(Smc::default())));
            world.set_contact_stiff(stiff);
            for k in 0..3 {
                let mut b = ball(3 * k, if k == 0 { 0. } else { 0.2475 }, 1, material);
                b.fixed = k == 0;
                if k > 0 {
                    b.velocity = velocity * k as f64;
                    b.angular_velocity = omega;
                }
                world.add_body(b);
            }
            for k in 1..3 {
                assert!(world.add_contact(floor_hit(&world, k).unwrap(), Some([material; 2])));
            }
            world.step(h).unwrap();
            let mut out = Vec::new();
            for b in &world.bodies()[1..] {
                out.extend(list(b.velocity));
                out.extend(list(b.orientation.conjugate().rotate(b.angular_velocity)));
            }
            out
        };
        // The largest relative difference is 4.1e-12: the Jacobians are finite differences.
        check("stiff step", &mut worst, &run(true), d.0, 1., 4e-11);
        assert!(error(&run(false), d.0, 1.) > 1e-4);
    }
    println!("stiff steps: {worst:e}");
}

#[test]
fn invalid_input_leaves_the_contacts_unchanged() {
    let world = world();
    let row = table(0).next().unwrap();
    let hit = Reader(&row).hit();
    let good = CompositeNsc {
        static_friction: 0.5,
        rolling_friction: 0.1,
        ..CompositeNsc::default()
    };
    let new = |hit, m: &CompositeNsc, cache| NscContact::new(&world, hit, m, cache);
    let mut o = new(hit, &good, Some([1., 2., 3.])).unwrap();
    let text = format!("{o:?}");
    let bad = CompositeNsc {
        compliance: f32::NAN,
        ..good
    };
    assert_eq!(
        o.reset(&world, hit, &bad, None),
        Err(ContactError::NonFinite)
    );
    let gone = Hit { b: 9, ..hit };
    assert_eq!(o.reset(&world, gone, &good, None), Err(ContactError::Index));
    let same = Hit { b: hit.a, ..hit };
    assert_eq!(
        o.reset(&world, same, &good, None),
        Err(ContactError::NonFinite)
    );
    let mut long = hit;
    long.contact.normal = v(0., 0., 1.1);
    assert_eq!(
        o.reset(&world, long, &good, None),
        Err(ContactError::NonFinite)
    );
    assert!(o
        .reset(&world, hit, &good, Some([f32::INFINITY, 0., 0.]))
        .is_err());
    for f in [-1., f64::NAN, f64::INFINITY] {
        assert!(!o.set_friction(f));
        assert!(!o.set_rolling_friction(f as f32));
        assert!(!o.set_spinning_friction(f as f32));
    }
    let mut qc = vec![0.; 6];
    for (step, c, limit) in [(0., 100., 0.1), (0.01, f64::NAN, 0.1), (0.01, 100., -1.)] {
        assert!(o
            .load_constraint_c(&world, step, 0, &mut qc, c, true, limit)
            .is_err());
        assert!(o.bi_load_c(&world, step, c, limit, true).is_err());
    }
    assert!(o
        .load_constraint_c(&world, 0.01, 1, &mut qc, 100., true, 0.1)
        .is_err());
    assert!(o
        .load_constraint_c(&world, 0.01, usize::MAX, &mut qc, 100., true, 0.1)
        .is_err());
    assert!(o.scatter_reactions(1, &[0.; 6]).is_err());
    assert!(o.scatter_reactions(0, &[1e300; 6]).is_err());
    assert!(o.to_descriptor(0, &[f64::NAN; 6], &[0.; 6]).is_err());
    assert!(o.set_multipliers(&[0.; 5]).is_err());
    assert!(o.fetch_react(f64::INFINITY).is_err());
    let mut r = vec![0.; 5];
    assert!(o.load_residual_cql(0, &mut r, &[1.; 6], 1.).is_err());
    assert_eq!((qc, r), (vec![0.; 6], vec![0.; 5]));
    assert_eq!(format!("{o:?}"), text);
    // Accepted values change the contact, and a sliding contact has no rolling coefficients.
    assert!(o.set_friction(0.25) && o.set_rolling_friction(0.5) && o.set_spinning_friction(0.75));
    let set = (o.friction(), o.rolling_friction(), o.spinning_friction());
    assert_eq!(set, (0.25, 0.5, 0.75));
    o.set_multipliers(&[1., 2., 3., 4., 5., 6.]).unwrap();
    o.fetch_react(2.).unwrap();
    assert_eq!(o.contact_torque(), v(8., 10., 12.));
    // Each query gives its own row of the list.
    let named = [
        Some(o.constraint_nx()),
        Some(o.constraint_tu()),
        Some(o.constraint_tv()),
        o.constraint_rx(),
        o.constraint_ru(),
        o.constraint_rv(),
    ];
    for (named, row) in named.into_iter().zip(o.rows()) {
        assert!(std::ptr::eq(named.unwrap(), row));
    }
    let mut sliding = new(hit, &CompositeNsc::default(), None).unwrap();
    assert!(!sliding.set_rolling_friction(0.1) && !sliding.set_spinning_friction(0.1));
    assert!(sliding.constraint_rx().is_none());
    assert!(ContactContainer::new(&world).is_some());

    // The SMC contact needs an SMC system, overlap and a valid step.
    let pair = composite_smc([5e5, 2e5, 0.4, 0., 0., 0.5, 0., 0., 0., 3e5, 1e5, 50., 30.]);
    assert!(SmcContact::new(&world, 0.01, hit, &pair).is_err());
    let mut smooth = world.clone();
    assert!(smooth.set_smc(Some(Smc::default())));
    let mut s = SmcContact::new(&smooth, 0.01, hit, &pair).unwrap();
    assert!(s.jacobian_krm().is_none());
    let text = format!("{s:?}");
    let mut apart = hit;
    apart.contact.depth = 0.;
    assert!(s.reset(&smooth, 0.01, apart, &pair).is_err());
    assert!(s.reset(&smooth, 0.01, gone, &pair).is_err());
    assert!(s
        .calculate_force_torque(&smooth, 0.01, f64::NAN, Vec3::Z, [Vec3::ZERO; 2])
        .is_err());
    let none = s.calculate_force_torque(&smooth, 0.01, 0., Vec3::Z, [Vec3::X; 2]);
    assert_eq!(none, Ok((Vec3::ZERO, Vec3::ZERO)));
    let short = s.calculate_q(&smooth, 0.01, [&[0.; 7], &[0.; 6]], [&[0.; 6]; 2]);
    assert!(short.is_err());
    let mut r = vec![0.; 5];
    assert!(s.load_residual_f(&smooth, &mut r, 1.).is_err());
    assert_eq!(r, [0.; 5]);
    assert_eq!(format!("{s:?}"), text);
}

#[test]
fn a_refused_composite_fails_the_step_and_keeps_the_system() {
    let mut world = coated(0);
    let row = table(3).next().unwrap();
    let hit = Reader(&row[1..]).hit();
    let nsc = ContactMaterial::Nsc(ContactMaterialNsc::default());
    let smc = ContactMaterial::Smc(ContactMaterialSmc::default());
    assert!(!world.add_contact(hit, Some([nsc, smc])));
    assert!(!world.add_contact(Hit { a: 9, ..hit }, None));
    assert!(world.custom_contacts().is_empty());
    assert!(world.add_contact(hit, Some([nsc, nsc])));
    assert!(world.add_contact(hit, None));
    assert_eq!(world.custom_contacts().len(), 2);
    world.register_add_contact_callback(Some(AddContactCallback::new(
        |_: &Hit, m: &mut Composite| {
            if let Composite::Nsc(m) = m {
                m.cohesion = -1.;
            }
        },
    )));
    let before: Vec<Vec3> = world.bodies().iter().map(|b| b.position).collect();
    assert!(world.step(1e-3).is_err());
    let after: Vec<Vec3> = world.bodies().iter().map(|b| b.position).collect();
    assert_eq!(before, after);
    assert_eq!(world.custom_contacts().len(), 2);
    // Without the callback the same step runs, and the materials serve one step.
    world.register_add_contact_callback(None);
    world.step(1e-3).unwrap();
    assert!(world.custom_contacts().is_empty());
    let mut offsets = Vec::new();
    world.report_all_contacts(5, |r| {
        offsets.push(r.constraint_offset);
        true
    });
    assert_eq!(offsets.first(), Some(&5));
    let mut seen = 0;
    world.report_all_contacts(0, |_| {
        seen += 1;
        false
    });
    assert_eq!(seen, 1);
}

/// ChSystem::Clear empties the assembly alone (ChSystem.cpp:166): the contact container keeps its callback and the
/// system its flag.
#[test]
fn clear_keeps_the_contact_callback_and_the_stiff_flag() {
    let mut world = coated(1);
    world.set_contact_stiff(true);
    world.register_add_contact_callback(Some(AddContactCallback::new(change)));
    world.clear();
    assert!(world.contact_stiff());
    assert!(world.add_contact_callback().is_some());
}

/// Two balls that overlap, the lower one fixed.
fn pressed(stiff: bool) -> System {
    let mut world = System::new(v(0., 0., -9.81));
    assert!(world.set_smc(Some(Smc::default())));
    world.set_contact_stiff(stiff);
    for k in 0..2 {
        let mut b = Body::new(1.5, v(0., 0.02 * k as f64, 0.49 * k as f64)).unwrap();
        b.radius = 0.25;
        b.fixed = k == 0;
        world.add_body(b);
    }
    world
}

/// A restored system continues with the stiff contacts of the saved one.
#[test]
fn a_checkpoint_keeps_the_stiff_contacts() {
    let speed = |mut world: System| {
        world.step(1e-3).unwrap();
        list(world.bodies()[1].velocity)
    };
    for stiff in [false, true] {
        let world = pressed(stiff);
        let restored = System::from_checkpoint(&world.checkpoint().unwrap()).unwrap();
        assert_eq!(restored.contact_stiff(), stiff);
        assert_eq!(speed(restored), speed(world));
    }
    assert_ne!(speed(pressed(true)), speed(pressed(false)));
}

/// The flag acts on penalty contacts alone, so the matrices of an NSC system do not depend on it.
#[test]
fn the_stiff_flag_leaves_the_matrices_of_an_nsc_system() {
    let mut world = coated(0);
    let expected = world.stiffness_matrix().unwrap();
    world.set_contact_stiff(true);
    assert_eq!(world.stiffness_matrix().unwrap().entries, expected.entries);
    let mut world = coated(1);
    world.set_contact_stiff(true);
    assert!(world.stiffness_matrix().is_err());
}

/// ChBody::GetContactPointSpeed gives the stored speed of a fixed body too (ChBody.cpp:732-735), so a ball at rest
/// rebounds from a floor that moves up at 0.5 m/s: 0.5 * 0.5 m/s with a restitution of 0.5. The compiled system gives
/// 0.24999999999999997 m/s.
#[test]
fn a_ball_rebounds_from_the_stored_speed_of_a_fixed_body() {
    let mut world = System::new(Vec3::ZERO);
    let nsc = Nsc {
        friction: 0.,
        restitution: 0.5,
        ..Nsc::default()
    };
    assert!(world.set_nsc(Some(nsc)));
    for k in 0..2 {
        let mut b = Body::new(1.5, v(0., 0., 0.5 * k as f64)).unwrap();
        b.radius = 0.25;
        b.fixed = k == 0;
        if k == 0 {
            b.velocity = v(0., 0., 0.5);
        }
        world.add_body(b);
    }
    world.step(0.01).unwrap();
    assert!((world.bodies()[1].velocity.z - 0.25).abs() < 1e-12);
    assert_eq!(world.bodies()[0].position, Vec3::ZERO);
}

/// The compatibility option preserves the inert SetContactStiff flag from before #479.
#[test]
fn the_legacy_stiff_flag_has_no_effect() {
    let step = |stiff: bool, inert_contact_stiffness: bool| {
        let mut world = pressed(stiff);
        world.set_compiled_quirks(CompiledQuirks {
            inert_contact_stiffness,
            ..CompiledQuirks::default()
        });
        assert_eq!(world.contact_stiff(), stiff);
        assert_eq!(
            world.stiffness_matrix().is_ok(),
            !stiff || inert_contact_stiffness
        );
        world.step(1e-3).unwrap();
        list(world.bodies()[1].velocity)
    };
    assert_eq!(step(true, true), step(false, false));
    assert_ne!(step(true, false), step(false, false));
}

/// ChContactContainerNSC keeps a list of sliding contacts in front of the list of rolling ones, so a custom sliding
/// contact comes before a detected rolling one, with and without a callback.
#[test]
fn sliding_contacts_come_before_rolling_ones() {
    for callback in [false, true] {
        let mut world = System::new(Vec3::ZERO);
        assert!(world.set_nsc(Some(Nsc::default())));
        for k in 0..3 {
            let mut b = Body::new(1., v(0.49 * k as f64, 0., 0.)).unwrap();
            b.radius = if k < 2 { 0.25 } else { 0. };
            b.fixed = k == 0;
            if k < 2 {
                b.resistance.rolling = 0.125;
            }
            world.add_body(b);
        }
        if callback {
            let keep = |_: &Hit, _: &mut Composite| {};
            world.register_add_contact_callback(Some(AddContactCallback::new(keep)));
        }
        let point = v(0.75, 0., 0.);
        let custom = Hit {
            a: 1,
            b: 2,
            contact: Contact {
                point_a: point,
                point_b: point,
                normal: Vec3::X,
                depth: 0.,
                effective_radius: 0.25,
            },
        };
        assert!(world.add_contact(custom, None));
        world.step(1e-3).unwrap();
        let mut seen = Vec::new();
        world.report_all_contacts(0, |r| {
            seen.push((r.hit.a, r.hit.b, r.constraint_offset));
            true
        });
        assert_eq!(seen, [(1, 2, 0), (0, 1, 3)], "{callback}");
    }
}

/// A step after the callback was removed does not see the composites of the step before.
#[test]
fn a_removed_callback_has_no_effect_on_the_next_step() {
    let step = |callback: bool| {
        let mut world = pressed(false);
        if callback {
            let slippery = |_: &Hit, m: &mut Composite| {
                if let Composite::Smc(m) = m {
                    m.e_eff *= 4.;
                }
            };
            world.register_add_contact_callback(Some(AddContactCallback::new(slippery)));
        }
        let start = world.bodies()[1].clone();
        world.step(1e-3).unwrap();
        world.register_add_contact_callback(None);
        let first = world.bodies()[1].velocity;
        *world.body_mut(1).unwrap() = start;
        world.step(1e-3).unwrap();
        (list(first), list(world.bodies()[1].velocity))
    };
    let (plain, changed) = (step(false), step(true));
    assert_ne!(plain.0, changed.0);
    assert_eq!(plain.1, changed.1);
}

/// The linear penalty law has no composite material.
#[test]
fn the_linear_penalty_law_has_no_contact_candidates() {
    let mut world = pressed(false);
    assert_eq!(world.contact_candidates().unwrap().len(), 1);
    assert!(world.set_smc(None));
    assert!(!world.contacts().unwrap().is_empty());
    assert!(world.contact_candidates().unwrap().is_empty());
}

/// EndAddContact drops the objects that were not used again, and the index of a contact runs over both lists.
#[test]
fn a_container_drops_unused_contacts_and_indexes_both_lists() {
    let mut world = coated(0);
    world.register_add_contact_callback(Some(AddContactCallback::new(change)));
    let hits: Vec<Hit> = table(3)
        .filter(|r| r[0] == 0. && r[15] == 0.)
        .map(|r| Reader(&r[1..]).hit())
        .collect();
    let mut container = ContactContainer::new(&world).unwrap();
    let fill = |container: &mut ContactContainer, hits: &[Hit]| {
        container.begin_add_contact();
        for hit in hits {
            container.add_contact(&world, 0.01, *hit, None).unwrap();
        }
        container.end_add_contact();
        container
            .nsc_contacts()
            .map(NscContact::is_rolling)
            .collect::<Vec<_>>()
    };
    let rolling = fill(&mut container, &hits);
    assert!(rolling.contains(&false) && rolling.contains(&true) && rolling.is_sorted());
    let expected: Vec<Hit> = container.nsc_contacts().map(|c| *c.hit()).collect();
    for (index, hit) in expected.iter().enumerate() {
        assert_eq!(container.nsc_contact_mut(index).unwrap().hit(), hit);
    }
    assert!(container.nsc_contact_mut(expected.len()).is_none());
    assert_eq!(fill(&mut container, &hits[..1]).len(), 1);
    assert_eq!(container.num_contacts(), 1);
}

/// The option of a container acts on the contacts that it holds: a contact with a compliance that is reset to a rigid one
/// keeps the compliance in pre-#493 compatibility mode.
#[test]
fn the_compiled_option_of_a_container_reaches_its_contacts() {
    let world = coated(0);
    let row = table(3).find(|r| r[0] == 0.).unwrap();
    let hit = Reader(&row[1..]).hit();
    let surface = |compliance: f32| {
        let m = surface_nsc([
            0.5, 0.5, 0., 0., 0., 0., 0.01, compliance, compliance, 0., 0.,
        ]);
        Some([ContactMaterial::Nsc(m); 2])
    };
    let run = |on: bool| {
        let mut container = ContactContainer::new(&world).unwrap();
        container
            .add_contact(&world, 0.01, hit, surface(1e-4))
            .unwrap();
        // ConstraintsBiLoad_C writes the compliances of the rows, like IntLoadConstraint_C.
        container.bi_load_c(&world, 0.01, 100., 0.2, true).unwrap();
        let first = container
            .nsc_contact_mut(0)
            .unwrap()
            .constraint_nx()
            .flags
            .compliance();
        container.set_compiled_quirks(on);
        container.begin_add_contact();
        container
            .add_contact(&world, 0.01, hit, surface(0.))
            .unwrap();
        let contact = container.nsc_contact_mut(0).unwrap();
        (first, contact.constraint_nx().flags.compliance())
    };
    let (first, kept) = run(true);
    assert!(first > 0. && kept == first, "{first} {kept}");
    assert_eq!(run(false), (first, 0.));

    // The compatibility option reproduces the missing Jacobians from before #479.
    let mut world = coated(1);
    world.set_contact_stiff(true);
    let mut container = ContactContainer::new(&world).unwrap();
    container.add_contact(&world, 0.01, hit, None).unwrap();
    container.set_compiled_quirks(true);
    container.begin_add_contact();
    container.add_contact(&world, 0.01, hit, None).unwrap();
    assert!(container
        .smc_contacts()
        .iter()
        .all(|c| c.jacobian_k().is_none()));
}

/// A residual that ends behind the first body refuses the force and keeps its values.
#[test]
fn a_short_residual_keeps_its_values() {
    let mut world = pressed(false);
    world.body_mut(0).unwrap().fixed = false;
    let hit = world.contacts().unwrap()[0];
    let Some(Composite::Smc(composite)) = world.composite(&hit, None) else {
        panic!("composite");
    };
    let contact = SmcContact::new(&world, 1e-3, hit, &composite).unwrap();
    assert!(contact.contact_force() != Vec3::ZERO);
    for n in [6, 11] {
        let mut r = vec![0.5; n];
        assert!(contact.load_residual_f(&world, &mut r, 1.).is_err());
        assert_eq!(r, vec![0.5; n]);
    }
    assert!(contact.load_residual_f(&world, &mut [0.5; 12], 1.).is_ok());
}

// Same two contacts and external law as utest_CH_smc_report.cpp (#906).
#[test]
fn smc_reports_direct_couple_and_loads_the_force_moment_separately() {
    let mut world = System::default();
    assert!(world.set_smc(Some(Smc::default())));
    let a = world.add_body(Body::new(1., Vec3::ZERO).unwrap());
    let mut body = Body::new(1., v(0., 1.99, 0.)).unwrap();
    body.angular_velocity = v(-2., 0., 3.);
    let b = world.add_body(body);
    let mut list = ContactContainer::new(&world).unwrap();
    let hit = |point_a: Vec3, normal: Vec3| Hit {
        a,
        b,
        contact: Contact {
            point_a,
            point_b: point_a - normal * 0.01,
            normal,
            depth: -0.01,
            effective_radius: 0.5,
        },
    };
    let centered = hit(Vec3::Y, Vec3::Y);
    let oblique = hit(v(0.5, 1., 0.), v(0.6, 0.8, 0.));
    let force = v(0., 8., 0.);
    let couple = v(2., 0., -3.);
    for item in [centered, oblique] {
        list.begin_add_contact();
        assert!(list.add_contact(&world, 0.01, item, None).unwrap());
        list.end_add_contact();
        assert!(list.set_smc_wrench(0, force, couple));
        assert!(!list.set_smc_wrench(1, force, couple));
        assert!(!list.set_smc_wrench(0, Vec3::ZERO, v(f64::NAN, 0., 1.)));
        let mut seen = 0;
        list.report_all_contacts(|r| {
            seen += 1;
            assert_eq!(r.hit, item);
            assert_eq!(r.constraint_offset, -1);
            let [n, u, t] = r.plane;
            let global = |x: Vec3| n * x.x + u * x.y + t * x.z;
            assert!((global(r.force) - force).norm() < 1e-12);
            assert!((global(r.torque) - couple).norm() < 1e-12);
            true
        });
        assert_eq!(seen, 1);
        let mut residual = [0.; 12];
        list.load_residual_f(&world, &mut residual, 1.).unwrap();
        let c = item.contact;
        let expected = [
            0.,
            -8.,
            0.,
            -2.,
            0.,
            3. - 8. * c.point_a.x,
            0.,
            8.,
            0.,
            2.,
            0.,
            -3. + 8. * c.point_b.x,
        ];
        for (got, want) in residual.into_iter().zip(expected) {
            assert!((got - want).abs() < 1e-12);
        }
        list.set_compiled_quirks(true);
        list.report_all_contacts(|r| {
            assert_eq!(r.torque, Vec3::ZERO);
            true
        });
        list.set_compiled_quirks(false);
    }
    list.begin_add_contact();
    for item in [centered, oblique] {
        assert!(list.add_contact(&world, 0.01, item, None).unwrap());
    }
    list.end_add_contact();
    let mut seen = Vec::new();
    list.report_all_contacts(|r| {
        seen.push(r.hit);
        false
    });
    assert_eq!(seen, [centered]);
    list.report_all_contacts(|r| {
        assert_eq!(r.torque, Vec3::ZERO);
        true
    });
    world.set_contact_stiff(true);
    list.begin_add_contact();
    assert!(list.add_contact(&world, 0.01, centered, None).unwrap());
    list.end_add_contact();
    assert!(!list.set_smc_wrench(0, force, couple));
}

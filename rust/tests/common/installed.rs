//! Support of the replays of the suspension classes of chrono_models: installs the description of a class and compares
//! it with the rows that `installed` in src/tests/rust/models-suspension.h writes for the class itself: the masses,
//! places, inertia tensors and velocities of its bodies, its drawn cylinders, spring-dampers, massless rods, axle shafts
//! and every getter of its header.
use chrono_rs::{
    axle::{tsda_query, Getter, VisualLink},
    composite::aggregate,
    coupled::Couplings,
    joints::Joint,
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    shaft::checkpoint::Train,
    wheeled::{Axle, SuspensionSpec},
};

/// The mounting of the generator.
pub const LOCATION: Vec3 = Vec3 {
    x: 1.3,
    y: 0.,
    z: 0.05,
};
/// Offsets from the rest length (m) and speeds (m/s) of the force samples, as in the generator.
const SAMPLES: [[f64; 2]; 7] = [
    [-0.05, -0.5],
    [0., 0.],
    [0.05, 0.7],
    [0.15, 1.5],
    [-0.2, -2.],
    [0.3, 3.],
    [0.6, 0.2],
];

pub struct Stand {
    pub world: System,
    pub train: Train,
    pub axle: Axle,
    pub spec: SuspensionSpec,
    pub chassis: Frame,
}

/// The description on a fixed tilted chassis, with wheel spins 4 and -6 rad/s.
pub fn stand(text: &str) -> Option<Stand> {
    let spec = SuspensionSpec::from_json(text)?;
    let position = Vec3::new(0.7, -0.4, 0.3);
    let orientation = Quat::from_axis_angle(Vec3::Z, 0.4)
        * Quat::from_axis_angle(Vec3::Y, -0.05)
        * Quat::from_axis_angle(Vec3::X, 0.05);
    let mut world = System::new(Vec3::new(0., 0., -9.81));
    let mut chassis = Body::new(2000., position).ok()?;
    chassis.orientation = orientation;
    chassis.fixed = true;
    let id = world.add_body(chassis);
    let (mut train, mut links) = (Train::default(), Couplings::default());
    let spin = [4., -6.];
    let axle = spec.install(&mut world, &mut train, &mut links, id, LOCATION, spin, None)?;
    Some(Stand {
        world,
        train,
        axle,
        spec,
        chassis: Frame::new(position, orientation),
    })
}

/// Rows of the port, with the kinds and the columns of the generator. `names` are the getters to answer, with the rest
/// length of a force functor.
pub fn dump(stand: &Stand, names: &[(String, f64)]) -> Vec<(String, Vec<f64>)> {
    let Stand {
        world, train, axle, ..
    } = stand;
    let xyz = |v: Vec3| [v.x, v.y, v.z];
    let inertia = axle.shafts().map(|i| train.shafts[i].inertia);
    let flag = |b: bool| f64::from(u8::from(b));
    let mass = axle.compiled_mass(world).unwrap();
    let mut rows = vec![(
        "T".to_string(),
        vec![
            flag(axle.is_steerable()),
            flag(axle.is_independent()),
            axle.track(),
            mass,
            inertia[0],
            inertia[1],
        ],
    )];
    for body in world.bodies().iter().filter(|b| !b.fixed) {
        let j = aggregate(std::slice::from_ref(body)).unwrap().inertia;
        let mut v = vec![body.mass()];
        v.extend(xyz(body.position));
        v.extend([j[0][0], j[1][1], j[2][2], j[0][1], j[0][2], j[1][2]]);
        v.extend(xyz(body.velocity));
        v.extend(xyz(body.angular_velocity));
        rows.push(("B".to_string(), v));
    }
    let frame = stand.chassis * Frame::new(LOCATION, Quat::IDENTITY);
    let shapes = stand
        .spec
        .visual_shapes(world, axle, frame, true, true)
        .unwrap();
    for c in &shapes.cylinders {
        let body = world.body(c.body).unwrap();
        let mut v = xyz(body.position).to_vec();
        c.ends
            .iter()
            .for_each(|p| v.extend(xyz(body.point_to_world(*p))));
        v.push(c.radius);
        rows.push(("C".to_string(), v));
    }
    let at = |body: usize, p| xyz(world.body(body).unwrap().point_to_world(p));
    for id in 0..world.spring_count() {
        let s = world.spring(id).unwrap();
        let q = tsda_query(world, id).unwrap();
        let mut v = [at(s.a, s.local_a), at(s.b, s.local_b)].concat();
        v.extend([q.length - q.deformation, q.force]);
        rows.push(("L".to_string(), v));
    }
    // The massless rods that the suspension draws are its distance links.
    for link in &shapes.links {
        let VisualLink::Distance(id, _) = *link else {
            continue;
        };
        let Joint::DistanceAt {
            a,
            b,
            local_a,
            local_b,
            length,
            ..
        } = world.joints[id]
        else {
            panic!("joint {id} is not a rod")
        };
        let mut v = [at(a, local_a), at(b, local_b)].concat();
        v.push(length);
        rows.push(("D".to_string(), v));
    }
    for (name, rest) in names {
        let value = match stand.spec.getter(name) {
            Some(Getter::Number(v)) => vec![v],
            Some(Getter::Vector(v)) => xyz(v).to_vec(),
            Some(ref f @ Getter::Force(_)) => SAMPLES
                .iter()
                .map(|[dx, v]| f.sample(rest + dx, *v).unwrap())
                .collect(),
            other => panic!("{name}: {other:?}"),
        };
        rows.push((format!("G,{name}"), value));
    }
    rows
}

/// The rows of one variant of a table.
pub fn table(text: &str, variant: usize) -> Vec<(String, Vec<f64>)> {
    text.lines()
        .filter_map(|line| {
            let (n, line) = line.split_once(',')?;
            (n.parse() == Ok(variant)).then_some(line)
        })
        .map(|line| {
            let at = if line.starts_with("G,") { 2 } else { 0 };
            let end = at + line[at..].find(',').unwrap();
            let values = line[end + 1..].split(',').map(|v| v.parse().unwrap());
            (line[..end].to_string(), values.collect())
        })
        .collect()
}

/// The getters of a table, with the rest length that a force functor is sampled at. A header without its own getter of
/// the shock rest length leaves the default 0 of the template.
pub fn getters(expected: &[(String, Vec<f64>)]) -> Vec<(String, f64)> {
    let find = |name: &str| expected.iter().find(|r| r.0 == format!("G,{name}"));
    expected
        .iter()
        .filter_map(|(kind, _)| kind.strip_prefix("G,"))
        .map(|name| {
            let rest = name
                .find("Force")
                .and_then(|end| find(&format!("{}RestLength", &name[..end])));
            (name.to_string(), rest.map_or(0., |r| r.1[0]))
        })
        .collect()
}

/// Largest difference relative to max(1, |value|) per kind. Every row of each side is paired once: the bodies, the
/// cylinders (their ends in either order), the spring-dampers and the rods with the nearest one of their kind.
/// `Err` names a row without a partner within `tolerance`.
pub fn compare(
    ours: &[(String, Vec<f64>)],
    expected: &[(String, Vec<f64>)],
    tolerance: f64,
) -> Result<f64, String> {
    // The last value of a spring row is its force, which cancels at the free length: its unit is 1 kN there.
    let gap = |kind: &str, a: &[f64], b: &[f64]| {
        if a.len() != b.len() {
            return f64::INFINITY;
        }
        let unit = |i| {
            if kind == "L" && i + 1 == b.len() {
                1e3
            } else {
                1.
            }
        };
        let errors = a.iter().zip(b).enumerate();
        // A closed air spring gives NaN in C++ (a power of a negative height) and an infinite force in the port.
        errors
            .map(|(i, (a, b))| match (a - b).abs() / b.abs().max(unit(i)) {
                _ if b.is_nan() && *a == f64::INFINITY => 0.,
                e if e.is_nan() => f64::INFINITY,
                e => e,
            })
            .fold(0., f64::max)
    };
    let mut left: Vec<&(String, Vec<f64>)> = ours.iter().collect();
    let mut worst = 0_f64;
    for (kind, row) in expected {
        let distance = |ours: &(String, Vec<f64>)| {
            if ours.0 != *kind {
                return f64::INFINITY;
            }
            let v = &ours.1;
            let same = gap(kind, v, row);
            if kind != "C" {
                return same;
            }
            let turned = [&v[..3], &v[6..9], &v[3..6], &v[9..]].concat();
            same.min(gap(kind, &turned, row))
        };
        let best = (0..left.len())
            .min_by(|&i, &j| distance(left[i]).total_cmp(&distance(left[j])))
            .ok_or_else(|| format!("no partner of {kind} {row:?}"))?;
        let error = distance(left[best]);
        if error > tolerance {
            return Err(format!("{kind} {row:?} is off by {error:e}"));
        }
        worst = worst.max(error);
        left.swap_remove(best);
    }
    match left.first() {
        Some(extra) => Err(format!("extra {extra:?}")),
        None => Ok(worst),
    }
}

/// Copies of a JSON text, each with one number changed by 1 % and 0.001, with the text before that number.
pub fn one_number_changed(text: &str) -> Vec<(String, String)> {
    let mut out = Vec::new();
    let (mut quoted, mut i) = (false, 0);
    while i < text.len() {
        let c = text.as_bytes()[i];
        quoted ^= c == b'"';
        let end = i + text[i..]
            .find(|c: char| !"+-.0123456789eE".contains(c))
            .unwrap_or(0);
        if quoted || end == i || !(c == b'-' || c.is_ascii_digit()) {
            i += 1;
            continue;
        }
        let value = text[i..end].parse::<f64>().unwrap() * 1.01 + 2.3e-3;
        let place = text[i.saturating_sub(40)..end].to_string();
        out.push((place, format!("{}{value}{}", &text[..i], &text[end..])));
        i = end;
    }
    out
}

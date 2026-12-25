//! Restart a peridynamic system from its last accepted step. The C++
//! ChPeridynamics::ArchiveOut and ChMatterPeri::ArchiveOut store neither
//! nodes nor bonds.
use super::*;
use crate::{
    archive::{Reader, Writer},
    physics::{contact_material::SurfaceFriction, Nsc},
};

const TAG: [u8; 4] = *b"PERI";
const NODE_BYTES: usize = 7 * 8 + 1;
const BOND_BYTES: usize = 2 * 4 + 8 + 2;
const IMPACT_BYTES: usize = 2 * 4 + 7 * 8;
const LEAK_BYTES: usize = 1 + 4 + 4 * 8;
const MAX_NODES: usize = if cfg!(target_arch = "wasm32") {
    100_000
} else {
    usize::MAX
};
/// Node indices of all parts, as peri_new_composite takes.
const MAX_MEMBERS: usize = if cfg!(target_arch = "wasm32") {
    1_000_000
} else {
    usize::MAX
};

fn put_option(w: &mut Writer, value: Option<f64>) -> Option<()> {
    w.bool(value.is_some())?;
    value.map_or(Some(()), |v| w.f64(v))
}

fn get_option(r: &mut Reader<'_>) -> Option<Option<f64>> {
    Some(if r.bool()? { Some(r.f64()?) } else { None })
}

/// `None` or one value per node.
fn put_values(w: &mut Writer, values: Option<&[f64]>) -> Option<()> {
    w.bool(values.is_some())?;
    values
        .unwrap_or_default()
        .iter()
        .try_for_each(|&v| w.f64(v))
}

fn list<'a, T>(
    r: &mut Reader<'a>,
    count: usize,
    mut item: impl FnMut(&mut Reader<'a>) -> Option<T>,
) -> Option<Vec<T>> {
    let mut out = Vec::new();
    out.try_reserve_exact(count).ok()?;
    for _ in 0..count {
        out.push(item(r)?);
    }
    Some(out)
}

/// One finite value per node, all positive when `positive`.
fn values(r: &mut Reader<'_>, count: usize, positive: bool) -> Option<Vec<f64>> {
    // The count of a hostile file must not outgrow its bytes.
    if !r.holds(count.checked_mul(8)?) {
        return None;
    }
    list(r, count, |r| r.f64().filter(|v| !positive || *v > 0.))
}

fn vectors(r: &mut Reader<'_>, count: usize) -> Option<Vec<Vec3>> {
    if !r.holds(count.checked_mul(24)?) {
        return None;
    }
    list(r, count, Reader::vec3)
}

/// Indices below `end` in strictly increasing order.
fn indices(r: &mut Reader<'_>, end: usize) -> Option<Vec<usize>> {
    let count = r.count(4)?;
    let out = list(r, count, |r| r.usize().filter(|&i| i < end))?;
    out.windows(2).all(|w| w[0] < w[1]).then_some(out)
}

fn put_indices(w: &mut Writer, list: &[usize]) -> Option<()> {
    w.usize(list.len())?;
    list.iter().try_for_each(|&i| w.usize(i))
}

fn put_material(w: &mut Writer, m: &Material) -> Option<()> {
    [m.young, m.density, m.damping, m.max_stretch]
        .into_iter()
        .try_for_each(|v| w.f64(v))
}

fn get_material(r: &mut Reader<'_>) -> Option<Material> {
    Some(Material {
        young: r.f64()?,
        density: r.f64()?,
        damping: r.f64()?,
        max_stretch: r.f64()?,
    })
}

fn put_springs(w: &mut Writer, m: &Springs) -> Option<()> {
    [m.density, m.stiffness, m.damping]
        .into_iter()
        .try_for_each(|v| w.f64(v))?;
    put_option(w, m.max_stretch)
}

fn get_springs(r: &mut Reader<'_>) -> Option<Springs> {
    Some(Springs {
        density: r.f64()?,
        stiffness: r.f64()?,
        damping: r.f64()?,
        max_stretch: get_option(r)?,
    })
}

fn put_liquid(w: &mut Writer, m: &Liquid) -> Option<()> {
    [m.density, m.viscosity, m.pressure_stiffness]
        .into_iter()
        .try_for_each(|v| w.f64(v))?;
    w.bool(m.compiled_quirks)
}

fn get_liquid(r: &mut Reader<'_>) -> Option<Liquid> {
    Some(Liquid {
        density: r.f64()?,
        viscosity: r.f64()?,
        pressure_stiffness: r.f64()?,
        compiled_quirks: r.bool()?,
    })
}

fn put_matter(w: &mut Writer, matter: &Matter) -> Option<()> {
    match matter {
        Matter::Brittle(m) => {
            w.u8(0)?;
            put_material(w, m)
        }
        Matter::Linear(m) => {
            w.u8(1)?;
            w.f64(m.young)?;
            w.f64(m.density)?;
            w.f64(m.poisson)
        }
        Matter::Springs(m) => {
            w.u8(2)?;
            put_springs(w, m)
        }
        Matter::Liquid(m) => {
            w.u8(3)?;
            put_liquid(w, m)
        }
        Matter::Implicit {
            material,
            break_stretch,
        } => {
            w.u8(4)?;
            put_material(w, material)?;
            w.f64(*break_stretch)
        }
    }
}

fn get_matter(r: &mut Reader<'_>) -> Option<Matter> {
    Some(match r.u8()? {
        0 => Matter::Brittle(get_material(r)?),
        1 => Matter::Linear(LinearElastic {
            young: r.f64()?,
            density: r.f64()?,
            poisson: r.f64()?,
        }),
        2 => Matter::Springs(get_springs(r)?),
        3 => Matter::Liquid(get_liquid(r)?),
        4 => Matter::Implicit {
            material: get_material(r)?,
            break_stretch: r.f64()?,
        },
        _ => return None,
    })
}

fn put_law(w: &mut Writer, law: &Law) -> Option<()> {
    match law {
        Law::Brittle(m) => {
            w.u8(0)?;
            put_material(w, m)
        }
        Law::Linear(m) => {
            w.u8(1)?;
            [m.density, m.bulk, m.shear]
                .into_iter()
                .try_for_each(|v| w.f64(v))?;
            m.weighted_volume.iter().try_for_each(|&v| w.f64(v))
        }
        Law::Springs(m) => {
            w.u8(2)?;
            put_springs(w, m)
        }
        Law::Liquid(m, _) => {
            w.u8(3)?;
            put_liquid(w, m)
        }
        Law::Composite(parts, masses) => {
            w.u8(4)?;
            masses.iter().try_for_each(|&v| w.f64(v))?;
            w.usize(parts.len())?;
            for part in parts {
                put_matter(w, &part.matter)?;
                put_option(w, part.horizon)?;
                w.usize(part.nodes.len())?;
                part.nodes.iter().try_for_each(|&i| w.usize(i))?;
            }
            Some(())
        }
    }
}

fn get_law(r: &mut Reader<'_>, n: usize, horizon: f64) -> Option<Law> {
    Some(match r.u8()? {
        0 => Law::Brittle(get_material(r).filter(valid_brittle)?),
        1 => {
            let [density, bulk, shear] = [r.f64()?, r.f64()?, r.f64()?];
            if bulk <= 0. || shear <= 0. {
                return None;
            }
            let weighted_volume = values(r, n, false)?;
            if weighted_volume.iter().any(|v| *v < 0.) {
                return None;
            }
            Law::Linear(LinearLaw {
                density,
                bulk,
                shear,
                horizon,
                weighted_volume,
            })
        }
        2 => Law::Springs(get_springs(r).filter(valid_springs)?),
        3 => Law::Liquid(get_liquid(r).filter(valid_liquid)?, horizon),
        4 => {
            let masses = values(r, n, true)?;
            let count = r.usize().filter(|c| *c <= MAX_PARTS)?;
            let mut members = 0;
            let parts = list(r, count, |r| {
                let matter = get_matter(r)?;
                let horizon = get_option(r)?;
                let count = r.count(4).filter(|c| *c <= n)?;
                members += count;
                if members.saturating_sub(MAX_MEMBERS) > 0 {
                    return None;
                }
                let nodes = list(r, count, Reader::usize)?;
                Some(Part {
                    matter,
                    nodes,
                    horizon,
                })
            })?;
            System::check_parts(n, &masses, &parts).ok()?;
            Law::Composite(parts, masses)
        }
        _ => return None,
    })
}

fn put_surface(w: &mut Writer, m: &ContactMaterialNsc) -> Option<()> {
    let f = &m.friction;
    [
        f.static_friction,
        f.sliding_friction,
        f.rolling_friction,
        f.spinning_friction,
        f.restitution,
        m.cohesion,
        m.dampingf,
        m.compliance,
        m.compliance_t,
        m.compliance_rolling,
        m.compliance_spinning,
    ]
    .into_iter()
    .try_for_each(|v| w.f64(v.into()))
}

fn get_surface(r: &mut Reader<'_>) -> Option<ContactMaterialNsc> {
    let mut single = || {
        let v = r.f64()?;
        (f64::from(v as f32) == v).then_some(v as f32)
    };
    Some(ContactMaterialNsc {
        friction: SurfaceFriction {
            static_friction: single()?,
            sliding_friction: single()?,
            rolling_friction: single()?,
            spinning_friction: single()?,
            restitution: single()?,
        },
        cohesion: single()?,
        dampingf: single()?,
        compliance: single()?,
        compliance_t: single()?,
        compliance_rolling: single()?,
        compliance_spinning: single()?,
    })
}

fn put_obstacle(w: &mut Writer, body: &Obstacle) -> Option<()> {
    match *body {
        Obstacle::Sphere {
            position,
            velocity,
            spin,
            radius,
            mass,
        } => {
            w.u8(0)?;
            w.vec3(position)?;
            w.vec3(velocity)?;
            w.vec3(spin)?;
            w.f64(radius)?;
            w.f64(mass)
        }
        Obstacle::Box {
            position,
            lengths,
            rotation,
        } => {
            w.u8(1)?;
            w.vec3(position)?;
            w.vec3(lengths)?;
            w.quat(rotation)
        }
    }
}

fn get_obstacle(r: &mut Reader<'_>) -> Option<Obstacle> {
    Some(match r.u8()? {
        0 => Obstacle::Sphere {
            position: r.vec3()?,
            velocity: r.vec3()?,
            spin: r.vec3()?,
            radius: r.f64()?,
            mass: r.f64()?,
        },
        1 => Obstacle::Box {
            position: r.vec3()?,
            lengths: r.vec3()?,
            rotation: r.quat()?,
        },
        _ => return None,
    })
}

/// Bonds in the order that every part expects: by part, then by node pair.
fn get_bonds(r: &mut Reader<'_>, law: &Law, n: usize, leaks: &[Leak]) -> Option<Vec<Bond>> {
    let mut member = vec![0u64; n];
    let mut solid = u64::from(!matches!(law, Law::Liquid(..)));
    if let Law::Composite(parts, _) = law {
        solid = 0;
        for (k, part) in parts.iter().enumerate() {
            solid |= u64::from(!matches!(part.matter, Matter::Liquid(_))) << k;
            for &i in &part.nodes {
                member[i] |= 1 << k;
            }
        }
        for leak in leaks {
            member[leak.node] |= 1 << leak.part;
        }
    } else {
        member.fill(1);
    }
    let count = r
        .count(BOND_BYTES)
        .filter(|c| c.saturating_sub(PAIR_LIMIT) == 0)?;
    let bonds = list(r, count, |r| {
        let (a, b, rest) = (r.usize()?, r.usize()?, r.f64()?);
        let (material, flags) = (usize::from(r.u8()?), r.u8()?);
        // Broken bonds have lost their tensile strength as well.
        let sound =
            a < b && b < n && rest > 0. && material < MAX_PARTS && matches!(flags, 0 | 1 | 3);
        (sound && member[a] & member[b] & solid & (1 << material) != 0).then_some(Bond {
            a,
            b,
            rest,
            material,
            fractured: flags & 1 != 0,
            broken: flags & 2 != 0,
        })
    })?;
    let key = |b: &Bond| (b.material, b.a, b.b);
    bonds
        .windows(2)
        .all(|w| key(&w[0]) < key(&w[1]))
        .then_some(bonds)
}

/// Most bytes per node: the node, five optional values, the volume size, two
/// vectors and a flag.
const PER_NODE: usize = NODE_BYTES + 6 * 8 + 2 * 24 + 1;
/// More than the settings, 64 parts with their surfaces and 256 obstacles.
const SETTINGS: usize = 40_000;

impl System {
    /// An upper bound of the bytes of [System::checkpoint].
    pub(crate) fn checkpoint_bound(&self) -> usize {
        let members: usize = self.parts().iter().map(|p| p.nodes.len()).sum();
        let fresh = self.fresh_breaks.len() + self.fresh_fractures.len();
        SETTINGS
            + self.nodes.len() * PER_NODE
            + self.bonds.len() * BOND_BYTES
            + self.leaks.len() * LEAK_BYTES
            + self.impacts.len() * IMPACT_BYTES
            + (members + fresh) * 4
    }

    /// Save the state after the last accepted step with every setting:
    /// nodes, bonds with their damage, laws, contact, obstacles, impacts and
    /// the histories of the last step. A system from
    /// [System::from_checkpoint] continues bit for bit. `None` when a value
    /// is not finite or a count exceeds 32 bits.
    pub fn checkpoint(&self) -> Option<Vec<u8>> {
        let mut w = Writer::new(TAG);
        w.reserve(self.checkpoint_bound())?;
        self.write(&mut w)?;
        Some(w.finish())
    }

    /// The bytes `start` to `start + len` of [System::checkpoint], fewer at
    /// its end and none past it. A whole file next to the largest network
    /// does not fit in Wasm memory.
    pub fn checkpoint_page(&self, start: usize, len: usize) -> Option<Vec<u8>> {
        Writer::page(TAG, start, len, |w| self.write(w))
    }

    fn write(&self, w: &mut Writer) -> Option<()> {
        w.usize(self.nodes.len())?;
        for node in &self.nodes {
            w.vec3(node.position)?;
            w.vec3(node.velocity)?;
            w.f64(node.volume)?;
            w.u8(u8::from(node.fixed) | u8::from(node.boundary) << 1)?;
        }
        w.f64(self.horizon)?;
        w.vec3(self.gravity)?;
        put_law(w, &self.law)?;
        w.usize(self.leaks.len())?;
        for leak in &self.leaks {
            w.u8(leak.part as u8)?;
            w.usize(leak.node)?;
            w.vec3(leak.force)?;
            w.f64(leak.volume)?;
        }
        w.usize(self.bonds.len())?;
        for bond in &self.bonds {
            w.usize(bond.a)?;
            w.usize(bond.b)?;
            w.f64(bond.rest)?;
            w.u8(bond.material as u8)?;
            w.u8(u8::from(bond.fractured) | u8::from(bond.broken) << 1)?;
        }
        w.bool(self.implicit.is_some())?;
        if let Some(options) = &self.implicit {
            // Each implicit part of a composite has its own break stretch.
            let one = !matches!(self.law, Law::Composite(..));
            put_option(w, one.then_some(options.break_stretch))?;
            w.f64(options.tolerance)?;
            w.usize(options.max_iterations)?;
        }
        put_values(w, self.reference_family.as_deref())?;
        put_values(w, self.horizons.as_deref())?;
        w.bool(self.horizon_rule == HorizonRule::Compiled)?;
        put_values(w, self.collision_radii.as_deref())?;
        w.usize(self.linear_limits.len())?;
        for limits in &self.linear_limits {
            w.f64(limits.bulk_damping)?;
            w.f64(limits.max_stretch)?;
            w.bool(limits.compiled_quirks)?;
        }
        w.bool(self.contact.is_some())?;
        if let Some(contact) = &self.contact {
            let m = &contact.material;
            [
                contact.radius,
                m.friction,
                m.restitution,
                m.bounce_threshold,
                m.recovery,
                m.max_recovery_speed,
            ]
            .into_iter()
            .try_for_each(|v| w.f64(v))?;
            w.bool(self.contact_quirks)?;
            // The envelopes are valid for the radii of the surfaces, so the
            // reader needs those first.
            w.bool(self.surfaces.is_some())?;
            if let Some(surfaces) = &self.surfaces {
                let mut materials = surfaces.materials.iter();
                materials.try_for_each(|m| put_surface(w, m))?;
                surfaces.radii.iter().try_for_each(|&v| w.f64(v))?;
            }
            w.bool(self.projectile_envelopes.is_some())?;
            let envelopes = self.projectile_envelopes.iter().flatten();
            envelopes.copied().try_for_each(|v| w.f64(v))?;
            w.bool(self.fragment_envelopes.is_some())?;
            let envelopes = self.fragment_envelopes.iter().flatten();
            envelopes.copied().try_for_each(|v| w.f64(v))?;
            w.usize(self.obstacles.len())?;
            let mut bodies = self.obstacles.iter();
            bodies.try_for_each(|b| put_obstacle(w, b))?;
            w.usize(self.impacts.len())?;
            for impact in &self.impacts {
                w.usize(impact.a)?;
                w.usize(impact.b)?;
                w.vec3(impact.normal)?;
                w.vec3(impact.impulse)?;
                w.f64(impact.penetration)?;
            }
        }
        w.bool(self.compiled_quirks)?;
        w.f64(self.time)?;
        put_option(w, self.damage.first_fracture_time)?;
        put_option(w, self.damage.first_break_time)?;
        self.volume_sizes.iter().try_for_each(|&v| w.f64(v))?;
        self.accelerations.iter().try_for_each(|&v| w.vec3(v))?;
        self.applied.iter().try_for_each(|&v| w.vec3(v))?;
        self.colliding.iter().try_for_each(|&v| w.bool(v))?;
        put_indices(w, &self.fresh_breaks)?;
        put_indices(w, &self.fresh_fractures)
    }

    /// The system of [System::checkpoint]. `None` for a damaged file, an
    /// index out of range, a value that the constructors and setters reject,
    /// or more nodes and bonds than this target accepts. Every count is
    /// checked against the length of the file before memory is reserved.
    pub fn from_checkpoint(bytes: &[u8]) -> Option<Self> {
        let r = &mut Reader::new(bytes, TAG)?;
        let n = r
            .count(NODE_BYTES)
            .filter(|n| (1..=MAX_NODES).contains(n))?;
        let nodes = list(r, n, |r| {
            let (position, velocity, volume) = (r.vec3()?, r.vec3()?, r.f64()?);
            let flags = r.u8()?;
            let fixed = flags & 1 != 0;
            let sound = flags < 4 && volume > 0. && (!fixed || velocity == Vec3::ZERO);
            sound.then_some(Node {
                position,
                velocity,
                volume,
                fixed,
                boundary: flags & 2 != 0,
            })
        })?;
        let horizon = r.f64().filter(|h| *h > 0.)?;
        let gravity = r.vec3()?;
        let law = get_law(r, n, horizon)?;
        let density = law.density().unwrap_or(1.);
        if density <= 0. || nodes.iter().any(|m| !valid_mass(m.volume * density)) {
            return None;
        }
        let parts = match &law {
            Law::Composite(parts, _) => parts.as_slice(),
            _ => &[],
        };
        let count = r.count(LEAK_BYTES)?;
        let mut leaking = vec![false; n];
        let leaks = list(r, count, |r| {
            let (part, node) = (usize::from(r.u8()?), r.usize()?);
            let (force, volume) = (r.vec3()?, r.f64()?);
            let matter = &parts.get(part)?.matter;
            let sound = !matches!(matter, Matter::Linear(_) | Matter::Liquid(_))
                && !std::mem::replace(leaking.get_mut(node)?, true);
            sound.then_some(Leak {
                part,
                node,
                force,
                volume,
            })
        })?;
        // A node that left as compiled belongs to no part.
        if parts.iter().any(|p| p.nodes.iter().any(|&i| leaking[i])) {
            return None;
        }
        let bonds = get_bonds(r, &law, n, &leaks)?;
        let implicit = if r.bool()? {
            Some(Implicit {
                break_stretch: get_option(r)?.unwrap_or(f64::INFINITY),
                tolerance: r.f64()?,
                max_iterations: r.usize()?,
            })
        } else {
            None
        };
        // Only these systems step implicitly.
        let expected = match &law {
            Law::Composite(parts, _) => {
                let mut parts = parts.iter();
                parts.any(|p| matches!(p.matter, Matter::Implicit { .. })) == implicit.is_some()
                    && implicit.is_none_or(|o| o.break_stretch == f64::INFINITY)
            }
            Law::Brittle(m) => implicit
                .is_none_or(|o| o.break_stretch.is_finite() && o.break_stretch >= m.max_stretch),
            _ => implicit.is_none(),
        };
        if !expected {
            return None;
        }
        let mut model = Self::assemble(nodes, bonds, law, gravity, horizon, implicit);
        model.leaks = leaks;
        if let Some(o) = implicit {
            if model.implicit_rows().saturating_sub(IMPLICIT_LIMIT) > 0 {
                return None;
            }
            model.set_solver(o.tolerance, o.max_iterations).ok()?;
        }
        model.reference_family = if r.bool()? {
            matches!(model.law, Law::Brittle(_)).then_some(())?;
            Some(values(r, n, true)?)
        } else {
            None
        };
        let composite = !model.parts().is_empty();
        model.horizons = if r.bool()? {
            composite.then_some(())?;
            Some(values(r, n, true)?)
        } else {
            None
        };
        if r.bool()? {
            model.horizon_rule = HorizonRule::Compiled;
        }
        model.collision_radii = if r.bool()? {
            model.horizons.as_ref()?;
            Some(values(r, n, true)?)
        } else {
            None
        };
        let slots = model.parts().len().max(1);
        let count = r.usize().filter(|c| *c == 0 || *c == slots)?;
        model.linear_limits = list(r, count, |r| {
            let (bulk_damping, max_stretch) = (r.f64()?, r.f64()?);
            (bulk_damping >= 0. && max_stretch >= 0.).then_some(LinearLimits {
                bulk_damping,
                max_stretch,
                compiled_quirks: r.bool()?,
            })
        })?;
        if r.bool()? {
            model.read_contact(r)?;
        }
        model.compiled_quirks = r.bool()?;
        model.time = r.f64().filter(|t| *t >= 0.)?;
        let count = |f: fn(&Bond) -> bool| model.bonds.iter().filter(|b| f(b)).count();
        model.damage = Damage {
            intact: count(|b| !b.fractured),
            fractured: count(|b| b.fractured),
            broken: count(|b| b.broken),
            first_fracture_time: get_option(r)?,
            first_break_time: get_option(r)?,
        };
        model.volume_sizes = values(r, n, false)?;
        model.accelerations = vectors(r, n)?;
        model.applied = vectors(r, n)?;
        model.colliding = list(r, n, Reader::bool)?;
        model.fresh_breaks = indices(r, model.bonds.len())?;
        model.fresh_fractures = indices(r, model.bonds.len())?;
        if model.fresh_breaks.iter().any(|&k| !model.bonds[k].broken)
            || model
                .fresh_fractures
                .iter()
                .any(|&k| !model.bonds[k].fractured)
            || !r.done()
        {
            return None;
        }
        // The response is a function of the state.
        model.response = forces::evaluate(&model).ok()?;
        Some(model)
    }

    /// The contact of a system at time zero, through the setters that
    /// validate it.
    fn read_contact(&mut self, r: &mut Reader<'_>) -> Option<()> {
        let n = self.nodes.len();
        let contact = Contact {
            radius: r.f64()?,
            material: Nsc {
                friction: r.f64()?,
                restitution: r.f64()?,
                bounce_threshold: r.f64()?,
                recovery: r.f64()?,
                max_recovery_speed: r.f64()?,
            },
        };
        self.set_contact(contact, &[]).ok()?;
        self.set_contact_quirks(r.bool()?).ok()?;
        if r.bool()? {
            let materials = list(r, self.parts().len().max(1), get_surface)?;
            let radii = values(r, n, true)?;
            self.set_surfaces(materials, radii).ok()?;
        }
        if r.bool()? {
            let envelopes = [r.f64()?, r.f64()?];
            self.set_projectile_envelopes(envelopes).ok()?;
        }
        if r.bool()? {
            let envelopes = [r.f64()?, r.f64()?, r.f64()?];
            self.set_fragment_envelopes(envelopes).ok()?;
        }
        let count = r.usize().filter(|c| *c <= 256)?;
        let bodies = list(r, count, get_obstacle)?;
        self.set_obstacles(bodies.clone()).ok()?;
        // The setter normalizes a rotation again, which can change a bit.
        self.obstacles = bodies;
        let end = n + count;
        let count = r.count(IMPACT_BYTES)?;
        self.impacts = list(r, count, |r| {
            Some(Impact {
                a: r.usize().filter(|a| *a < n)?,
                b: r.usize().filter(|b| *b < end)?,
                normal: r.vec3()?,
                impulse: r.vec3()?,
                penetration: r.f64()?,
            })
        })?;
        Some(())
    }
}

fn valid_mass(mass: f64) -> bool {
    mass.is_finite() && mass > 0.
}

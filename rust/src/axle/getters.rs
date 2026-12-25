//! The data getters of the JSON suspension classes, keyed by the C++ method name: DoubleWishbone::getUCAMass,
//! LeafspringAxle::getSpringForceFunctor, SAELeafspringAxle::getLatTorqueFunctorA, HendricksonPRIMAXX::
//! getAxlehousingCOM and the others of the 23 templates read from JSON. Masses are in kg, lengths in m, angles in
//! rad, inertias in kg·m² (centroidal, body axes) and positions in the suspension frame of the left side.
use super::{
    ControlArm, DoubleSpec, GuidanceSpec, LeafElement, LeafSpec, PanhardSupport, PivotSpec,
    SaeBody, Spindle, TierodSpec, TruckBody, Upright,
};
use crate::{
    math::Vec3,
    tsda::{ForceLaw, Response},
    wheeled::SuspensionSpec,
};

/// The value that one C++ getter returns.
#[derive(Clone, Debug, PartialEq)]
pub enum Getter {
    /// A mass, length, angle, inertia, stiffness or damping.
    Number(f64),
    /// UseTierodBodies.
    Flag(bool),
    /// A position or the diagonal or the products (Ixy, Ixz, Iyz) of an inertia.
    Vector(Vec3),
    /// A spring or shock force functor (ChLinkTSDA::ForceFunctor), in N.
    Force(ForceLaw),
    /// utils::LinearSpringDamperTorque with rest angle 0: torque − stiffness·angle − damping·speed, in N·m.
    Torque {
        stiffness: f64,
        damping: f64,
        torque: f64,
    },
    /// ChVehicleBushingData as K_lin, K_rot, D_lin, D_rot, K_lin_dof, K_rot_dof, D_lin_dof and D_rot_dof, or None
    /// for the empty pointer of a joint without a bushing.
    Bushing(Option<[f64; 8]>),
}

impl Getter {
    /// A functor evaluated at a length (m) and extension speed (m/s), or at an angle (rad) and angular speed
    /// (rad/s). The force functor uses its own rest length, the one its RestLength getter reports. None for a
    /// value that is not a functor.
    pub fn sample(&self, x: f64, speed: f64) -> Option<f64> {
        match self {
            Getter::Force(law) => Some(law.force(x, speed)),
            Getter::Torque {
                stiffness,
                damping,
                torque,
            } => Some(torque - stiffness * x - damping * speed),
            _ => None,
        }
    }
}

/// A rigid part: get<Name>Mass, get<Name>COM, get<Name>Inertia (or InertiaMoments and InertiaProducts) and
/// get<Name>Radius, each only where the class declares it.
struct Part {
    name: &'static str,
    mass: f64,
    com: Option<Vec3>,
    inertia: Vec3,
    products: Option<Vec3>,
    radius: Option<f64>,
}

fn part(name: &'static str, mass: f64, inertia: Vec3, radius: Option<f64>) -> Part {
    Part {
        name,
        mass,
        com: None,
        inertia,
        products: None,
        radius,
    }
}

fn upright(name: &'static str, u: &Upright) -> Part {
    part(name, u.mass, u.inertia, Some(u.radius))
}

fn rod(name: &'static str, t: &TierodSpec) -> Part {
    part(name, t.mass, t.inertia, Some(t.radius))
}

fn truck(name: &'static str, b: &TruckBody) -> Part {
    part(name, b.mass, b.inertia, None)
}

fn sae(name: &'static str, b: &SaeBody) -> Part {
    part(name, b.mass, b.inertia, None)
}

fn arm(name: &'static str, a: &ControlArm) -> Part {
    Part {
        products: Some(a.products),
        ..part(name, a.mass, a.inertia, Some(a.radius))
    }
}

fn with_com(p: Part, com: Vec3) -> Part {
    Part {
        com: Some(com),
        ..p
    }
}

fn spindle(s: &Spindle) -> Part {
    part("Spindle", s.mass, s.inertia, Some(s.radius))
}

/// The getters of one class: its rigid parts and its other named values.
#[derive(Default)]
struct Table {
    parts: Vec<Part>,
    values: Vec<(&'static str, Getter)>,
}

impl Table {
    fn new(s: &Spindle, axle_inertia: f64) -> Self {
        let mut t = Table::default();
        t.parts.push(spindle(s));
        t.number("getSpindleWidth", s.width);
        t.number("getAxleInertia", axle_inertia);
        t
    }

    fn number(&mut self, name: &'static str, v: f64) {
        self.values.push((name, Getter::Number(v)));
    }

    fn alignment(&mut self, camber: f64, toe: f64) {
        self.number("getCamberAngle", camber);
        self.number("getToeAngle", toe);
    }

    /// getSpringRestLength, getShockRestLength and their force functors.
    fn elements(&mut self, spring: &ForceLaw, shock: &ForceLaw) {
        self.number("getSpringRestLength", spring.rest_length);
        self.number("getShockRestLength", shock.rest_length);
        self.values
            .push(("getSpringForceFunctor", Getter::Force(spring.clone())));
        self.values
            .push(("getShockForceFunctor", Getter::Force(shock.clone())));
    }

    /// A tie rod modeled as a distance constraint: UseTierodBodies false and zero mass, radius and inertia.
    fn tierod(&mut self, body: Option<&TierodSpec>) {
        self.values
            .push(("UseTierodBodies", Getter::Flag(body.is_some())));
        let zero = TierodSpec {
            mass: 0.,
            inertia: Vec3::ZERO,
            radius: 0.,
        };
        self.parts.push(rod("Tierod", body.unwrap_or(&zero)));
    }

    fn bushing(&mut self, name: &'static str, pivot: Option<PivotSpec>) {
        let data = pivot.map(|p| {
            let [k_lin, k_rot, k_rot_dof] = p.stiffness;
            let [d_lin, d_rot, d_rot_dof] = p.damping;
            let [k_lin_dof, d_lin_dof] = p.linear_dof;
            [
                k_lin, k_rot, d_lin, d_rot, k_lin_dof, k_rot_dof, d_lin_dof, d_rot_dof,
            ]
        });
        self.values.push((name, Getter::Bushing(data)));
    }

    fn get(&self, name: &str) -> Option<Getter> {
        if let Some((_, v)) = self.values.iter().find(|(n, _)| *n == name) {
            return Some(v.clone());
        }
        let rest = name.strip_prefix("get")?;
        self.parts.iter().find_map(|p| {
            let field = rest.strip_prefix(p.name)?;
            match (field, p.products) {
                ("Mass", _) => Some(Getter::Number(p.mass)),
                ("COM", _) => p.com.map(Getter::Vector),
                ("Radius", _) => p.radius.map(Getter::Number),
                ("Inertia", None) | ("InertiaMoments", Some(_)) => Some(Getter::Vector(p.inertia)),
                ("InertiaProducts", Some(products)) => Some(Getter::Vector(products)),
                _ => None,
            }
        })
    }
}

fn leaf_laws<'a>(spring: &'a LeafElement, shock: &'a LeafElement) -> [&'a ForceLaw; 2] {
    [&spring.law, &shock.law]
}

/// The axle tube, alignment, elements and toe-bar steering of the leaf-spring family.
fn leaf(s: &LeafSpec) -> Table {
    let mut t = Table::new(&s.spindle, s.axle_inertia);
    t.parts
        .push(with_com(upright("AxleTube", &s.tube), s.tube.com));
    t.alignment(s.camber, s.toe);
    let [spring, shock] = leaf_laws(&s.spring, &s.shock);
    t.elements(spring, shock);
    if let Some(bar) = &s.steering {
        t.parts.push(upright("Knuckle", &bar.knuckle));
        t.parts.push(rod("Tierod", &bar.tierod));
        t.parts.push(rod("Draglink", &bar.draglink));
    }
    t
}

fn double(s: &DoubleSpec) -> Table {
    let mut t = Table::new(&s.spindle, s.axle_inertia);
    t.alignment(s.camber, s.toe);
    t.elements(&s.spring.law, &s.shock.law);
    t.parts.push(arm("UCA", &s.upper));
    t.parts.push(arm("LCA", &s.lower));
    t.parts.push(Part {
        products: Some(s.upright_products),
        ..upright("Upright", &s.upright)
    });
    t.tierod(s.tierod_body.as_ref());
    t.bushing("getUCABushingData", s.upper.bushing);
    t.bushing("getLCABushingData", s.lower.bushing);
    t.bushing("getTierodBushingData", s.tierod_bushing);
    t
}

impl SuspensionSpec {
    /// The value of a getter of the C++ class that reads this file, by its C++ name ("getUCAMass",
    /// "UseTierodBodies"). None for a name the class does not declare. The PRIMAXX shock getters are
    /// getShockAHForceCallback and getShockLBForceCallback; the generic suspension answers its spindle, axle inertia
    /// and alignment getters.
    pub fn getter(&self, name: &str) -> Option<Getter> {
        let table = match self {
            SuspensionSpec::Rigid(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                if let Some(tube) = &s.tube {
                    let body = part("AxleTube", tube.mass, tube.inertia, Some(tube.radius));
                    t.parts.push(with_com(body, tube.com));
                    t.values
                        .push(("getAxlePinLocation", Getter::Vector(tube.pin)));
                }
                t
            }
            SuspensionSpec::Leaf(s) => leaf(s),
            SuspensionSpec::Sae(s) => {
                let mut t = leaf(&s.base);
                t.parts.push(sae("FrontLeaf", &s.leaves[0]));
                t.parts.push(sae("RearLeaf", &s.leaves[1]));
                t.parts.push(sae("Clamp", &s.half_clamp));
                t.parts.push(sae("Shackle", &s.shackle_body));
                let rates = s.rates();
                let torque = |stiffness, damping, torque| Getter::Torque {
                    stiffness,
                    damping,
                    torque,
                };
                for (name, r) in [
                    ("getLatTorqueFunctorA", rates[0]),
                    ("getLatTorqueFunctorB", rates[1]),
                ] {
                    t.values
                        .push((name, torque(r.lateral, r.lateral_damping, 0.)));
                }
                for (name, r) in [
                    ("getVertTorqueFunctorA", rates[0]),
                    ("getVertTorqueFunctorB", rates[1]),
                ] {
                    t.values
                        .push((name, torque(r.vertical, r.vertical_damping, r.preload)));
                }
                // As read; SaeSpec::with_compiled_quirks gives the data that the C++ readers store.
                for (name, data) in [
                    ("getShackleBushingData", s.shackle_bushing),
                    ("getClampBushingData", s.clamp_bushing),
                    ("getLeafspringBushingData", s.leafspring_bushing),
                ] {
                    t.bushing(name, data);
                }
                t
            }
            SuspensionSpec::Guided(s) => {
                let mut t = leaf(&s.base);
                match &s.guidance {
                    GuidanceSpec::DeDion(d) => {
                        t.parts
                            .push(part("WattCenter", d.center_mass, d.center_inertia, None));
                        t.parts
                            .push(part("WattSide", d.side_mass, d.side_inertia, None));
                        t.number("getWattLinkRadius", d.radius);
                    }
                    GuidanceSpec::Panhard(p) => {
                        t.parts.push(rod("PanhardRod", &p.rod));
                        match &p.support {
                            PanhardSupport::PushPipe { portal_offset, .. } => {
                                t.number("getPortalOffset", *portal_offset);
                            }
                            PanhardSupport::Planar {
                                arm,
                                stiffness,
                                damping,
                                ..
                            } => {
                                t.parts.push(rod("ARB", arm));
                                t.number("getARBStiffness", *stiffness);
                                t.number("getARBDamping", *damping);
                            }
                        }
                    }
                }
                t
            }
            SuspensionSpec::Truck(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.parts
                    .push(with_com(upright("AxleTube", &s.tube), s.tube.com));
                t.alignment(s.camber, s.toe);
                let [spring, shock] = leaf_laws(&s.spring, &s.shock);
                t.elements(spring, shock);
                t.parts.push(truck("Triangle", &s.triangle.body));
                t.parts.push(truck("Link", &s.link.body));
                if let Some(st) = &s.steering {
                    t.parts.push(truck("Knuckle", &st.knuckle));
                    t.parts.push(truck("Bellcrank", &st.bell_crank));
                    t.parts.push(truck("Draglink", &st.draglink));
                    t.parts.push(truck("Tierod", &st.tierod));
                }
                t
            }
            SuspensionSpec::Solid(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.parts
                    .push(with_com(upright("AxleTube", &s.tube), s.tube.com));
                t.alignment(s.camber, s.toe);
                let [spring, shock] = leaf_laws(&s.spring, &s.shock);
                t.elements(spring, shock);
                t.parts.push(upright("UL", &s.upper.body));
                t.parts.push(upright("LL", &s.lower.body));
                t.parts.push(upright("Knuckle", &s.knuckle));
                t.parts.push(rod("Tierod", &s.tierod));
                t.parts.push(rod("Draglink", &s.draglink));
                t.parts.push(rod("BellCrank", &s.bell_crank));
                t.parts.push(rod("Trackbar", &s.trackbar));
                t
            }
            SuspensionSpec::Generic(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                if s.template == super::Template::HendricksonPrimaxx {
                    for (name, body, com) in s.parts() {
                        let p = upright(name, body);
                        t.parts.push(if *com { with_com(p, body.com) } else { p });
                    }
                    t.tierod(s.tierod_body.as_ref());
                    t.bushing("getTierodBushingData", s.tierod_bushing);
                    for (name, rest, functor) in [
                        ("ShockAH", "getShockAHRestLength", "getShockAHForceCallback"),
                        ("ShockLB", "getShockLBRestLength", "getShockLBForceCallback"),
                    ] {
                        let law = s.spring_law(name)?;
                        t.number(rest, law.rest_length);
                        t.values.push((functor, Getter::Force(law.clone())));
                    }
                } else {
                    t.alignment(s.camber, s.toe);
                }
                t
            }
            SuspensionSpec::Double(s) => double(s),
            SuspensionSpec::Reduced(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.alignment(s.camber, s.toe);
                t.parts.push(upright("Upright", &s.upright));
                // DoubleWishboneReduced has one linear spring-damper whose free length is getSpringRestLength.
                let shock = ForceLaw {
                    rest_length: s.shock.rest_length,
                    spring: Response::Linear(s.shock.stiffness),
                    damper: Response::Linear(s.shock.damping),
                    stops: None,
                    preload: 0.,
                    stop_curves: None,
                };
                t.number("getSpringRestLength", shock.rest_length);
                t.values
                    .push(("getShockForceFunctor", Getter::Force(shock)));
                t
            }
            SuspensionSpec::Strut(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.alignment(s.camber, s.toe);
                t.elements(&s.spring.law, &s.shock.law);
                t.parts.push(part(
                    "Strut",
                    s.strut.mass,
                    s.strut.inertia,
                    Some(s.strut.radius),
                ));
                t.parts.push(part(
                    "LCA",
                    s.lower.mass,
                    s.lower.inertia,
                    Some(s.lower.radius),
                ));
                t.parts.push(upright("Upright", &s.upright));
                t.tierod(s.tierod_body.as_ref());
                t.bushing("getLCABushingData", s.lower.bushing);
                t.bushing("getTierodBushingData", s.tierod_bushing);
                t
            }
            SuspensionSpec::Multi(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.alignment(s.camber, s.toe);
                t.elements(&s.spring.law, &s.shock.law);
                let link =
                    |name, r: &super::MultiLinkRod| part(name, r.mass, r.inertia, Some(r.radius));
                t.parts.push(part(
                    "UpperArm",
                    s.upper.mass,
                    s.upper.inertia,
                    Some(s.upper.radius),
                ));
                t.parts.push(link("Lateral", &s.lateral));
                t.parts.push(link("TrailingLink", &s.trailing));
                t.parts.push(upright("Upright", &s.upright));
                t.tierod(s.tierod_body.as_ref());
                t.bushing("getTierodBushingData", s.tierod_bushing);
                t
            }
            SuspensionSpec::Three(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.alignment(s.camber, s.toe);
                t.elements(&s.spring.law, &s.shock.law);
                t.parts
                    .push(part("Arm", s.arm.mass, s.arm.inertia, Some(s.arm.radius)));
                t.parts.push(part(
                    "UpperLink",
                    s.upper.mass,
                    s.upper.inertia,
                    Some(s.upper.radius),
                ));
                t.parts.push(part(
                    "LowerLink",
                    s.lower.mass,
                    s.lower.inertia,
                    Some(s.lower.radius),
                ));
                for (name, data) in [
                    ("getArmChassisBushingData", s.arm.chassis_bushing),
                    ("getArmUpperBushingData", s.upper.arm_bushing),
                    ("getArmLowerBushingData", s.lower.arm_bushing),
                    ("getChassisUpperBushingData", s.upper.chassis_bushing),
                    ("getChassisLowerBushingData", s.lower.chassis_bushing),
                ] {
                    t.bushing(name, data);
                }
                t
            }
            SuspensionSpec::Semi(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.alignment(s.camber, s.toe);
                t.elements(&s.spring.law, &s.shock.law);
                t.parts
                    .push(part("Arm", s.arm.mass, s.arm.inertia, Some(s.arm.radius)));
                t.bushing("getCABushingData", s.arm.bushing);
                t
            }
            SuspensionSpec::Single(s) => {
                let mut t = Table::new(&s.spindle, s.axle_inertia);
                t.alignment(s.camber, s.toe);
                t.number("getShockRestLength", s.shock.law.rest_length);
                t.values
                    .push(("getShockForceFunctor", Getter::Force(s.shock.law.clone())));
                t.parts.push(Part {
                    products: Some(s.arm.products),
                    ..part("CA", s.arm.mass, s.arm.inertia, Some(s.arm.radius))
                });
                t.parts.push(Part {
                    products: Some(s.upright_products),
                    ..upright("Upright", &s.upright)
                });
                t.tierod(s.tierod_body.as_ref());
                t.bushing("getCABushingData", s.arm.bushing);
                t.bushing("getTierodBushingData", s.tierod_bushing);
                t
            }
        };
        table.get(name)
    }
}

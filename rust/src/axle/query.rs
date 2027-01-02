//! Queries that every `ChSuspension` template answers, over the springs and
//! bodies that each installed [Axle] names: `GetTemplateName`, `IsSteerable`,
//! `IsIndependent`, `GetSpring`, `GetShock`, the spring and shock getters,
//! `ReportSuspensionForce` and the `ChPart` inertia properties (`GetMass`,
//! `GetCOMFrame`, `GetInertia`, `GetTransform`) that
//! `InitializeInertiaProperties` and `UpdateInertiaProperties` compute.
//! Lengths in metres, speeds in m/s, forces in newtons, masses in kg and
//! inertia in kg·m².
use crate::{
    composite::{from_components, rotate_inertia, Component, Tensor},
    math::{Frame, Quat, Vec3},
    physics::{Body, System},
    wheeled::Axle,
};

/// The C++ suspension template of an installed [Axle]
/// (`ChSuspension::GetTemplateName`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Template {
    /// ChRigidSuspension.
    RigidSuspension,
    /// ChRigidPinnedAxle.
    RigidPinnedAxle,
    /// ChLeafspringAxle.
    LeafspringAxle,
    /// ChToeBarLeafspringAxle.
    ToeBarLeafspringAxle,
    /// ChSAELeafspringAxle.
    SaeLeafspringAxle,
    /// ChSAEToeBarLeafspringAxle.
    SaeToeBarLeafspringAxle,
    /// ChDeDionAxle.
    DeDionAxle,
    /// ChToeBarDeDionAxle.
    ToeBarDeDionAxle,
    /// ChPushPipeAxle.
    PushPipeAxle,
    /// ChToeBarPushPipeAxle.
    ToeBarPushPipeAxle,
    /// ChRigidPanhardAxle.
    RigidPanhardAxle,
    /// ChToeBarRigidPanhardAxle.
    ToeBarRigidPanhardAxle,
    /// ChSolidThreeLinkAxle.
    SolidThreeLinkAxle,
    /// ChSolidBellcrankThreeLinkAxle.
    SolidBellcrankThreeLinkAxle,
    /// ChSolidAxle.
    SolidAxle,
    /// ChHendricksonPRIMAXX.
    HendricksonPrimaxx,
    /// ChGenericWheeledSuspension.
    GenericWheeledSuspension,
    /// ChDoubleWishbone.
    DoubleWishbone,
    /// ChDoubleWishboneReduced.
    DoubleWishboneReduced,
    /// ChMacPhersonStrut.
    MacPhersonStrut,
    /// ChMultiLink.
    MultiLink,
    /// ChThreeLinkIRS.
    ThreeLinkIrs,
    /// ChSemiTrailingArm.
    SemiTrailingArm,
    /// ChSingleWishbone.
    SingleWishbone,
}

impl Template {
    /// Every template, in the order of their codes ([Template::code]).
    pub const ALL: [Self; 24] = [
        Self::RigidSuspension,
        Self::RigidPinnedAxle,
        Self::LeafspringAxle,
        Self::ToeBarLeafspringAxle,
        Self::SaeLeafspringAxle,
        Self::SaeToeBarLeafspringAxle,
        Self::DeDionAxle,
        Self::ToeBarDeDionAxle,
        Self::PushPipeAxle,
        Self::ToeBarPushPipeAxle,
        Self::RigidPanhardAxle,
        Self::ToeBarRigidPanhardAxle,
        Self::SolidThreeLinkAxle,
        Self::SolidBellcrankThreeLinkAxle,
        Self::SolidAxle,
        Self::HendricksonPrimaxx,
        Self::GenericWheeledSuspension,
        Self::DoubleWishbone,
        Self::DoubleWishboneReduced,
        Self::MacPhersonStrut,
        Self::MultiLink,
        Self::ThreeLinkIrs,
        Self::SemiTrailingArm,
        Self::SingleWishbone,
    ];

    /// The string of `GetTemplateName`.
    pub fn name(self) -> &'static str {
        match self {
            Self::RigidSuspension => "RigidSuspension",
            Self::RigidPinnedAxle => "RigidPinnedAxle",
            Self::LeafspringAxle => "LeafspringAxle",
            Self::ToeBarLeafspringAxle => "ToeBarLeafspringAxle",
            Self::SaeLeafspringAxle => "SAELeafspringAxle",
            Self::SaeToeBarLeafspringAxle => "SAEToeBarLeafspringAxle",
            Self::DeDionAxle => "DeDionAxle",
            Self::ToeBarDeDionAxle => "ToeBarDeDionAxle",
            Self::PushPipeAxle => "PushPipeAxle",
            Self::ToeBarPushPipeAxle => "ToeBarPushPipeAxle",
            Self::RigidPanhardAxle => "RigidPanhardAxle",
            Self::ToeBarRigidPanhardAxle => "ToeBarRigidPanhardAxle",
            Self::SolidThreeLinkAxle => "SolidThreeLinkAxle",
            Self::SolidBellcrankThreeLinkAxle => "SolidBellcrankThreeLinkAxle",
            Self::SolidAxle => "SolidAxle",
            Self::HendricksonPrimaxx => "HendricksonPRIMAXX",
            Self::GenericWheeledSuspension => "GenericWheeledSuspension",
            Self::DoubleWishbone => "DoubleWishbone",
            Self::DoubleWishboneReduced => "DoubleWishboneReduced",
            Self::MacPhersonStrut => "MacPhersonStrut",
            Self::MultiLink => "MultiLink",
            Self::ThreeLinkIrs => "ThreeLinkIRS",
            Self::SemiTrailingArm => "SemiTrailingArm",
            Self::SingleWishbone => "SingleWishbone",
        }
    }

    /// The template with the given `GetTemplateName` string.
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|t| t.name() == name)
    }

    /// The position of the template in [Template::ALL].
    pub fn code(self) -> usize {
        Self::ALL.iter().position(|&t| t == self).unwrap_or(0)
    }

    /// `IsSteerable` of the fixed templates. A generic suspension reads it
    /// from its file: see [Axle::is_steerable].
    pub fn is_steerable(self) -> bool {
        matches!(
            self,
            Self::ToeBarLeafspringAxle
                | Self::SaeToeBarLeafspringAxle
                | Self::ToeBarDeDionAxle
                | Self::ToeBarPushPipeAxle
                | Self::ToeBarRigidPanhardAxle
                | Self::SolidBellcrankThreeLinkAxle
                | Self::SolidAxle
                | Self::HendricksonPrimaxx
                | Self::DoubleWishbone
                | Self::DoubleWishboneReduced
                | Self::MacPhersonStrut
                | Self::MultiLink
                | Self::SingleWishbone
        )
    }

    /// `IsIndependent` of the fixed templates. A generic suspension reads it
    /// from its file: see [Axle::is_independent].
    pub fn is_independent(self) -> bool {
        matches!(
            self,
            Self::DoubleWishbone
                | Self::DoubleWishboneReduced
                | Self::MacPhersonStrut
                | Self::MultiLink
                | Self::ThreeLinkIrs
                | Self::SemiTrailingArm
                | Self::SingleWishbone
        )
    }
}

/// The state of one translational spring-damper (`ChLinkTSDA::GetForce`,
/// `GetLength`, `GetVelocity` and `GetDeformation`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TsdaQuery {
    /// Positive in compression, as `ChLinkTSDA::GetForce`.
    pub force: f64,
    pub length: f64,
    /// Rate of change of the length, positive in extension.
    pub velocity: f64,
    /// Length minus rest length.
    pub deformation: f64,
}

/// One entry of `ChSuspension::ReportSuspensionForce` (`ForceTSDA`).
#[derive(Clone, Debug, PartialEq)]
pub struct ForceTsda {
    pub name: String,
    pub force: f64,
    pub length: f64,
    pub velocity: f64,
}

/// One entry of `ReportSuspensionTorque`.
#[derive(Clone, Debug, PartialEq)]
pub struct ForceRsda {
    pub name: String,
    /// Torque on the second body about the axis, in N·m.
    pub torque: f64,
    /// Angle from the assembled pose in rad and its rate in rad/s.
    pub angle: f64,
    pub velocity: f64,
}

/// The `ChPart` inertia properties of a suspension.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartInertia {
    /// `GetMass`: the sum of the masses of the bodies of the template.
    pub mass: f64,
    /// `GetCOMFrame` position in the subsystem frame (its rotation is the identity).
    pub com: Vec3,
    /// `GetInertia`: the centroidal tensor in the axes of the subsystem frame.
    pub inertia: Tensor,
    /// `GetTransform`: the subsystem frame in the world.
    pub transform: Frame,
}

/// The state of a spring-damper of `world`, or None for an unknown ID.
pub fn tsda_query(world: &System, id: usize) -> Option<TsdaQuery> {
    let state = world.spring_state(id)?;
    let rest = world.spring(id)?.rest_length;
    Some(TsdaQuery {
        force: state.force,
        length: state.length,
        velocity: state.velocity,
        deformation: state.length - rest,
    })
}

const SIDES: [&str; 2] = ["left", "right"];

impl Axle {
    /// `ChSuspension::GetTemplateName` as a [Template].
    pub fn template(&self) -> Template {
        use crate::axle::AxleGuidance;
        match self {
            Self::Rigid(a) if a.tube.is_some() => Template::RigidPinnedAxle,
            Self::Rigid(_) => Template::RigidSuspension,
            Self::Leaf(a) if a.steering.is_some() => Template::ToeBarLeafspringAxle,
            Self::Leaf(_) => Template::LeafspringAxle,
            Self::Sae(a) if a.base.steering.is_some() => Template::SaeToeBarLeafspringAxle,
            Self::Sae(_) => Template::SaeLeafspringAxle,
            Self::Guided(a) => {
                let steered = a.base.steering.is_some();
                match a.guidance {
                    AxleGuidance::DeDion(_) if steered => Template::ToeBarDeDionAxle,
                    AxleGuidance::DeDion(_) => Template::DeDionAxle,
                    AxleGuidance::Panhard(p) => match (p.bar.is_some(), steered) {
                        (true, true) => Template::ToeBarRigidPanhardAxle,
                        (true, false) => Template::RigidPanhardAxle,
                        (false, true) => Template::ToeBarPushPipeAxle,
                        (false, false) => Template::PushPipeAxle,
                    },
                }
            }
            Self::Truck(a) if a.steering.is_some() => Template::SolidBellcrankThreeLinkAxle,
            Self::Truck(_) => Template::SolidThreeLinkAxle,
            Self::Solid(_) => Template::SolidAxle,
            Self::Generic(a) => a.template,
            Self::Double(_) => Template::DoubleWishbone,
            Self::Reduced(_) => Template::DoubleWishboneReduced,
            Self::Strut(_) => Template::MacPhersonStrut,
            Self::Multi(_) => Template::MultiLink,
            Self::Three(_) => Template::ThreeLinkIrs,
            Self::Semi(_) => Template::SemiTrailingArm,
            Self::Single(_) => Template::SingleWishbone,
        }
    }

    /// `ChSuspension::GetTrack`: the distance of the spindle centers in the
    /// data file, in metres.
    pub fn track(&self) -> f64 {
        match self {
            Self::Rigid(a) => a.track,
            Self::Leaf(a) => a.track,
            Self::Generic(a) => a.track,
            Self::Guided(a) => a.base.track,
            Self::Sae(a) => a.base.track,
            Self::Reduced(a) => a.track,
            Self::Double(a) => a.track,
            Self::Strut(a) => a.track,
            Self::Solid(a) => a.track,
            Self::Truck(a) => a.track,
            Self::Single(a) => a.track,
            Self::Multi(a) => a.track,
            Self::Three(a) => a.track,
            Self::Semi(a) => a.track,
        }
    }

    /// `ChSuspension::IsSteerable`.
    pub fn is_steerable(&self) -> bool {
        match self {
            Self::Generic(a) => a.steerable,
            _ => self.template().is_steerable(),
        }
    }

    /// `ChSuspension::IsIndependent`.
    pub fn is_independent(&self) -> bool {
        match self {
            Self::Generic(a) => a.independent,
            _ => self.template().is_independent(),
        }
    }

    /// The named spring-dampers of one side (0 left, 1 right) in the order of
    /// `ReportSuspensionForce`, with their IDs for [System::spring_state].
    /// None for a side other than 0 or 1, but 2 for the unmirrored elements of
    /// a generic suspension, which the C++ reports on neither side.
    pub fn named_tsdas(&self, side: usize) -> Option<Vec<(String, usize)>> {
        if !(matches!(self, Self::Generic(_)) && side == 2) {
            SIDES.get(side)?;
        }
        let pair = |spring: [usize; 2], shock: [usize; 2]| {
            vec![
                ("Spring".to_string(), spring[side]),
                ("Shock".to_string(), shock[side]),
            ]
        };
        Some(match self {
            Self::Rigid(_) => Vec::new(),
            Self::Leaf(a) => pair(a.springs, a.shocks),
            Self::Sae(a) => pair(a.base.springs, a.base.shocks),
            Self::Guided(a) => pair(a.base.springs, a.base.shocks),
            Self::Truck(a) => pair(a.springs, a.shocks),
            Self::Solid(a) => pair(a.springs, a.shocks),
            Self::Double(a) => pair(a.springs, a.shocks),
            Self::Strut(a) => pair(a.springs, a.shocks),
            Self::Multi(a) => pair(a.springs, a.shocks),
            Self::Three(a) => pair(a.springs, a.shocks),
            Self::Semi(a) => pair(a.springs, a.shocks),
            Self::Reduced(a) => vec![("Shock".to_string(), a.shocks[side])],
            Self::Single(a) => vec![("Shock".to_string(), a.shocks[side])],
            Self::Generic(a) => a
                .spring_names
                .iter()
                .zip(&a.springs)
                .filter(|((_, s), _)| *s == side)
                .map(|((name, _), &id)| (name.clone(), id))
                .collect(),
        })
    }

    fn named(&self, side: usize, name: &str) -> Option<usize> {
        if matches!(self, Self::Generic(_)) {
            return None;
        }
        self.named_tsdas(side)?
            .into_iter()
            .find(|(n, _)| n == name)
            .map(|(_, id)| id)
    }

    /// `GetSpring`: the spring ID of one side, None for a template without one.
    pub fn spring(&self, side: usize) -> Option<usize> {
        self.named(side, "Spring")
    }

    /// `GetShock`: the shock ID of one side, None for a template without one.
    pub fn shock(&self, side: usize) -> Option<usize> {
        self.named(side, "Shock")
    }

    /// `GetSpringForce`, `GetSpringLength` and `GetSpringDeformation` of one side.
    pub fn spring_query(&self, world: &System, side: usize) -> Option<TsdaQuery> {
        tsda_query(world, self.spring(side)?)
    }

    /// `GetShockForce`, `GetShockLength` and `GetShockVelocity` of one side.
    pub fn shock_query(&self, world: &System, side: usize) -> Option<TsdaQuery> {
        tsda_query(world, self.shock(side)?)
    }

    /// `ReportSuspensionForce` of one side.
    pub fn report_suspension_force(&self, world: &System, side: usize) -> Option<Vec<ForceTsda>> {
        self.named_tsdas(side)?
            .into_iter()
            .map(|(name, id)| {
                let s = world.spring_state(id)?;
                Some(ForceTsda {
                    name,
                    force: s.force,
                    length: s.length,
                    velocity: s.velocity,
                })
            })
            .collect()
    }

    /// The named rotational springs of one side (0 left, 1 right, 2 unmirrored) with their IDs for
    /// [System::torsion]. Only a generic suspension names them. None for another side.
    pub fn named_rsdas(&self, side: usize) -> Option<Vec<(String, usize)>> {
        (side < 3).then_some(())?;
        let Self::Generic(a) = self else {
            return Some(Vec::new());
        };
        let own = a.torsion_names.iter().zip(&a.torsions);
        Some(
            own.filter(|((_, s), _)| *s == side)
                .map(|((n, _), &id)| (n.clone(), id))
                .collect(),
        )
    }

    /// `ReportSuspensionTorque` of one side: empty but for a generic suspension with rotational springs. Side 2 gives
    /// the unmirrored springs, which the C++ reports on neither side.
    pub fn report_suspension_torque(&self, world: &System, side: usize) -> Option<Vec<ForceRsda>> {
        self.named_rsdas(side)?
            .into_iter()
            .map(|(name, id)| {
                let [torque, angle, velocity] = world.torsion(id)?.state(world.bodies())?;
                Some(ForceRsda {
                    name,
                    torque,
                    angle,
                    velocity,
                })
            })
            .collect()
    }

    /// The bodies whose masses and inertia `InitializeInertiaProperties` and
    /// `UpdateInertiaProperties` sum, spindles first.
    pub fn part_bodies(&self) -> Vec<usize> {
        let mut out = self.spindles().to_vec();
        let toe = |out: &mut Vec<usize>, bar: &Option<crate::axle::ToeBar>| {
            if let Some(t) = bar {
                out.extend(t.knuckles);
                out.extend([t.tierod, t.draglink]);
            }
        };
        match self {
            Self::Rigid(a) => out.extend(a.tube),
            Self::Leaf(a) => {
                out.push(a.tube);
                toe(&mut out, &a.steering);
            }
            Self::Sae(a) => {
                out.push(a.base.tube);
                toe(&mut out, &a.base.steering);
                for s in &a.sides {
                    out.push(s.shackle);
                    out.extend(s.leaves);
                    out.extend(s.clamps);
                }
            }
            Self::Guided(a) => {
                use crate::axle::AxleGuidance;
                out.push(a.base.tube);
                toe(&mut out, &a.base.steering);
                match a.guidance {
                    AxleGuidance::DeDion(d) => {
                        out.push(d.center);
                        out.extend(d.sides);
                    }
                    AxleGuidance::Panhard(p) => {
                        out.push(p.rod);
                        if let Some(bar) = p.bar {
                            out.extend(bar.arms);
                        }
                    }
                }
            }
            Self::Truck(a) => {
                out.extend([a.tube, a.triangle]);
                out.extend(a.links);
                if let Some(s) = a.steering {
                    out.extend(s.knuckles);
                    out.extend(s.tierods);
                    out.extend([s.bell_crank, s.draglink]);
                }
            }
            Self::Solid(a) => {
                out.extend([a.tube, a.trackbar, a.tierod, a.draglink, a.bell_crank]);
                out.extend(a.knuckles);
                out.extend(a.upper);
                out.extend(a.lower);
            }
            Self::Generic(a) => out.extend(&a.bodies),
            Self::Double(a) => {
                out.extend(a.uprights);
                out.extend(a.upper);
                out.extend(a.lower);
                if let Some(links) = a.links {
                    out.extend(links.map(|l| l.body));
                }
            }
            Self::Reduced(a) => out.extend(a.uprights),
            Self::Strut(a) => {
                out.extend(a.uprights);
                out.extend(a.lower);
                out.extend(a.struts);
                if let Some(links) = a.links {
                    out.extend(links.map(|l| l.body));
                }
            }
            Self::Multi(a) => {
                out.extend(a.uprights);
                out.extend(a.upper);
                out.extend(a.lateral);
                out.extend(a.trailing);
                if let Some(links) = a.links {
                    out.extend(links.map(|l| l.body));
                }
            }
            Self::Three(a) => {
                out.extend(a.arms);
                out.extend(a.upper);
                out.extend(a.lower);
            }
            Self::Semi(a) => out.extend(a.arms),
            Self::Single(a) => {
                out.extend(a.uprights);
                out.extend(a.arms);
                if let Some(links) = a.links {
                    out.extend(links.map(|l| l.body));
                }
            }
        }
        out
    }

    /// `ChPart::GetMass` after `InitializeInertiaProperties`: the sum of the
    /// masses of [Axle::part_bodies], or None when one is not in `world`.
    /// See [Axle::compiled_mass] for the value of the compiled C++.
    pub fn mass(&self, world: &System) -> Option<f64> {
        self.part_bodies()
            .into_iter()
            .map(|id| world.body(id).map(Body::mass))
            .sum()
    }

    /// The `ChPart` inertia properties after `UpdateInertiaProperties`: the
    /// composite of [Axle::part_bodies]. The subsystem frame is the chassis
    /// reference frame moved to the suspension location, with the chassis
    /// rotation: give the chassis reference frame (`ChChassis::GetTransform`)
    /// and the location in its axes. See [Axle::compiled_inertia_properties]
    /// for the values of the compiled C++.
    pub fn inertia_properties(
        &self,
        world: &System,
        chassis: Frame,
        location: Vec3,
    ) -> Option<PartInertia> {
        let parts = self
            .part_bodies()
            .into_iter()
            .map(|id| Part::of(world, id))
            .collect::<Option<Vec<_>>>()?;
        composite(&parts, chassis, location)
    }

    /// `GetMass` as the compiled C++ computes it (compiled quirks). It differs
    /// from [Axle::mass] where `InitializeInertiaProperties` miscounts bodies:
    /// ChDeDionAxle.cpp:288 counts the Watt center link twice and each side
    /// link twice, ChToeBarDeDionAxle.cpp:428 omits the Watt links,
    /// ChRigidPanhardAxle.cpp:271 and its toe-bar version omit the Panhard
    /// rod and the anti-roll arms, as ChPushPipeAxle.cpp:234 and its toe-bar
    /// version omitted the rod before #1058,
    /// ChSolidAxle.cpp:432 omits the track bar and ChMultiLink.cpp:353 counts
    /// the upper arm in place of the lateral link.
    pub fn compiled_mass(&self, world: &System) -> Option<f64> {
        use crate::axle::AxleGuidance;
        let mass = |id: usize| world.body(id).map(Body::mass);
        let base = self.mass(world)?;
        Some(match self {
            Self::Guided(a) => match a.guidance {
                AxleGuidance::DeDion(d) if a.base.steering.is_none() => {
                    base + mass(d.center)? + mass(d.sides[0])? + mass(d.sides[1])?
                }
                AxleGuidance::DeDion(d) => {
                    base - mass(d.center)? - mass(d.sides[0])? - mass(d.sides[1])?
                }
                AxleGuidance::Panhard(p) => {
                    let arms = match p.bar {
                        Some(bar) => mass(bar.arms[0])? + mass(bar.arms[1])?,
                        None => 0.,
                    };
                    base - mass(p.rod)? - arms
                }
            },
            Self::Solid(a) => base - mass(a.trackbar)?,
            Self::Multi(a) => base + 2. * (mass(a.upper[0])? - mass(a.lateral[0])?),
            _ => base,
        })
    }

    /// The inertia properties as the compiled C++ computes them (compiled
    /// quirks). `UpdateInertiaProperties` of ChLeafspringAxle.cpp:216,
    /// ChDeDionAxle, ChPushPipeAxle (before #1058) and ChRigidPanhardAxle gives the axle tube
    /// the inertia of the axle shaft (`getAxleInertia`, in kg·m², on all three
    /// axes) in place of its own; the Panhard axles leave out the Panhard rod
    /// and the anti-roll arms, ChToeBarDeDionAxle the Watt links, and
    /// ChMultiLink.cpp gives the lateral links the mass of the upper arms.
    pub fn compiled_inertia_properties(
        &self,
        world: &System,
        axle_inertia: f64,
        chassis: Frame,
        location: Vec3,
    ) -> Option<PartInertia> {
        use crate::axle::AxleGuidance;
        if !axle_inertia.is_finite() || axle_inertia <= 0. {
            return None;
        }
        let mut drop = Vec::new();
        let mut tube = None;
        let mut lateral = None;
        match self {
            Self::Leaf(a) if a.steering.is_none() => tube = Some(a.tube),
            Self::Guided(a) => {
                if a.base.steering.is_none() {
                    tube = Some(a.base.tube);
                }
                match a.guidance {
                    AxleGuidance::DeDion(d) if a.base.steering.is_some() => {
                        drop.extend([d.center, d.sides[0], d.sides[1]]);
                    }
                    AxleGuidance::DeDion(_) => {}
                    AxleGuidance::Panhard(p) => {
                        drop.push(p.rod);
                        drop.extend(p.bar.iter().flat_map(|b| b.arms));
                    }
                }
            }
            Self::Multi(a) => lateral = Some((a.lateral, world.body(a.upper[0])?.mass())),
            _ => {}
        }
        let mut parts = Vec::new();
        for id in self.part_bodies() {
            if drop.contains(&id) {
                continue;
            }
            let mut part = Part::of(world, id)?;
            if tube == Some(id) {
                part.inertia = Vec3::new(axle_inertia, axle_inertia, axle_inertia);
            }
            if let Some((ids, mass)) = lateral {
                if ids.contains(&id) {
                    part.mass = mass;
                }
            }
            parts.push(part);
        }
        composite(&parts, chassis, location)
    }
}

/// One component of a composite: a body frame with a mass and diagonal inertia.
struct Part {
    frame: Frame,
    mass: f64,
    inertia: Vec3,
}

impl Part {
    fn of(world: &System, id: usize) -> Option<Self> {
        let b = world.body(id)?;
        Some(Self {
            frame: b.frame(),
            mass: b.mass(),
            inertia: b.inertia,
        })
    }
}

/// CompositeInertia of the parts, expressed in the subsystem frame.
fn composite(parts: &[Part], chassis: Frame, location: Vec3) -> Option<PartInertia> {
    if !location.is_finite()
        || !chassis.position.is_finite()
        || !chassis.rotation.norm().is_normal()
    {
        return None;
    }
    let components: Vec<Component> = parts
        .iter()
        .map(|p| Component {
            frame: p.frame,
            mass: p.mass,
            inertia: [
                [p.inertia.x, 0., 0.],
                [0., p.inertia.y, 0.],
                [0., 0., p.inertia.z],
            ],
            is_void: false,
        })
        .collect();
    let total = from_components(&components)?;
    let transform = chassis * Frame::new(location, Quat::IDENTITY);
    // The subsystem axes in the world are the rows of Rᵀ: I_local = Rᵀ I R.
    let axes = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| transform.rotation.rotate(v));
    let inertia = rotate_inertia(&total.inertia, &axes.map(|a| [a.x, a.y, a.z]))?;
    Some(PartInertia {
        mass: total.mass,
        com: transform.inverse_transform_point(total.com),
        inertia,
        transform,
    })
}

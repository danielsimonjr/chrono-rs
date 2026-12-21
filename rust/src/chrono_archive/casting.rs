//! Class-tag conversions in the portable archive registry.
//! A view preserves the original Rust value. It never reinterprets memory.
use std::collections::{BTreeMap, BTreeSet, VecDeque};

// CH_UPCASTING and CH_UPCASTING_SANITIZED declarations in src/chrono,
// excluding the optional multicore collision backend.
const CORE: &[(&str, &str)] = &[
    ("ChBody", "ChBodyFrame"),
    ("ChBody", "ChContactable"),
    ("ChBody", "ChLoadableUVW"),
    ("ChBody", "ChPhysicsItem"),
    ("ChBodyAuxRef", "ChBody"),
    ("ChBodyEasyBox", "ChBody"),
    ("ChBodyEasyClusterOfSpheres", "ChBody"),
    ("ChBodyEasyConvexHull", "ChBody"),
    ("ChBodyEasyConvexHullAuxRef", "ChBodyAuxRef"),
    ("ChBodyEasyCylinder", "ChBody"),
    ("ChBodyEasyEllipsoid", "ChBody"),
    ("ChBodyEasyMesh", "ChBodyAuxRef"),
    ("ChBodyEasySphere", "ChBody"),
    ("ChCollisionModelBullet", "ChCollisionModelImpl"),
    ("ChCollisionShapeArc2D", "ChCollisionShape"),
    ("ChCollisionShapeBarrel", "ChCollisionShape"),
    ("ChCollisionShapeBox", "ChCollisionShape"),
    ("ChCollisionShapeCapsule", "ChCollisionShape"),
    ("ChCollisionShapeCone", "ChCollisionShape"),
    ("ChCollisionShapeConnectedTriangle", "ChCollisionShape"),
    ("ChCollisionShapeConvexHull", "ChCollisionShape"),
    ("ChCollisionShapeCylinder", "ChCollisionShape"),
    ("ChCollisionShapeEllipsoid", "ChCollisionShape"),
    ("ChCollisionShapePath2D", "ChCollisionShape"),
    ("ChCollisionShapePoint", "ChCollisionShape"),
    ("ChCollisionShapeRoundedBox", "ChCollisionShape"),
    ("ChCollisionShapeRoundedCylinder", "ChCollisionShape"),
    ("ChCollisionShapeSegment", "ChCollisionShape"),
    ("ChCollisionShapeSegment2D", "ChCollisionShape"),
    ("ChCollisionShapeSphere", "ChCollisionShape"),
    ("ChCollisionShapeTriangle", "ChCollisionShape"),
    ("ChCollisionShapeTriangleMesh", "ChCollisionShape"),
    ("ChCollisionSystemBullet", "ChCollisionSystem"),
    (
        "ChContactMaterialCompositeNSC",
        "ChContactMaterialComposite",
    ),
    ("ChContactMaterialNSC", "ChContactMaterial"),
    ("ChIterativeSolverLS", "ChIterativeSolver"),
    ("ChIterativeSolverLS", "ChSolverLS"),
    ("ChIterativeSolverVI", "ChIterativeSolver"),
    ("ChIterativeSolverVI", "ChSolverVI"),
    ("ChMarker", "ChFrameMoving<double>"),
    ("ChMarker", "ChObj"),
    ("ChShaft", "ChLoadable"),
    ("ChShaft", "ChPhysicsItem"),
    ("ChSolverLumped", "ChSolver"),
    ("ChSolverLumpedPSOR", "ChIterativeSolverVI"),
    ("ChSolverPSOR", "ChIterativeSolverVI"),
    ("ChSolverVI", "ChSolver"),
    ("ChTimestepperEulerExplicitIIorder", "ChTimestepperExplicit"),
    ("ChTimestepperEulerExplicitIIorder", "ChTimestepperIIorder"),
    ("ChTimestepperEulerExplicitIorder", "ChTimestepperExplicit"),
    ("ChTimestepperEulerExplicitIorder", "ChTimestepperIorder"),
    ("ChTimestepperEulerImplicit", "ChTimestepperIIorder"),
    ("ChTimestepperEulerImplicit", "ChTimestepperImplicit"),
    (
        "ChTimestepperEulerImplicitLinearized",
        "ChTimestepperIIorder",
    ),
    (
        "ChTimestepperEulerImplicitLinearized",
        "ChTimestepperImplicit",
    ),
    (
        "ChTimestepperEulerImplicitProjected",
        "ChTimestepperIIorder",
    ),
    (
        "ChTimestepperEulerImplicitProjected",
        "ChTimestepperImplicit",
    ),
    ("ChTimestepperEulerSemiImplicit", "ChTimestepperExplicit"),
    ("ChTimestepperEulerSemiImplicit", "ChTimestepperIIorder"),
    ("ChTimestepperExplicit", "ChTimestepper"),
    ("ChTimestepperExplicitProjected", "ChTimestepperExplicit"),
    ("ChTimestepperExplicitProjected", "ChTimestepperIIorder"),
    ("ChTimestepperHHT", "ChTimestepperIIorder"),
    ("ChTimestepperHHT", "ChTimestepperImplicit"),
    ("ChTimestepperHeun", "ChTimestepperExplicit"),
    ("ChTimestepperHeun", "ChTimestepperIorder"),
    ("ChTimestepperImplicit", "ChTimestepper"),
    ("ChTimestepperLeapfrog", "ChTimestepperExplicit"),
    ("ChTimestepperLeapfrog", "ChTimestepperIIorder"),
    ("ChTimestepperNewmark", "ChTimestepperIIorder"),
    ("ChTimestepperNewmark", "ChTimestepperImplicit"),
    ("ChTimestepperRungeKutta", "ChTimestepperExplicit"),
    ("ChTimestepperRungeKutta", "ChTimestepperIorder"),
    ("ChTimestepperTrapezoidal", "ChTimestepperIIorder"),
    ("ChTimestepperTrapezoidal", "ChTimestepperImplicit"),
    ("ChTimestepperTrapezoidalLinearized", "ChTimestepperIIorder"),
    (
        "ChTimestepperTrapezoidalLinearized",
        "ChTimestepperImplicit",
    ),
];

/// Directed inheritance registrations for an archive reader. Instances are
/// independent. The default map uses the Chrono_core registrations. The list
/// of conversions is independent of the set of supported object constructors.
#[derive(Clone, Debug)]
pub struct CastingMap {
    bases: BTreeMap<String, BTreeSet<String>>,
    edges: usize,
}

impl Default for CastingMap {
    fn default() -> Self {
        let mut map = Self::empty();
        for &(from, to) in CORE {
            map.insert(from, to);
        }
        map
    }
}

fn valid(tag: &str) -> bool {
    (1..=128).contains(&tag.len())
        && tag
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || b"_.:<>-".contains(&c))
}

impl CastingMap {
    /// Start with no registered upcasts.
    pub fn empty() -> Self {
        Self {
            bases: BTreeMap::new(),
            edges: 0,
        }
    }

    fn insert(&mut self, from: &str, to: &str) {
        self.bases
            .entry(from.to_owned())
            .or_default()
            .insert(to.to_owned());
        self.edges += 1;
    }

    /// Register a direct base. Repeated registrations are idempotent. Invalid
    /// tags, cycles and registrations past the 4096 edge limit are rejected.
    pub fn register(&mut self, from: &str, to: &str) -> Option<()> {
        if !valid(from) || !valid(to) {
            return None;
        }
        if self.bases.get(from).is_some_and(|v| v.contains(to)) {
            return Some(());
        }
        if self.edges >= 4096 || self.path(to, from).is_some() {
            return None;
        }
        self.insert(from, to);
        Some(())
    }

    /// Direct registrations, sorted by derived tag then base tag.
    pub fn entries(&self) -> impl Iterator<Item = (&str, &str)> {
        self.bases
            .iter()
            .flat_map(|(from, targets)| targets.iter().map(move |to| (from.as_str(), to.as_str())))
    }

    /// A deterministic shortest path, including both endpoints. Equal tags
    /// need no registration. Invalid or unrelated tags have no path.
    pub fn path(&self, from: &str, to: &str) -> Option<Vec<String>> {
        if !valid(from) || !valid(to) {
            return None;
        }
        let mut prev = BTreeMap::from([(from, None)]);
        let mut queue = VecDeque::from([from]);
        while let Some(tag) = queue.pop_front() {
            if tag == to {
                let mut cursor = Some(tag);
                let mut path = Vec::new();
                while let Some(current) = cursor {
                    path.push(current.to_owned());
                    cursor = prev[current];
                }
                path.reverse();
                return Some(path);
            }
            if let Some(bases) = self.bases.get(tag) {
                for base in bases {
                    if !prev.contains_key(base.as_str()) {
                        prev.insert(base.as_str(), Some(tag));
                        queue.push_back(base.as_str());
                    }
                }
            }
        }
        None
    }

    /// Check the requested archive view and forward the original handle
    /// unchanged. A failed conversion returns ownership in the error.
    /// The caller supplies the object's tag and remains responsible for it.
    pub fn convert<T>(&self, from: &str, to: &str, handle: T) -> Result<T, T> {
        if self.path(from, to).is_some() {
            Ok(handle)
        } else {
            Err(handle)
        }
    }
}

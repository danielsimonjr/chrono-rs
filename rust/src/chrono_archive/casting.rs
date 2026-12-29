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

/// Most pointer types of one map: two for each edge.
const MAX_TYPES: usize = 8192;

/// `typeid(T*).name()` of a class of [CORE], as GCC and Clang name it.
fn core_pointer_type(tag: &str) -> String {
    let (class, arguments) = match tag.strip_suffix("<double>") {
        Some(class) => (class, "IdE"),
        None => (tag, ""),
    };
    format!("PN6chrono{}{class}{arguments}E", class.len())
}

/// Directed inheritance registrations for an archive reader. A pair of class tags is one
/// registration (`PairHash` and `EqualHash` compare both tags). Instances are
/// independent. The default map uses the Chrono_core registrations. The list
/// of conversions is independent of the set of supported object constructors.
#[derive(Clone, Debug)]
pub struct CastingMap {
    bases: BTreeMap<String, BTreeSet<String>>,
    edges: usize,
    /// `getTypeIndexMap()`: the `typeid` names of the pointer types.
    types: BTreeMap<String, String>,
}

impl Default for CastingMap {
    fn default() -> Self {
        let mut map = Self::empty();
        for &(from, to) in CORE {
            map.insert(from, to);
            for tag in [from, to] {
                map.types.insert(core_pointer_type(tag), tag.to_owned());
            }
        }
        map
    }
}

pub(super) fn valid(tag: &str) -> bool {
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
            types: BTreeMap::new(),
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

    /// `CH_UPCASTING(from, to)` and `CH_UPCASTING_SANITIZED`: register a direct base and the
    /// `typeid` names of the two pointer types. The last tag of a type counts. Refuses what
    /// [Self::register] refuses, a type name that is no tag, and a type of its own for each
    /// of more than 8192 names.
    pub fn register_types(
        &mut self,
        from: &str,
        from_type: &str,
        to: &str,
        to_type: &str,
    ) -> Option<()> {
        let fresh = |t: &str| usize::from(!self.types.contains_key(t));
        if !valid(from_type)
            || !valid(to_type)
            || self.types.len() + fresh(from_type) + fresh(to_type) > MAX_TYPES
        {
            return None;
        }
        self.register(from, to)?;
        self.types.insert(from_type.to_owned(), from.to_owned());
        self.types.insert(to_type.to_owned(), to.to_owned());
        Some(())
    }

    /// `getTypeIndexMap()`: the `typeid` names of the pointer types with their tags.
    pub fn types(&self) -> impl Iterator<Item = (&str, &str)> {
        self.types.iter().map(|(t, tag)| (t.as_str(), tag.as_str()))
    }

    /// `GetClassnameFromPtrTypeindex(typeindex)`, None where C++ returns an empty name
    /// (and then keeps it in its map, ChClassFactory.cpp:118).
    pub fn class_name(&self, pointer_type: &str) -> Option<&str> {
        self.types.get(pointer_type).map(String::as_str)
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
    /// The error is what C++ returns: the pointer unchanged, without a sign that it is not
    /// one to the requested class (ChClassFactory.cpp:126).
    pub fn convert<T>(&self, from: &str, to: &str, handle: T) -> Result<T, T> {
        if self.path(from, to).is_some() {
            Ok(handle)
        } else {
            Err(handle)
        }
    }

    /// `Convert(from, to_ti, ptr)`: [Self::convert] to the class of a pointer type.
    pub fn convert_to_type<T>(&self, from: &str, to_type: &str, handle: T) -> Result<T, T> {
        match self.class_name(to_type) {
            Some(to) => self.convert(from, to, handle),
            None => Err(handle),
        }
    }

    /// `Convert(from_ti, to, ptr)`: [Self::convert] from the class of a pointer type.
    pub fn convert_from_type<T>(&self, from_type: &str, to: &str, handle: T) -> Result<T, T> {
        match self.class_name(from_type) {
            Some(from) => self.convert(from, to, handle),
            None => Err(handle),
        }
    }

    /// `Convert(from_ti, to_ti, ptr)`: [Self::convert] between the classes of two pointer
    /// types.
    pub fn convert_types<T>(&self, from_type: &str, to_type: &str, handle: T) -> Result<T, T> {
        match self.class_name(from_type) {
            Some(from) => self.convert_to_type(from, to_type, handle),
            None => Err(handle),
        }
    }
}

//! The Chrono variable families of `FmuChronoComponentBase` and `FmuChronoUnit`:
//! `ChVector3d` (x, y, z), `ChQuaternion` (e0..e3), `ChCoordsys` and `ChFrame`
//! (pos, rot) and `ChFrameMoving` (pos, rot, pos_dt, rot_dt).

/// The kind of a family, which decides the component names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum FamilyKind {
    Vector,
    Quaternion,
    Coordsys,
    FrameMoving,
}

const VEC: [&str; 3] = ["x", "y", "z"];
const QUAT: [&str; 4] = ["e0", "e1", "e2", "e3"];

impl FamilyKind {
    /// Component names in declaration order.
    pub fn components(self, name: &str) -> Vec<String> {
        let vec = |n: &str| VEC.iter().map(|c| format!("{n}.{c}")).collect::<Vec<_>>();
        let quat = |n: &str| QUAT.iter().map(|c| format!("{n}.{c}")).collect::<Vec<_>>();
        match self {
            FamilyKind::Vector => vec(name),
            FamilyKind::Quaternion => quat(name),
            FamilyKind::Coordsys => {
                [vec(&format!("{name}.pos")), quat(&format!("{name}.rot"))].concat()
            }
            FamilyKind::FrameMoving => [
                vec(&format!("{name}.pos")),
                quat(&format!("{name}.rot")),
                vec(&format!("{name}.pos_dt")),
                quat(&format!("{name}.rot_dt")),
            ]
            .concat(),
        }
    }

    /// Number of Real components.
    pub fn size(self) -> usize {
        match self {
            FamilyKind::Vector => 3,
            FamilyKind::Quaternion => 4,
            FamilyKind::Coordsys => 7,
            FamilyKind::FrameMoving => 14,
        }
    }
}

/// Current values of a family. Quaternions are stored as e0..e3 (w, x, y, z).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Family {
    Vector([f64; 3]),
    Quaternion([f64; 4]),
    /// Position and rotation.
    Coordsys([f64; 3], [f64; 4]),
    /// Position, rotation and their time derivatives.
    FrameMoving([f64; 3], [f64; 4], [f64; 3], [f64; 4]),
}

impl Family {
    pub fn kind(&self) -> FamilyKind {
        match self {
            Family::Vector(_) => FamilyKind::Vector,
            Family::Quaternion(_) => FamilyKind::Quaternion,
            Family::Coordsys(..) => FamilyKind::Coordsys,
            Family::FrameMoving(..) => FamilyKind::FrameMoving,
        }
    }

    /// All values in component order.
    pub fn values(&self) -> Vec<f64> {
        match self {
            Family::Vector(v) => v.to_vec(),
            Family::Quaternion(q) => q.to_vec(),
            Family::Coordsys(p, q) => [&p[..], &q[..]].concat(),
            Family::FrameMoving(p, q, pd, qd) => [&p[..], &q[..], &pd[..], &qd[..]].concat(),
        }
    }

    /// Rebuild a family of `kind` from values in component order.
    pub fn from_values(kind: FamilyKind, v: &[f64]) -> Option<Self> {
        if v.len() != kind.size() {
            return None;
        }
        let a3 = |i: usize| [v[i], v[i + 1], v[i + 2]];
        let a4 = |i: usize| [v[i], v[i + 1], v[i + 2], v[i + 3]];
        Some(match kind {
            FamilyKind::Vector => Family::Vector(a3(0)),
            FamilyKind::Quaternion => Family::Quaternion(a4(0)),
            FamilyKind::Coordsys => Family::Coordsys(a3(0), a4(3)),
            FamilyKind::FrameMoving => Family::FrameMoving(a3(0), a4(3), a3(7), a4(10)),
        })
    }

    /// (name, value, unit selector, description) of each component. The unit
    /// selector is 0 for the given unit, 1 for "1" (a rotation inside a
    /// coordinate system) and 2 for the derivative unit.
    pub(super) fn members(&self, name: &str, description: &str) -> Vec<(String, f64, u8, String)> {
        let kind = self.kind();
        let names = kind.components(name);
        let values = self.values();
        let unit_and_text = |i: usize| -> (u8, String) {
            let (unit, base, comp) = match kind {
                FamilyKind::Vector => (0, description.to_owned(), VEC[i]),
                FamilyKind::Quaternion => (0, description.to_owned(), QUAT[i]),
                FamilyKind::Coordsys | FamilyKind::FrameMoving => match i {
                    0..=2 => (0, format!("{description} position"), VEC[i]),
                    3..=6 => (1, format!("{description} orientation"), QUAT[i - 3]),
                    7..=9 => (2, format!("{description} position derivative"), VEC[i - 7]),
                    _ => (
                        1,
                        format!("{description} orientation derivative"),
                        QUAT[i - 10],
                    ),
                },
            };
            (unit, format!("{base} ({comp})"))
        };
        names
            .into_iter()
            .zip(values)
            .enumerate()
            .map(|(i, (n, v))| {
                let (u, t) = unit_and_text(i);
                (n, v, u, t)
            })
            .collect()
    }
}

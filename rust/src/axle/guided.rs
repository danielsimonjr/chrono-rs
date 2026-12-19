//! Axle tubes guided by a Panhard rod or a Watt linkage. The two ends
//! share a tube, with optional steering knuckles, a tie rod and a drag link.
use super::{leaf::ToeBarModel, LeafAxle, LeafSpec};
use crate::{
    coupled::Couplings, math::Vec3, physics::System, shaft::checkpoint::Train, vehicle_json::Object,
};

mod dedion;
mod panhard;
pub use dedion::{DeDion, DeDionSpec};
pub use panhard::{Panhard, PanhardBar, PanhardSpec, PanhardSupport};

/// Lateral linkage and the primary joint controlling axle motion.
#[derive(Clone, Debug, PartialEq)]
pub enum GuidanceSpec {
    Panhard(PanhardSpec),
    DeDion(DeDionSpec),
}

#[derive(Clone, Debug, PartialEq)]
pub struct GuidedSpec {
    /// The tube, spring, damper and steering geometry. The linkage below
    /// replaces the revolute-prismatic guide used by a plain leaf spring.
    pub base: LeafSpec,
    pub guidance: GuidanceSpec,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AxleGuidance {
    Panhard(Panhard),
    DeDion(DeDion),
}

/// Retain these IDs alongside a coupled checkpoint.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuidedAxle {
    /// Common components. The guide ID refers to the main tube joint.
    pub base: LeafAxle,
    pub guidance: AxleGuidance,
}

impl GuidedSpec {
    /// Read PushPipeAxle, RigidPanhardAxle or DeDionAxle, including their
    /// steered ToeBar versions.
    pub fn from_json(text: &str) -> Option<Self> {
        Self::from_object(&Object::parse_suspension(text)?)
    }

    pub(crate) fn from_object(part: &Object) -> Option<Self> {
        let ("Suspension", template) = part.part()? else {
            return None;
        };
        let steered = template.starts_with("ToeBar");
        let guidance = match template {
            "PushPipeAxle" | "ToeBarPushPipeAxle" => {
                GuidanceSpec::Panhard(PanhardSpec::from_object(part, true)?)
            }
            "RigidPanhardAxle" | "ToeBarRigidPanhardAxle" => {
                GuidanceSpec::Panhard(PanhardSpec::from_object(part, false)?)
            }
            "DeDionAxle" | "ToeBarDeDionAxle" => {
                GuidanceSpec::DeDion(DeDionSpec::from_object(part, steered)?)
            }
            _ => return None,
        };
        Some(Self {
            base: LeafSpec::read_tube(part, steered)?,
            guidance,
        })
    }

    pub fn valid(&self) -> bool {
        self.base.valid()
            && match &self.guidance {
                GuidanceSpec::DeDion(s) => s.steered == self.base.steering.is_some() && s.valid(),
                GuidanceSpec::Panhard(s) => s.valid(),
            }
    }

    /// Attach the suspension in chassis-local coordinates. Supply left and
    /// right spindle spin in rad/s and an optional steering link body ID.
    #[allow(clippy::too_many_arguments)]
    pub fn install(
        &self,
        world: &mut System,
        train: &mut Train,
        couplings: &mut Couplings,
        chassis: usize,
        location: Vec3,
        spin: [f64; 2],
        steering: Option<usize>,
    ) -> Option<GuidedAxle> {
        if !self.valid() {
            return None;
        }
        let (base, guidance) = self.base.install_with(
            (world, train, couplings),
            chassis,
            location,
            spin,
            steering,
            match self.guidance {
                GuidanceSpec::DeDion(_) => ToeBarModel::DeDion,
                GuidanceSpec::Panhard(_) => ToeBarModel::Standard,
            },
            |mount, trial, tube| {
                Some(match &self.guidance {
                    GuidanceSpec::Panhard(s) => {
                        let (guide, links) = s.install(mount, trial, chassis, tube)?;
                        (guide, AxleGuidance::Panhard(links))
                    }
                    GuidanceSpec::DeDion(s) => {
                        let (guide, links) = s.install(mount, trial, chassis, tube)?;
                        (guide, AxleGuidance::DeDion(links))
                    }
                })
            },
        )?;
        Some(GuidedAxle { base, guidance })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_template_cannot_silently_discard_a_second_guide() {
        let uaz = include_str!("../../../data/vehicle/uaz/suspension/UAZBUS_RearPushPipeAxle.json");
        let duro = include_str!("../../../data/vehicle/duro/suspension/duro_dedion_axle.json");
        let leaf =
            include_str!("../../../data/vehicle/uaz/suspension/UAZBUS_RearLeafspringAxle.json");
        let extra = |s: &str, key: &str| s.replacen('{', &format!(r#"{{"{key}":{{}},"#), 1);
        assert!(GuidedSpec::from_json(&extra(uaz, "Watt Mechanism")).is_none());
        for key in ["Panhard Rod", "Anti Roll Bar"] {
            assert!(GuidedSpec::from_json(&extra(duro, key)).is_none());
            assert!(LeafSpec::from_json(&extra(leaf, key)).is_none());
        }
        let mut spec = GuidedSpec::from_json(duro).unwrap();
        let GuidanceSpec::DeDion(ref mut watt) = spec.guidance else {
            panic!()
        };
        watt.steered = true;
        assert!(!spec.valid());
    }
}

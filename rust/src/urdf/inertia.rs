//! URDF stores inertia about the link COM in the inertial frame.
use super::{child, number, origin, required, xml::Node, Inertial, Result, Robot};
use crate::{
    composite::MassProperties,
    math::{Frame, Vec3},
};

/// The inertial element as the text gives it.
pub(super) fn read(link: &Node) -> Result<Option<Inertial>> {
    let Some(node) = child(link, "inertial")? else {
        return Ok(None);
    };
    let mass = child(node, "mass")?.ok_or("missing inertial mass")?;
    let mass = number(required(mass, "value")?)?;
    let tensor = child(node, "inertia")?.ok_or("missing inertia tensor")?;
    let entry = |key| number(required(tensor, key)?);
    let (xx, yy, zz) = (entry("ixx")?, entry("iyy")?, entry("izz")?);
    let (xy, xz, yz) = (entry("ixy")?, entry("ixz")?, entry("iyz")?);
    let inertia = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]];
    Ok(Some(Inertial {
        mass,
        origin: origin(node)?,
        inertia,
    }))
}

pub(super) fn parse(link: &Node) -> Result<Option<Inertial>> {
    let part = read(link)?;
    part.map_or(Ok(()), Inertial::validate)?;
    Ok(part)
}

impl Inertial {
    // Recheck public fields when users edit a parsed tree.
    pub(super) fn validate(self) -> Result<()> {
        let Self {
            mass,
            origin,
            inertia,
        } = self;
        if !mass.is_finite()
            || !origin.position.is_finite()
            || !origin.rotation.is_finite()
            || (origin.rotation.norm() - 1.).abs() > 1e-10
        {
            return Err("invalid inertial frame or mass".into());
        }
        // RoboSimian represents some massless links with a zero tensor.
        if mass < 0. || (mass == 0. && inertia != [[0.; 3]; 3]) {
            return Err("invalid link mass or nonzero inertia on a massless link".into());
        }
        let properties = MassProperties {
            mass,
            com: Vec3::ZERO,
            inertia,
        };
        let (moments, _) = properties.principal().ok_or("invalid inertia tensor")?;
        if moments.x < -64. * f64::EPSILON * moments.z.abs() {
            return Err("negative principal moment of inertia".into());
        }
        Ok(())
    }
}

fn checked(frame: Frame) -> Result<Frame> {
    let norm = frame.rotation.norm();
    if !frame.position.is_finite() || !norm.is_finite() || norm < f64::MIN_POSITIVE {
        return Err("invalid inertial or link frame".into());
    }
    Ok(Frame::new(frame.position, frame.rotation))
}

impl Robot {
    /// Combined world-space COM and central inertia at one world pose per link,
    /// in link index order. Links without inertial data contribute no mass.
    pub fn mass_properties(&self, poses: &[Frame]) -> Result<MassProperties> {
        if poses.len() != self.links.len() {
            return Err("expected one pose per link".into());
        }
        let mut mass = 0.;
        let mut moment = Vec3::ZERO;
        let mut reference = None;
        let mut parts = Vec::new();
        for (link, &pose) in self.links.iter().zip(poses) {
            let mut pose = checked(pose)?;
            let Some(part) = link.inertial else { continue };
            if !part.mass.is_finite() || part.mass < 0. {
                return Err("invalid link mass".into());
            }
            if part.mass == 0. {
                continue;
            }
            // Work relative to a nearby link before applying local COM offsets.
            pose.position -= *reference.get_or_insert(pose.position);
            let frame = pose * checked(part.origin)?;
            mass += part.mass;
            moment += frame.position * part.mass;
            parts.push((part, frame));
        }
        let reference = reference.ok_or("robot has no positive mass")?;
        let center = moment / mass;
        let com = reference + center;
        if !mass.is_finite() || !com.is_finite() {
            return Err("mass or center of mass overflow".into());
        }
        let mut inertia = [[0.; 3]; 3];
        for (part, frame) in parts {
            // Rows of R are the world unit vectors expressed in local axes.
            let rows = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| frame.rotation.conjugate().rotate(v));
            let local = part.inertia.map(|[x, y, z]| Vec3::new(x, y, z));
            let d = frame.position - center;
            // (e_i × d) · (e_j × d) = |d|² δ_ij - d_i d_j
            let shift = [Vec3::X, Vec3::Y, Vec3::Z].map(|v| v.cross(d));
            for i in 0..3 {
                let [x, y, z] = local.map(|row| row.dot(rows[i]));
                let column = Vec3::new(x, y, z);
                for j in 0..=i {
                    inertia[i][j] += rows[j].dot(column) + part.mass * shift[i].dot(shift[j]);
                    inertia[j][i] = inertia[i][j];
                }
            }
        }
        if !inertia.iter().flatten().all(|v| v.is_finite()) {
            return Err("invalid combined inertia".into());
        }
        Ok(MassProperties { mass, com, inertia })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bundled_link_masses() {
        for (text, expected) in [
            (
                include_str!("../../../data/robot/robosimian/rs.urdf"),
                124.018746,
            ),
            (include_str!("../../../data/robot/r2d2/r2d2.urdf"), 57.25),
            (include_str!("../../../data/urdf/box.urdf"), 3.0),
        ] {
            let model = Robot::parse(text).unwrap();
            let result = model
                .mass_properties(&vec![Frame::IDENTITY; model.links.len()])
                .unwrap();
            assert!((result.mass - expected).abs() < 1e-10);
        }
    }

    #[test]
    fn rotated_full_tensor_and_parallel_axis() {
        let model = Robot::parse(
            r#"<robot name='model'><link name="a"><inertial><mass value="2"/>
            <origin xyz="1 0 0" rpy="0 0 1.5707963267948966"/>
            <inertia ixx="4" iyy="5" izz="6" ixy=".1" ixz=".2" iyz=".3"/>
            </inertial></link><link name="b"><inertial><mass value="2"/>
            <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
            </inertial></link>
            <joint name='ab' type='fixed'><parent link='a'/><child link='b'/></joint></robot>"#,
        )
        .unwrap();
        let mut poses = [Frame::IDENTITY; 2];
        poses[0].position = Vec3::Y;
        poses[1].position = Vec3::new(-1., -1., 0.);
        let result = model.mass_properties(&poses).unwrap();
        assert_eq!(result.com, Vec3::ZERO);
        let expected = [[10., -4.1, -0.3], [-4.1, 9., 0.2], [-0.3, 0.2, 15.]];
        for (actual, target) in result
            .inertia
            .iter()
            .flatten()
            .zip(expected.iter().flatten())
        {
            assert!((actual - target).abs() < 1e-12);
        }
        assert!(model.mass_properties(&poses[..1]).is_err());
        poses[0].position.x = f64::NAN;
        assert!(model.mass_properties(&poses).is_err());
    }

    #[test]
    fn invalid_inertials_and_massless_assembly() {
        let text = r#"<robot name='model'><link name="a"><inertial><mass value="1"/>
            <inertia ixx="1" iyy="1" izz="1" ixy="0" ixz="0" iyz="0"/>
            </inertial></link></robot>"#;
        for invalid in [
            text.replace("value=\"1\"", "value=\"-1\""),
            text.replace("ixy=\"0\"", "ixy=\"2\""),
            text.replace("izz=\"1\"", ""),
        ] {
            assert!(Robot::parse(&invalid).is_err());
        }
        let model = Robot::parse("<robot name='model'><link name='empty'/></robot>").unwrap();
        assert!(model.mass_properties(&[Frame::IDENTITY]).is_err());
    }
}

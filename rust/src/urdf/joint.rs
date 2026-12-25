//! Joint records for the fixed and single-axis types in ChParserURDF.
//! Axes are expressed in the joint frame. Kinematics applies the origin pose.

use super::{child, number, origin, required, vector, xml::Node, Joint, Kind, Result};
use crate::math::Vec3;
use std::collections::BTreeMap;

fn attribute(node: Option<&Node>, key: &str) -> Result<Option<f64>> {
    node.and_then(|n| n.attr(key)).map(number).transpose()
}

fn nonnegative(node: Option<&Node>, key: &str) -> Result<Option<f64>> {
    let value = attribute(node, key)?;
    if value.is_some_and(|v| v < 0.) {
        return Err(format!("negative joint {key}"));
    }
    Ok(value)
}

pub(super) fn parse(node: &Node, links: &BTreeMap<String, usize>) -> Result<Joint> {
    let name = required(node, "name")?;
    let kind = match required(node, "type")? {
        "fixed" => Kind::Fixed,
        "continuous" => Kind::Continuous,
        "revolute" => Kind::Revolute,
        "prismatic" => Kind::Prismatic,
        other => return Err(format!("unsupported joint type {other}")),
    };
    if child(node, "mimic")?.is_some() {
        return Err("mimic joints are unsupported".into());
    }
    let link = |key: &str| -> Result<usize> {
        let entry = child(node, key)?.ok_or_else(|| format!("missing {key}"))?;
        let label = required(entry, "link")?;
        links
            .get(label)
            .copied()
            .ok_or_else(|| format!("unknown {key} link {label}"))
    };
    let parent = link("parent")?;
    let child_id = link("child")?;
    if parent == child_id {
        return Err("joint connects a link to itself".into());
    }

    let axis = match child(node, "axis")? {
        None => Vec3::X,
        // A fixed joint has no axis, whatever its element says.
        Some(_) if kind == Kind::Fixed => Vec3::X,
        Some(axis) => {
            let direction = vector(required(axis, "xyz")?)?;
            if direction.norm() < f64::MIN_POSITIVE {
                return Err("invalid joint axis".into());
            }
            direction.normalized()
        }
    };

    let limit = child(node, "limit")?;
    let lower = attribute(limit, "lower")?;
    let upper = attribute(limit, "upper")?;
    let limits = match (lower, upper) {
        (Some(lo), Some(hi)) if lo > hi => return Err("reversed joint limits".into()),
        (Some(lo), Some(hi)) if matches!(kind, Kind::Prismatic | Kind::Revolute) => Some((lo, hi)),
        _ if matches!(kind, Kind::Prismatic | Kind::Revolute) => {
            return Err("joint requires lower and upper limits".into())
        }
        // Some models retain limit tags when locking a previously movable joint.
        _ => None,
    };
    let dynamics = child(node, "dynamics")?;
    let damping = nonnegative(dynamics, "damping")?;
    let friction = nonnegative(dynamics, "friction")?;
    if dynamics.is_some() && damping.is_none() && friction.is_none() {
        return Err("empty joint dynamics".into());
    }
    Ok(Joint {
        name: name.to_owned(),
        kind,
        parent,
        child: child_id,
        origin: origin(node)?,
        axis,
        limits,
        effort: nonnegative(limit, "effort")?,
        velocity: nonnegative(limit, "velocity")?,
        damping: damping.unwrap_or_default(),
        friction: friction.unwrap_or_default(),
    })
}

#[cfg(test)]
mod tests {
    use super::super::xml;
    use super::*;

    fn parse_joint(kind: &str, records: &str) -> Result<Joint> {
        let xml = format!(
            r#"<joint name="joint1" type="{kind}">
           <parent link="base"/><child link="arm"/>{records}
        </joint>"#
        );
        let links = BTreeMap::from([("arm".to_owned(), 0), ("base".to_owned(), 1)]);
        parse(&xml::parse(&xml)?, &links)
    }

    #[test]
    fn prismatic_defaults_to_joint_local_x() {
        let joint = parse_joint(
            "prismatic",
            r#"
            <origin xyz="0.19 0 0.2" rpy="0 0 1.5707963267948966"/>
            <limit effort="1000" lower="-0.38" upper="0" velocity="0.5"/>"#,
        )
        .unwrap();
        assert_eq!(joint.kind, Kind::Prismatic);
        assert_eq!((joint.parent, joint.child), (1, 0));
        assert_eq!(joint.axis, Vec3::X);
        assert_eq!(joint.origin.position, Vec3::new(0.19, 0., 0.2));
        assert!((joint.origin.rotation.rotate(joint.axis) - Vec3::Y).norm() < 1e-12);
        assert_eq!(joint.limits, Some((-0.38, 0.)));
        assert_eq!(joint.effort, Some(1000.));
        assert_eq!(joint.velocity, Some(0.5));
        assert_eq!((joint.friction, joint.damping), (0., 0.));
    }

    #[test]
    fn normalizes_signed_axes_and_parses_dynamics() {
        let joint = parse_joint(
            "revolute",
            r#"
            <axis xyz="0 -2 0"/>
            <limit lower="-2e19" upper="2e19"/>
            <dynamics damping="1.0" friction="10.0"/>"#,
        )
        .unwrap();
        assert_eq!(joint.axis, -Vec3::Y);
        assert_eq!(joint.limits, Some((-2e19, 2e19)));
        assert_eq!((joint.damping, joint.friction), (1., 10.));
        let wheel = parse_joint("continuous", r#"<axis rpy="0 0 0" xyz="0 1 0"/>"#).unwrap();
        assert_eq!(wheel.axis, Vec3::Y);
        assert!(wheel.limits.is_none());
        let fixed = parse_joint(
            "fixed",
            r#"<limit lower="-3.4" upper="3.4" effort="1000"/>"#,
        )
        .unwrap();
        assert_eq!(fixed.kind, Kind::Fixed);
        // Exporters write a zero axis for a fixed joint; urdfdom does not read it.
        assert!(parse_joint("fixed", r#"<axis xyz="0 0 0"/>"#).is_ok());
        assert!(fixed.limits.is_none());
    }

    #[test]
    fn rejects_bad_records() {
        for (kind, extra) in [
            ("floating", ""),
            ("revolute", ""),
            ("prismatic", r#"<limit lower="-1"/>"#),
            ("revolute", r#"<limit lower="3" upper="-1"/>"#),
            ("continuous", r#"<axis xyz="0 0 0"/>"#),
            ("continuous", r#"<axis xyz="NaN 1 0"/>"#),
            ("continuous", r#"<limit effort="-1"/>"#),
            ("continuous", r#"<limit velocity="inf"/>"#),
            ("continuous", r#"<dynamics damping="-1"/>"#),
            ("continuous", r#"<dynamics/>"#),
            ("fixed", r#"<mimic joint="other"/>"#),
            ("fixed", r#"<parent link="base"/>"#),
        ] {
            assert!(parse_joint(kind, extra).is_err(), "{kind} {extra}");
        }
    }

    #[test]
    fn rejects_unknown_missing_and_self_links() {
        let links = BTreeMap::from([("base".to_owned(), 0)]);
        for child in ["", r#"<child link="unknown"/>"#, r#"<child link="base"/>"#] {
            let source =
                format!(r#"<joint name="j" type="fixed"><parent link="base"/>{child}</joint>"#);
            assert!(parse(&xml::parse(&source).unwrap(), &links).is_err());
        }
    }
}

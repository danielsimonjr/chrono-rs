//! ChLinkLock subclasses read their frames through ChMarker pointers.
//! The revolute locks translation and tilt. The prismatic exchanges
//! the Z translation row for a Z rotation row. Spherical joints
//! constrain only the separation of the two marker origins.
use super::{fields, marker::Marker, Formulation, Functions, Link, Object};
use std::collections::BTreeMap;

fn standard_mask(mask: &Object, kind: &str) -> Option<()> {
    let constraints = mask.objects("constraints")?;
    // ChLinkMaskLF stores XYZ, then scalar-first quaternion components.
    let modes = match kind {
        "ChLinkLockPrismatic" => ["LOCK", "LOCK", "FREE", "FREE", "LOCK", "LOCK", "LOCK"],
        "ChLinkLockRevolute" => ["LOCK", "LOCK", "LOCK", "FREE", "LOCK", "LOCK", "FREE"],
        "ChLinkLockSpherical" => ["LOCK", "LOCK", "LOCK", "FREE", "FREE", "FREE", "FREE"],
        _ => return None,
    };
    if !fields(mask, &["constraints"]) || constraints.len() != modes.len() {
        return None;
    }
    for (row, mode) in constraints.iter().zip(modes) {
        if !fields(
            row,
            &[
                "_type",
                "_object_ID",
                "cfm_i",
                "valid",
                "disabled",
                "redundant",
                "broken",
                "mode",
            ],
        ) || row.string("_type")? != "ChConstraintTwoBodies"
            || row.id("_object_ID")? == 0
            || row.string("mode")? != mode
            || row.number("cfm_i")? != 0.
            || !row.boolean("valid")?
            || row.boolean("disabled")?
            || row.boolean("redundant")?
            || row.boolean("broken")?
        {
            return None;
        }
    }
    Some(())
}

pub(super) fn read(
    link: &Object,
    indices: &BTreeMap<u32, usize>,
    markers: &[Marker],
    functions: &Functions,
    time: f64,
) -> Option<Link> {
    let kind = link.string("_type")?;
    let slider = kind == "ChLinkLockPrismatic";
    let spherical = kind == "ChLinkLockSpherical";
    let tag = if spherical {
        "SPHERICAL"
    } else if slider {
        "PRISMATIC"
    } else {
        "REVOLUTE"
    };
    if !fields(
        link,
        &[
            "_type",
            "_object_ID",
            "m_name",
            "m_tag",
            "ChTime",
            "visual_model",
            "cameras",
            "disabled",
            "valid",
            "broken",
            "m_body1",
            "m_body2",
            "marker1",
            "marker2",
            "mask",
            "link_type",
            "d_restlength",
            "force_D_ptr",
        ],
    ) || link.boolean("disabled")?
        || !link.boolean("valid")?
        || link.boolean("broken")?
        || link.string("link_type")? != tag
        || link.number("d_restlength")? != 0.
        || link.object("force_D_ptr")?.id("_reference_ID")? != 0
    {
        return None;
    }
    standard_mask(link.object("mask")?, kind)?;
    let endpoint = |key: &str, owner: &str| {
        let id = link.object(key)?.id("_reference_ID")?;
        let m = markers.iter().find(|m| m.id == id)?;
        let body = *indices.get(&link.object(owner)?.id("_reference_ID")?)?;
        (m.body == body && m.fixed_to_body(functions)).then_some(m)
    };
    let a = endpoint("marker1", "m_body1")?;
    let b = endpoint("marker2", "m_body2")?;
    let local = [a.local.frame, b.local.frame];
    let relative = b.world.frame.rotation.conjugate() * a.world.frame.rotation;
    if a.body == b.body
        || (!spherical && crate::math::hypot(relative.x, relative.y) > 1e-12)
        || (slider && relative.z.abs() > 1e-12)
        || ((time == 0. || (!slider && !Link::displaced(&local)))
            && (a.world.frame.position - b.world.frame.position).norm() > 1e-12)
    {
        return None;
    }
    Some(Link {
        formulation: if spherical {
            Formulation::Spherical([a.id, b.id])
        } else if slider {
            Formulation::Prismatic([a.id, b.id])
        } else {
            Formulation::Lock([a.id, b.id])
        },
        local,
        id: link.id("_object_ID")?,
        first: a.body,
        second: b.body,
        function: None,
        frame: a.world.frame,
        angle: None,
        torque_drive: false,
        spindle: Default::default(),
    })
}

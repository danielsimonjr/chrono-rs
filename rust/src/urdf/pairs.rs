//! Topological candidate selection for self-collision queries.
use super::{Kind, Result, Robot, Shape};

impl Robot {
    /// Candidate self-collision link pairs in lexicographic declaration order.
    /// Each link must have at least one collider and all of its colliders must
    /// be spheres, boxes or cylinders. At most 707 links may qualify.
    ///
    /// Links separated by fewer than two moving joints are omitted. This
    /// excludes rigid attachments and immediate neighbors while retaining
    /// siblings. The result is independent of pose and geometric overlap.
    pub fn self_pairs(&self) -> Result<Vec<(usize, usize)>> {
        let incoming = self.incoming_joints()?;
        let mut eligible = Vec::new();
        for (id, link) in self.links.iter().enumerate() {
            if !link.collisions.is_empty()
                && link.collisions.iter().all(|collider| {
                    matches!(
                        collider.shape,
                        Shape::Sphere { .. } | Shape::Box { .. } | Shape::Cylinder { .. }
                    )
                })
            {
                eligible.push(id);
                if eligible.len() > 707 {
                    return Err("self-collision requires at most 707 eligible links".into());
                }
            }
        }

        // Each rigid cluster is represented by its highest link. Include
        // links with no usable geometry when collapsing the kinematic tree.
        let mut cluster: Vec<_> = (0..self.links.len()).collect();
        for &id in &self.order {
            let joint = &self.joints[id];
            if joint.kind == Kind::Fixed {
                cluster[joint.child] = cluster[joint.parent];
            }
        }
        let parent = |root: usize| incoming[root].map(|id| cluster[self.joints[id].parent]);
        let mut pairs = Vec::new();
        for (i, &a) in eligible.iter().enumerate() {
            let ca = cluster[a];
            for &b in &eligible[i + 1..] {
                let cb = cluster[b];
                if ca != cb && parent(ca) != Some(cb) && parent(cb) != Some(ca) {
                    pairs.push((a, b));
                }
            }
        }
        Ok(pairs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::fmt::Write;

    fn tree() -> Robot {
        Robot::parse(r#"<robot name="tree">
            <link name="tip"><collision><geometry><sphere radius="1"/></geometry></collision></link>
            <link name="base"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
            <link name="mount"/>
            <link name="arm"><collision><geometry><cylinder radius="1" length="1"/></geometry></collision></link>
            <link name="sibling"><collision><geometry><sphere radius="1"/></geometry></collision></link>
            <link name="wrist"><collision><geometry><sphere radius="1"/></geometry></collision></link>
            <joint name="end" type="continuous"><parent link="wrist"/><child link="tip"/></joint>
            <joint name="fixture" type="fixed"><parent link="arm"/><child link="wrist"/></joint>
            <joint name="spin" type="continuous"><parent link="mount"/><child link="arm"/></joint>
            <joint name="slide" type="prismatic"><parent link="base"/><child link="sibling"/>
                <limit lower="0" upper="1"/></joint>
            <joint name="adapter" type="fixed"><parent link="base"/><child link="mount"/></joint>
        </robot>"#).unwrap()
    }

    #[test]
    fn fixed_clusters_and_neighbors_are_excluded_but_siblings_remain() {
        let robot = tree();
        assert_eq!(
            robot.self_pairs().unwrap(),
            [(0, 1), (0, 4), (3, 4), (4, 5)]
        );
    }

    #[test]
    fn mixed_geometry_excludes_whole_link_without_changing_topology() {
        let mut robot = tree();
        let mut other = robot.links[0].collisions[0].clone();
        other.shape = Shape::Unsupported;
        robot.links[3].collisions.push(other.clone());
        other.shape = Shape::Mesh {
            filename: "a.obj".into(),
            scale: crate::math::Vec3::new(1., 1., 1.),
            vertices: Vec::new(),
        };
        robot.links[4].collisions.push(other);
        assert_eq!(robot.self_pairs().unwrap(), [(0, 1)]);
    }

    #[test]
    fn edited_topology_is_revalidated() {
        let mut robot = tree();
        robot.joints[0].parent = usize::MAX;
        assert!(robot.self_pairs().is_err());
    }

    #[test]
    fn cap_counts_eligible_links_before_enumeration() {
        let mut xml = String::from(r#"<robot name="many"><link name="base"/>"#);
        for id in 0..708 {
            write!(xml, r#"<link name="l{id}"><collision><geometry><sphere radius="1"/></geometry></collision></link>
            <joint name="j{id}" type="fixed"><parent link="base"/><child link="l{id}"/></joint>"#).unwrap();
        }
        xml.push_str("</robot>");
        let mut robot = Robot::parse(&xml).unwrap();
        assert!(robot.self_pairs().is_err());
        robot.links[1].collisions.clear();
        assert!(robot.self_pairs().unwrap().is_empty());
    }
}

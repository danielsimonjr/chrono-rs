//! One parsed tree per Wasm instance. Names use a separate UTF-8 buffer
//! so arbitrary link names require no JS or JSON escaping.
mod assets;
mod dynamics;
mod parser;
use super::geometry::{DATA, INPUT};
use crate::{
    math::{Frame, Quat, Vec3},
    urdf::{Kind, Robot, Shape},
};
use std::cell::RefCell;

thread_local! {
    static ROBOT: RefCell<Option<Robot>>=const{RefCell::new(None)};
    static COORDS:RefCell<Vec<f64>>=const{RefCell::new(Vec::new())};
}

fn error(msg: String) -> i32 {
    let size = msg.len();
    INPUT.with(|slot| slot.replace(msg.into_bytes()));
    -(size as i32)
}

fn pose(out: &mut Vec<f64>, frame: Frame) {
    let (p, q) = (frame.position, frame.rotation);
    out.extend([p.x, p.y, p.z, q.w, q.x, q.y, q.z]);
}

#[no_mangle]
pub extern "C" fn urdf_text() -> *const u8 {
    INPUT.with_borrow(|bytes| bytes.as_ptr())
}

#[no_mangle]
pub extern "C" fn urdf_parse() -> i32 {
    let result = INPUT.with_borrow(|bytes| {
        let text = std::str::from_utf8(bytes).map_err(|_| "invalid UTF-8")?;
        Robot::parse(text)
    });
    let robot = match result {
        Ok(r) => r,
        Err(e) => return error(e),
    };
    let mut names = robot.name.as_bytes().to_vec();
    for name in robot
        .links
        .iter()
        .map(|l| &l.name)
        .chain(robot.joints.iter().map(|j| &j.name))
    {
        names.push(0);
        names.extend(name.as_bytes());
    }
    let len = DATA.with_borrow_mut(|out| {
        out.clear();
        out.extend([
            names.len() as f64,
            robot.links.len() as f64,
            robot.root as f64,
        ]);
        for l in &robot.links {
            out.push(l.inertial.map_or(0., |i| i.mass));
        }
        for j in &robot.joints {
            let code = match j.kind {
                Kind::Fixed => 0.,
                Kind::Continuous => 1.,
                Kind::Revolute => 2.,
                Kind::Prismatic => 3.,
            };
            let (lo, hi) = j.limits.unwrap_or((0., 0.));
            out.extend([
                code,
                j.parent as f64,
                j.child as f64,
                j.axis.x,
                j.axis.y,
                j.axis.z,
                lo,
                hi,
                j.effort.unwrap_or(-1.),
                j.velocity.unwrap_or(-1.),
                j.damping,
                j.friction,
            ]);
            pose(out, j.origin);
        }
        // Append link-indexed collider records after the joint metadata.
        for (index, link) in robot.links.iter().enumerate() {
            for collider in &link.collisions {
                out.push(index as f64);
                pose(out, collider.origin);
                out.extend(match &collider.shape {
                    Shape::Unsupported => [0.; 4],
                    Shape::Sphere { radius } => [1., *radius, 0., 0.],
                    Shape::Box { size } => [2., size.x, size.y, size.z],
                    Shape::Cylinder { radius, length } => [3., *radius, *length, 0.],
                    Shape::Mesh {
                        filename, scale, ..
                    } => {
                        names.push(0);
                        names.extend(filename.as_bytes());
                        [4., scale.x, scale.y, scale.z]
                    }
                });
            }
        }
        out[0] = names.len() as f64;
        out.len() as i32
    });
    INPUT.with(|slot| slot.replace(names));
    COORDS.with_borrow_mut(|v| v.resize(7 + robot.joints.len(), 0.));
    ROBOT.with(|slot| slot.replace(Some(robot)));
    len
}

#[no_mangle]
pub extern "C" fn urdf_coords() -> *mut f64 {
    COORDS.with_borrow_mut(|v| v.as_mut_ptr())
}

// Pass the coordinates again on each query so an older JS pose can be
// differentiated after evaluating a different configuration.
#[no_mangle]
pub extern "C" fn urdf_evaluate(link: i32, x: f64, y: f64, z: f64) -> i32 {
    ROBOT
        .with_borrow(|slot| -> Result<i32, String> {
            let model = slot.as_ref().ok_or("missing robot")?;
            let poses = COORDS.with_borrow(|v| {
                let root = Frame {
                    position: Vec3::new(v[0], v[1], v[2]),
                    rotation: Quat::new(v[3], v[4], v[5], v[6]),
                };
                model.forward(root, &v[7..])
            })?;
            DATA.with_borrow_mut(|out| {
                out.clear();
                if link < 0 {
                    if model
                        .links
                        .iter()
                        .any(|l| l.inertial.is_some_and(|i| i.mass > 0.))
                    {
                        let props = model.mass_properties(&poses)?;
                        out.extend([props.mass, props.com.x, props.com.y, props.com.z]);
                        out.extend(props.inertia.into_iter().flatten());
                    } else {
                        out.resize(13, 0.);
                    }
                    for p in poses {
                        pose(out, p);
                    }
                } else {
                    let cols = model.jacobian(&poses, link as usize, Vec3::new(x, y, z))?;
                    out.extend(cols.into_iter().flatten());
                }
                Ok(out.len() as i32)
            })
        })
        .unwrap_or_else(error)
}

// Candidate link pairs in declaration order, flat pairs of link indices.
fn self_pairs(meshes: bool) -> i32 {
    let pairs = ROBOT.with_borrow(|slot| {
        let model = slot.as_ref().ok_or("missing robot")?;
        if meshes {
            model.self_pairs_with_meshes()
        } else {
            model.self_pairs()
        }
    });
    match pairs {
        Ok(pairs) => DATA.with_borrow_mut(|out| {
            out.clear();
            for (a, b) in pairs {
                out.extend([a as f64, b as f64]);
            }
            out.len() as i32
        }),
        Err(msg) => error(msg),
    }
}

#[no_mangle]
pub extern "C" fn urdf_self_pairs() -> i32 {
    self_pairs(false)
}

#[no_mangle]
pub extern "C" fn urdf_self_pairs_with_meshes() -> i32 {
    self_pairs(true)
}

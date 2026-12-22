//! Standalone Bullet point, line and interval queries.
use super::geometry::DATA;
use crate::{geometry::bullet_queries::*, math::Vec3};

fn query(op: u32, input: &[f64]) -> Result<Vec<f64>, InvalidQuery> {
    let xyz = |i| Vec3::new(input[i], input[i + 1], input[i + 2]);
    match (op, input.len()) {
        (0, 6) => {
            let q = point_box(xyz(0), xyz(3))?;
            Ok(vec![
                q.point.x,
                q.point.y,
                q.point.z,
                q.mask.into(),
                u8::from(q.inside).into(),
                q.face.into(),
            ])
        }
        (1, 9) => {
            let (p, d) = project_line(xyz(0), xyz(3), xyz(6))?;
            Ok(vec![p.x, p.y, p.z, d])
        }
        (2, 13) => Ok(line_plane(xyz(0), xyz(3), xyz(6), xyz(9), input[12])?
            .into_iter()
            .collect()),
        (3, 11) => Ok(segment_box(xyz(0), xyz(3), xyz(6), input[9], input[10])?
            .into_iter()
            .flatten()
            .collect()),
        (4, 16) => Ok(segment_cylinder(
            (xyz(0), xyz(3), input[6]),
            (xyz(7), xyz(10), input[13]),
            input[14],
            input[15],
        )?
        .into_iter()
        .flatten()
        .collect()),
        _ => Err(InvalidQuery),
    }
}

#[no_mangle]
pub extern "C" fn bullet_query(op: u32) -> i32 {
    DATA.with_borrow_mut(|data| {
        let Ok(output) = query(op, data) else {
            return -1;
        };
        *data = output;
        data.len() as i32
    })
}

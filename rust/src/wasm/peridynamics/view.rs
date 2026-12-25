//! Glyphs, node attributes and bond force densities of the network.
use super::{flag, MODEL};
use crate::{
    color::Color,
    glyphs::Glyphs,
    math::Vec3,
    peridynamics::{BondVisual, Field, NodeVisual, Range, Values},
    wasm::geometry::DATA,
};

/// Most bonds of one call of [peri_bond_glyphs]: 10 values each stay below
/// 8 MB of the buffer.
const BOND_PAGE: usize = 100_000;

/// Replace the buffer by `size` values. Returns the count, or -1 when the
/// buffer cannot grow.
pub(super) fn write(size: usize, values: impl Iterator<Item = f64>) -> i32 {
    DATA.with_borrow_mut(|out| {
        if out
            .try_reserve_exact(size.saturating_sub(out.len()))
            .is_err()
        {
            return -1;
        }
        out.clear();
        out.extend(values);
        debug_assert_eq!(out.len(), size);
        out.len() as i32
    })
}

/// [NodeVisual::glyphs] of a part. The buffer holds the attached fields in
/// order, each as [field, min, max] with the fields 0 velocity,
/// 1 acceleration, 2 dilation and 3 density. `flags`: 1 draw the colliding
/// nodes, 2 the others, 4 the compiled values, 8 use the color `r`, `g`, `b`
/// in place of the default. The result is [name, min, max] per field, where
/// `name` is the index of the field whose name applies or -1 for an empty
/// name, then per glyph the node, the point, the color and the values of each
/// field. Returns the number of values, or -1 for invalid input.
#[no_mangle]
pub extern "C" fn peri_node_glyphs(part: u32, flags: u32, r: f64, g: f64, b: f64) -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        if flags > 15 {
            return -1;
        }
        let mut visual = NodeVisual::new(part as usize);
        visual.draw_colliding = flags & 1 != 0;
        visual.draw_noncolliding = flags & 2 != 0;
        visual.compiled_quirks = flags & 4 != 0;
        if flags & 8 != 0 {
            if ![r, g, b].iter().all(|v| (0. ..=1.).contains(v)) {
                return -1;
            }
            visual.color = Some(Color::new(r as f32, g as f32, b as f32));
        }
        let attached = DATA.with_borrow(|data| {
            if data.len() > 12 || !data.len().is_multiple_of(3) {
                return None;
            }
            for (i, row) in data.as_chunks::<3>().0.iter().enumerate() {
                let field = match row[0] {
                    0. => Field::Velocity,
                    1. => Field::Acceleration,
                    2. => Field::Dilation,
                    3. => Field::Density,
                    _ => return None,
                };
                let range = Range {
                    name: i.to_string(),
                    min: row[1],
                    max: row[2],
                };
                visual.attach(field, range).ok()?;
            }
            Some(())
        });
        if attached.is_none() {
            return -1;
        }
        let Ok(shown) = visual.glyphs(model) else {
            return -1;
        };
        let Glyphs::Points(points) = &shown.glyphs else {
            return -1;
        };
        let width: usize = shown
            .properties
            .iter()
            .map(|p| match p.values {
                Values::Scalar(_) => 1,
                Values::Vector(_) => 3,
            })
            .sum();
        let head = shown.properties.iter().flat_map(|p| {
            [
                p.range.name.parse().unwrap_or(-1.),
                p.range.min,
                p.range.max,
            ]
        });
        let properties = &shown.properties;
        let rows = points
            .iter()
            .zip(&shown.nodes)
            .enumerate()
            .flat_map(|(k, ((p, c), &node))| {
                [
                    node as f64,
                    p.x,
                    p.y,
                    p.z,
                    c.r.into(),
                    c.g.into(),
                    c.b.into(),
                ]
                .into_iter()
                .chain(properties.iter().flat_map(move |property| {
                    let (v, width) = match &property.values {
                        Values::Scalar(s) => (Vec3::new(s[k], 0., 0.), 1),
                        Values::Vector(v) => (v[k], 3),
                    };
                    [v.x, v.y, v.z].into_iter().take(width)
                }))
            });
        write(
            3 * properties.len() + (7 + width) * points.len(),
            head.chain(rows),
        )
    })
}

/// [BondVisual::glyphs_in] of the bonds `start` to `start + count` of the
/// network, at most [BOND_PAGE] of them. `flags`: 1 draw the broken bonds,
/// 2 the unbroken (active) ones, 4 the fractured ones, 8 keep the bonds
/// broken before the last step. The result is per glyph the bond, the point,
/// the vector and the color. Returns the number of values, or -1 for invalid
/// input.
#[no_mangle]
pub extern "C" fn peri_bond_glyphs(part: u32, flags: u32, start: u32, count: u32) -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        if flags > 15 || count as usize > BOND_PAGE {
            return -1;
        }
        let visual = BondVisual {
            part: part as usize,
            draw_broken: flags & 1 != 0,
            draw_unbroken: flags & 2 != 0,
            draw_fractured: flags & 4 != 0,
            keep_broken: flags & 8 != 0,
        };
        let start = start as usize;
        let Ok(shown) = visual.glyphs_in(model, start..start.saturating_add(count as usize)) else {
            return -1;
        };
        let Glyphs::Vectors(vectors) = &shown.glyphs else {
            return -1;
        };
        let rows = shown.bonds.iter().zip(vectors).flat_map(|(&i, (p, d, c))| {
            [
                i as f64,
                p.x,
                p.y,
                p.z,
                d.x,
                d.y,
                d.z,
                c.r.into(),
                c.g.into(),
                c.b.into(),
            ]
        });
        write(10 * vectors.len(), rows)
    })
}

/// [crate::peridynamics::System::force_densities] (N/m⁶) of every bond, with
/// 1 for the compiled values. Returns the bond count, or -1 for another
/// value, without a network or on a numerical failure.
#[no_mangle]
pub extern "C" fn peri_force_densities(compiled_quirks: i32) -> i32 {
    MODEL.with_borrow(|slot| {
        let (Some(model), Some(quirks)) = (slot, flag(compiled_quirks.into())) else {
            return -1;
        };
        match model.force_densities(quirks) {
            Ok(values) => write(values.len(), values.into_iter()),
            Err(_) => -1,
        }
    })
}

/// Per node the horizon, collision radius and volume size (m), volume (m³),
/// mass (kg), the flags is_requiring_bonds, is_boundary, is_fluid and
/// is_colliding, and the acceleration of the last step (m/s²). Returns the
/// number of values, or -1 without a network.
#[no_mangle]
pub extern "C" fn peri_node_attributes() -> i32 {
    MODEL.with_borrow(|slot| {
        let Some(model) = slot else {
            return -1;
        };
        let rows = model.attributes();
        let size = 12 * rows.len();
        let values = rows.iter().zip(model.accelerations()).flat_map(|(n, a)| {
            let flag = |on: bool| f64::from(u8::from(on));
            [
                n.horizon,
                n.collision_radius,
                n.volume_size,
                n.volume,
                n.mass,
                flag(n.is_requiring_bonds),
                flag(n.is_boundary),
                flag(n.is_fluid),
                flag(n.is_colliding),
                a.x,
                a.y,
                a.z,
            ]
        });
        write(size, values)
    })
}

/// [crate::peridynamics::System::set_volume_size] of one node in m. Returns
/// 0, or -1 with the size unchanged.
#[no_mangle]
pub extern "C" fn peri_set_volume_size(node: u32, size: f64) -> i32 {
    MODEL.with_borrow_mut(|slot| match slot {
        Some(model) => model
            .set_volume_size(node as usize, size)
            .map_or(-1, |()| 0),
        None => -1,
    })
}

//! `DemView` for `dem.view` of chrono.mjs: each call builds the view from
//! the options in the mesh buffer and reads the system of `wasm/dem.rs`.
use super::{dem::SYSTEM, geometry::DATA};
use crate::{
    color::{Color, Colormap},
    dem::view::{Component, DemView, HeightColor, NetworkColoring, ParticleColor, VelocityColor},
    geometry::Aabb,
    math::Vec3,
};

const NETWORK_OPTIONS: usize = 22;
const REGION_OPTIONS: usize = 16;

fn xyz(v: &[f64]) -> Vec3 {
    Vec3::new(v[0], v[1], v[2])
}

fn rgb(v: &[f64]) -> Color {
    Color::new(v[0] as f32, v[1] as f32, v[2] as f32)
}

// Slab flag, point, normal and half-thickness; box flag and corners; whether
// the region also filters the grains.
fn region(view: &mut DemView, v: &[f64]) -> Option<()> {
    if v[0] != 0. && !view.set_region_slab(xyz(&v[1..]), xyz(&v[4..]), v[7]) {
        return None;
    }
    if v[8] != 0. {
        view.set_region_box(Aabb {
            min: xyz(&v[9..]),
            max: xyz(&v[12..]),
        });
    }
    view.set_region_particle_filtering(v[15] != 0.);
    Some(())
}

// Lines, quantity, range flag and range, colormap or -1 with both colors of
// a ramp, radius, scale flag with radii and forces, threshold and its
// relative flag, capacity, visibility.
fn network(view: &mut DemView, v: &[f64]) -> Option<()> {
    let quantity = *[
        NetworkColoring::NormalForce,
        NetworkColoring::CoulombRatio,
        NetworkColoring::TangentialDisplacement,
    ]
    .get(v[1] as usize)?;
    view.set_network_lines(v[0] != 0.);
    view.set_network_coloring(quantity);
    if v[2] != 0. && !view.set_network_range(quantity, [v[3], v[4]]) {
        return None;
    }
    if v[5] < 0. {
        view.set_network_color_ramp(rgb(&v[6..]), rgb(&v[9..]));
    } else {
        view.set_network_colormap(*Colormap::ALL.get(v[5] as usize)?);
    }
    let mut valid = view.set_network_radius(v[12]);
    if v[13] != 0. {
        valid &= view.set_network_radius_range([v[14], v[15]], [v[16], v[17]]);
    }
    valid &= view.set_network_force_threshold(v[18], v[19] != 0.);
    view.set_network_capacity(v[20] as usize);
    view.set_network_visibility(v[21] != 0.);
    valid.then_some(())
}

/// The force network. Writes contacts, drawn segments, segments within and
/// over the capacity, both ends of the color range, the common radius and
/// whether contacts are available, then 8 numbers for each segment within
/// the capacity: two points, value and radius (-1 for the common one).
/// Returns the count, or 0 for invalid options or without a system.
#[no_mangle]
pub extern "C" fn dem_view_network() -> usize {
    DATA.with_borrow_mut(|data| {
        let result = SYSTEM.with_borrow(|slot| {
            let dem = slot.as_ref()?;
            let (options, filter) = data.split_at_checked(NETWORK_OPTIONS)?;
            let mut view = DemView::new();
            network(&mut view, options)?;
            (filter.len() == REGION_OPTIONS).then_some(())?;
            region(&mut view, filter)?;
            view.enable_particles(false);
            let available = view.update(dem);
            let capacity = view.network_capacity(dem.particles().len());
            let [contacts, drawn] = view.network_contacts();
            let shown = drawn.min(capacity);
            let settings = view.network_settings();
            let mut out = vec![contacts as f64, drawn as f64];
            out.extend([shown as f64, (drawn - shown) as f64]);
            out.extend(settings.range);
            out.extend([settings.radius[0], f64::from(u8::from(available))]);
            for bond in &view.bonds()[..shown] {
                out.extend(bond.points.concat().into_iter().map(f64::from));
                out.extend([bond.value, bond.radius.unwrap_or(-1.)].map(f64::from));
            }
            Some(out)
        });
        *data = result.unwrap_or_default();
        data.len()
    })
}

/// The grains: 7 numbers for each, centre, color and visibility. Input: kind
/// of color (0 one color, 1 height, 2 velocity), colormap, color or up
/// vector or velocity component, both ends of the range, then the region.
/// Returns the count, or 0 for invalid options or without a system.
#[no_mangle]
pub extern "C" fn dem_view_particles() -> usize {
    DATA.with_borrow_mut(|data| {
        let result = SYSTEM.with_borrow(|slot| {
            let dem = slot.as_ref()?;
            let (v, filter) = data.split_at_checked(7)?;
            (filter.len() == REGION_OPTIONS).then_some(())?;
            let mut view = DemView::new();
            region(&mut view, filter)?;
            let map = *Colormap::ALL.get(v[1] as usize)?;
            let range = [v[5], v[6]];
            let color: Option<Box<dyn ParticleColor>> = match v[0] as usize {
                0 => {
                    view.set_default_color(rgb(&v[2..]));
                    None
                }
                1 => Some(Box::new(HeightColor {
                    range,
                    up: xyz(&v[2..]),
                })),
                2 => Some(Box::new(VelocityColor {
                    range,
                    component: *[Component::X, Component::Y, Component::Z, Component::Norm]
                        .get(v[2] as usize)?,
                })),
                _ => return None,
            };
            view.set_color(color, map);
            view.update(dem);
            let grains = view.particles(dem.radius());
            Some(
                (grains.iter())
                    .flat_map(|p| {
                        let (x, c) = (p.frame.position, p.color);
                        let [r, g, b] = [c.r, c.g, c.b].map(f64::from);
                        [x.x, x.y, x.z, r, g, b, f64::from(u8::from(p.visible))]
                    })
                    .collect::<Vec<_>>(),
            )
        });
        *data = result.unwrap_or_default();
        data.len()
    })
}

use super::*;
use crate::distribution::Random;

type Lattice = (Vec<(Vec3, bool)>, f64);

/// Local cell centers and analytic volume, following FillBox and FillSphere.
pub(super) fn generate(shape: Shape<'_>, spacing: f64) -> Result<Lattice, Error> {
    let (lengths, volume, radius, randomness, seed) = match shape {
        Shape::Box {
            lengths,
            randomness,
            seed,
        } if (0.0..=1.0).contains(&randomness) => (
            lengths,
            lengths.x * lengths.y * lengths.z,
            None,
            randomness,
            seed,
        ),
        Shape::Sphere { radius } => {
            let d = 2.0 * radius;
            let volume = 4.0 / 3.0 * std::f64::consts::PI * radius.powi(3);
            (Vec3::new(d, d, d), volume, Some(radius), 0.0, 0)
        }
        _ => return Err(Error::InvalidInput),
    };
    // Truncate incomplete cells on the positive side, keeping the negative
    // face as the origin of the sampling grid even for nonintegral lengths.
    let [nx, ny, nz] = [lengths.x, lengths.y, lengths.z].map(|d| (d / spacing) as usize);
    let count = nx
        .checked_mul(ny)
        .and_then(|n| n.checked_mul(nz))
        .ok_or(Error::InvalidInput)?;
    let limit = if radius.is_some() {
        8 * MAX_NODES
    } else {
        MAX_NODES
    };
    if count == 0 || count > limit || !volume.is_finite() || volume <= 0.0 {
        return Err(Error::InvalidInput);
    }
    let mut sites = Vec::with_capacity(count.min(MAX_NODES));
    // The seed restarts ChRandom as ChRandom::SetSeed does.
    let mut rng = Random::new(seed);
    let center = |i: usize, d: f64| i as f64 * spacing + 0.5 * spacing - 0.5 * d;
    for i in 0..nx {
        for j in 0..ny {
            for k in 0..nz {
                let mut p = Vec3::new(
                    center(i, lengths.x),
                    center(j, lengths.y),
                    center(k, lengths.z),
                );
                let boundary = if let Some(r) = radius {
                    let distance = p.dot(p).sqrt();
                    if distance >= r {
                        continue;
                    }
                    r - distance < 0.866025 * spacing
                } else {
                    if randomness > 0.0 {
                        // Chrono adds one-sided jitter without clipping to the box.
                        // GCC evaluates the ChVector3d arguments right to left,
                        // so the z offset takes the first draw.
                        let mut jitter = || randomness * rng.get() * spacing;
                        let z = jitter();
                        let y = jitter();
                        p += Vec3::new(jitter(), y, z);
                    }
                    i == 0 || i + 1 == nx || j == 0 || j + 1 == ny || k == 0 || k + 1 == nz
                };
                if sites.len() == MAX_NODES {
                    return Err(Error::InvalidInput);
                }
                sites.push((p, boundary));
            }
        }
    }
    if sites.is_empty() || volume / sites.len() as f64 == 0.0 {
        return Err(Error::InvalidInput);
    }
    Ok((sites, volume))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn box_preserves_order_and_boundary_under_seeded_jitter() {
        let fill = |randomness, seed| {
            generate(
                Shape::Box {
                    lengths: Vec3::new(3.5, 3., 3.),
                    randomness,
                    seed,
                },
                1.,
            )
            .unwrap()
        };
        let (grid, volume) = fill(0., 0);
        assert_eq!(volume, 31.5);
        assert_eq!(grid.len(), 27);
        assert_eq!(grid[0].0, Vec3::new(-1.25, -1., -1.));
        assert_eq!(grid[1].0, Vec3::new(-1.25, -1., 0.));
        assert_eq!(grid[26].0, Vec3::new(0.75, 1., 1.));
        let shifted = fill(0.25, 42);
        assert_eq!(shifted, fill(0.25, 42));
        assert_ne!(shifted, fill(0.25, 43));
        for (i, (p, boundary)) in shifted.0.into_iter().enumerate() {
            assert_eq!(boundary, i != 13);
            assert_eq!(boundary, grid[i].1);
            let d = p - grid[i].0;
            assert!([d.x, d.y, d.z].iter().all(|v| (0.0..0.25).contains(v)));
        }
    }

    #[test]
    fn sphere_filters_corners_and_marks_outer_shell() {
        let (sites, volume) = generate(Shape::Sphere { radius: 1.5 }, 1.).unwrap();
        assert_eq!(sites.len(), 19);
        assert!((volume - 4.5 * std::f64::consts::PI).abs() < 1e-13);
        for (p, boundary) in sites {
            assert_eq!(boundary, p != Vec3::ZERO);
        }
    }

    #[test]
    fn rejects_invalid_dimensions_jitter_and_excessive_grids() {
        for radius in [0.4, -1., f64::NAN, 31., 50., 1e40] {
            assert_eq!(
                generate(Shape::Sphere { radius }, 1.),
                Err(Error::InvalidInput)
            );
        }
        for (x, randomness) in [
            (0., 0.),
            (-1., 0.),
            (1., -0.1),
            (1., 1.01),
            (1., f64::NAN),
            (100001., 0.),
        ] {
            let shape = Shape::Box {
                lengths: Vec3::new(x, 1., 1.),
                randomness,
                seed: 0,
            };
            assert_eq!(generate(shape, 1.), Err(Error::InvalidInput));
        }
    }
}

//! Replays `terrain-scm-geometry.csv` from SCMTerrain.cpp
//! (src/tests/rust/terrain-scm-geometry.sh): GetHeight, GetNormal,
//! GetInitHeight, GetInitNormal and GetPoint of a bump64.bmp height map and
//! a flat patch in a raised, yawed and rolled reference frame, inside the
//! patch and beyond its edge, and a height map in the identity frame queried
//! exactly halfway between nodes.
use chrono_rs::{
    math::{Frame, Quat, Vec3},
    scm::{Grid, HeightMap},
    soil::Soil,
};

/// The reference stores node levels as double (CH_USE_SCM_DOUBLE=ON), as
/// the port does. Both sides interpolate the same gray levels in double;
/// only the order of the bilinear products and of the frame transform
/// differ, by a few ulp of values below 10.
const TOL: f64 = 1e-11;

fn rows() -> Vec<Vec<f64>> {
    include_str!("terrain-scm-geometry.csv")
        .lines()
        .map(|l| l.split(',').map(|v| v.parse().unwrap()).collect())
        .collect()
}

/// Pixels of bump64.bmp, top row first: an 8-bit palette image whose rows
/// are stored bottom-up. stb_image expands the palette to RGB and
/// `STB::Gray` weighs the three equal channels back to the palette gray.
fn bump64() -> (usize, usize, Vec<u8>) {
    let bmp = include_bytes!("../../data/vehicle/terrain/height_maps/bump64.bmp");
    let u32_at = |at: usize| u32::from_le_bytes(bmp[at..at + 4].try_into().unwrap()) as usize;
    let (offset, width, height) = (u32_at(10), u32_at(18), u32_at(22));
    assert_eq!(u16::from_le_bytes([bmp[28], bmp[29]]), 8);
    let stride = width.div_ceil(4) * 4;
    let mut pixels = Vec::with_capacity(width * height);
    for row in 0..height {
        let line = offset + (height - 1 - row) * stride;
        for &k in &bmp[line..line + width] {
            let entry = &bmp[54 + 4 * k as usize..][..3];
            assert!(entry[0] == entry[1] && entry[1] == entry[2]);
            pixels.push(entry[0]);
        }
    }
    (width, height, pixels)
}

fn frame() -> Frame {
    let yaw = Quat::from_axis_angle(Vec3::Z, 20f64.to_radians());
    let roll = Quat::from_axis_angle(Vec3::X, 3f64.to_radians());
    Frame::new(Vec3::new(1.0, -2.0, 0.5), yaw * roll)
}

/// The three terrains with the compiled quirks of the grid set to `quirks`.
fn grids_with(quirks: bool) -> [Grid; 3] {
    grids().map(|mut g| {
        g.set_compiled_quirks(quirks);
        g
    })
}

fn grids() -> [Grid; 3] {
    let (width, height, pixels) = bump64();
    let map = HeightMap {
        width,
        height,
        pixels: &pixels,
        min: -0.3,
        max: 0.5,
    };
    let bump = Grid::centered_height_map(6.1, 4.3, 0.125, Soil::default(), map).unwrap();
    let flat = Grid::centered(5.0, 3.0, 0.1, Soil::default()).unwrap();
    let [bump, flat] = [bump, flat].map(|g| g.with_reference_frame(frame()).unwrap());
    // Identity frame, for queries exactly halfway between nodes.
    let ties = Grid::centered_height_map(6.0, 4.0, 0.125, Soil::default(), map).unwrap();
    [bump, flat, ties]
}

#[test]
fn replays_compiled_scm_geometry() {
    let rows = rows();
    assert_eq!(rows.len(), 340);
    // The grid-wide setting selects the compiled GetPoint for every query.
    let (grids, documented) = (grids_with(true), grids_with(false));
    let (mut worst, mut off_surface, mut beyond) = (0f64, 0f64, 0);
    for r in &rows {
        assert_eq!(r.len(), 16);
        let g = &grids[r[0] as usize];
        let p = Vec3::new(r[2], r[3], r[4]);
        let q = g.terrain_query(p).unwrap();
        let actual = [
            q.height,
            q.normal.x,
            q.normal.y,
            q.normal.z,
            q.initial_height,
            q.initial_normal.x,
            q.initial_normal.y,
            q.initial_normal.z,
            q.point.x,
            q.point.y,
            q.point.z,
        ];
        for (k, (a, e)) in actual.iter().zip(&r[5..]).enumerate() {
            let err = (a - e).abs();
            assert!(
                err <= TOL,
                "terrain {} query {} field {k}: {a} vs {e}",
                r[0],
                r[1]
            );
            worst = worst.max(err);
        }
        // The documented point lies on the surface, the compiled one does not.
        let on = documented[r[0] as usize].terrain_query(p).unwrap();
        assert_eq!(on.height, q.height);
        assert!((on.point.z - r[5]).abs() <= TOL);
        off_surface = off_surface.max((q.point.z - r[5]).abs());
        let local = g.reference_frame().inverse_transform_point(p);
        let [columns, rows] = g.dimensions();
        let half = |n: usize| (n - 1) as f64 / 2. * g.spacing();
        if local.x.abs() > half(columns) || local.y.abs() > half(rows) {
            beyond += 1;
        }
    }
    assert!(off_surface > 0.4, "{off_surface}");
    assert!(beyond >= 20, "{beyond}");
    println!(
        "SCMTerrain geometry: {} queries ({beyond} beyond the edge), largest error {worst:e}",
        rows.len()
    );
}

#[test]
fn centered_lattices_follow_scm_loader_initialize() {
    let g = Grid::centered(5.0, 3.0, 0.11, Soil::default()).unwrap();
    // ceil(2.5 / 0.11) = 23, ceil(1.5 / 0.11) = 14, spacing 5 / 46 on both axes.
    assert_eq!(g.dimensions(), [47, 29]);
    assert_eq!(g.spacing(), 5.0 / 46.0);
    assert_eq!(
        g.origin(),
        Vec3::new(-23.0 * (5.0 / 46.0), -14.0 * (5.0 / 46.0), 0.0)
    );
    // 2 * 255 + 1 = 511 nodes per side fit the 262,144-node limit, 513 do not.
    assert_eq!(
        Grid::centered(510.0, 510.0, 1.0, Soil::default())
            .unwrap()
            .dimensions(),
        [511, 511]
    );
    for bad in [
        [0.0, 3.0, 0.1],
        [5.0, f64::NAN, 0.1],
        [5.0, 3.0, 0.0],
        [5.0, 3.0, f64::INFINITY],
        [512.0, 512.0, 1.0],
        [1e6, 1e6, 0.01],
    ] {
        assert!(Grid::centered(bad[0], bad[1], bad[2], Soil::default()).is_none());
    }
    let map = HeightMap {
        width: 2,
        height: 2,
        pixels: &[0, 255, 0, 255],
        min: 0.0,
        max: 1.0,
    };
    assert!(Grid::centered_height_map(5.0, 3.0, 0.0, Soil::default(), map).is_none());
    for location in [
        Vec3::new(0.0, f64::NAN, 0.0),
        Vec3::new(f64::INFINITY, 0.0, 0.0),
    ] {
        assert!(g.terrain_query(location).is_none());
    }
}

#[test]
fn queries_beyond_the_edge_clamp_each_neighbour() {
    // Levels rise along +X only: 0, 1, 2 m per column.
    let map = HeightMap {
        width: 3,
        height: 2,
        pixels: &[0, 127, 255, 0, 127, 255],
        min: 0.0,
        max: 2.0,
    };
    let g = Grid::centered_height_map(2.0, 2.0, 1.0, Soil::default(), map).unwrap();
    assert_eq!(g.dimensions(), [3, 3]);
    let level = |x: f64| g.terrain_query(Vec3::new(x, 0.0, 9.0)).unwrap();
    let slope = Vec3::new(-2.0, 0.0, 2.0).normalized();
    let edge = Vec3::new(-(2.0 - 254.0 / 255.0), 0.0, 2.0).normalized();
    // Inside: central differences. The edge node takes its own level for
    // the missing east neighbour; one node beyond, west is the edge node and
    // east clamps to it; further out both neighbours clamp to the edge.
    assert!((level(0.0).normal - slope).norm() < 1e-15);
    assert!((level(1.0).normal - edge).norm() < 1e-15);
    assert_eq!(level(2.0).normal, Vec3::Z);
    assert_eq!(level(50.0).normal, Vec3::Z);
    for x in [1.0, 2.0, 50.0, 1e300] {
        assert_eq!(level(x).height, 2.0);
        assert_eq!(level(-x).height, 0.0);
    }
    // A flat grid answers its plane and +Z everywhere.
    let mut flat = Grid::centered(2.0, 2.0, 1.0, Soil::default()).unwrap();
    flat.set_compiled_quirks(true);
    let far = flat.terrain_query(Vec3::new(-40.0, 7.0, 3.0)).unwrap();
    assert_eq!((far.height, far.normal), (0.0, Vec3::Z));
    assert_eq!(far.point, Vec3::new(-40.0, 7.0, 0.0));
}

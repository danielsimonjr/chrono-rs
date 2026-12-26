//! The tooth outline of any track sprocket and the gear mesh that `ChSprocket::CreateVisualizationMesh` builds from it.
use super::{single_pin::sprocket_tooth, SprocketProfile, TrackSprocket};
use crate::{
    line_path::Piece,
    math::{Frame, Quat, Vec3},
    surface::{ConnectedAsset, TriangleMesh},
};

/// The most points on the tooth outline of a gear mesh, which has 8 vertices and 16 triangles per point.
pub const MAX_GEAR_POINTS: usize = 4096;

impl TrackSprocket {
    /// `GetProfile`: the closed outline of the gear in its XY plane, in m. `None` for dimensions without an outline.
    pub fn profile(&self) -> Option<Vec<Piece>> {
        match self.profile {
            SprocketProfile::SinglePin { .. } => self.single_pin_profile(),
            SprocketProfile::DoublePin { .. } => self.double_pin()?.profile(),
            SprocketProfile::Band { .. } => self.band_profile(),
        }
    }

    /// `ChSprocketSinglePin::GetProfile`: per tooth a segment, a counterclockwise arc and a segment.
    fn single_pin_profile(&self) -> Option<Vec<Piece>> {
        let SprocketProfile::SinglePin {
            addendum_radius,
            arc_radius,
            arc_centers_radius,
            ..
        } = self.profile
        else {
            return None;
        };
        let tooth = sprocket_tooth(self.teeth, addendum_radius, arc_centers_radius, arc_radius);
        // Every tooth is a rotation of the first one.
        tooth(0).angles.iter().all(|a| a.is_finite()).then(|| {
            let at = |p: [f64; 2]| Vec3::new(p[0], p[1], 0.);
            (0..self.teeth)
                .flat_map(|i| {
                    let t = tooth(i);
                    let segment = |k: usize| Piece::Segment {
                        start: at(t.points[k]),
                        end: at(t.points[k + 1]),
                    };
                    let arc = Piece::Arc {
                        origin: Frame::new(at(t.center), Quat::IDENTITY),
                        radius: t.radius,
                        angle1: t.angles[0],
                        angle2: t.angles[1],
                        counterclockwise: true,
                    };
                    [segment(0), arc, segment(2)]
                })
                .collect()
        })
    }

    /// `CreateVisualizationMesh`: the two gears of the sprocket, in the axes of the gear body with Y along the axle.
    /// Each gear is a ring of thickness `width` between the tooth outline and the circle `radius`, and `delta` is the
    /// largest arc length between two points of the outline, all in m. As in C++ every face of the outline and of the
    /// ring has the normal +Y; the radial normals of the points are in the list, but no face names them. `None` for a
    /// value that is not positive, more than [MAX_GEAR_POINTS] points or a mesh with a degenerate triangle.
    pub fn visualization_mesh(
        &self,
        radius: f64,
        width: f64,
        delta: f64,
    ) -> Option<ConnectedAsset> {
        if ![radius, width, delta]
            .iter()
            .all(|v| v.is_finite() && *v > 0.)
        {
            return None;
        }
        let pieces = self.profile()?;
        let counts: Vec<f64> = pieces
            .iter()
            .map(|p| (p.length(false) / delta).ceil())
            .collect();
        let total: f64 = counts.iter().sum();
        if !(3. ..=MAX_GEAR_POINTS as f64).contains(&total) {
            return None;
        }
        let mut outline = Vec::with_capacity(total as usize);
        for (piece, count) in pieces.into_iter().zip(counts) {
            for i in 0..count as usize {
                let p = piece.point(i as f64 / count);
                outline.push(Vec3::new(p.x, 0., p.y));
            }
        }
        let n = outline.len();
        let ring: Vec<Vec3> = outline.iter().map(|&p| p * (radius / p.norm())).collect();
        let radial: Vec<Vec3> = ring.iter().map(|&p| p.normalized()).collect();

        // Four layers along Y: the outer and the inner face of the outer gear, then of the inner gear.
        let mut vertices = Vec::with_capacity(8 * n);
        for (gear, side) in [(0.5, 0.5), (0.5, -0.5), (-0.5, 0.5), (-0.5, -0.5)] {
            let y = Vec3::new(0., gear * self.separation + side * width, 0.);
            vertices.extend(outline.iter().chain(&ring).map(|&p| p + y));
        }
        let mut normals = [1., -1., 1., -1.].map(|y| Vec3::new(0., y, 0.)).to_vec();
        normals.extend(&radial);
        normals.extend(radial.iter().map(|&p| -p));

        let mut faces = Vec::with_capacity(16 * n);
        let mut normal_indices = Vec::with_capacity(16 * n);
        let mut quad = |triangles: [[usize; 3]; 2], normal: usize| {
            faces.extend(triangles);
            normal_indices.extend([[Some(normal); 3]; 2]);
        };
        for layer in 0..4 {
            let start = 2 * n * layer;
            for i in 0..n {
                let (a, b) = (start + i, start + (i + 1) % n);
                quad(
                    if layer % 2 == 0 {
                        [[a, b, a + n], [b, b + n, a + n]]
                    } else {
                        [[a, a + n, b], [b, a + n, b + n]]
                    },
                    layer,
                );
            }
        }
        for (rim, outward) in [(0, true), (n, false)] {
            for gear in 0..2 {
                let start = 4 * n * gear + rim;
                for i in 0..n {
                    let (a, b) = (start + i, start + (i + 1) % n);
                    let (c, d) = (a + 2 * n, b + 2 * n);
                    quad(
                        if outward {
                            [[a, c, b], [b, c, d]]
                        } else {
                            [[a, b, c], [b, d, c]]
                        },
                        0,
                    );
                }
            }
        }
        let mut mesh = ConnectedAsset::from_mesh(TriangleMesh::new(vertices, faces).ok()?);
        (mesh.normals, mesh.normal_indices) = (normals, normal_indices);
        Some(mesh)
    }
}

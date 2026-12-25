//! The point cloud windows of chrono_sensor: ChFilterVisualizePointCloud,
//! ChFilterRadarXYZVisualize and ChFilterRadarVisualizeCluster. A canvas
//! replaces the GLFW window. [CloudWindow::draw] gives the image that the
//! OpenGL calls of `Apply` draw: one pixel for each point, without a depth
//! test, on black.
use crate::lidar::MAX_RAYS;

/// The buffer that a window shows and the color of its points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CloudKind {
    /// ChFilterVisualizePointCloud: `PixelXYZI`, red without and green with
    /// full intensity.
    Lidar,
    /// ChFilterRadarXYZVisualize: `RadarXYZReturn`, red without and green
    /// with full amplitude.
    Radar,
    /// ChFilterRadarVisualizeCluster: `RadarXYZReturn` of a buffer with this
    /// many clusters, colored by the cluster. Without clusters no point shows.
    Clusters(u32),
}

impl CloudKind {
    /// The f32 values of one element of the buffer.
    pub fn stride(self) -> usize {
        match self {
            CloudKind::Lidar => 4,
            CloudKind::Radar | CloudKind::Clusters(_) => 8,
        }
    }

    /// The position and the color of the vertices that `Apply` draws, for
    /// the points in the sensor frame. The lidar window looks along its z
    /// axis at x; a radar window looks along the x axis of the radar. None
    /// for a buffer that is empty, too large, not finite or of another size.
    pub fn vertices(self, points: &[f32]) -> Option<impl Iterator<Item = [[f32; 3]; 2]> + '_> {
        let valid = (1..=4 * MAX_RAYS).contains(&points.len())
            && points.len().is_multiple_of(self.stride())
            && points.iter().all(|v| v.is_finite());
        let shown = if self == CloudKind::Clusters(0) {
            &[]
        } else {
            points
        };
        valid.then(|| {
            shown.chunks_exact(self.stride()).map(move |p| {
                let [x, y, z] = [p[0], p[1], p[2]];
                match self {
                    CloudKind::Lidar => [[-y, z, x], [1. - p[3], p[3], 0.]],
                    CloudKind::Radar => [[-y, z, -x], [1. - p[6], p[6], 0.]],
                    CloudKind::Clusters(count) => {
                        let share = 1. / count as f32;
                        let green = share * p[7];
                        // The factor 0.5 is a double in C++.
                        let blue = f64::from(share) * 0.5 * f64::from(p[7]);
                        [[-y, z, -x], [1. - green, green, blue as f32]]
                    }
                }
            })
        })
    }
}

/// The projection of a window.
#[derive(Clone, Debug, PartialEq)]
pub struct CloudWindow {
    matrix: [[f64; 4]; 4],
    size: Option<[u32; 2]>,
}

impl CloudWindow {
    /// ChFilterVisualizePointCloud: a box of 20 m times `zoom` to each side,
    /// turned by 45 and 30 degrees. None unless the box is finite and
    /// positive.
    pub fn lidar(zoom: f32) -> Option<Self> {
        let half = 20. * zoom;
        if !(half.is_finite() && half > 0.) {
            return None;
        }
        // glOrtho * glRotatef(-30, x) * glRotatef(-45, y).
        let scale = 1. / f64::from(half);
        let (s, c) = (-30f64).to_radians().sin_cos();
        let (t, d) = (-45f64).to_radians().sin_cos();
        let rows = [
            [d, 0., t, 0.],
            [s * t, c, -s * d, 0.],
            [c * t, -s, -c * d, 0.],
        ];
        let [x, y, z] = rows.map(|r| r.map(|v| v * scale));
        Some(Self {
            matrix: [x, y, z, [0., 0., 0., 1.]],
            size: None,
        })
    }

    /// ChFilterRadarXYZVisualize and ChFilterRadarVisualizeCluster: the
    /// frustum of the fields of view of the radar in radians, between its near
    /// and far distance in metres, in a window 960 pixels wide. None unless
    /// the angles are below a half turn, `0 < near < far` and the window has
    /// 1 to 2^24 rows.
    pub fn radar(h_fov: f32, v_fov: f32, near: f32, far: f32) -> Option<Self> {
        let angle = |v: f32| v > 0. && v < std::f32::consts::PI;
        if !(angle(h_fov) && angle(v_fov) && 0. < near && near < far && far.is_finite()) {
            return None;
        }
        let height = (960. / h_fov * v_fov) as u32;
        if !(1..=1 << 24).contains(&height) {
            return None;
        }
        // C++ takes the tangent of the f32 angle in f64.
        let side = |angle: f32| f64::from((f64::from(angle / 2.).tan() * f64::from(near)) as f32);
        let [right, top] = [h_fov, v_fov].map(side);
        let [near, far] = [near, far].map(f64::from);
        let depth = far - near;
        let matrix = [
            [near / right, 0., 0., 0.],
            [0., near / top, 0., 0.],
            [0., 0., -(far + near) / depth, -2. * far * near / depth],
            [0., 0., -1., 0.],
        ];
        let valid = matrix.iter().flatten().all(|v| v.is_finite());
        valid.then_some(Self {
            matrix,
            size: Some([960, height]),
        })
    }

    /// The projection times the model view matrix, by rows.
    pub fn matrix(&self) -> &[[f64; 4]; 4] {
        &self.matrix
    }

    /// The width and height that `Apply` gives the window of a radar. The
    /// window of a lidar keeps the size of its constructor.
    pub fn size(&self) -> Option<[u32; 2]> {
        self.size
    }

    /// The RGBA8 image of the window with `size` columns and rows, the first
    /// row at the bottom as in a sensor buffer. A later point covers an
    /// earlier one, and a color above one is cut. None for an invalid buffer
    /// or an image without or above [MAX_RAYS] pixels.
    pub fn draw(&self, kind: CloudKind, points: &[f32], size: [usize; 2]) -> Option<Vec<u8>> {
        let vertices = kind.vertices(points)?;
        let count = size[0].checked_mul(size[1])?;
        if !(1..=MAX_RAYS).contains(&count) {
            return None;
        }
        let mut image = Vec::new();
        image.try_reserve_exact(4 * count).ok()?;
        image.resize(4 * count, 0);
        image
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .for_each(|p| p[3] = 255);
        for [p, color] in vertices {
            let [x, y, z] = p.map(f64::from);
            let [x, y, z, w] = self.matrix.map(|m| m[0] * x + m[1] * y + m[2] * z + m[3]);
            // The clip volume of OpenGL.
            if !(w > 0. && [x, y, z].iter().all(|v| v.abs() <= w)) {
                continue;
            }
            let pixel = |v: f64, n: usize| ((v / w + 1.) / 2. * n as f64) as usize;
            let (column, row) = (pixel(x, size[0]), pixel(y, size[1]));
            if column < size[0] && row < size[1] {
                let at = 4 * (row * size[0] + column);
                for (out, c) in image[at..at + 3].iter_mut().zip(color) {
                    *out = (c.clamp(0., 1.) * 255.).round() as u8;
                }
            }
        }
        Some(image)
    }
}

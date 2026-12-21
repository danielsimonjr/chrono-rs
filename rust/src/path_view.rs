//! Headless pose playback and camera projection for paths such as
//! `demo_IRR_paths.cpp`. Consumes recorded absolute body frames rather than
//! solving path constraints or opening a native Irrlicht window.
use crate::math::{Frame, Vec3};

/// Right-handed perspective with a vertical field of view in radians.
/// Defaults match the initial 800×600 paths demo and ChIrrCamera.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Camera {
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub width: u32,
    pub height: u32,
    pub fov_y: f64,
    pub near: f64,
    pub far: f64,
}

impl Default for Camera {
    fn default() -> Self {
        Self {
            eye: Vec3::new(0., 4., -6.),
            target: Vec3::ZERO,
            up: Vec3::Y,
            width: 800,
            height: 600,
            fov_y: f64::from(std::f32::consts::PI / 2.5),
            near: f64::from(0.1f32),
            far: 3000.,
        }
    }
}

/// Continuous viewport coordinates from the top left, positive forward depth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Projection {
    pub pixel: [f64; 2],
    pub depth: f64,
    pub visible: bool,
}

impl Camera {
    fn basis(&self) -> Option<(Vec3, Vec3, Vec3, f64)> {
        let dir = self.target - self.eye;
        if !dir.norm().is_normal()
            || !self.up.norm().is_normal()
            || self.width == 0
            || self.height == 0
            || !self.near.is_finite()
            || !self.far.is_finite()
            || self.near <= 0.
            || self.far <= self.near
            || !(0. ..std::f64::consts::PI).contains(&self.fov_y)
        {
            return None;
        }
        let scale = 0.5 * self.height as f64 / (self.fov_y * 0.5).tan();
        let forward = dir.normalized();
        let mut up = self.up.normalized();
        // RTSCamera::OnRegisterSceneNode handles Y or Z vertical views.
        if forward.dot(up).abs() > f64::from(0.9999f32) {
            up += Vec3::X;
        }
        let right = forward.cross(up);
        if !right.norm().is_normal() || !scale.is_finite() {
            return None;
        }
        let right = right.normalized();
        Some((right, right.cross(forward), forward, scale))
    }

    /// Project a live or recorded world point. Return None for a bad camera
    /// or points on/behind the camera plane. Visibility uses frustum clipping,
    /// without occlusion or rasterization.
    pub fn project(&self, point: Vec3) -> Option<Projection> {
        let (right, up, forward, scale) = self.basis()?;
        let v = point - self.eye;
        let depth = v.dot(forward);
        if !depth.is_finite() || depth <= 0. {
            return None;
        }
        let w = self.width as f64;
        let h = self.height as f64;
        let x = 0.5 * w + scale * (v.dot(right) / depth);
        let y = 0.5 * h - scale * (v.dot(up) / depth);
        (x.is_finite() && y.is_finite()).then_some(Projection {
            pixel: [x, y],
            depth,
            visible: (0. ..w).contains(&x)
                && (0. ..h).contains(&y)
                && (self.near..=self.far).contains(&depth),
        })
    }
}

/// Fixed-step trace, initially paused at sample zero. Drop to dispose.
#[derive(Debug)]
pub struct PathView {
    poses: Vec<Frame>,
    bodies: usize,
    dt: f64,
    index: usize,
    paused: bool,
    camera: Camera,
}

impl PathView {
    /// Input is in time-major order, with one pose per body per sample.
    /// The total pose count must be between 1 and 262144.
    pub fn new(poses: Vec<Frame>, bodies: usize, dt: f64) -> Option<Self> {
        if poses.is_empty()
            || poses.len() > 262144
            || bodies == 0
            || !poses.len().is_multiple_of(bodies)
            || !dt.is_finite()
            || dt <= 0.
            || !(dt * ((poses.len() / bodies - 1) as f64)).is_finite()
            || poses.iter().any(|p| {
                !p.position.is_finite()
                    || !p.rotation.is_finite()
                    || (p.rotation.norm() - 1.).abs() > 1e-10
            })
        {
            return None;
        }
        Some(Self {
            poses,
            bodies,
            dt,
            index: 0,
            paused: true,
            camera: Camera::default(),
        })
    }

    pub fn set_camera(&mut self, camera: Camera) -> bool {
        if camera.basis().is_none() {
            return false;
        }
        self.camera = camera;
        true
    }
    pub fn camera(&self) -> Camera {
        self.camera
    }
    pub fn index(&self) -> usize {
        self.index
    }
    pub fn time(&self) -> f64 {
        self.dt * self.index as f64
    }
    pub fn paused(&self) -> bool {
        self.paused
    }
    pub fn set_paused(&mut self, paused: bool) {
        self.paused = paused || self.index + 1 == self.poses.len() / self.bodies;
    }

    /// Advance by one frame only while playing. Stop at the final frame.
    pub fn tick(&mut self) -> bool {
        if self.paused {
            return false;
        }
        self.index += 1;
        self.set_paused(false);
        true
    }

    /// Advance exactly once if possible, leaving playback paused.
    pub fn single_step(&mut self) -> bool {
        self.set_paused(false);
        let advanced = self.tick();
        self.paused = true;
        advanced
    }

    /// Rewind and pause, retaining the selected camera.
    pub fn reset(&mut self) {
        self.index = 0;
        self.paused = true;
    }

    pub fn pose(&self, body: usize) -> Option<Frame> {
        (body < self.bodies).then(|| self.poses[self.index * self.bodies + body])
    }
    /// Track a marker in body-local coordinates, returning the world position
    /// even when the marker is behind the camera.
    pub fn track(&self, body: usize, local: Vec3) -> Option<(Vec3, Option<Projection>)> {
        let p = self.pose(body)?.transform_point(local);
        p.is_finite().then(|| (p, self.camera.project(p)))
    }
}

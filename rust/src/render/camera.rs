// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Interactive cameras: the camera that follows a body and the camera that a mouse turns.
use super::Camera;
use crate::math::{Frame, Quat, Vec3};
use std::f64::consts::{PI, TAU};

/// Operation modes of a [Chase] camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Mode {
    /// Behind the body, as on a flexible beam that is fixed to it.
    Chase,
    /// Behind the body, as on a flexible beam that can turn around it.
    Follow,
    /// At a fixed position, with the body in view.
    Track,
    /// At the driver position.
    Inside,
    /// Without a body.
    Free,
    /// At a fixed position with a fixed target.
    Fixed,
}

impl Mode {
    /// The order of `ChChaseCamera::State`.
    pub const ALL: [Self; 6] = [
        Self::Chase,
        Self::Follow,
        Self::Track,
        Self::Inside,
        Self::Free,
        Self::Fixed,
    ];
}

/// `utils::ChChaseCamera`, the camera of the vehicle visualization. The caller gives the frame of
/// the body. The C++ takes the forward direction from the center of mass frame of the body, which
/// can have other axes. Here all directions belong to the one frame.
#[derive(Clone, Debug)]
pub struct Chase {
    /// Reference frame of the body. Its X axis is the forward direction.
    pub body: Frame,
    up: Vec3,
    target: Vec3,
    driver: Frame,
    distance: f64,
    height: f64,
    mode: Mode,
    zoom: f64,
    /// Limits of the zoom factor.
    pub limits: [f64; 2],
    /// Horizontal and vertical gain of the camera motion, in 1/s.
    pub gains: [f64; 2],
    angle: f64,
    location: Vec3,
    /// Position when the mode changed.
    last: Vec3,
    fixed_target: Vec3,
}

impl Chase {
    /// A camera behind a point on the body. DRIVER is the view point of [Mode::Inside]. UP is the
    /// vertical unit vector of the world.
    pub fn new(
        body: Frame,
        target: Vec3,
        driver: Frame,
        [distance, height]: [f64; 2],
        up: Vec3,
    ) -> Option<Self> {
        let valid = body.position.is_finite()
            && target.is_finite()
            && driver.position.is_finite()
            && distance.is_finite()
            && height.is_finite()
            && (up.norm() - 1.).abs() < 1e-9;
        let location = body.transform_point(target + Vec3::new(-distance, 0., height));
        valid.then_some(Self {
            body,
            up,
            target,
            driver,
            distance,
            height,
            mode: Mode::Chase,
            zoom: 1.,
            limits: [0.5, 10.],
            gains: [4., 2.],
            angle: 0.,
            location,
            last: location,
            fixed_target: Vec3::ZERO,
        })
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    pub fn set_mode(&mut self, mode: Mode) {
        if self.mode == Mode::Free {
            self.zoom = 1.;
            self.angle = 0.;
        }
        self.last = self.location;
        self.mode = mode;
        if mode == Mode::Chase {
            self.angle = 0.;
        }
        if mode == Mode::Free {
            self.location = self.position();
            self.zoom = 0.;
            self.angle = 0.;
        }
    }

    /// Move back for a positive STEP and closer for a negative one. The closest position is the
    /// driver position.
    pub fn zoom(&mut self, step: i32) {
        match self.mode {
            _ if step == 0 => {}
            Mode::Inside if step > 0 => self.set_mode(Mode::Chase),
            Mode::Chase | Mode::Follow => {
                if step < 0 && self.zoom > self.limits[0] {
                    self.zoom /= 1.01;
                } else if step > 0 && self.zoom < self.limits[1] {
                    self.zoom *= 1.01;
                }
                if self.zoom <= self.limits[0] {
                    self.set_mode(Mode::Inside);
                }
            }
            Mode::Free => self.zoom -= 0.01 * f64::from(step.signum()),
            _ => {}
        }
    }

    /// Lower a free camera for a positive STEP and raise it for a negative one.
    pub fn raise(&mut self, step: i32) {
        if self.mode == Mode::Free {
            self.location -= 0.01 * f64::from(step.signum()) * self.up;
        }
    }

    /// Turn around the body, or turn a free camera.
    pub fn turn(&mut self, step: i32) {
        let step = f64::from(step.signum());
        match self.mode {
            Mode::Follow | Mode::Track => {}
            Mode::Free => self.angle -= step * PI / 600.,
            _ if step * self.angle < PI => self.angle += step * PI / 100.,
            _ => {}
        }
    }

    pub fn set_angle(&mut self, angle: f64) {
        self.angle = angle;
    }

    /// Track the body from a fixed position, or look from there at a fixed target.
    pub fn fix(&mut self, position: Vec3, target: Option<Vec3>) {
        self.location = position;
        self.last = position;
        self.fixed_target = target.unwrap_or_default();
        self.mode = target.map_or(Mode::Track, |_| Mode::Fixed);
    }

    pub fn position(&self) -> Vec3 {
        match self.mode {
            Mode::Inside => {
                let view = self.driver.rotation.rotate(Vec3::X);
                self.body.transform_point(self.driver.position)
                    - 1.1 * self.body.transform_direction(view)
            }
            Mode::Track => self.last,
            _ => self.location,
        }
    }

    pub fn target(&self) -> Vec3 {
        match self.mode {
            Mode::Fixed => self.fixed_target,
            Mode::Inside => self.body.transform_point(self.driver.position),
            Mode::Free => {
                self.location + Quat::from_axis_angle(self.up, self.angle).rotate(Vec3::X)
            }
            _ => self.body.transform_point(self.target),
        }
    }

    /// Move the camera to its place by one explicit Euler step.
    pub fn update(&mut self, step: f64) {
        if self.mode == Mode::Fixed {
            return;
        }
        let target = self.target();
        let desired = if self.mode == Mode::Free {
            self.location + (target - self.location).normalized() * self.zoom
        } else {
            let mut forward = if self.mode == Mode::Follow {
                target - self.location
            } else {
                let turn = Quat::from_axis_angle(self.up, self.angle);
                turn.rotate(self.body.transform_direction(Vec3::X))
            };
            forward -= forward.dot(self.up) * self.up;
            let mut p = target - self.zoom * self.distance * forward.normalized();
            let height = self.up.dot(target) + self.zoom * self.height;
            p += (height - p.dot(self.up)) * self.up;
            p
        };
        let [horizontal, vertical] = self.gains;
        let gains = Vec3::new(1., 1., 1.) * horizontal + (vertical - horizontal) * self.up;
        self.location += step * gains.component_mul(desired - self.location);
        // A tracked body that leaves the view gets the chase camera again.
        if self.mode == Mode::Track && (self.body.position - self.last).norm() > 100. {
            self.set_mode(Mode::Chase);
        }
    }

    pub fn camera(&self) -> Camera {
        Camera {
            eye: self.position(),
            target: self.target(),
            up: self.up,
            ..Camera::default()
        }
    }
}

/// Keys that move an [Orbit] camera.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Key {
    Up,
    Down,
    Right,
    Left,
    PageUp,
    PageDown,
}

impl Key {
    pub const ALL: [Self; 6] = [
        Self::Up,
        Self::Down,
        Self::Right,
        Self::Left,
        Self::PageUp,
        Self::PageDown,
    ];
}

/// `RTSCamera` of `chrono_irrlicht`. The left button turns the camera around its target, the
/// right button and the keys move both, the wheel or both buttons change the distance.
///
/// Three rules differ from the C++. The wheel and the end of a zoom drag keep the distance limits.
/// The end of a zoom drag keeps the distance that the drag shows, where the C++ divides the change
/// by 100. A second drag with the right button starts at its own pixel, not at that of the first.
#[derive(Clone, Debug)]
pub struct Orbit {
    y_up: bool,
    position: Vec3,
    target: Vec3,
    next_target: Vec3,
    up: Vec3,
    distance: f64,
    /// Angles in degrees around the vertical axis and to it.
    angles: [f64; 2],
    /// Limits of the distance.
    pub limits: [f64; 2],
    /// Speed of rotation, zoom and translation.
    pub speeds: [f64; 3],
    mouse: [f64; 2],
    buttons: [bool; 2],
    key: [bool; 6],
    zooming: Option<f64>,
    rotating: Option<[f64; 2]>,
    moving: Option<[f64; 2]>,
}

/// `vector3df::rotateXZBy` or `rotateXYBy` in degrees around a center.
fn turn(p: Vec3, degrees: f64, center: Vec3, y_up: bool) -> Vec3 {
    let (s, c) = degrees.to_radians().sin_cos();
    let d = p - center;
    center
        + if y_up {
            Vec3::new(d.x * c - d.z * s, d.y, d.x * s + d.z * c)
        } else {
            Vec3::new(d.x * c - d.y * s, d.x * s + d.y * c, d.z)
        }
}

/// `vector2df::getAngle`: degrees between 0 and 360, reversed.
fn angle(x: f64, y: f64) -> f64 {
    let a = (-y.atan2(x)).to_degrees();
    if a < 0. {
        a + 360.
    } else {
        a
    }
}

impl Orbit {
    pub fn new(position: Vec3, target: Vec3, y_up: bool) -> Option<Self> {
        let mut camera = Self {
            y_up,
            position,
            target,
            next_target: target,
            up: if y_up { Vec3::Y } else { Vec3::Z },
            distance: 1.,
            angles: [0.; 2],
            limits: [0.6, 2000.],
            speeds: [-160., 1., 0.003],
            mouse: [0.; 2],
            buttons: [false; 2],
            key: [false; 6],
            zooming: None,
            rotating: None,
            moving: None,
        };
        (position.is_finite() && target.is_finite() && position != target).then(|| {
            camera.sync();
            camera
        })
    }

    /// Place the camera.
    pub fn set(&mut self, position: Vec3, target: Vec3) -> bool {
        let valid = position.is_finite() && target.is_finite() && position != target;
        if valid {
            (self.position, self.target, self.next_target) = (position, target, target);
            self.sync();
        }
        valid
    }

    /// The pointer position as a fraction of the window size.
    pub fn pointer(&mut self, position: [f64; 2]) {
        if position.iter().all(|v| v.is_finite()) {
            self.mouse = position;
        }
    }

    /// Press or release the left (0) or the right (1) button.
    pub fn button(&mut self, button: usize, down: bool) {
        if let Some(b) = self.buttons.get_mut(button) {
            *b = down;
        }
    }

    pub fn key(&mut self, key: Key, down: bool) {
        self.key[key as usize] = down;
    }

    /// Turn the wheel. A positive STEP moves closer.
    pub fn wheel(&mut self, step: f64) {
        if step.is_finite() {
            self.distance = self.limit(self.distance - step * 0.05 * self.speeds[1]);
        }
    }

    fn limit(&self, distance: f64) -> f64 {
        distance.max(self.limits[0]).min(self.limits[1])
    }

    fn vertical(&self) -> Vec3 {
        if self.y_up {
            Vec3::Y
        } else {
            Vec3::Z
        }
    }

    /// `updateAnimationState`: angles and distance from the position.
    fn sync(&mut self) {
        let d = self.position - self.target;
        let plane = |v: Vec3| if self.y_up { (v.x, v.z) } else { (v.x, v.y) };
        let height = |v: Vec3| if self.y_up { v.y } else { v.z };
        let (x, y) = plane(d);
        let around = angle(x, y);
        let flat = turn(d, around, Vec3::ZERO, self.y_up);
        self.angles = [around, -angle(flat.x, height(flat))];
        self.distance = d.norm();
    }

    fn drag(&self, start: [f64; 2]) -> [f64; 2] {
        [start[0] - self.mouse[0], start[1] - self.mouse[1]]
    }

    fn shift(&mut self, by: Vec3) {
        self.position += by;
        self.target += by;
        self.next_target = self.target;
        self.sync();
    }

    /// Apply the input of one image.
    pub fn animate(&mut self) {
        let [mut around, mut over] = self.angles;
        let mut distance = self.distance;
        let mut translate = self.next_target;
        let side = (self.target - self.position).cross(self.up).normalized();
        let [left, right] = self.buttons;
        let [rotate_speed, zoom_speed, move_speed] = self.speeds;

        if left && right {
            let start = *self.zooming.get_or_insert(self.mouse[0]);
            distance = self.limit(distance + (start - self.mouse[0]) * zoom_speed * 100.);
        } else if let Some(start) = self.zooming.take() {
            distance = self.limit(distance + (start - self.mouse[0]) * zoom_speed * 100.);
            self.distance = distance;
        }
        let zooming = self.zooming.is_some();

        if (left && !zooming) || self.rotating.is_some() {
            let start = *self.rotating.get_or_insert(self.mouse);
            let [x, y] = self.drag(start).map(|d| d * rotate_speed);
            around += if self.y_up { -x } else { x };
            over += y;
            if !left || zooming {
                self.angles = [around, over];
                self.rotating = None;
            }
        }

        let pressed = Key::ALL.into_iter().find(|&k| self.key[k as usize]);
        if zooming || !(right || pressed.is_some()) {
            self.moving = None;
        } else if self.moving.is_none() {
            self.moving = Some(self.mouse);
        } else if right {
            let [x, y] = self.drag(self.moving.unwrap_or(self.mouse));
            translate += side * (x * move_speed);
            translate.x += side.z * y * move_speed;
            translate.z -= side.x * y * move_speed;
            self.next_target = translate;
        } else if let Some(key) = pressed {
            let back = self.position - self.target;
            let level = (back - back.dot(self.vertical()) * self.vertical()).normalized();
            let aside = back.normalized().cross(self.up).normalized();
            let by = match key {
                Key::Up => -level,
                Key::Down => level,
                Key::Right => -aside,
                Key::Left => aside,
                Key::PageUp => self.vertical(),
                Key::PageDown => -self.vertical(),
            };
            self.shift(by * move_speed);
        }

        self.target = translate;
        let start = self.target + distance * Vec3::X;
        // The elevation turns in the plane of X and the vertical axis.
        let position = turn(start, over, self.target, !self.y_up);
        self.position = turn(position, -around, self.target, self.y_up);
        let up = turn(self.vertical(), -over, Vec3::ZERO, !self.y_up);
        self.up = turn(up, -around + 180., Vec3::ZERO, self.y_up);
    }

    /// Turn around the target by an angle in degrees for each image, as the keys F2 and F4 do.
    pub fn auto_rotate(&mut self, degrees: f64) {
        let position = turn(self.position, degrees, self.target, self.y_up);
        self.set(position, self.target);
    }

    pub fn camera(&self) -> Camera {
        Camera {
            eye: self.position,
            target: self.target,
            up: self.up,
            ..Camera::default()
        }
    }
}

/// The world point under a pixel ray in the plane through START that faces the camera. A dragged
/// body follows it.
pub fn drag_point(camera: &Camera, pixel: [f64; 2], size: [u32; 2], start: Vec3) -> Option<Vec3> {
    let (origin, direction) = camera.ray(pixel, size)?;
    let normal = (camera.target - camera.eye).normalized();
    let t = (start - origin).dot(normal) / direction.dot(normal);
    (t.is_finite() && t > 0.).then(|| origin + t * direction)
}

/// Segments of `tools::DrawRotSpring`: a spiral around Z with a radius that decreases by a tenth
/// of RADIUS each turn.
pub fn rotational_spring(radius: f64, angles: [f64; 2], count: usize) -> Vec<Vec3> {
    let step = (angles[1] - angles[0]) / count.max(1) as f64;
    let point = |i: usize| {
        let turned = i as f64 * step;
        let r = radius - turned / TAU * (radius / 10.);
        let (s, c) = (angles[0] + turned).sin_cos();
        Vec3::new(r * c, r * s, 0.)
    };
    (0..=count.max(1)).map(point).collect()
}

//! Diffuse colour images from the same rays as the CPU depth camera.
use super::DepthCamera;
use crate::{
    math::{Frame, Vec3},
    physics::System,
};

/// One directional light plus uniform ambient illumination.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lighting {
    /// World-space direction from a surface towards the light. The camera
    /// normalizes this vector once per frame.
    pub direction: Vec3,
    /// Fraction of each colour channel retained on unlit faces, in [0, 1].
    pub ambient: f64,
    /// RGB bytes for rays that miss all visible bodies.
    pub background: [u8; 3],
}

impl DepthCamera {
    /// Render opaque RGBA bytes in row-major order starting at the lower left.
    /// Supply one RGB albedo per body in ID order, including the ignored mount.
    /// Pixel centres, near and far limits, and visibility match [Self::capture].
    ///
    /// For a visible surface, multiply each channel by
    /// `ambient + (1 - ambient) * max(0, normal · light_direction)` and round
    /// to the nearest byte. Background colours pass through unchanged. The
    /// light casts no shadows.
    ///
    /// Returns `None` for invalid scene or lens data, a mismatched colour
    /// count, nonfinite or degenerate lighting, or a failed allocation.
    pub fn rgba(
        &self,
        system: &System,
        pose: Frame,
        ignore: Option<usize>,
        colors: &[[u8; 3]],
        lighting: Lighting,
    ) -> Option<Vec<u8>> {
        if colors.len() != system.bodies().len()
            || !(0.0..=1.0).contains(&lighting.ambient)
            || !lighting.direction.is_finite()
            || lighting.direction.norm() < f64::MIN_POSITIVE
        {
            return None;
        }
        let direction = lighting.direction.normalized();
        let mut image = Vec::new();
        image.try_reserve_exact(4 * self.width * self.height).ok()?;
        self.visit(system, pose, ignore, |scene, ray| {
            let (hit, normal) = scene.trace_surface(ray, self.near, self.max_depth);
            let rgb = if let Some(id) = hit.body {
                let diffuse = normal.dot(direction).max(0.);
                let scale = lighting.ambient + (1. - lighting.ambient) * diffuse;
                colors[id].map(|channel| (f64::from(channel) * scale).round() as u8)
            } else {
                lighting.background
            };
            image.extend_from_slice(&rgb);
            image.push(255);
        })?;
        Some(image)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        camera::{Label, Lens},
        math::Quat,
        physics::Body,
    };
    use std::f64::consts::FRAC_PI_2;

    const LIGHT: Lighting = Lighting {
        direction: Vec3::Y,
        ambient: 1.,
        background: [3, 5, 7],
    };

    fn camera(size: usize) -> DepthCamera {
        DepthCamera::new(size, size, FRAC_PI_2, 0.1, 12., Lens::Pinhole).unwrap()
    }

    #[test]
    fn colours_follow_occlusion_labels_and_bottom_up_depth_rows() {
        let camera = camera(2);
        let mut world = System::default();
        let mut cube = |p| world.add_body(Body::cuboid(1., p, Vec3::new(1., 1., 1.)).unwrap());
        let far = cube(Vec3::new(8., 4., -4.));
        let close = cube(Vec3::new(4., 2., -2.));
        let top = cube(Vec3::new(4., -2., 2.));
        let colors = [[1, 2, 3], [255, 128, 0], [18, 42, 199]];
        let labels = [far, close, top].map(|id| Label {
            class_id: 1,
            instance_id: id as u16,
        });
        for (ignored, visible) in [(None, close), (Some(close), far)] {
            let pixels = camera
                .surfaces(&world, Frame::IDENTITY, ignored, &labels)
                .unwrap();
            let image = camera
                .rgba(&world, Frame::IDENTITY, ignored, &colors, LIGHT)
                .unwrap();
            assert_eq!(image.len(), 16);
            for (i, id) in [Some(visible), None, None, Some(top)]
                .into_iter()
                .enumerate()
            {
                let rgb = id.map_or(LIGHT.background, |j| colors[j]);
                assert_eq!(&image[4 * i..4 * i + 3], rgb);
                assert_eq!(image[4 * i + 3], 255);
                assert_eq!(pixels[i].label, id.map_or(Label::default(), |j| labels[j]));
                assert_eq!(pixels[i].depth < 12., id.is_some());
            }
        }
    }

    #[test]
    fn rotated_camera_shades_a_flat_cap_in_world_axes() {
        let camera = camera(1);
        let pose = Frame::new(Vec3::X, Quat::from_axis_angle(Vec3::Z, FRAC_PI_2));
        let mut world = System::default();
        let mut body = Body::cylinder(1., pose.position + 5. * Vec3::Y, 1., 2.).unwrap();
        body.orientation = Quat::from_axis_angle(Vec3::X, -FRAC_PI_2);
        world.add_body(body);
        let render = |direction, ambient| {
            let light = Lighting {
                direction,
                ambient,
                ..LIGHT
            };
            camera
                .rgba(&world, pose, None, &[[101, 57, 255]], light)
                .unwrap()
        };
        // World normal -Y gives a diffuse term of 4/5 and total scale 0.85.
        assert_eq!(render(Vec3::new(-3., -4., 0.), 0.25), [86, 48, 217, 255]);
        assert_eq!(render(Vec3::Y, 0.5), [51, 29, 128, 255]);
        assert_eq!(render(Vec3::Y, 0.), [0, 0, 0, 255]);
    }

    #[test]
    fn clipped_rays_keep_the_background_even_in_darkness() {
        let mut world = System::default();
        for x in [0.05, 13.] {
            let mut body = Body::new(1., x * Vec3::X).unwrap();
            body.radius = 0.02;
            world.add_body(body);
        }
        let light = Lighting {
            ambient: 0.,
            ..LIGHT
        };
        let image = camera(1)
            .rgba(&world, Frame::IDENTITY, None, &[[255; 3]; 2], light)
            .unwrap();
        assert_eq!(image, [3, 5, 7, 255]);
    }

    #[test]
    fn rejects_invalid_lighting_and_colour_counts() {
        let camera = camera(1);
        let mut world = System::default();
        world.add_body(Body::new(1., Vec3::ZERO).unwrap());
        let render = |light| camera.rgba(&world, Frame::IDENTITY, None, &[[0; 3]], light);
        for direction in [
            Vec3::ZERO,
            f64::from_bits(1) * Vec3::X,
            Vec3::new(1., f64::INFINITY, 0.),
            Vec3::new(f64::NAN, 1., 1.),
        ] {
            assert!(render(Lighting { direction, ..LIGHT }).is_none());
        }
        for ambient in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
            assert!(render(Lighting { ambient, ..LIGHT }).is_none());
        }
        assert!(camera
            .rgba(&world, Frame::IDENTITY, Some(0), &[], LIGHT)
            .is_none());
        assert!(camera
            .rgba(&world, Frame::IDENTITY, None, &[[0; 3]; 2], LIGHT)
            .is_none());
    }
}

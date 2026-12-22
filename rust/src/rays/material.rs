//! Surface properties for each sensor, following `MaterialParameters`.

/// How a surface answers each kind of ray.
#[derive(Clone, Debug, PartialEq)]
pub struct Material {
    /// Reflectivity at the wavelength of a lidar, from 0 to 1.
    pub lidar_intensity: f64,
    /// Radar backscatter coefficient, zero or more.
    pub radar_backscatter: f64,
    /// Semantic class and instance for a segmentation camera.
    pub label: crate::camera::Label,
}

impl Default for Material {
    fn default() -> Self {
        Self {
            lidar_intensity: 1.,
            radar_backscatter: 1.,
            label: Default::default(),
        }
    }
}

impl Material {
    pub(super) fn valid(&self) -> bool {
        (0.0..=1.0).contains(&self.lidar_intensity)
            && self.radar_backscatter >= 0.
            && self.radar_backscatter.is_finite()
    }
}

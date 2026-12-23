//! The enum names of ChSensorUtils (chrono_sensor/utils/ChSensorUtils.h).
//! Each function takes the ordinal of the C++ enum value and returns the text
//! of the matching `...AsString` function, including its fallback for a value
//! outside the enum.

/// `CameraLensModelTypeAsString`: PINHOLE, FOV_LENS and RADIAL of
/// CameraLensModelType (rust/src/camera/lens.rs `Lens` in that order).
pub fn camera_lens_model_type_as_string(ordinal: u32) -> &'static str {
    match ordinal {
        0 => "Pinhole",
        1 => "Spherical",
        2 => "Radial",
        _ => "Unknown camera lens model",
    }
}

/// `CameraNoiseModelTypeAsString`: NONE, CONST_NORMAL and PIXEL_DEPENDENT of
/// CameraNoiseModelType (no filter, then the two variants of
/// rust/src/image/noise.rs `CameraNoise`).
pub fn camera_noise_model_type_as_string(ordinal: u32) -> &'static str {
    match ordinal {
        0 => "None",
        1 => "Const_normal",
        2 => "Pixel_dependent",
        _ => "Unknown noise model",
    }
}

/// `LightTypeAsString`: POINT_LIGHT, SPOT_LIGHT, DIRECTIONAL_LIGHT,
/// RECTANGLE_LIGHT, DISK_LIGHT, ENVIRONMENT_LIGHT and AREA_LIGHT of LightType.
pub fn light_type_as_string(ordinal: u32) -> &'static str {
    match ordinal {
        0 => "Point",
        1 => "Spot",
        2 => "Directional",
        3 => "Rectangle",
        4 => "Disk",
        5 => "Environment",
        6 => "Area",
        _ => "Unknown light type",
    }
}

/// `LidarReturnModeAsString`: STRONGEST_RETURN, MEAN_RETURN, FIRST_RETURN,
/// LAST_RETURN and DUAL_RETURN of LidarReturnMode.
pub fn lidar_return_mode_as_string(ordinal: u32) -> &'static str {
    match ordinal {
        0 => "Strongest_return",
        1 => "Mean_return",
        2 => "First_return",
        3 => "Last_return",
        4 => "Dual_return",
        _ => "Unknown lidar return mode",
    }
}

/// `LidarNoiseModelTypeAsString`: NONE and CONST_NORMAL of
/// LidarNoiseModelType (rust/src/lidar/noise.rs `Noise`, zero or not).
pub fn lidar_noise_model_type_as_string(ordinal: u32) -> &'static str {
    match ordinal {
        0 => "None",
        1 => "Const_normal",
        _ => "Unknown noise model",
    }
}

/// The name functions in the order of the `kind` column of
/// sensor-names.csv and of the Wasm export `sensor_enum_name`.
pub const NAME_FUNCTIONS: [fn(u32) -> &'static str; 5] = [
    camera_lens_model_type_as_string,
    camera_noise_model_type_as_string,
    light_type_as_string,
    lidar_return_mode_as_string,
    lidar_noise_model_type_as_string,
];

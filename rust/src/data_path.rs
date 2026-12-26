// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Chrono data and output directories, scoped to a simulation or a caller.
//! The C++ defaults and literal prefix concatenation are preserved. For reading
//! files use [DataPaths::resource] with a trusted prefix and relative names.
//! On Wasm the host supplies file contents and controls directory creation.

const MAX_PATH_BYTES: usize = 4096;

fn valid(path: &str) -> bool {
    path.len() <= MAX_PATH_BYTES && !path.contains('\0')
}

fn set(target: &mut String, path: &str) -> bool {
    if !valid(path) {
        return false;
    }
    *target = path.to_owned();
    true
}

/// Independent UTF-8 prefixes, each at most 4096 bytes without NUL.
/// Setters reject invalid values without changing the current prefix.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DataPaths {
    data: String,
    output: String,
    test_output: String,
    /// `chrono_vehicle_data_path` of `ChVehicleDataPath.cpp`.
    vehicle: String,
    /// `validation_data_path` of `ChValidation.cpp`.
    validation: String,
    /// `synchrono_data_path` of `SynDataPath.cpp`.
    synchrono: String,
}

impl Default for DataPaths {
    fn default() -> Self {
        Self {
            data: "../data/".into(),
            output: "DEMO_OUTPUT/".into(),
            test_output: "TEST_OUTPUT/".into(),
            vehicle: "../data/vehicle/".into(),
            validation: "../data/".into(),
            synchrono: "../data/synchrono/".into(),
        }
    }
}

impl DataPaths {
    pub fn set_data_path(&mut self, path: &str) -> bool {
        set(&mut self.data, path)
    }

    pub fn data_path(&self) -> &str {
        &self.data
    }

    /// Exact GetChronoDataFile semantics. The caller supplies any separator.
    /// This raw string operation permits parent traversal. Use [Self::resource]
    /// to resolve an asset name for a reader.
    pub fn data_file(&self, name: &str) -> Option<String> {
        valid(name).then(|| format!("{}{name}", self.data))
    }

    /// Build a portable key from a trusted directory prefix (which may be
    /// empty) and a relative slash-delimited asset name. Inserts a missing
    /// separator. Rejects empty, dot and parent components, control characters,
    /// drive and URI syntax, backslashes and encoded paths. The host remains
    /// responsible for filesystem permissions, aliases and redirects.
    pub fn resource(&self, name: &str) -> Option<String> {
        if !valid(name)
            || name.contains(['\\', ':', '?', '#', '%'])
            || name.chars().any(char::is_control)
            || name
                .split('/')
                .any(|part| part.is_empty() || part.ends_with(['.', ' ']))
        {
            return None;
        }
        let sep = if self.data.is_empty() || self.data.ends_with('/') {
            ""
        } else {
            "/"
        };
        Some(format!("{}{sep}{name}", self.data))
    }

    /// `SetVehicleDataPath` of `ChVehicleDataPath.h`: the Chrono::Vehicle
    /// data directory, independent of [Self::data_path].
    pub fn set_vehicle_data_path(&mut self, path: &str) -> bool {
        set(&mut self.vehicle, path)
    }

    /// `GetVehicleDataPath`. The default is "../data/vehicle/".
    pub fn vehicle_data_path(&self) -> &str {
        &self.vehicle
    }

    /// `GetVehicleDataFile`: the vehicle prefix followed by `name`, with no
    /// separator inserted, as [Self::data_file] does for the data prefix.
    pub fn vehicle_data_file(&self, name: &str) -> Option<String> {
        valid(name).then(|| format!("{}{name}", self.vehicle))
    }

    /// `SetValidationDataPath` of `ChValidation.h`: the directory of the
    /// reference validation data, independent of [Self::data_path].
    pub fn set_validation_data_path(&mut self, path: &str) -> bool {
        set(&mut self.validation, path)
    }

    /// `GetValidationDataPath`. The default is "../data/".
    pub fn validation_data_path(&self) -> &str {
        &self.validation
    }

    /// `GetValidationDataFile`: the validation prefix followed by `name`, with
    /// no separator inserted.
    pub fn validation_data_file(&self, name: &str) -> Option<String> {
        valid(name).then(|| format!("{}{name}", self.validation))
    }

    /// `SetSynchronoDataPath` of `SynDataPath.h`: the SynChrono data
    /// directory, independent of [Self::data_path].
    pub fn set_synchrono_data_path(&mut self, path: &str) -> bool {
        set(&mut self.synchrono, path)
    }

    /// `GetSynchronoDataPath`. The default is "../data/synchrono/".
    pub fn synchrono_data_path(&self) -> &str {
        &self.synchrono
    }

    /// `GetSynchronoDataFile`: the SynChrono prefix followed by `name`, with
    /// no separator inserted.
    pub fn synchrono_data_file(&self, name: &str) -> Option<String> {
        valid(name).then(|| format!("{}{name}", self.synchrono))
    }

    pub fn set_output_path(&mut self, path: &str) -> bool {
        set(&mut self.output, path)
    }

    /// Like GetChronoOutputPath, attempt directory creation on the native host
    /// and return the configured path even on failure.
    pub fn output_path(&self) -> &str {
        #[cfg(not(target_arch = "wasm32"))]
        create_output_directory(&self.output);
        &self.output
    }

    pub fn set_test_output_path(&mut self, path: &str) -> bool {
        set(&mut self.test_output, path)
    }

    /// Same creation behavior as [Self::output_path] for test output.
    pub fn test_output_path(&self) -> &str {
        #[cfg(not(target_arch = "wasm32"))]
        create_output_directory(&self.test_output);
        &self.test_output
    }
}

/// Create all parents, reporting whether a directory exists on return.
/// A race with another creator counts as success.
#[cfg(not(target_arch = "wasm32"))]
pub fn create_output_directory(path: impl AsRef<std::path::Path>) -> bool {
    let path = path.as_ref();
    let _ = std::fs::create_dir_all(path);
    path.is_dir()
}

#[cfg(not(target_arch = "wasm32"))]
impl DataPaths {
    /// Read a regular UTF-8 file (at most 8 MiB) under the data directory.
    /// Rejects links resolving outside that tree. Use only with a trusted
    /// filesystem, since concurrent renames can race the canonical path check.
    pub fn read_text(&self, name: &str) -> std::io::Result<String> {
        use std::{
            fs,
            io::{Error, ErrorKind, Read},
        };
        const LIMIT: u64 = 8 * 1024 * 1024;
        let key = self
            .resource(name)
            .ok_or_else(|| Error::new(ErrorKind::InvalidInput, "invalid Chrono data name"))?;
        let base = fs::canonicalize(if self.data.is_empty() {
            "."
        } else {
            self.data_path()
        })?;
        let path = fs::canonicalize(key)?;
        if !path.starts_with(base) || !path.is_file() {
            return Err(Error::new(
                ErrorKind::PermissionDenied,
                "expected a regular file inside the Chrono data directory",
            ));
        }
        let mut text = String::new();
        fs::File::open(path)?
            .take(LIMIT + 1)
            .read_to_string(&mut text)?;
        if text.len() as u64 > LIMIT {
            return Err(Error::new(
                ErrorKind::InvalidData,
                "Chrono text asset exceeds 8 MiB",
            ));
        }
        Ok(text)
    }

    /// Load a three- or nine-column ChBezierCurve path.
    pub fn load_path(
        &self,
        name: &str,
        closed: bool,
    ) -> std::io::Result<crate::curve::BezierCurve> {
        crate::curve::BezierCurve::parse(&self.read_text(name)?, closed).ok_or_else(|| {
            std::io::Error::new(std::io::ErrorKind::InvalidData, "invalid Chrono path")
        })
    }

    /// Load an indexed Wavefront triangle mesh.
    pub fn load_obj(&self, name: &str) -> std::io::Result<crate::surface::TriangleMesh> {
        crate::surface::TriangleMesh::from_obj(&self.read_text(name)?)
            .map_err(|err| std::io::Error::new(std::io::ErrorKind::InvalidData, err))
    }
}

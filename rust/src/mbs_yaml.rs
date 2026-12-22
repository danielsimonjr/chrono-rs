//! Chrono multibody YAML input: the typed descriptions of the YAML parsers
//! (`description`, `vehicle`), the world that `ChParserMbsYAML::Populate` builds
//! from them (`build`), and the ANCF cable models of the FEA files (`cable`).
pub mod build;
pub mod cable;
pub mod description;
pub mod fsi;
mod syntax;
pub mod utils;
pub mod vehicle;
pub use build::{sample_function, BuildError, FALLBACKS, BuiltController, BuiltMotor, Model, Part};
pub use syntax::YamlError;

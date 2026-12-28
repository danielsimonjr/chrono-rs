//! Chrono multibody YAML input: the typed descriptions of the YAML parsers
//! (`description`, `vehicle`), their common base class (`parser`), the world that `ChParserMbsYAML::Populate` builds
//! from them (`build`, `instances`), the ANCF cable models of the FEA files (`cable`), and the
//! fluid files and coupled systems of Chrono::FSI (`sph`, `tdpf`, `fsi`, `fluid`).
pub mod build;
pub mod cable;
pub mod car;
pub mod description;
pub mod fluid;
pub mod fsi;
pub mod instances;
pub(crate) mod output;
pub mod parser;
pub mod rig;
pub mod sph;
pub(crate) mod syntax;
pub mod tdpf;
pub mod utils;
pub mod vehicle;
pub use build::{sample_function, BuildError, BuiltController, BuiltMotor, Model, Part, FALLBACKS};
pub use instances::{
    LoadController, LoadControllerLoads, MotorController, MotorControllerActuations, NodePair,
};
pub use parser::ParserYaml;
pub use syntax::YamlError;

//! Chrono multibody YAML input: the typed descriptions of the YAML parsers
//! (`description`, `vehicle`), their common base class (`parser`), the world that `ChParserMbsYAML::Populate` builds
//! from them (`build`), the ANCF cable models of the FEA files (`cable`), and the
//! fluid files of Chrono::FSI (`sph`, `tdpf`).
pub mod build;
pub mod cable;
pub mod description;
pub mod fsi;
pub mod parser;
pub mod sph;
pub(crate) mod syntax;
pub mod tdpf;
pub mod utils;
pub mod vehicle;
pub use build::{sample_function, BuildError, BuiltController, BuiltMotor, Model, Part, FALLBACKS};
pub use parser::ParserYaml;
pub use syntax::YamlError;

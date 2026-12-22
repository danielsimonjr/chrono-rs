// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Text writers of `chrono/input_output`. They return named text buffers instead of
//! writing files: [csv] for ChWriterCSV and [utils] for ChUtilsInputOutput. ChOutputHDF5
//! needs the native HDF5 library and has no Rust port.
pub mod csv;
pub mod utils;

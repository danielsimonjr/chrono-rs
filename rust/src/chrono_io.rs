// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Writers and readers of `chrono/input_output`. They return named text or byte buffers
//! instead of writing files: [csv] for ChWriterCSV, [utils] for ChUtilsInputOutput,
//! [utils_hdf5] for ChUtilsHDF5 on the library-free reader of [crate::hdf5], and
//! [output], [output_ascii] and [output_hdf5] for ChOutput, ChOutputASCII and
//! ChOutputHDF5.
pub mod csv;
pub mod output;
pub mod output_ascii;
pub mod output_hdf5;
pub mod utils;
pub mod utils_hdf5;

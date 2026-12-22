// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Writers and readers of `chrono/input_output`. They return named text or byte buffers
//! instead of writing files: [csv] for ChWriterCSV, [utils] for ChUtilsInputOutput and
//! [utils_hdf5] for ChUtilsHDF5 on the library-free reader of [crate::hdf5].
pub mod csv;
pub mod utils;
pub mod utils_hdf5;

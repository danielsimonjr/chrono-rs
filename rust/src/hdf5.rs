// Copyright (c) 2025 projectchrono.org. BSD license, see LICENSE.
//! HDF5 files without the HDF5 library: the subset that `ChOutputHDF5`,
//! `ChUtilsHDF5` and the BEMIO hydrodynamic files of `chrono_fsi/tdpf` use.
//!
//! [read] accepts superblock versions 0 to 3, version 1 and 2 object headers, groups
//! stored as symbol tables or as compact link messages, compact, contiguous and
//! chunked datasets (version 1 B-tree, single-chunk, implicit and unpaged fixed-array
//! chunk indexes), the deflate and shuffle filters, integer and IEEE float types of
//! either byte order, fixed and variable-length strings, compound types and
//! attributes. Everything else is refused with [Error::Unsupported], which names the
//! structure. [write::Writer] produces the default libhdf5 1.10 layout that
//! `ChOutputHDF5` writes.
pub mod inflate;
pub mod read;
pub mod write;

pub use read::{Attribute, Dataset, Datatype, File, Group, Member, Object, StringPadding, Value};

/// Why a file was refused. The reader never panics on malformed input.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Error {
    /// A structure extends past the end of the file.
    Truncated,
    /// A structure lacks its signature (`HEAP`, `TREE`, `SNOD`, ...).
    Signature(&'static str),
    /// A version 2 structure fails its Jenkins lookup3 checksum.
    Checksum(&'static str),
    /// A field has an invalid value.
    Format(&'static str),
    /// A valid structure outside the supported subset.
    Unsupported(&'static str),
    /// A count or size exceeds a reader limit.
    Limit(&'static str),
    /// No link with this path.
    NotFound(String),
    /// The object or datatype is not of the requested kind.
    Type(&'static str),
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Truncated => write!(f, "HDF5: truncated file"),
            Self::Signature(s) => write!(f, "HDF5: missing {s} signature"),
            Self::Checksum(s) => write!(f, "HDF5: {s} checksum mismatch"),
            Self::Format(s) => write!(f, "HDF5: invalid {s}"),
            Self::Unsupported(s) => write!(f, "HDF5: unsupported {s}"),
            Self::Limit(s) => write!(f, "HDF5: {s} exceeds the reader limit"),
            Self::NotFound(s) => write!(f, "HDF5: no object {s}"),
            Self::Type(s) => write!(f, "HDF5: {s}"),
        }
    }
}

impl std::error::Error for Error {}

pub type Result<T> = std::result::Result<T, Error>;

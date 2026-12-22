// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Archive formats of `chrono/serialization`: ChArchiveXML, ChArchiveBinary,
//! ChArchiveASCII and ChObjectExplorer. The JSON archive is in
//! [chrono_archive](crate::chrono_archive).
//!
//! XML converts to and from the JSON archive text, so every class that reads and
//! writes JSON archives also reads and writes XML. Binary streams carry no names or
//! types, so each class needs a [binary::Shape] that gives its member order and C++
//! types. The shapes that exist are listed in [binary].
pub mod binary;
pub mod xml;

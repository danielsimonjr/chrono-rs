// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Archive formats of `chrono/serialization`: ChArchiveXML, ChArchiveBinary,
//! ChArchiveASCII and ChObjectExplorer. The JSON archive is in
//! [chrono_archive](crate::chrono_archive).
//!
//! XML converts to and from the JSON archive text, so every class that reads and
//! writes JSON archives also reads and writes XML. Binary streams carry no names or
//! types, so each class needs a [binary::Shape] that gives its member order and C++
//! types. The shapes that exist are listed in [binary].
//!
//! [model] is the name-value model of `ChArchive.h` with the traversal of
//! `ChArchiveOut`; [ascii], [json_out], [binary_out], [explorer] and [utils] are archive
//! heads over it, and [archive_in] reads a `ChArchiveOutJSON` or `ChArchiveOutXML`
//! document or a `ChArchiveOutBinary` stream into it as `ChArchiveIn` does. [rapidxml] and [number_text] are the C++ parsers of the XML reader.
pub mod archive_in;
pub mod ascii;
pub mod binary;
pub mod binary_out;
pub mod explorer;
pub mod json_out;
pub mod model;
pub mod model_json;
pub mod number_text;
pub mod rapidxml;
pub mod utils;
pub mod xml;

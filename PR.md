# Port ChArchiveIn, the archive model heads, the ROS CDR codec and FMU visual shape members

This lane adds the reader of `ChArchiveIn`, `ChArchiveInJSON` and `ChArchiveInXML`, the name-value model of
`ChArchive.h` with the heads `ChArchiveOutASCII`, `ChObjectExplorer`, `ChArchivePointerMap`
and `ChArchiveSetUniqueTags`, the rest of `core::CdrWriter` and `core::CdrReader` of
chrono_ros, and the archived members of the shapes of `AddFmuVisualShapes`. Each part has a
generator that compiles the C++ class, a native replay and a Wasm replay of the same table.

## Parts

| C++ | Fixture | Rows | Largest error native / Wasm |
|---|---|---|---|
| ChArchiveIn, ChArchiveInJSON | archive-in | 6352 (120 documents: 59 reads, 61 rejections) | 0 / 0: text equal; the syntax error compares its kind only |
| ChArchiveInXML | archive-in-xml | 552 documents: 290 reads, 262 rejections | 0 / 0 (text) |
| ChArchive model, ChArchiveOutASCII, ChObjectExplorer, ChArchivePointerMap, ChArchiveSetUniqueTags | archive-model | 1106 | 0 / 0 (text) |
| core::CdrWriter, core::CdrReader | ros-cdr | 130 | 0 / 0 (bytes and values) |
| ChFmuForgeExport AddFmuVisualShapes members | fmi2-visual-shapes | 335 | 8.9e-16 / 8.9e-16 (frames) |

Other changes: a repeated JSON key of an archive is kept and the first is read, as
RapidJSON reads it. A `std::map` sorts its keys and keeps the last value of a repeated key;
a `std::unordered_map` keeps one pair per key; a `std::unordered_set` keeps the first equal
item. The JSON to XML archive converter writes a container of containers as nested elements.
Unknown XML attributes are ignored as `ChArchiveInXML` ignores them. Display PNG files use
the one PNG writer. JSON integers up to `u64::MAX` stay exact.

Limits of Wasm: an archive read takes a document of at most 1 MiB and adds at most 2^18
values and 16 MiB of copied text. A CDR call takes at most 4 MiB of input and 65536 fields.
Each limit is tested at the largest accepted size and one above, with the memory below
96 MiB.

## Where the port differs from the C++ code

- The order of hashing of `std::unordered_map` and `std::unordered_set` is not specified by
  the C++ standard: their items keep the order of the document. libstdc++ iterates keys
  inserted as 1, 2, 3, 7, 4 in the order 4, 7, 3, 2, 1.
- `CdrReader::string` gives a Rust `String` and refuses text that is not UTF-8.
  `CdrReader::string_bytes` and the Wasm field `stringBytes` give the bytes that C++ keeps.
- The syntax error of the JSON reader does not quote the text or name the RapidJSON code.
- `SetUseGetTagAsID`: the default writes the tag with a negative sign, as documented;
  `compiled_quirks` writes the tag, as compiled.
- An XML string with half a surrogate pair is refused: a model holds UTF-8 text.
- A tolerated missing version token records no version; the compiled reader records an
  uninitialized `int`.

## C++ defects

1. ChFmuForgeExport `AddFmuVisualShapes`: a real visual shape throws "Only a variable of
   type = 'Real' can be 'continuous'" (ChArchive.h:902, FmuForgeVariable.h:186).
2. ChArchive.h:1238: `ChArchiveOut` with `ExternalTags()` and a null `shared_ptr` member
   reads `GetTag` through the null pointer.
3. ChArchive.cpp:26: `SetUseGetTagAsID` writes the tag; the documentation says with a
   negative sign.
4. ChObjectExplorer `out(bool)` compares the tab level with the token count: a bool member
   is never found.
5. ChObjectExplorer `out(std::string)` and `out(unsigned long long)` ignore `find_all`.
6. ChObjectExplorer `out_array_end` tests `in_array[tablevel]`: "*" returns inner
   containers of a nested vector.
7. ChObjectExplorer `out_ref` descends a null pointer: "*/*" crashes for a class with a
   virtual `ArchiveOut`.
8. ChObjectExplorer `ClearSearch` keeps `internal_ptr_id`: a second `FetchValues` throws for
   a tracked member.
9. ChArchiveUtils.h:154: `ChArchiveSetUniqueTags::out_ref` tests `process_objects_byval`.
10. ChArchiveASCII: the "NULL" branch of `out_ref` is unreachable.
11. ChArchive.cpp:62: with `TryTolerateMissingTokens(true)`, a missing `_version_` token
    returns an uninitialized `int`.
12. ChArchive.cpp:54, ChArchiveBinary.cpp:127: `try_tolerate_missing_tokens` of
    `ChArchiveInBinary` is not initialized.
13. ChArchiveJSON.cpp:117: `ChArchiveOutJSON` writes a string without escaping. `a"b` gives
    `"a"b"`, and `ChArchiveInJSON` refuses the document.

## Not ported

- Tracked objects and pointer tags of `ChArchiveBinary`.
- `indent` and `comma_cr` of `ChArchiveOutJSON`, and five rows of `ChFmuForgeExport`.
- ChROSMessage, ChROSMessageCodec, ChROSSchema, ChROSSubscription, ChROSTFHandler,
  ChROSPublisher and ChROSManager rows; SynChrono agents and messages; the vehicle FMUs;
  ChPovRay, ChBlender, ChGnuPlot and ChPostProcessBase; OpenSim contact, families, report
  and visual shapes.

junior chain run: no. Independent review with a fresh context instead.

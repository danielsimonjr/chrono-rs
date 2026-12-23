# Review of the io-rest lane

Branch `rust-io-rest`. Reviewed head of the author: `2ea80afc`. Lane base: `0676076d`.
I merged `origin/main` into the branch first (`564d0c6c`, one generated-count conflict in
`rust/audits/README.md`, resolved with `check-parity.mjs --write`). The launch message
named no merge-queue line, so I merged none.

Brief item 4 is done in full: the container of containers, the GetSet rows, and
ChArchiveXML.h `TryTolerateMissingTokens` and `token_notfound` with the port of
ChArchiveInXML (see below).

## Defects fixed (each with a failing test first, one commit each, pushed)

| # | file:line (before) | input | wrong result | right result (C++) | commit |
|---|---|---|---|---|---|
| 1 | rust/src/chrono_serialization/archive_in.rs:186, rust/src/json.rs:294 | `{"root":{},"root":{}}` | `ERROR: the file has bad JSON syntax` (the document is refused) | RapidJSON keeps both members and `FindMember` is linear (document.h:2267), so the first is read: `Cannot find '_version_4Root'` | 4e3c50fd |
| 2 | archive_in.rs:527 (`c.items = read`) | `mp` = `[{9,"a"},{-4,"b"},{9,"c"},{1,"d"}]` (std::map<int,string>); `um` = `[{4,1.5},{4,2.5}]`; `us` = `[5,5,5]` | 4 pairs in document order; 2 pairs; 3 items | ChArchive.h:1539-1592: map sorted with the last value, `-4:b, 1:d, 9:c`; one pair `4:2.5`; one item `5`. Three new cases in archive-in.sh, 321 new rows from the compiled reader | 4ce58666 |
| 3 | rust/src/wasm/ros_cdr.rs:166 | `ros_cdr_run(1)` with 381296 fields `["skip",0]` (4 MiB) | Wasm memory 141.75 MiB in one call (limit 96 MiB); `["align",1]` and `["bytes",0]` 134.6 MiB | at most 65536 fields per call; 65536 accepted, 65537 refused, memory 46 MiB at 4 MiB of fields | fead2583 |
| 4 | rust/src/ros/cdr.rs:238-249 | `00010000 04000000 61 00 62 00`; `... 02000000 ff 00`; `... 02000000 61 62` | `Err(String)`; `Err(String)`; error with the position moved past the text (10) | ChROSCdr.cpp:215-229: `"a\0b"`; the byte `ff`; error with `m_pos` after the length (8). `string_bytes` and Wasm `stringBytes` give the bytes; `string` refuses only text that is not UTF-8 | 8123990f |
| 5 | rust/src/vehicle_json.rs:530, rust/src/vehicle_json/archive_xml.rs:140 | `json_to_xml('{"root":{"grid":[[1],[2,3],[]]}}')` | `None` | nested elements named by index, as out_array_pre/out_array_end nest them (ChArchiveXML.cpp:143-167); reads back to the same document. The unit test `archives_are_strict_and_depth_limited` asserted that `{"x":[[]]}` is refused: it encoded the defect; it now refuses only mixed arrays | 6dbeaac2 |
| 6 | rust/audits/ChArchive.h.tsv:1044-1052 | GetSet::Bool ... GetSet::UnsignedLongLong | named by rows, built by no test (only Double and Int) | all nine go through ChArchiveOutASCII natively and in Wasm and write nothing | ee758b33 |
| 7 | rust/audits/ChArchiveASCII.h.tsv, ChObjectExplorer.h.tsv `using ChArchiveOut::out` | — | `n/a` with a reason that is not on the valid list | closed as an item: `Sink::scalar`, `archiveAscii`/`exploreArchive`, test | 3ecb27bd |

Docs: README sections of ArchiveIn and of the CDR reader, the ChROSCdr.h ReadString row,
the ChArchiveXML.h rows and the archive-in row of PARITY.md now describe the code (ff65b753,
4ce58666).

## ChArchiveInXML

New: `rust/src/chrono_serialization/rapidxml.rs` (`parse<0>`, in place),
`number_text.rs` (`stoi`, `stoull`, `from_chars`), `ArchiveIn::xml`,
`ArchiveIn::read_xml`, JS `readArchiveXml`. Table `archive-in-xml.csv`, written by the
same generator from the compiled reader: 552 documents, 290 read and 262 refused. The
dump of the object, the reader state and each exception text are equal, native and in
Wasm (0 / 0). Mutation run on the three files: 55 mutants, 53 fail the tests. The two
others are equivalent (the cut of the text at a NUL, where the parser stops anyway; a
test for a digit, without which the parse of the number fails). The first run left nine
more alive; cases and one unit test were added for them.

A level with 32 members or more is now looked up with an index, for JSON too: the
lookup was linear for each member, so a hostile document took quadratic time.

Differences: a string with half a surrogate pair (`&#xD800;`) is refused, because a
model holds UTF-8. A scalar item that is missing and tolerated is uninitialized in C++
and has the value of the item template here.

## Faults that no test caught

Mutation run on `archive_in.rs`, 24 mutants, one per kind of token and per branch of the
pointer reader (bool, int, double, float, char, unsigned, string, unsigned long, unsigned
long long, enum, fixed array size, external conflict, conflict counter, null reference,
tolerated container clear, tolerance switch, i32 range, u64 range, `_type`, external
fallback of `_reference_ID`, version token, class name of a shared pointer, duplicate ID):
22 fail the tests.

- #15 `cluster_class_versions &&` removed from the version skip: survives. Equivalent
  mutant: without clustering no version is recorded, so the map test is false either way.
- #21 `':'` removed from the characters of the version token (ChArchive.cpp:69): survived.
  Fixed: test `version_tokens_replace_the_characters_that_xml_and_fmu_names_refuse`
  (b2532e8d); the mutant now fails.

The "0 / 0" claim: no compared line is an input of the replay. `doc` rows are the input,
`result`, `reject` and `state` rows are compared. The model `archive-in.json` is written by
hand as the default-constructed C++ class; the tolerated missing-token cases check it.
The `state` column `tried` (the value TryTolerateMissingTokens returned) is not compared
with the reader; `setup` asserts the same value against the `set` row, which is the input.
Two rejections compared the kind only: `duplicate-root` (a real deviation, fixed in #1, now
exact) and `syntax` (the C++ text quotes the input and names the RapidJSON error code; still
kind only).

Not mutated (not done): model.rs, ascii.rs, explorer.rs, utils.rs, model_json.rs, cdr.rs,
fmi_output.rs, the Wasm wrappers.

## Tables regenerated with my own build

Chrono_core Release, same options as the brief. `archive-in.csv`, `archive-model.csv`,
`ros-cdr.csv` and `fmi2-visual-shapes.csv` (fmu-forge cbf2a58b from codeload.github.com,
the submodule clone needs credentials) are byte for byte equal to the committed files.
`archive-in.csv` then grew by the three cases of #2.

## C++ defects of the author, checked

| # | C++ | checked how | port |
|---|---|---|---|
| 3 | ChArchive.cpp:26-28 `obj_ID = val.CallGetTag()` against the documentation of SetUseGetTagAsID (ChArchive.h:1007-1014, "negative sign") | read | default writes `-tag` as i64; `compiled_quirks` writes `tag`. Open point: `obj_ID` is `size_t`, so the documented negation is 2^64−tag, and ChArchiveInJSON refuses a negative `_object_ID` (`IsUint64`). The port's default cannot be read back by the C++ reader |
| 11 | ChArchive.cpp:62 `int mver;` read by `in` that returns false when the token is tolerated | read; the reference prints `?` for these versions | records None |
| 12 | ChArchive.cpp:54 initializes only `can_tolerate_missing_tokens`; ChArchiveBinary.cpp:127 sets only that flag | read | `try_tolerate_missing_tokens` starts false |
| 13 | ChArchiveJSON.cpp:117 writes a string without escaping | RUN: `std::string s = "a\"b"` gives `"s"\t: "a"b"`; ChArchiveInJSON refuses it: `bad JSON syntax,6` | the Rust JSON writer is not in this lane (see below) |
| 2 | ChArchive.h:1236-1237 `val.CallGetTag()` with only the type test `HasGetTag()` | read | default skips; `compiled_quirks` refuses |
| 4 | ChObjectExplorer.cpp:112 `tablevel != search_tokens.size()` (the other overloads use `size() - 1`) | read | `compiled_quirks` in explorer.rs |
| 5 | ChObjectExplorer.cpp:120 `if (this->found) return` without `find_all` | read | `compiled_quirks` |
| 6 | ChObjectExplorer.cpp:183 `if (in_array[tablevel] == true)` | read | `compiled_quirks` |
| 9 | ChArchiveUtils.h:150 `process_objects_byval` inside `out_ref` | read | `compiled_quirks` in utils.rs |
| 7 | ChObjectExplorer.cpp out_ref | RUN: `*/*` over a null pointer to a class with a virtual ArchiveOut: signal 11; no crash for a class without virtual functions | archive_model.rs runs both settings of `compiled_quirks` |
| 8 | ChObjectExplorer ClearSearch | RUN: the second `FetchValues` throws "Cannot serialize tracked object 't' by value, AFTER already serialized by pointer." | as above |
| 10 | ChArchiveASCII out_ref | RUN: null raw and shared pointers write no `NULL` | as above |
| 1 | AddFmuVisualShapes throws for a real shape | RUN: rows visual-real and visual-unversioned of the regenerated fmi2-visual-shapes.csv hold the exception | - |

## Defects for other lanes

- rust/audits/ChArchiveJSON.h.tsv rows `indent()` and `comma_cr()` read "not needed:
  compact output". ChArchiveOutJSON writes tabs, `\t: ` and line breaks
  (ChArchiveJSON.cpp:24-50, 107); a Rust writer that writes compact text differs from the
  C++ text. Owner of the ChArchiveOutJSON port: rust/src/chrono_archive (core-rest).
- C++ defect 13: check that the Rust ChArchiveOutJSON writer escapes `"` (`a"b` must give
  `"a\"b"`) or keeps the compiled text under `compiled_quirks`. Not checked by me.
- rust/src/reduction.rs:23 (modal-rest): a private `dot`; use crate::dense::dot (from the
  author's report, not re-checked).

- rust/src/ros/message.rs:351 and :387 (ros-rest) read message strings with
  `CdrReader::string`, which refuses text that is not UTF-8: a string field with the bytes
  `02000000 ff 00` refuses the message, where C++ keeps the byte. Use `string_bytes` where a
  field may hold such bytes.

## Not ported

- ChArchiveBinary tracked objects and pointer tags (6 rows), ChArchiveJSON.h 3 rows,
  fmi2.ChFmuForgeExport.h 5 rows.
- The syntax-error text of ChArchiveInJSON (RapidJSON error code and the quoted input).
- The iteration order of libstdc++ for `std::unordered_map` and `std::unordered_set`
  (unspecified by the C++ standard, deterministic in libstdc++). Measured with the reference
  compiler, as ChArchiveIn::in builds them (`clear`, then `operator[]` or `insert` in
  document order): keys 1, 2, 3, 7, 4 iterate 4, 7, 3, 2, 1; set items 5, 11, 6, 5 iterate
  6, 11, 5. The port keeps 1, 2, 3, 7, 4 and 5, 11, 6. `archive-in.csv` has no case with two
  distinct keys, so no test shows it. A port needs the bucket and rehash policy of
  libstdc++ and its `std::hash` of each key type.
- From the author's list, not started: ChROSMessage, ChROSMessageCodec, ChROSSchema,
  ChROSSubscription, ChROSTFHandler, ChROSPublisher, ChROSManager rows; SynChrono, FMI
  vehicle FMUs, post-processing, OpenSim leftovers.

## Open rows of the lane's audits

Rule used (check-parity has no `--open` on this branch): a row whose Rust or JS cell starts
with `missing` and whose evidence has no `n/a:`. Before the review (2ea80afc): 16, plus the
two invalid `n/a` rows = 18. After: 14 (ChArchiveBinary.h 6, ChArchiveJSON.h 3,
fmi2.ChFmuForgeExport.h 5). Sampled `n/a` rows: destructors, copy of
value types (`new_clone`, copy constructor of ChNameValue) and the shared-memory transport
of ChROSFrame/Channel/Control/NodeProcess/RingBuffer/SharedMemory (replacement named:
rust/src/net) are valid; the two using-declarations were not.

## Claims of the author that were wrong

- "a repeated key, which Rust refuses" was listed as a deviation; RapidJSON's behaviour is
  defined (first member): a defect.
- "container items keep the document order" — std::map sorting and the merge of repeated
  keys are defined by ChArchive.h; only the order of hashing is unspecified.
- "a CDR string with a NUL or invalid UTF-8 is refused (C++ keeps the bytes)" — the C++
  behaviour is defined; the refusal also moved the read position.
- "CDR input at most 4 MiB ... memory.buffer.byteLength below 96 MiB" — false for a read
  of many empty fields (141.75 MiB).
- "every branch" — the colon of the version token had no test.

## What I did not read or run

- Not read line by line: model.rs (read the container, pointer and tag parts), ascii.rs,
  explorer.rs, utils.rs, model_json.rs, wasm/archive_model.rs, fmi_output.rs and
  wasm/fmi_output.rs, opensim.rs, render/symbols.rs and wasm/display.rs (PNG writer), the
  `dot` de-duplication in dense/linear/schur/lanczos/variables/ffrf, archive-model.sh and
  fmi2-visual-shapes.sh, archive_model.rs and fmi2_visual_shapes.rs.
- Hostile Wasm input measured only for ros_cdr_run; archive_model and fmi_output exports
  rely on the author's tests.
- `rust/audit-rows.mjs` ran after the merge and printed no finding.

## Gates and the whole suite

- Before the fix pushes: clippy native and wasm32 with `-D warnings`, `cargo doc` with
  `-D warnings`, the release Wasm build, rustfmt, `node rust/check-parity.mjs`; tests
  archive_in, archive_model, archive_xml, archive_binary, ros_cdr, vsg_display, lib
  `ros::`, `chrono_serialization::`, `json::`, `vehicle_json::`, `wasm::`; Wasm replays
  ros_cdr, archive_in, archive_model, archive_xml, ros_handlers, ros_manager. All passed.
  The last four commits (two audit rewordings, one XML test, one README line) ran the XML
  test and check-parity only, not clippy again.
- On `bb0333e3` (the ChArchiveInXML port merged with the remote lane head `af5fa024`):
  clippy native and wasm32, rustfmt, check-parity; `cargo test --locked --no-fail-fast`
  exit 0, 5513 tests passed, none failed; `package.sh --runtime`; every step of
  `check-wasm.sh`, run apart with two replays at a time: runtime, web test, fuzz self-test
  and 765 replays, all passed. `cargo doc` passed before that merge, not after it.
- Not covered: the commits pushed to the lane after `bb0333e3` (`077eef40`, `dba138ae`,
  `ad8713c6`: CDR bound, ChROSSchema, ChROSMessage and its codec). They are not from this
  review, and the ROS lines under "Not ported" are older than they are.
- CI of PR 328 failed on `af5fa024` in mesh-contact.mjs:52 (`3 !== 2`), as on
  rust-core-system `a561380b`: not from this lane. `331ecc33` of rust-core-system appears
  to be the fix; not checked.
- "Prepare standalone package" of rust.yml: no line uses a module of this lane (grep for
  archive, ros, cdr, xml and fmi in that step found none); CI reaches the lane replays
  through check-wasm.sh, which runs every rust/tests/*.mjs.

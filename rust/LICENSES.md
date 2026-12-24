# Rust distribution licenses

The [Project Chrono license](../LICENSE) applies to the port except where
the following components carry additional or separate terms.

* The scalar intersection test in [intersection.rs](src/geometry/intersection.rs)
  includes work derived from [libccd](libccd-LICENSE).
* The vertical potential-flow implementation incorporates work under the
  [SEA-Stack license](seastack-LICENSE).
* The connected mesh import in [import.rs](src/surface/import.rs) adapts
  tinyobjloader under the [MIT license](tinyobjloader-LICENSE).
* The collision geometry in [src/geometry](src/geometry) adapts parts of Bullet,
  the Stan Melax convex hull and the Open Dynamics Engine box-box test under the
  zlib license, with the credit for Real-Time Collision Detection by Christer
  Ericson. [zlib-NOTICES](zlib-NOTICES) collects the notices and names the files.
* Rust files that follow libraries bundled with Chrono line by line carry their
  terms: V-HACD (BSD-3-Clause), HACDv2 (MIT) with the Newton Game Dynamics mesh
  code (zlib), RapidXml and stb (MIT alternatives of their dual licenses) and
  FlatBuffers ([Apache License 2.0](Apache-2.0.txt)).
  [thirdparty-NOTICES](thirdparty-NOTICES) holds the notices and names the files.
* The separate crate [net](net) (`chrono_net`, native WebRTC) depends on `str0m`
  and the packages that Cargo resolves for it. They are not part of `chrono_rs`.
  [net/LICENSES.md](net/LICENSES.md) lists every package with its licence.
* [ordered.rs](src/linear/ordered.rs) adapts Eigen sparse QR and COLAMD
  under the [Mozilla Public License 2.0](MPL-2.0.txt) and the University
  of Florida notice in that source file. Keep the notices and make the
  covered file, including any modifications, available in source form.

The runtime's LICENSE includes these notices, the Apache License and that Rust file in full. The FMI packages
include it under documentation. For other binary distributions, include
the project and component licenses and the corresponding source of
ordered.rs, or provide access to that source as specified by the MPL.

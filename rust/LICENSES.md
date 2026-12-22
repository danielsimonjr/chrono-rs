# Rust distribution licenses

The [Project Chrono license](../LICENSE) applies to the port except where
the following components carry additional or separate terms.

* The scalar intersection test in [intersection.rs](src/geometry/intersection.rs)
  includes work derived from [libccd](libccd-LICENSE).
* The vertical potential-flow implementation incorporates work under the
  [SEA-Stack license](seastack-LICENSE).
* The separate crate [net](net) (`chrono_net`, native WebRTC) depends on `str0m`
  and the packages that Cargo resolves for it. They are not part of `chrono_rs`.
  [net/LICENSES.md](net/LICENSES.md) lists every package with its licence.
* [ordered.rs](src/linear/ordered.rs) adapts Eigen sparse QR and COLAMD
  under the [Mozilla Public License 2.0](MPL-2.0.txt) and the University
  of Florida notice in that source file. Keep the notices and make the
  covered file, including any modifications, available in source form.

The runtime's LICENSE includes that Rust file in full. The FMI packages
include it under documentation. For other binary distributions, include
the project and component licenses and the corresponding source of
ordered.rs, or provide access to that source as specified by the MPL.

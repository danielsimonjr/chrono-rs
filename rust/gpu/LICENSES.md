# Native GPU crate licenses

The [Project Chrono license](../../LICENSE) applies to `chrono_gpu`. The crate
links `chrono_rs`, so the [licenses of the Rust distribution](../LICENSES.md)
apply to its binaries too.

`wgpu` 31.0.1 is the only direct third-party dependency. It is available
under the MIT license or the Apache License 2.0. [Cargo.lock](Cargo.lock)
pins it with its own dependencies. These have the following terms:

| License | Packages |
| --- | --- |
| MIT or Apache-2.0, some also Zlib or BSD-2-Clause | All packages that this table does not name |
| MIT | Several packages, among them `ordered-float` and `objc2` |
| Apache-2.0 | `codespan-reporting`, `spirv` |
| ISC | `libloading` |
| Zlib | `foldhash` |
| Unicode-3.0 in addition to MIT or Apache-2.0 | `unicode-ident`, used only by the build |

All of them allow redistribution when their notices stay with the binary.
To list the license of each package for every platform, run

```sh
cargo tree --locked --target all -e normal,build --prefix none --format "{p} {l}"
```

in this directory. Repeat this check after each update of `Cargo.lock`. The
drivers for Vulkan, Direct3D 12 or Metal come with the system.

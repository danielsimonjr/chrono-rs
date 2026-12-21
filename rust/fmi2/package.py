"""Package an existing native chrono_rs rlib as a Linux x86-64 co-simulation FMU.

Run after a native build with the same Rust compiler. For example,
python3 rust/fmi2/package.py target/release/libchrono_rs.rlib target/chrono_drive.fmu
"""
from argparse import ArgumentParser
from pathlib import Path
import platform
import subprocess
from tempfile import TemporaryDirectory
from zipfile import ZIP_DEFLATED, ZipFile

here = Path(__file__).resolve().parent
parser = ArgumentParser(description=__doc__)
parser.add_argument("rlib", type=Path)
parser.add_argument("output", type=Path)
args = parser.parse_args()
if (platform.system(), platform.machine()) != ("Linux", "x86_64"):
    parser.error("Requires an x86-64 Linux host")
if args.output.suffix != ".fmu":
    parser.error("Provide an output path ending in .fmu")
with TemporaryDirectory() as tmp:
    binary = Path(tmp) / "chrono_drive.so"
    subprocess.run(["rustc", "--edition", "2021", "--crate-type", "cdylib",
                    "--extern", f"chrono_rs={args.rlib}", "-C", "strip=symbols",
                    str(here / "adapter.rs"), "-o", str(binary)], check=True)
    with ZipFile(args.output, "w", compression=ZIP_DEFLATED) as archive:
        archive.write(here / "modelDescription.xml", "modelDescription.xml")
        archive.write(here.parents[1] / "LICENSE", "documentation/LICENSE")
        archive.write(here.parent / "libccd-LICENSE", "documentation/libccd-LICENSE")
        archive.write(here / "README.md", "documentation/README.md")
        archive.write(binary, "binaries/linux64/chrono_drive.so")
        archive.writestr("resources/", "")

"""Package an existing native chrono_rs rlib as a Linux x86-64 co-simulation FMU.

Run after a native build with the same Rust compiler. For example,
python3 rust/fmi2/package.py target/release/libchrono_rs.rlib target/chrono_drive.fmu
"""
from argparse import ArgumentParser
from pathlib import Path
import platform
import subprocess
from tempfile import TemporaryDirectory
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile

def vehicle_description():
    """Build an FMI 2.0 metadata table in fmi2::vehicle_variables order."""
    root = ET.parse(here / "modelDescription.xml").getroot()
    root.set("guid", "{4b82659e-164d-4d2d-b72b-b71f8cebae1b}")
    root.set("modelName", "Chrono rolling 4WD rig")
    root.set("description", "Free chassis and torque steering with external wheel loads")
    root.find("CoSimulation").set("modelIdentifier", "chrono_vehicle_rig")
    units = root.find("UnitDefinitions")
    for name, powers in [("m", {"m": "1"}), ("m/s", {"m": "1", "s": "-1"}),
                         ("N", {"kg": "1", "m": "1", "s": "-2"}), ("1/s", {"s": "-1"})]:
        ET.SubElement(ET.SubElement(units, "Unit", name=name), "BaseUnit", powers)
    variables = root.find("ModelVariables")
    outputs = root.find("ModelStructure/Outputs")
    variables.clear()
    outputs.clear()

    def add(name, role, unit=None, start=0, **bounds):
        node = ET.SubElement(variables, "ScalarVariable", name=name,
                             valueReference=str(len(variables)), causality=role,
                             variability="fixed" if role == "parameter" else "continuous")
        if role != "input":
            node.set("initial", "exact")
        if role == "output":
            ET.SubElement(outputs, "Unknown", index=str(len(variables)), dependencies="")
        value = ET.SubElement(node, "Real", start=str(start), **bounds)
        if unit:
            value.set("unit", unit)

    wheels = ("wheel_FL", "wheel_FR", "wheel_RL", "wheel_RR")
    add("step_size", "parameter", "s", 0.001)
    add("driveshaft_torque", "input", "Nm")
    add("steering", "input", min="-1", max="1")
    for wheel in wheels:
        for signal, unit in [("point", "m"), ("force", "N"), ("moment", "Nm")]:
            for axis in "xyz":
                add(f"{wheel}.{signal}.{axis}", "input", unit)
    add("driveshaft_speed", "output", "rad/s")
    centers = [(0, 0, .625), (1.5, .875, .375), (1.5, -.875, .375),
               (-1.5, .875, .375), (-1.5, -.875, .375)]
    for part, center in zip(("ref_frame", *wheels), centers):
        chassis = part == "ref_frame"
        for axis, start in zip("xyz", center):
            add(f"{part}.pos.{axis}", "output", "m", start)
        for i in range(4):
            add(f"{part}.rot.e{i}", "output", start=int(i == 0))
        for axis in "xyz":
            add(f"{part}.{'pos_dt' if chassis else 'lin_vel'}.{axis}", "output", "m/s")
        if chassis:
            for i in range(4):
                add(f"{part}.rot_dt.e{i}", "output", "1/s")
        else:
            for axis in "xyz":
                add(f"{part}.ang_vel.{axis}", "output", "rad/s")
    return ET.tostring(root, encoding="utf-8", xml_declaration=True)


here = Path(__file__).resolve().parent
parser = ArgumentParser(description=__doc__)
parser.add_argument("rlib", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("--vehicle", action="store_true", help="package the free rolling vehicle rig")
args = parser.parse_args()
if (platform.system(), platform.machine()) != ("Linux", "x86_64"):
    parser.error("Requires an x86-64 Linux host")
if args.output.suffix != ".fmu":
    parser.error("Provide an output path ending in .fmu")
with TemporaryDirectory() as tmp:
    binary = Path(tmp) / ("chrono_vehicle_rig.so" if args.vehicle else "chrono_drive.so")
    flags = ["--cfg", "fmi_vehicle"] if args.vehicle else []
    subprocess.run(["rustc", *flags, "--edition", "2021", "--crate-type", "cdylib",
                    "--extern", f"chrono_rs={args.rlib}", "-C", "strip=symbols",
                    str(here / "adapter.rs"), "-o", str(binary)], check=True)
    with ZipFile(args.output, "w", compression=ZIP_DEFLATED) as archive:
        if args.vehicle:
            archive.writestr("modelDescription.xml", vehicle_description())
        else:
            archive.write(here / "modelDescription.xml", "modelDescription.xml")
        archive.write(here.parents[1] / "LICENSE", "documentation/LICENSE")
        archive.write(here.parent / "libccd-LICENSE", "documentation/libccd-LICENSE")
        archive.write(here.parent / "seastack-LICENSE", "documentation/seastack-LICENSE")
        archive.write(here.parent / "zlib-NOTICES", "documentation/zlib-NOTICES")
        archive.write(here.parent / "tinyobjloader-LICENSE", "documentation/tinyobjloader-LICENSE")
        archive.write(here.parent / "thirdparty-NOTICES", "documentation/thirdparty-NOTICES")
        archive.write(here.parent / "Apache-2.0.txt", "documentation/Apache-2.0.txt")
        archive.write(here.parent / "MPL-2.0.txt", "documentation/MPL-2.0.txt")
        archive.write(here.parent / "src/linear/ordered.rs", "documentation/ordered.rs")
        archive.write(here / "README.md", "documentation/README.md")
        archive.write(binary, f"binaries/linux64/{binary.name}")
        archive.writestr("resources/", "")

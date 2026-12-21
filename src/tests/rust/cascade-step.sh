#!/usr/bin/env bash
# Usage: bash cascade-step.sh BUILD OUT. Requires Python cadquery-ocp only
# for regeneration. Follows ChCascadeDoc's STEPCAF reader and metre setting.
set -euo pipefail
root=$(sed -n 's/^CMAKE_HOME_DIRECTORY:[^=]*=//p' "${1:?Chrono build directory}/CMakeCache.txt")
mkdir -p "${2:?output directory}"
python3 - "$root/data/cascade/assembly.stp" "$2/cpp.csv" <<'PY'
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDF import TDF_LabelSequence, TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.TopLoc import TopLoc_Location
import sys

doc = TDocStd_Document(TCollection_ExtendedString("XmlXCAF"))
reader = STEPCAFControl_Reader()
if not Interface_Static.SetCVal_s("xstep.cascade.unit", "M"):
    raise RuntimeError("length unit")
if reader.ReadFile(sys.argv[1]) != IFSelect_RetDone or not reader.Transfer(doc):
    raise RuntimeError("STEP read failed")
tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
roots = TDF_LabelSequence()
tool.GetFreeShapes(roots)
paths = []
def visit(label, parent, path):
    ref = TDF_Label()
    part = ref if tool.GetReferredShape_s(label, ref) else label
    name = TDataStd_Name()
    if not part.FindAttribute(TDataStd_Name.GetID_s(), name):
        raise RuntimeError("unnamed part")
    path = path + name.Get().ToExtString()
    paths.append(path)
    world = parent.Multiplied(tool.GetLocation_s(label))
    affine = world.Transformation()
    row = [affine.Value(i,j) for i in range(1,4) for j in range(1,5)]
    shape = tool.GetShape_s(part).Located(world)
    # Both ChCascadeDoc's default integration and a tighter OCCT reference.
    for settings in ((), (1e-12,)):
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props, *settings)
        row += [props.Mass(), *props.CentreOfMass().Coord()]
    print(",".join(map(str,row)), file=out)
    children = TDF_LabelSequence()
    tool.GetComponents_s(part, children)
    for i in range(children.Length()):
        visit(children.Value(i+1), world, path + "/")
with open(sys.argv[2], "w") as out:
    for i in range(roots.Length()):
        visit(roots.Value(i+1), TopLoc_Location(), "")
if paths != ["Assem1","Assem1/body1","Assem1/body2"]:
    raise RuntimeError(paths)
PY

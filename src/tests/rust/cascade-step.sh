#!/usr/bin/env bash
# Usage: bash cascade-step.sh BUILD OUT. Requires Python cadquery-ocp only
# for regeneration. Follows ChCascadeDoc's STEPCAF reader and metre setting.
set -euo pipefail
root=$(sed -n 's/^CMAKE_HOME_DIRECTORY:[^=]*=//p' "${1:?Chrono build directory}/CMakeCache.txt")
mkdir -p "${2:?output directory}"
python3 - "$root/data/cascade/assembly.stp" "$2/cpp.csv" "$2/inertia.csv" "$2/tessellation.csv" <<'PY'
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
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Pnt, gp_Dir, gp_Lin
from OCP.BRepMesh import BRepMesh_IncrementalMesh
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
def triangulate(part, index):
    # Axial rays through bores, planar material, chamfers, fillet and slot.
    tests = {
        1: [(.001234,.12), (.026543,.121234), (.02056,.120723),
            (.06647,.01787), (.004728,.09214)],
        2: [(.001234,-.100969), (.02456,-.100151), (.0205,-.100113),
            (.01742,.049075), (.0285,.049875), (.0059,-.009441)]
    }
    ray = IntCurvesFace_ShapeIntersector()
    ray.Load(part, 1e-10)
    # Reproduce demo_CAS_stepfile.cpp settings then resolve a finer
    # approximation. Compute properties from the triangulations themselves.
    properties = []
    for chord, angle in ((.05 if index == 1 else .02, .5), (.000002, .03)):
        mesh = BRepMesh_IncrementalMesh(part, chord, False, angle, False)
        if not mesh.IsDone():
            raise RuntimeError("OCCT tessellation failed")
        volume = GProp_GProps()
        area = GProp_GProps()
        BRepGProp.VolumeProperties_s(part, volume, False, False, True)
        BRepGProp.SurfaceProperties_s(part, area, False, True)
        properties += [volume.Mass(), area.Mass()]
    for x, z in tests[index]:
        ray.Perform(gp_Lin(gp_Pnt(x, 0, z), gp_Dir(0, 1, 0)), -1., 1.)
        if not ray.IsDone() or ray.NbPnt() not in (0, 2):
            raise RuntimeError("Unexpected intersections")
        hits = sorted(ray.WParameter(j+1) for j in range(ray.NbPnt()))
        row = [index, x, z, len(hits), *(hits or [0, 0]), *properties]
        print(",".join(map(str, row)), file=mesh_out)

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
    # demo_CAS_stepfile.cpp uses 1000 kg/m^3. ChBodyEasyCascade::Init
    # resets the instance placement for its centroid and full inertia.
    density = 1000.
    mass = [density]
    for placed in (shape, shape.Located(TopLoc_Location())):
        for settings in ((), (1e-12,)):
            props = GProp_GProps()
            BRepGProp.VolumeProperties_s(placed, props, *settings)
            tensor = props.MatrixOfInertia()
            mass += [density * props.Mass(), *props.CentreOfMass().Coord()]
            mass += [density * tensor.Value(i, j) for i in range(1, 4) for j in range(1, 4)]
            mass += sorted(density * v for v in props.PrincipalProperties().Moments())
    print(",".join(map(str, mass)), file=inertia)
    # Both ChCascadeDoc's default integration and a tighter OCCT reference.
    for settings in ((), (1e-12,)):
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(shape, props, *settings)
        row += [props.Mass(), *props.CentreOfMass().Coord()]
    print(",".join(map(str,row)), file=out)
    if len(paths) > 1:
        triangulate(shape.Located(TopLoc_Location()), len(paths)-1)
    children = TDF_LabelSequence()
    tool.GetComponents_s(part, children)
    for i in range(children.Length()):
        visit(children.Value(i+1), world, path + "/")
with open(sys.argv[2], "w") as out, open(sys.argv[3], "w") as inertia, open(sys.argv[4], "w") as mesh_out:
    for i in range(roots.Length()):
        visit(roots.Value(i+1), TopLoc_Location(), "")
if paths != ["Assem1","Assem1/body1","Assem1/body2"]:
    raise RuntimeError(paths)
PY

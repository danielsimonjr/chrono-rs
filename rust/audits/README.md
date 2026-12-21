# C++ declaration reviews

These counts cover only the entries in the linked audits. A header may
declare more than one class. The thermal review covers the scalar element
ChElementTetraCorot_4_P. A shared operation or a partial counterpart may
stand in for several overloads. Read the evidence column for limitations.

Each gap column counts entries marked `missing` in that field. They overlap.
A gap can describe a C++ storage or lifetime interface. An entry without
test evidence can still have an implementation.

| Header | Reviewed | Rust gaps | JavaScript gaps | No test evidence |
| --- | ---: | ---: | ---: | ---: |
| [ChBezierCurve.h](ChBezierCurve.h.tsv) | 25 | 0 | 0 | 0 |
| [ChCoordsys.h](ChCoordsys.h.tsv) | 49 | 1 | 1 | 1 |
| [ChCubicSpline.h](ChCubicSpline.h.tsv) | 7 | 0 | 0 | 0 |
| [ChFrame.h](ChFrame.h.tsv) | 65 | 1 | 1 | 2 |
| [ChFrameMoving.h](ChFrameMoving.h.tsv) | 72 | 0 | 0 | 1 |
| [ChMatrix33.h](ChMatrix33.h.tsv) | 36 | 2 | 2 | 2 |
| [ChMatrixMBD.h](ChMatrixMBD.h.tsv) | 31 | 0 | 0 | 0 |
| [ChQuadrature.h](ChQuadrature.h.tsv) | 27 | 4 | 4 | 4 |
| [ChQuaternion.h](ChQuaternion.h.tsv) | 130 | 6 | 6 | 6 |
| [ChRandom.h](ChRandom.h.tsv) | 36 | 6 | 6 | 6 |
| [ChRotation.h](ChRotation.h.tsv) | 25 | 0 | 0 | 0 |
| [ChTensors.h](ChTensors.h.tsv) | 67 | 1 | 1 | 1 |
| [ChVector2.h](ChVector2.h.tsv) | 75 | 6 | 6 | 6 |
| [ChVector3.h](ChVector3.h.tsv) | 99 | 12 | 12 | 12 |
| [ChElementTetraCorot_4.h](ChElementTetraCorot_4.h.tsv) | 35 | 9 | 9 | 9 |
| [ChFunctionBase.h](ChFunctionBase.h.tsv) | 26 | 5 | 5 | 5 |
| [ChTriangleMeshConnected.h](ChTriangleMeshConnected.h.tsv) | 62 | 35 | 35 | 35 |
| [ChShaft.h](ChShaft.h.tsv) | 62 | 20 | 20 | 20 |
| [ChShaftsClutch.h](ChShaftsClutch.h.tsv) | 41 | 11 | 11 | 11 |
| [ChShaftsGear.h](ChShaftsGear.h.tsv) | 37 | 8 | 8 | 8 |
| [ChShaftsGearbox.h](ChShaftsGearbox.h.tsv) | 32 | 11 | 11 | 11 |
| [ChShaftsGearboxAngled.h](ChShaftsGearboxAngled.h.tsv) | 35 | 12 | 12 | 12 |
| [ChShaftsPlanetary.h](ChShaftsPlanetary.h.tsv) | 40 | 12 | 12 | 12 |
| [ChSolverADMM.h](ChSolverADMM.h.tsv) | 34 | 1 | 1 | 1 |
| [ChSolverBB.h](ChSolverBB.h.tsv) | 11 | 0 | 0 | 0 |
| **All reviewed declarations** | 1159 | 163 | 163 | 165 |

Run `node rust/check-parity.mjs --declarations > declarations.csv` to
export all entries. Update the TSV files and run `node rust/check-parity.mjs --write`
to regenerate this report. See the [source inventory](../PARITY_SOURCES.md#files-and-declarations)
for the file and area tracking rules.

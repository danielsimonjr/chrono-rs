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
| [ChCoordsys.h](ChCoordsys.h.tsv) | 49 | 2 | 2 | 2 |
| [ChFrame.h](ChFrame.h.tsv) | 65 | 2 | 2 | 7 |
| [ChFrameMoving.h](ChFrameMoving.h.tsv) | 72 | 0 | 0 | 3 |
| [ChQuadrature.h](ChQuadrature.h.tsv) | 27 | 4 | 4 | 4 |
| [ChQuaternion.h](ChQuaternion.h.tsv) | 130 | 7 | 7 | 7 |
| [ChRotation.h](ChRotation.h.tsv) | 25 | 0 | 0 | 0 |
| [ChVector2.h](ChVector2.h.tsv) | 75 | 7 | 7 | 15 |
| [ChVector3.h](ChVector3.h.tsv) | 99 | 13 | 13 | 25 |
| [ChElementTetraCorot_4.h](ChElementTetraCorot_4.h.tsv) | 35 | 9 | 9 | 9 |
| [ChShaftsClutch.h](ChShaftsClutch.h.tsv) | 41 | 11 | 11 | 11 |
| [ChShaftsGearbox.h](ChShaftsGearbox.h.tsv) | 32 | 11 | 11 | 11 |
| [ChShaftsGearboxAngled.h](ChShaftsGearboxAngled.h.tsv) | 35 | 12 | 12 | 12 |
| [ChSolverADMM.h](ChSolverADMM.h.tsv) | 34 | 1 | 1 | 1 |
| **All reviewed declarations** | 719 | 79 | 79 | 107 |

Run `node rust/check-parity.mjs --declarations > declarations.csv` to
export all entries. Update the TSV files and run `node rust/check-parity.mjs --write`
to regenerate this report. See the [source inventory](../PARITY_SOURCES.md#files-and-declarations)
for the file and area tracking rules.

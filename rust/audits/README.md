# C++ declaration reviews

These counts cover only the entries in the linked audits. A header may
declare more than one class. The thermal review covers the scalar element
ChElementTetraCorot_4_P. A shared operation or a partial counterpart may
stand in for several overloads. Read the evidence column for limitations.

Each entry has three columns: the Rust item, the JavaScript item and the
test. A column is **open** when its cell starts with `missing`, names an
absent item, or (for the test) names only tests marked `(not named)` or
tests that never name the item. It is **not applicable** (n/a) when the
cell reads `missing — n/a: REASON`: the entry has no meaning outside C++,
such as a destructor or the handle of a replaced back-end. Otherwise it
is **closed**. An entry is open when one of its columns is open, n/a when
all three are, and closed otherwise. The column cells give open / n/a /
closed; the shares give the closed entries of the applicable ones.
`node rust/check-parity.mjs --open [FOLDER]` lists the open entries, and
`node rust/check-parity.mjs --rows` lists the entries that name an absent
item or a test that never names the item.

Individual audits cover 1505 headers and 100 CUDA files. Other source audits: 1. Embedded library folder audits: 1.

## Rust references

Each Rust cell with an implementation claim counts once. The categories describe
the form of the evidence and do not change the coverage denominator. The checker
validates names in `rust/src` and checks file existence for other crates.
A reference to a whole module needs a reason after ` — module-wide: `.
A missing reason or an invalid name reopens the Rust column.

| Named items only | Modules only | Mixed items and modules | Outside rust/src |
| ---: | ---: | ---: | ---: |
| 28137 | 2 | 0 | 3 |

| Source | Line | Reference | Rationale |
| --- | --- | --- | --- |
| [src/chrono_fsi/ChApiFsi.h](ChApiFsi.h.tsv) | 25 | Modules only | FSI symbols use Rust pub visibility across the crate |
| [src/chrono_parsers/ChApiParsers.h](ChApiParsers.h.tsv) | 47 | Modules only | the C++ parsers namespace groups four independent public Rust modules |

## Open entries by C++ folder

| C++ folder | Audits | Entries | Open | N/A | Closed | Closed of applicable |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| src/chrono | 1 | 1 | 0 | 1 | 0 | — |
| src/chrono/assets | 27 | 538 | 0 | 25 | 513 | 100.0% |
| src/chrono/collision | 25 | 425 | 0 | 34 | 391 | 100.0% |
| src/chrono/collision/bullet | 3 | 109 | 0 | 42 | 67 | 100.0% |
| src/chrono/collision/multicore | 8 | 274 | 0 | 7 | 267 | 100.0% |
| src/chrono/core | 28 | 1010 | 0 | 98 | 912 | 100.0% |
| src/chrono/fea | 88 | 3231 | 0 | 181 | 3050 | 100.0% |
| src/chrono/fea/multiphysics | 38 | 937 | 0 | 60 | 877 | 100.0% |
| src/chrono/functions | 33 | 625 | 0 | 93 | 532 | 100.0% |
| src/chrono/geometry | 30 | 698 | 0 | 26 | 672 | 100.0% |
| src/chrono/gpu | 2 | 154 | 0 | 154 | 0 | — |
| src/chrono/input_output | 11 | 214 | 0 | 2 | 212 | 100.0% |
| src/chrono/multicore_math | 12 | 524 | 0 | 307 | 217 | 100.0% |
| src/chrono/particlefactory | 9 | 170 | 0 | 7 | 163 | 100.0% |
| src/chrono/physics | 110 | 3605 | 1 | 626 | 2978 | 99.97% |
| src/chrono/serialization | 7 | 417 | 0 | 15 | 402 | 100.0% |
| src/chrono/solver | 48 | 816 | 0 | 71 | 745 | 100.0% |
| src/chrono/timestepper | 8 | 316 | 0 | 3 | 313 | 100.0% |
| src/chrono/utils | 18 | 658 | 0 | 95 | 563 | 100.0% |
| src/chrono_cascade | 7 | 35 | 0 | 11 | 24 | 100.0% |
| src/chrono_dem | 2 | 44 | 0 | 11 | 33 | 100.0% |
| src/chrono_dem/gpu | 10 | 92 | 0 | 31 | 61 | 100.0% |
| src/chrono_dem/physics | 4 | 187 | 0 | 15 | 172 | 100.0% |
| src/chrono_dem/utils | 3 | 9 | 0 | 0 | 9 | 100.0% |
| src/chrono_dem/visualization | 1 | 41 | 0 | 5 | 36 | 100.0% |
| src/chrono_fmi | 2 | 30 | 0 | 2 | 28 | 100.0% |
| src/chrono_fmi/fmi2 | 2 | 49 | 0 | 2 | 47 | 100.0% |
| src/chrono_fmi/fmi3 | 2 | 25 | 0 | 1 | 24 | 100.0% |
| src/chrono_fsi | 6 | 132 | 0 | 1 | 131 | 100.0% |
| src/chrono_fsi/sph | 9 | 371 | 0 | 9 | 362 | 100.0% |
| src/chrono_fsi/sph/math | 5 | 411 | 0 | 297 | 114 | 100.0% |
| src/chrono_fsi/sph/physics | 21 | 638 | 0 | 122 | 516 | 100.0% |
| src/chrono_fsi/sph/utils | 6 | 134 | 0 | 64 | 70 | 100.0% |
| src/chrono_fsi/sph/visualization | 1 | 106 | 0 | 19 | 87 | 100.0% |
| src/chrono_fsi/tdpf | 4 | 52 | 0 | 3 | 49 | 100.0% |
| src/chrono_fsi/tdpf/impl | 1 | 6 | 0 | 1 | 5 | 100.0% |
| src/chrono_fsi/tdpf/visualization | 1 | 34 | 0 | 8 | 26 | 100.0% |
| src/chrono_irrlicht | 12 | 347 | 0 | 323 | 24 | 100.0% |
| src/chrono_modal | 3 | 152 | 0 | 23 | 129 | 100.0% |
| src/chrono_models | 1 | 4 | 0 | 4 | 0 | — |
| src/chrono_models/robot | 1 | 21 | 0 | 3 | 18 | 100.0% |
| src/chrono_models/robot/copters | 2 | 46 | 0 | 1 | 45 | 100.0% |
| src/chrono_models/robot/curiosity | 1 | 89 | 0 | 0 | 89 | 100.0% |
| src/chrono_models/robot/industrial | 10 | 170 | 0 | 10 | 160 | 100.0% |
| src/chrono_models/robot/robosimian | 2 | 120 | 0 | 0 | 120 | 100.0% |
| src/chrono_models/robot/turtlebot | 1 | 77 | 0 | 9 | 68 | 100.0% |
| src/chrono_models/robot/viper | 1 | 109 | 0 | 12 | 97 | 100.0% |
| src/chrono_models/vehicle | 1 | 1 | 0 | 0 | 1 | 100.0% |
| src/chrono_models/vehicle/artcar | 13 | 175 | 0 | 15 | 160 | 100.0% |
| src/chrono_models/vehicle/bmw | 18 | 181 | 0 | 17 | 164 | 100.0% |
| src/chrono_models/vehicle/citybus | 17 | 219 | 0 | 17 | 202 | 100.0% |
| src/chrono_models/vehicle/duro | 14 | 189 | 0 | 15 | 174 | 100.0% |
| src/chrono_models/vehicle/feda | 16 | 211 | 0 | 16 | 195 | 100.0% |
| src/chrono_models/vehicle/gator | 17 | 157 | 0 | 17 | 140 | 100.0% |
| src/chrono_models/vehicle/gclass | 14 | 134 | 0 | 16 | 118 | 100.0% |
| src/chrono_models/vehicle/generic | 4 | 34 | 0 | 4 | 30 | 100.0% |
| src/chrono_models/vehicle/generic/brake | 2 | 7 | 0 | 2 | 5 | 100.0% |
| src/chrono_models/vehicle/generic/driveline | 3 | 25 | 0 | 3 | 22 | 100.0% |
| src/chrono_models/vehicle/generic/powertrain | 6 | 38 | 0 | 3 | 35 | 100.0% |
| src/chrono_models/vehicle/generic/steering | 2 | 22 | 0 | 2 | 20 | 100.0% |
| src/chrono_models/vehicle/generic/suspension | 8 | 248 | 0 | 11 | 237 | 100.0% |
| src/chrono_models/vehicle/generic/tire | 7 | 58 | 0 | 7 | 51 | 100.0% |
| src/chrono_models/vehicle/hmmwv | 6 | 81 | 1 | 7 | 73 | 98.6% |
| src/chrono_models/vehicle/hmmwv/brake | 2 | 7 | 0 | 2 | 5 | 100.0% |
| src/chrono_models/vehicle/hmmwv/driveline | 3 | 25 | 0 | 3 | 22 | 100.0% |
| src/chrono_models/vehicle/hmmwv/powertrain | 6 | 31 | 0 | 5 | 26 | 100.0% |
| src/chrono_models/vehicle/hmmwv/steering | 3 | 38 | 0 | 3 | 35 | 100.0% |
| src/chrono_models/vehicle/hmmwv/suspension | 2 | 86 | 0 | 4 | 82 | 100.0% |
| src/chrono_models/vehicle/hmmwv/tire | 9 | 81 | 0 | 9 | 72 | 100.0% |
| src/chrono_models/vehicle/jeep | 15 | 133 | 0 | 15 | 118 | 100.0% |
| src/chrono_models/vehicle/kraz | 18 | 184 | 0 | 18 | 166 | 100.0% |
| src/chrono_models/vehicle/m113 | 9 | 128 | 0 | 14 | 114 | 100.0% |
| src/chrono_models/vehicle/m113/driveline | 2 | 9 | 0 | 2 | 7 | 100.0% |
| src/chrono_models/vehicle/m113/powertrain | 6 | 33 | 0 | 5 | 28 | 100.0% |
| src/chrono_models/vehicle/m113/sprocket | 3 | 69 | 0 | 9 | 60 | 100.0% |
| src/chrono_models/vehicle/m113/track_assembly | 4 | 17 | 0 | 0 | 17 | 100.0% |
| src/chrono_models/vehicle/m113/track_shoe | 4 | 76 | 0 | 4 | 72 | 100.0% |
| src/chrono_models/vehicle/man | 17 | 202 | 0 | 9 | 193 | 100.0% |
| src/chrono_models/vehicle/man/powertrain | 8 | 28 | 0 | 0 | 28 | 100.0% |
| src/chrono_models/vehicle/man/suspension | 5 | 119 | 0 | 5 | 114 | 100.0% |
| src/chrono_models/vehicle/man/tire | 3 | 24 | 0 | 0 | 24 | 100.0% |
| src/chrono_models/vehicle/marder | 14 | 168 | 0 | 22 | 146 | 100.0% |
| src/chrono_models/vehicle/marder/powertrain | 6 | 33 | 0 | 5 | 28 | 100.0% |
| src/chrono_models/vehicle/mrole/driveline | 6 | 50 | 0 | 6 | 44 | 100.0% |
| src/chrono_models/vehicle/mrole | 15 | 246 | 0 | 22 | 224 | 100.0% |
| src/chrono_models/vehicle/mrole/powertrain | 5 | 29 | 0 | 4 | 25 | 100.0% |
| src/chrono_models/vehicle/mtv | 24 | 319 | 0 | 26 | 293 | 100.0% |
| src/chrono_models/vehicle/mtv/powertrain | 6 | 33 | 0 | 5 | 28 | 100.0% |
| src/chrono_models/vehicle/sedan | 17 | 174 | 0 | 17 | 157 | 100.0% |
| src/chrono_models/vehicle/uaz | 20 | 300 | 0 | 23 | 277 | 100.0% |
| src/chrono_models/vehicle/unimog | 17 | 193 | 0 | 16 | 177 | 100.0% |
| src/chrono_multicore | 6 | 294 | 0 | 64 | 230 | 100.0% |
| src/chrono_multicore/collision | 4 | 43 | 0 | 11 | 32 | 100.0% |
| src/chrono_multicore/constraints | 3 | 50 | 0 | 4 | 46 | 100.0% |
| src/chrono_multicore/physics | 3 | 233 | 0 | 5 | 228 | 100.0% |
| src/chrono_multicore/solver | 2 | 127 | 0 | 53 | 74 | 100.0% |
| src/chrono_multicore/visualization | 1 | 50 | 0 | 21 | 29 | 100.0% |
| src/chrono_mumps | 3 | 31 | 0 | 18 | 13 | 100.0% |
| src/chrono_pardisomkl | 2 | 14 | 0 | 8 | 6 | 100.0% |
| src/chrono_parsers | 5 | 508 | 0 | 467 | 41 | 100.0% |
| src/chrono_parsers/urdf | 2 | 45 | 0 | 10 | 35 | 100.0% |
| src/chrono_parsers/yaml | 8 | 207 | 3 | 8 | 196 | 98.5% |
| src/chrono_peridynamics | 9 | 257 | 0 | 55 | 202 | 100.0% |
| src/chrono_postprocess | 5 | 148 | 0 | 4 | 144 | 100.0% |
| src/chrono_precice | 5 | 288 | 0 | 16 | 272 | 100.0% |
| src/chrono_ros | 9 | 101 | 0 | 13 | 88 | 100.0% |
| src/chrono_ros/core | 6 | 162 | 0 | 17 | 145 | 100.0% |
| src/chrono_ros/core/transport | 3 | 3 | 0 | 3 | 0 | — |
| src/chrono_ros/handlers | 3 | 22 | 0 | 0 | 22 | 100.0% |
| src/chrono_ros/handlers/robot | 1 | 5 | 0 | 0 | 5 | 100.0% |
| src/chrono_ros/handlers/robot/viper | 1 | 5 | 0 | 0 | 5 | 100.0% |
| src/chrono_ros/handlers/sensor | 8 | 49 | 0 | 0 | 49 | 100.0% |
| src/chrono_ros/handlers/vehicle | 1 | 5 | 0 | 0 | 5 | 100.0% |
| src/chrono_ros/node | 1 | 1 | 0 | 0 | 1 | 100.0% |
| src/chrono_ros/tests_dev | 1 | 11 | 0 | 11 | 0 | — |
| src/chrono_sensor | 5 | 135 | 0 | 14 | 121 | 100.0% |
| src/chrono_sensor/cuda | 26 | 148 | 0 | 30 | 118 | 100.0% |
| src/chrono_sensor/filters | 28 | 406 | 0 | 132 | 274 | 100.0% |
| src/chrono_sensor/metal | 13 | 115 | 0 | 77 | 38 | 100.0% |
| src/chrono_sensor/metal/shaders | 2 | 23 | 0 | 21 | 2 | 100.0% |
| src/chrono_sensor/optix | 9 | 196 | 0 | 128 | 68 | 100.0% |
| src/chrono_sensor/optix/shaders | 35 | 134 | 0 | 116 | 18 | 100.0% |
| src/chrono_sensor/sensors | 18 | 425 | 0 | 55 | 370 | 100.0% |
| src/chrono_sensor/utils | 7 | 83 | 0 | 10 | 73 | 100.0% |
| src/chrono_sensor/vulkan | 7 | 75 | 0 | 53 | 22 | 100.0% |
| src/chrono_swig/chrono_csharp | 1 | 1 | 0 | 1 | 0 | — |
| src/chrono_swig/interface/core | 1 | 22 | 0 | 2 | 20 | 100.0% |
| src/chrono_synchrono | 2 | 43 | 0 | 4 | 39 | 100.0% |
| src/chrono_synchrono/agent | 7 | 102 | 0 | 6 | 96 | 100.0% |
| src/chrono_synchrono/communication | 1 | 15 | 0 | 1 | 14 | 100.0% |
| src/chrono_synchrono/communication/dds | 5 | 70 | 0 | 70 | 0 | — |
| src/chrono_synchrono/communication/dds/idl | 2 | 40 | 0 | 40 | 0 | — |
| src/chrono_synchrono/communication/mpi | 1 | 16 | 0 | 7 | 9 | 100.0% |
| src/chrono_synchrono/controller | 1 | 9 | 0 | 0 | 9 | 100.0% |
| src/chrono_synchrono/controller/driver | 1 | 22 | 0 | 1 | 21 | 100.0% |
| src/chrono_synchrono/flatbuffer | 1 | 15 | 0 | 3 | 12 | 100.0% |
| src/chrono_synchrono/flatbuffer/message | 13 | 780 | 0 | 98 | 682 | 100.0% |
| src/chrono_synchrono/utils | 3 | 18 | 0 | 1 | 17 | 100.0% |
| src/chrono_vehicle | 15 | 393 | 0 | 64 | 329 | 100.0% |
| src/chrono_vehicle/chassis | 10 | 81 | 0 | 12 | 69 | 100.0% |
| src/chrono_vehicle/cosim | 7 | 91 | 0 | 0 | 91 | 100.0% |
| src/chrono_vehicle/cosim/mbs | 5 | 97 | 2 | 4 | 91 | 97.8% |
| src/chrono_vehicle/cosim/terrain | 6 | 155 | 0 | 12 | 143 | 100.0% |
| src/chrono_vehicle/cosim/tire | 3 | 31 | 0 | 4 | 27 | 100.0% |
| src/chrono_vehicle/driver | 7 | 134 | 0 | 9 | 125 | 100.0% |
| src/chrono_vehicle/fmi/cosim/fmu2_force_element_tire | 1 | 8 | 0 | 0 | 8 | 100.0% |
| src/chrono_vehicle/fmi/cosim/fmu2_path_follower_driver | 1 | 17 | 0 | 4 | 13 | 100.0% |
| src/chrono_vehicle/fmi/cosim/fmu2_powertrain | 1 | 7 | 0 | 0 | 7 | 100.0% |
| src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle | 1 | 14 | 0 | 3 | 11 | 100.0% |
| src/chrono_vehicle/fmi/cosim/fmu2_wheeled_vehicle_ptrain | 1 | 8 | 0 | 0 | 8 | 100.0% |
| src/chrono_vehicle/fmi/modex/fmu2_path_follower_driver | 1 | 12 | 0 | 1 | 11 | 100.0% |
| src/chrono_vehicle/powertrain | 14 | 139 | 0 | 13 | 126 | 100.0% |
| src/chrono_vehicle/terrain | 13 | 244 | 0 | 33 | 211 | 100.0% |
| src/chrono_vehicle/terrain/gpu | 2 | 28 | 0 | 21 | 7 | 100.0% |
| src/chrono_vehicle/tracked_vehicle | 12 | 273 | 0 | 25 | 248 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/brake | 4 | 27 | 0 | 4 | 23 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/driveline | 4 | 41 | 0 | 4 | 37 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/idler | 4 | 56 | 0 | 4 | 52 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/sprocket | 6 | 81 | 0 | 6 | 75 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/suspension | 4 | 60 | 0 | 4 | 56 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/test_rig | 7 | 74 | 0 | 21 | 53 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/track_assembly | 10 | 96 | 0 | 10 | 86 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/track_shoe | 10 | 192 | 0 | 10 | 182 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/track_wheel | 4 | 36 | 0 | 4 | 32 | 100.0% |
| src/chrono_vehicle/tracked_vehicle/vehicle | 1 | 6 | 1 | 1 | 4 | 80.0% |
| src/chrono_vehicle/utils | 5 | 100 | 0 | 1 | 99 | 100.0% |
| src/chrono_vehicle/visualization | 3 | 34 | 0 | 34 | 0 | — |
| src/chrono_vehicle/wheeled_vehicle | 14 | 239 | 0 | 25 | 214 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/antirollbar | 2 | 43 | 0 | 2 | 41 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/brake | 4 | 41 | 0 | 5 | 36 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/driveline | 10 | 103 | 0 | 10 | 93 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/steering | 7 | 161 | 0 | 7 | 154 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/subchassis | 2 | 41 | 0 | 2 | 39 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/suspension | 48 | 1245 | 0 | 30 | 1215 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/test_rig | 7 | 137 | 0 | 20 | 117 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/tire | 23 | 420 | 0 | 28 | 392 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/vehicle | 2 | 14 | 0 | 2 | 12 | 100.0% |
| src/chrono_vehicle/wheeled_vehicle/wheel | 1 | 13 | 0 | 1 | 12 | 100.0% |
| src/chrono_vsg | 4 | 133 | 0 | 133 | 0 | — |
| src/chrono_vsg/impl | 9 | 79 | 0 | 79 | 0 | — |
| src/chrono_vsg/plugins | 3 | 53 | 0 | 0 | 53 | 100.0% |
| src/chrono_vsg/utils | 4 | 85 | 0 | 62 | 23 | 100.0% |
| **All folders** | 1607 | 33762 | 8 | 5611 | 28143 | 99.97% |

## Entries by source

| Source | Entries | Open | N/A | Closed | Rust open / n/a / closed | JavaScript open / n/a / closed | Tests open / n/a / closed | Rust closed | JavaScript closed | Tests closed |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| [ChCorePCH.h](ChCorePCH.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChCamera.h](ChCamera.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChColor.h](ChColor.h.tsv) | 14 | 0 | 2 | 12 | 0 / 2 / 12 | 0 / 2 / 12 | 0 / 2 / 12 | 100.0% | 100.0% | 100.0% |
| [ChColormap.h](ChColormap.h.tsv) | 13 | 0 | 0 | 13 | 0 / 0 / 13 | 0 / 0 / 13 | 0 / 0 / 13 | 100.0% | 100.0% | 100.0% |
| [ChGlyphs.h](ChGlyphs.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChTexture.h](ChTexture.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChVisualBSDFType.h](ChVisualBSDFType.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChVisualMaterial.h](ChVisualMaterial.h.tsv) | 72 | 0 | 0 | 72 | 0 / 0 / 72 | 0 / 0 / 72 | 0 / 0 / 72 | 100.0% | 100.0% | 100.0% |
| [ChVisualModel.h](ChVisualModel.h.tsv) | 30 | 0 | 2 | 28 | 0 / 2 / 28 | 0 / 2 / 28 | 0 / 2 / 28 | 100.0% | 100.0% | 100.0% |
| [ChVisualShape.h](ChVisualShape.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeBarrel.h](ChVisualShapeBarrel.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeBox.h](ChVisualShapeBox.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeCapsule.h](ChVisualShapeCapsule.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeCone.h](ChVisualShapeCone.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeCylinder.h](ChVisualShapeCylinder.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeEllipsoid.h](ChVisualShapeEllipsoid.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeFEA.h](ChVisualShapeFEA.h.tsv) | 25 | 0 | 0 | 25 | 0 / 0 / 25 | 0 / 0 / 25 | 0 / 0 / 25 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeLine.h](ChVisualShapeLine.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeModelFile.h](ChVisualShapeModelFile.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapePath.h](ChVisualShapePath.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapePointPoint.h](ChVisualShapePointPoint.h.tsv) | 15 | 0 | 0 | 15 | 0 / 0 / 15 | 0 / 0 / 15 | 0 / 0 / 15 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeRoundedBox.h](ChVisualShapeRoundedBox.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeRoundedCylinder.h](ChVisualShapeRoundedCylinder.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeSphere.h](ChVisualShapeSphere.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeSurface.h](ChVisualShapeSurface.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeTriangleMesh.h](ChVisualShapeTriangleMesh.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapes.h](ChVisualShapes.h.tsv) | 16 | 0 | 0 | 16 | 0 / 0 / 16 | 0 / 0 / 16 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [ChVisualSystem.h](ChVisualSystem.h.tsv) | 74 | 0 | 3 | 71 | 0 / 3 / 71 | 0 / 3 / 71 | 0 / 3 / 71 | 100.0% | 100.0% | 100.0% |
| [ChCollisionInfo.h](ChCollisionInfo.h.tsv) | 16 | 0 | 0 | 16 | 0 / 0 / 16 | 0 / 0 / 16 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [ChCollisionModel.h](ChCollisionModel.h.tsv) | 45 | 0 | 7 | 38 | 0 / 7 / 38 | 0 / 7 / 38 | 0 / 7 / 38 | 100.0% | 100.0% | 100.0% |
| [ChCollisionPair.h](ChCollisionPair.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShape.h](ChCollisionShape.h.tsv) | 37 | 0 | 1 | 36 | 0 / 1 / 36 | 0 / 1 / 36 | 0 / 1 / 36 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeArc2D.h](ChCollisionShapeArc2D.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeBarrel.h](ChCollisionShapeBarrel.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeBox.h](ChCollisionShapeBox.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeCapsule.h](ChCollisionShapeCapsule.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeCone.h](ChCollisionShapeCone.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeConnectedTriangle.h](ChCollisionShapeConnectedTriangle.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeConvexHull.h](ChCollisionShapeConvexHull.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeCylinder.h](ChCollisionShapeCylinder.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeEllipsoid.h](ChCollisionShapeEllipsoid.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapePath2D.h](ChCollisionShapePath2D.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapePoint.h](ChCollisionShapePoint.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeRoundedBox.h](ChCollisionShapeRoundedBox.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeRoundedCylinder.h](ChCollisionShapeRoundedCylinder.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeSegment.h](ChCollisionShapeSegment.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeSegment2D.h](ChCollisionShapeSegment2D.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeSphere.h](ChCollisionShapeSphere.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeTriangle.h](ChCollisionShapeTriangle.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapeTriangleMesh.h](ChCollisionShapeTriangleMesh.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChCollisionShapes.h](ChCollisionShapes.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChCollisionSystem.h](ChCollisionSystem.h.tsv) | 57 | 0 | 6 | 51 | 0 / 6 / 51 | 0 / 6 / 51 | 0 / 6 / 51 | 100.0% | 100.0% | 100.0% |
| [ChConvexDecomposition.h](ChConvexDecomposition.h.tsv) | 36 | 0 | 3 | 33 | 0 / 3 / 33 | 0 / 3 / 33 | 0 / 3 / 33 | 100.0% | 100.0% | 100.0% |
| [(folder)](bullet.folder.tsv) | 74 | 0 | 40 | 34 | 0 / 40 / 34 | 0 / 40 / 34 | 0 / 40 / 34 | 100.0% | 100.0% | 100.0% |
| [ChCollisionSystemBullet.h](ChCollisionSystemBullet.h.tsv) | 23 | 0 | 2 | 21 | 0 / 2 / 21 | 0 / 2 / 21 | 0 / 2 / 21 | 100.0% | 100.0% | 100.0% |
| [ChCollisionUtilsBullet.h](ChCollisionUtilsBullet.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChBroadphase.h](ChBroadphase.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChCollisionData.h](ChCollisionData.h.tsv) | 47 | 0 | 0 | 47 | 0 / 0 / 47 | 0 / 0 / 47 | 0 / 0 / 47 | 100.0% | 100.0% | 100.0% |
| [ChCollisionModelMulticore.h](ChCollisionModelMulticore.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChCollisionSystemMulticore.h](ChCollisionSystemMulticore.h.tsv) | 36 | 0 | 0 | 36 | 0 / 0 / 36 | 0 / 0 / 36 | 0 / 0 / 36 | 100.0% | 100.0% | 100.0% |
| [ChCollisionUtils.h](ChCollisionUtils.h.tsv) | 61 | 0 | 0 | 61 | 0 / 0 / 61 | 0 / 0 / 61 | 0 / 0 / 61 | 100.0% | 100.0% | 100.0% |
| [ChConvexShape.h](ChConvexShape.h.tsv) | 71 | 0 | 7 | 64 | 0 / 7 / 64 | 0 / 7 / 64 | 0 / 7 / 64 | 100.0% | 100.0% | 100.0% |
| [ChNarrowphase.h](ChNarrowphase.h.tsv) | 26 | 0 | 0 | 26 | 0 / 0 / 26 | 0 / 0 / 26 | 0 / 0 / 26 | 100.0% | 100.0% | 100.0% |
| [ChRayTest.h](ChRayTest.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [ChAlignedAllocator.h](ChAlignedAllocator.h.tsv) | 39 | 0 | 39 | 0 | 0 / 39 / 0 | 0 / 39 / 0 | 0 / 39 / 0 | — | — | — |
| [ChApiCE.h](ChApiCE.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChBezierCurve.h](ChBezierCurve.h.tsv) | 25 | 0 | 0 | 25 | 0 / 0 / 25 | 0 / 0 / 25 | 0 / 0 / 25 | 100.0% | 100.0% | 100.0% |
| [ChChrono.h](ChChrono.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChClassFactory.h](ChClassFactory.h.tsv) | 115 | 0 | 2 | 113 | 0 / 2 / 113 | 0 / 2 / 113 | 0 / 2 / 113 | 100.0% | 100.0% | 100.0% |
| [ChCoordsys.h](ChCoordsys.h.tsv) | 49 | 0 | 0 | 49 | 0 / 0 / 49 | 0 / 0 / 49 | 0 / 0 / 49 | 100.0% | 100.0% | 100.0% |
| [ChCubicSpline.h](ChCubicSpline.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChDataPath.h](ChDataPath.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [ChFrame.h](ChFrame.h.tsv) | 65 | 0 | 1 | 64 | 0 / 1 / 64 | 0 / 1 / 64 | 0 / 1 / 64 | 100.0% | 100.0% | 100.0% |
| [ChFrameMoving.h](ChFrameMoving.h.tsv) | 72 | 0 | 1 | 71 | 0 / 1 / 71 | 0 / 1 / 71 | 0 / 1 / 71 | 100.0% | 100.0% | 100.0% |
| [ChMatrix.h](ChMatrix.h.tsv) | 37 | 0 | 8 | 29 | 0 / 8 / 29 | 0 / 8 / 29 | 0 / 8 / 29 | 100.0% | 100.0% | 100.0% |
| [ChMatrix33.h](ChMatrix33.h.tsv) | 36 | 0 | 0 | 36 | 0 / 0 / 36 | 0 / 0 / 36 | 0 / 0 / 36 | 100.0% | 100.0% | 100.0% |
| [ChMatrixEigenExtensions.h](ChMatrixEigenExtensions.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChMatrixMBD.h](ChMatrixMBD.h.tsv) | 31 | 0 | 0 | 31 | 0 / 0 / 31 | 0 / 0 / 31 | 0 / 0 / 31 | 100.0% | 100.0% | 100.0% |
| [ChPlatform.h](ChPlatform.h.tsv) | 9 | 0 | 9 | 0 | 0 / 9 / 0 | 0 / 9 / 0 | 0 / 9 / 0 | — | — | — |
| [ChQuadrature.h](ChQuadrature.h.tsv) | 27 | 0 | 3 | 24 | 0 / 3 / 24 | 0 / 3 / 24 | 0 / 3 / 24 | 100.0% | 100.0% | 100.0% |
| [ChQuaternion.h](ChQuaternion.h.tsv) | 130 | 0 | 0 | 130 | 0 / 0 / 130 | 0 / 0 / 130 | 0 / 0 / 130 | 100.0% | 100.0% | 100.0% |
| [ChRandom.h](ChRandom.h.tsv) | 36 | 0 | 5 | 31 | 0 / 5 / 31 | 0 / 5 / 31 | 0 / 5 / 31 | 100.0% | 100.0% | 100.0% |
| [ChRealtimeStep.h](ChRealtimeStep.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChRotation.h](ChRotation.h.tsv) | 25 | 0 | 0 | 25 | 0 / 0 / 25 | 0 / 0 / 25 | 0 / 0 / 25 | 100.0% | 100.0% | 100.0% |
| [ChSparseMatrixEigenExtensions.h](ChSparseMatrixEigenExtensions.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChSparsityPatternLearner.h](ChSparsityPatternLearner.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChTemplateExpressions.h](ChTemplateExpressions.h.tsv) | 19 | 0 | 16 | 3 | 0 / 16 / 3 | 0 / 16 / 3 | 0 / 16 / 3 | 100.0% | 100.0% | 100.0% |
| [ChTensors.h](ChTensors.h.tsv) | 67 | 0 | 1 | 66 | 0 / 1 / 66 | 0 / 1 / 66 | 0 / 1 / 66 | 100.0% | 100.0% | 100.0% |
| [ChTimer.h](ChTimer.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChTypes.h](ChTypes.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [ChVector2.h](ChVector2.h.tsv) | 75 | 0 | 0 | 75 | 0 / 0 / 75 | 0 / 0 / 75 | 0 / 0 / 75 | 100.0% | 100.0% | 100.0% |
| [ChVector3.h](ChVector3.h.tsv) | 99 | 0 | 0 | 99 | 0 / 0 / 99 | 0 / 0 / 99 | 0 / 0 / 99 | 100.0% | 100.0% | 100.0% |
| [ChBeamSection.h](ChBeamSection.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChBeamSectionCableANCF.h](ChBeamSectionCableANCF.h.tsv) | 19 | 0 | 0 | 19 | 0 / 0 / 19 | 0 / 0 / 19 | 0 / 0 / 19 | 100.0% | 100.0% | 100.0% |
| [ChBeamSectionCosserat.h](ChBeamSectionCosserat.h.tsv) | 196 | 0 | 20 | 176 | 0 / 20 / 176 | 0 / 20 / 176 | 0 / 20 / 176 | 100.0% | 100.0% | 100.0% |
| [ChBeamSectionEuler.h](ChBeamSectionEuler.h.tsv) | 110 | 0 | 5 | 105 | 0 / 5 / 105 | 0 / 5 / 105 | 0 / 5 / 105 | 100.0% | 100.0% | 100.0% |
| [ChBeamSectionShape.h](ChBeamSectionShape.h.tsv) | 27 | 0 | 1 | 26 | 0 / 1 / 26 | 0 / 1 / 26 | 0 / 1 / 26 | 100.0% | 100.0% | 100.0% |
| [ChBeamSectionTaperedTimoshenko.h](ChBeamSectionTaperedTimoshenko.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChBeamSectionTaperedTimoshenkoFPM.h](ChBeamSectionTaperedTimoshenkoFPM.h.tsv) | 23 | 0 | 2 | 21 | 0 / 2 / 21 | 0 / 2 / 21 | 0 / 2 / 21 | 100.0% | 100.0% | 100.0% |
| [ChBuilderBeam.h](ChBuilderBeam.h.tsv) | 45 | 0 | 0 | 45 | 0 / 0 / 45 | 0 / 0 / 45 | 0 / 0 / 45 | 100.0% | 100.0% | 100.0% |
| [ChContactSurface.h](ChContactSurface.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChContactSurfaceMesh.h](ChContactSurfaceMesh.h.tsv) | 151 | 0 | 3 | 148 | 0 / 3 / 148 | 0 / 3 / 148 | 0 / 3 / 148 | 100.0% | 100.0% | 100.0% |
| [ChContactSurfaceNodeCloud.h](ChContactSurfaceNodeCloud.h.tsv) | 97 | 0 | 3 | 94 | 0 / 3 / 94 | 0 / 3 / 94 | 0 / 3 / 94 | 100.0% | 100.0% | 100.0% |
| [ChContactSurfaceSegmentSet.h](ChContactSurfaceSegmentSet.h.tsv) | 69 | 0 | 3 | 66 | 0 / 3 / 66 | 0 / 3 / 66 | 0 / 3 / 66 | 100.0% | 100.0% | 100.0% |
| [ChContinuumElectrostatics.h](ChContinuumElectrostatics.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 1 / 7 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChContinuumMaterial.h](ChContinuumMaterial.h.tsv) | 82 | 0 | 8 | 74 | 0 / 8 / 74 | 0 / 8 / 74 | 0 / 8 / 74 | 100.0% | 100.0% | 100.0% |
| [ChContinuumPoisson3D.h](ChContinuumPoisson3D.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 1 / 5 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChContinuumThermal.h](ChContinuumThermal.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 1 / 9 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChElementANCF.h](ChElementANCF.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ChElementBar.h](ChElementBar.h.tsv) | 34 | 0 | 0 | 34 | 0 / 0 / 34 | 0 / 0 / 34 | 0 / 0 / 34 | 100.0% | 100.0% | 100.0% |
| [ChElementBase.h](ChElementBase.h.tsv) | 32 | 0 | 1 | 31 | 0 / 1 / 31 | 0 / 1 / 31 | 0 / 1 / 31 | 100.0% | 100.0% | 100.0% |
| [ChElementBeam.h](ChElementBeam.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChElementBeamANCF_3243.h](ChElementBeamANCF_3243.h.tsv) | 75 | 0 | 0 | 75 | 0 / 0 / 75 | 0 / 0 / 75 | 0 / 0 / 75 | 100.0% | 100.0% | 100.0% |
| [ChElementBeamANCF_3333.h](ChElementBeamANCF_3333.h.tsv) | 76 | 0 | 0 | 76 | 0 / 0 / 76 | 0 / 0 / 76 | 0 / 0 / 76 | 100.0% | 100.0% | 100.0% |
| [ChElementBeamEuler.h](ChElementBeamEuler.h.tsv) | 51 | 0 | 1 | 50 | 0 / 1 / 50 | 0 / 1 / 50 | 0 / 1 / 50 | 100.0% | 100.0% | 100.0% |
| [ChElementBeamIGA.h](ChElementBeamIGA.h.tsv) | 50 | 0 | 2 | 48 | 0 / 2 / 48 | 0 / 2 / 48 | 0 / 2 / 48 | 100.0% | 100.0% | 100.0% |
| [ChElementBeamTaperedTimoshenko.h](ChElementBeamTaperedTimoshenko.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChElementBeamTaperedTimoshenkoFPM.h](ChElementBeamTaperedTimoshenkoFPM.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChElementCableANCF.h](ChElementCableANCF.h.tsv) | 51 | 0 | 0 | 51 | 0 / 0 / 51 | 0 / 0 / 51 | 0 / 0 / 51 | 100.0% | 100.0% | 100.0% |
| [ChElementCorotational.h](ChElementCorotational.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChElementGeneric.h](ChElementGeneric.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChElementHexaANCF_3813.h](ChElementHexaANCF_3813.h.tsv) | 63 | 0 | 0 | 63 | 0 / 0 / 63 | 0 / 0 / 63 | 0 / 0 / 63 | 100.0% | 100.0% | 100.0% |
| [ChElementHexaANCF_3813_9.h](ChElementHexaANCF_3813_9.h.tsv) | 80 | 0 | 0 | 80 | 0 / 0 / 80 | 0 / 0 / 80 | 0 / 0 / 80 | 100.0% | 100.0% | 100.0% |
| [ChElementHexaANCF_3843.h](ChElementHexaANCF_3843.h.tsv) | 90 | 0 | 0 | 90 | 0 / 0 / 90 | 0 / 0 / 90 | 0 / 0 / 90 | 100.0% | 100.0% | 100.0% |
| [ChElementHexaCorot_20.h](ChElementHexaCorot_20.h.tsv) | 43 | 0 | 6 | 37 | 0 / 6 / 37 | 0 / 6 / 37 | 0 / 6 / 37 | 100.0% | 100.0% | 100.0% |
| [ChElementHexaCorot_8.h](ChElementHexaCorot_8.h.tsv) | 43 | 0 | 6 | 37 | 0 / 6 / 37 | 0 / 6 / 37 | 0 / 6 / 37 | 100.0% | 100.0% | 100.0% |
| [ChElementHexahedron.h](ChElementHexahedron.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChElementShell.h](ChElementShell.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChElementShellANCF_3423.h](ChElementShellANCF_3423.h.tsv) | 72 | 0 | 1 | 71 | 0 / 1 / 71 | 0 / 1 / 71 | 0 / 1 / 71 | 100.0% | 100.0% | 100.0% |
| [ChElementShellANCF_3443.h](ChElementShellANCF_3443.h.tsv) | 82 | 0 | 0 | 82 | 0 / 0 / 82 | 0 / 0 / 82 | 0 / 0 / 82 | 100.0% | 100.0% | 100.0% |
| [ChElementShellANCF_3833.h](ChElementShellANCF_3833.h.tsv) | 86 | 0 | 0 | 86 | 0 / 0 / 86 | 0 / 0 / 86 | 0 / 0 / 86 | 100.0% | 100.0% | 100.0% |
| [ChElementShellBST.h](ChElementShellBST.h.tsv) | 71 | 0 | 2 | 69 | 0 / 2 / 69 | 0 / 2 / 69 | 0 / 2 / 69 | 100.0% | 100.0% | 100.0% |
| [ChElementShellReissner4.h](ChElementShellReissner4.h.tsv) | 62 | 0 | 0 | 62 | 0 / 0 / 62 | 0 / 0 / 62 | 0 / 0 / 62 | 100.0% | 100.0% | 100.0% |
| [ChElementSpring.h](ChElementSpring.h.tsv) | 16 | 0 | 0 | 16 | 0 / 0 / 16 | 0 / 0 / 16 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [ChElementTetraCorot_10.h](ChElementTetraCorot_10.h.tsv) | 43 | 0 | 0 | 43 | 0 / 0 / 43 | 0 / 0 / 43 | 0 / 0 / 43 | 100.0% | 100.0% | 100.0% |
| [ChElementTetraCorot_4.h](ChElementTetraCorot_4.h.tsv) | 35 | 0 | 1 | 34 | 0 / 1 / 34 | 0 / 1 / 34 | 0 / 1 / 34 | 100.0% | 100.0% | 100.0% |
| [ChElementTetrahedron.h](ChElementTetrahedron.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChFfrfBody.h](ChFfrfBody.h.tsv) | 79 | 0 | 30 | 49 | 0 / 30 / 49 | 0 / 30 / 49 | 0 / 30 / 49 | 100.0% | 100.0% | 100.0% |
| [ChFfrfHistoryWriter.h](ChFfrfHistoryWriter.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFfrfNastranLoader.h](ChFfrfNastranLoader.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChFfrfReduction.h](ChFfrfReduction.h.tsv) | 53 | 0 | 0 | 53 | 0 / 0 / 53 | 0 / 0 / 53 | 0 / 0 / 53 | 100.0% | 100.0% | 100.0% |
| [ChFfrfRotation.h](ChFfrfRotation.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFfrfSurface.h](ChFfrfSurface.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChFfrfTolerances.h](ChFfrfTolerances.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChGaussIntegrationRule.h](ChGaussIntegrationRule.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChGaussPoint.h](ChGaussPoint.h.tsv) | 13 | 0 | 0 | 13 | 0 / 0 / 13 | 0 / 0 / 13 | 0 / 0 / 13 | 100.0% | 100.0% | 100.0% |
| [ChHexahedronFace.h](ChHexahedronFace.h.tsv) | 19 | 0 | 6 | 13 | 0 / 6 / 13 | 0 / 6 / 13 | 0 / 6 / 13 | 100.0% | 100.0% | 100.0% |
| [ChLinkBeamIGAFrame.h](ChLinkBeamIGAFrame.h.tsv) | 34 | 0 | 9 | 25 | 0 / 9 / 25 | 0 / 9 / 25 | 0 / 9 / 25 | 100.0% | 100.0% | 100.0% |
| [ChLinkNodeFace.h](ChLinkNodeFace.h.tsv) | 15 | 0 | 0 | 15 | 0 / 0 / 15 | 0 / 0 / 15 | 0 / 0 / 15 | 100.0% | 100.0% | 100.0% |
| [ChLinkNodeFrame.h](ChLinkNodeFrame.h.tsv) | 28 | 0 | 0 | 28 | 0 / 0 / 28 | 0 / 0 / 28 | 0 / 0 / 28 | 100.0% | 100.0% | 100.0% |
| [ChLinkNodeNode.h](ChLinkNodeNode.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChLinkNodeSlopeFrame.h](ChLinkNodeSlopeFrame.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChLoadContactSurfaceMesh.h](ChLoadContactSurfaceMesh.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChLoaderGravity.h](ChLoaderGravity.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLoaderPressure.h](ChLoaderPressure.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLoadsBeam.h](ChLoadsBeam.h.tsv) | 19 | 0 | 2 | 17 | 0 / 2 / 17 | 0 / 2 / 17 | 0 / 2 / 17 | 100.0% | 100.0% | 100.0% |
| [ChLoadsNodeXYZRot.h](ChLoadsNodeXYZRot.h.tsv) | 108 | 0 | 7 | 101 | 0 / 7 / 101 | 0 / 7 / 101 | 0 / 7 / 101 | 100.0% | 100.0% | 100.0% |
| [ChMaterialBeamANCF.h](ChMaterialBeamANCF.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChMaterialFEA.h](ChMaterialFEA.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChMaterialHexaANCF.h](ChMaterialHexaANCF.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChMaterialShellANCF.h](ChMaterialShellANCF.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChMaterialShellKirchhoff.h](ChMaterialShellKirchhoff.h.tsv) | 65 | 0 | 8 | 57 | 0 / 8 / 57 | 0 / 8 / 57 | 0 / 8 / 57 | 100.0% | 100.0% | 100.0% |
| [ChMaterialShellReissner.h](ChMaterialShellReissner.h.tsv) | 61 | 0 | 0 | 61 | 0 / 0 / 61 | 0 / 0 / 61 | 0 / 0 / 61 | 100.0% | 100.0% | 100.0% |
| [ChMatrixCorotation.h](ChMatrixCorotation.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChMesh.h](ChMesh.h.tsv) | 80 | 0 | 17 | 63 | 0 / 17 / 63 | 0 / 19 / 61 | 0 / 17 / 63 | 100.0% | 100.0% | 100.0% |
| [ChMeshExporter.h](ChMeshExporter.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChMeshFileLoader.h](ChMeshFileLoader.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChMeshSurface.h](ChMeshSurface.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAbase.h](ChNodeFEAbase.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAcurv.h](ChNodeFEAcurv.h.tsv) | 47 | 0 | 3 | 44 | 0 / 3 / 44 | 0 / 3 / 44 | 0 / 3 / 44 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAxyz.h](ChNodeFEAxyz.h.tsv) | 43 | 0 | 3 | 40 | 0 / 3 / 40 | 0 / 3 / 40 | 0 / 3 / 40 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAxyzD.h](ChNodeFEAxyzD.h.tsv) | 52 | 0 | 3 | 49 | 0 / 3 / 49 | 0 / 3 / 49 | 0 / 3 / 49 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAxyzDD.h](ChNodeFEAxyzDD.h.tsv) | 51 | 0 | 3 | 48 | 0 / 3 / 48 | 0 / 3 / 48 | 0 / 3 / 48 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAxyzDDD.h](ChNodeFEAxyzDDD.h.tsv) | 52 | 0 | 3 | 49 | 0 / 3 / 49 | 0 / 3 / 49 | 0 / 3 / 49 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAxyzP.h](ChNodeFEAxyzP.h.tsv) | 40 | 0 | 3 | 37 | 0 / 3 / 37 | 0 / 3 / 37 | 0 / 3 / 37 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAxyzrot.h](ChNodeFEAxyzrot.h.tsv) | 60 | 0 | 3 | 57 | 0 / 3 / 57 | 0 / 3 / 57 | 0 / 3 / 57 | 100.0% | 100.0% | 100.0% |
| [ChPolarDecomposition.h](ChPolarDecomposition.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChRotUtils.h](ChRotUtils.h.tsv) | 27 | 0 | 0 | 27 | 0 / 0 / 27 | 0 / 0 / 27 | 0 / 0 / 27 | 100.0% | 100.0% | 100.0% |
| [ChTetrahedronFace.h](ChTetrahedronFace.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChUtilsFEA.h](ChUtilsFEA.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChBuilderVolume.h](ChBuilderVolume.h.tsv) | 22 | 0 | 0 | 22 | 0 / 0 / 22 | 0 / 0 / 22 | 0 / 0 / 22 | 100.0% | 100.0% | 100.0% |
| [ChDrawer.h](ChDrawer.h.tsv) | 36 | 0 | 3 | 33 | 0 / 3 / 33 | 0 / 3 / 33 | 0 / 3 / 33 | 100.0% | 100.0% | 100.0% |
| [ChFEModel.h](ChFEModel.h.tsv) | 98 | 0 | 7 | 91 | 0 / 7 / 91 | 0 / 7 / 91 | 0 / 7 / 91 | 100.0% | 100.0% | 100.0% |
| [ChFEModelDeformation.h](ChFEModelDeformation.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChFEModelThermal.h](ChFEModelThermal.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [ChFEModelThermoDeformation.h](ChFEModelThermoDeformation.h.tsv) | 28 | 0 | 0 | 28 | 0 / 0 / 28 | 0 / 0 / 28 | 0 / 0 / 28 | 100.0% | 100.0% | 100.0% |
| [ChField.h](ChField.h.tsv) | 59 | 0 | 4 | 55 | 0 / 4 / 55 | 0 / 4 / 55 | 0 / 4 / 55 | 100.0% | 100.0% | 100.0% |
| [ChFieldData.h](ChFieldData.h.tsv) | 100 | 0 | 4 | 96 | 0 / 4 / 96 | 0 / 4 / 96 | 0 / 4 / 96 | 100.0% | 100.0% | 100.0% |
| [ChFieldElement.h](ChFieldElement.h.tsv) | 40 | 0 | 4 | 36 | 0 / 4 / 36 | 0 / 4 / 36 | 0 / 4 / 36 | 100.0% | 100.0% | 100.0% |
| [ChFieldElementHexahedron8.h](ChFieldElementHexahedron8.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChFieldElementHexahedron8Face.h](ChFieldElementHexahedron8Face.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChFieldElementLoadableSurface.h](ChFieldElementLoadableSurface.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChFieldElementLoadableVolume.h](ChFieldElementLoadableVolume.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChFieldElementTetrahedron4.h](ChFieldElementTetrahedron4.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChFieldElementTetrahedron4Face.h](ChFieldElementTetrahedron4Face.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChLinkFieldNode.h](ChLinkFieldNode.h.tsv) | 109 | 0 | 6 | 103 | 0 / 6 / 103 | 0 / 6 / 103 | 0 / 6 / 103 | 100.0% | 100.0% | 100.0% |
| [ChLoaderHeatConvection.h](ChLoaderHeatConvection.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLoaderHeatFlux.h](ChLoaderHeatFlux.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChLoaderHeatRadiation.h](ChLoaderHeatRadiation.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLoaderHeatVolumetricSource.h](ChLoaderHeatVolumetricSource.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [ChMaterial.h](ChMaterial.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DDensity.h](ChMaterial3DDensity.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DHyperelastic.h](ChMaterial3DHyperelastic.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStress.h](ChMaterial3DStress.h.tsv) | 9 | 0 | 3 | 6 | 0 / 3 / 6 | 0 / 3 / 6 | 0 / 3 / 6 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStressNeoHookean.h](ChMaterial3DStressNeoHookean.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStressOgden.h](ChMaterial3DStressOgden.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStressParallel.h](ChMaterial3DStressParallel.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStressStVenant.h](ChMaterial3DStressStVenant.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStressViscoLinear.h](ChMaterial3DStressViscoLinear.h.tsv) | 12 | 0 | 3 | 9 | 0 / 3 / 9 | 0 / 3 / 9 | 0 / 3 / 9 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DStressViscoNewton.h](ChMaterial3DStressViscoNewton.h.tsv) | 12 | 0 | 3 | 9 | 0 / 3 / 9 | 0 / 3 / 9 | 0 / 3 / 9 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DThermal.h](ChMaterial3DThermal.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DThermalLinear.h](ChMaterial3DThermalLinear.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DThermalNonlinear.h](ChMaterial3DThermalNonlinear.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChMaterial3DThermalStress.h](ChMaterial3DThermalStress.h.tsv) | 12 | 0 | 2 | 10 | 0 / 2 / 10 | 0 / 2 / 10 | 0 / 2 / 10 | 100.0% | 100.0% | 100.0% |
| [ChMaterialPoisson.h](ChMaterialPoisson.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChNodeFEAfieldXYZ.h](ChNodeFEAfieldXYZ.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChSurfaceOfModel.h](ChSurfaceOfModel.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChVisualDataExtractor.h](ChVisualDataExtractor.h.tsv) | 85 | 0 | 1 | 84 | 0 / 1 / 84 | 0 / 1 / 84 | 0 / 1 / 84 | 100.0% | 100.0% | 100.0% |
| [ChFunction.h](ChFunction.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChFunctionBSpline.h](ChFunctionBSpline.h.tsv) | 20 | 0 | 3 | 17 | 0 / 3 / 17 | 0 / 3 / 17 | 0 / 3 / 17 | 100.0% | 100.0% | 100.0% |
| [ChFunctionBase.h](ChFunctionBase.h.tsv) | 26 | 0 | 3 | 23 | 0 / 3 / 23 | 0 / 3 / 23 | 0 / 3 / 23 | 100.0% | 100.0% | 100.0% |
| [ChFunctionConst.h](ChFunctionConst.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFunctionConstAcc.h](ChFunctionConstAcc.h.tsv) | 25 | 0 | 3 | 22 | 0 / 3 / 22 | 0 / 3 / 22 | 0 / 3 / 22 | 100.0% | 100.0% | 100.0% |
| [ChFunctionConstJerk.h](ChFunctionConstJerk.h.tsv) | 24 | 0 | 3 | 21 | 0 / 3 / 21 | 0 / 3 / 21 | 0 / 3 / 21 | 100.0% | 100.0% | 100.0% |
| [ChFunctionCycloidal.h](ChFunctionCycloidal.h.tsv) | 17 | 0 | 3 | 14 | 0 / 3 / 14 | 0 / 3 / 14 | 0 / 3 / 14 | 100.0% | 100.0% | 100.0% |
| [ChFunctionDerivative.h](ChFunctionDerivative.h.tsv) | 12 | 0 | 3 | 9 | 0 / 3 / 9 | 0 / 3 / 9 | 0 / 3 / 9 | 100.0% | 100.0% | 100.0% |
| [ChFunctionFillet3.h](ChFunctionFillet3.h.tsv) | 23 | 0 | 3 | 20 | 0 / 3 / 20 | 0 / 3 / 20 | 0 / 3 / 20 | 100.0% | 100.0% | 100.0% |
| [ChFunctionIntegral.h](ChFunctionIntegral.h.tsv) | 22 | 0 | 3 | 19 | 0 / 3 / 19 | 0 / 3 / 19 | 0 / 3 / 19 | 100.0% | 100.0% | 100.0% |
| [ChFunctionInterp.h](ChFunctionInterp.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChFunctionLambda.h](ChFunctionLambda.h.tsv) | 9 | 0 | 2 | 7 | 0 / 2 / 7 | 0 / 2 / 7 | 0 / 2 / 7 | 100.0% | 100.0% | 100.0% |
| [ChFunctionMirror.h](ChFunctionMirror.h.tsv) | 13 | 0 | 3 | 10 | 0 / 3 / 10 | 0 / 3 / 10 | 0 / 3 / 10 | 100.0% | 100.0% | 100.0% |
| [ChFunctionOperator.h](ChFunctionOperator.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPoly.h](ChFunctionPoly.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPoly23.h](ChFunctionPoly23.h.tsv) | 22 | 0 | 3 | 19 | 0 / 3 / 19 | 0 / 3 / 19 | 0 / 3 / 19 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPoly345.h](ChFunctionPoly345.h.tsv) | 20 | 0 | 3 | 17 | 0 / 3 / 17 | 0 / 3 / 17 | 0 / 3 / 17 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPosition.h](ChFunctionPosition.h.tsv) | 11 | 0 | 3 | 8 | 0 / 3 / 8 | 0 / 3 / 8 | 0 / 3 / 8 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPositionLine.h](ChFunctionPositionLine.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPositionSetpoint.h](ChFunctionPositionSetpoint.h.tsv) | 20 | 0 | 3 | 17 | 0 / 3 / 17 | 0 / 3 / 17 | 0 / 3 / 17 | 100.0% | 100.0% | 100.0% |
| [ChFunctionPositionXYZFunctions.h](ChFunctionPositionXYZFunctions.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRamp.h](ChFunctionRamp.h.tsv) | 17 | 0 | 3 | 14 | 0 / 3 / 14 | 0 / 3 / 14 | 0 / 3 / 14 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRepeat.h](ChFunctionRepeat.h.tsv) | 18 | 0 | 3 | 15 | 0 / 3 / 15 | 0 / 3 / 15 | 0 / 3 / 15 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRotation.h](ChFunctionRotation.h.tsv) | 11 | 0 | 3 | 8 | 0 / 3 / 8 | 0 / 3 / 8 | 0 / 3 / 8 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRotationABCFunctions.h](ChFunctionRotationABCFunctions.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRotationAxis.h](ChFunctionRotationAxis.h.tsv) | 14 | 0 | 3 | 11 | 0 / 3 / 11 | 0 / 3 / 11 | 0 / 3 / 11 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRotationBSpline.h](ChFunctionRotationBSpline.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRotationSQUAD.h](ChFunctionRotationSQUAD.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [ChFunctionRotationSetpoint.h](ChFunctionRotationSetpoint.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [ChFunctionSequence.h](ChFunctionSequence.h.tsv) | 41 | 0 | 5 | 36 | 0 / 5 / 36 | 0 / 5 / 36 | 0 / 5 / 36 | 100.0% | 100.0% | 100.0% |
| [ChFunctionSetpoint.h](ChFunctionSetpoint.h.tsv) | 20 | 0 | 2 | 18 | 0 / 2 / 18 | 0 / 5 / 15 | 0 / 2 / 18 | 100.0% | 100.0% | 100.0% |
| [ChFunctionSine.h](ChFunctionSine.h.tsv) | 23 | 0 | 3 | 20 | 0 / 3 / 20 | 0 / 3 / 20 | 0 / 3 / 20 | 100.0% | 100.0% | 100.0% |
| [ChFunctionSineStep.h](ChFunctionSineStep.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChAABB.h](ChAABB.h.tsv) | 37 | 0 | 0 | 37 | 0 / 0 / 37 | 0 / 0 / 37 | 0 / 0 / 37 | 100.0% | 100.0% | 100.0% |
| [ChBasisToolsBSpline.h](ChBasisToolsBSpline.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChBasisToolsNurbs.h](ChBasisToolsNurbs.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChBox.h](ChBox.h.tsv) | 25 | 0 | 0 | 25 | 0 / 0 / 25 | 0 / 0 / 25 | 0 / 0 / 25 | 100.0% | 100.0% | 100.0% |
| [ChCapsule.h](ChCapsule.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [ChCone.h](ChCone.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [ChCylinder.h](ChCylinder.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [ChDelaunay2D.h](ChDelaunay2D.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChEllipsoid.h](ChEllipsoid.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChGeometry.h](ChGeometry.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChLine.h](ChLine.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChLineArc.h](ChLineArc.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChLineBSpline.h](ChLineBSpline.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [ChLineBezier.h](ChLineBezier.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChLineCam.h](ChLineCam.h.tsv) | 87 | 0 | 1 | 86 | 0 / 1 / 86 | 0 / 1 / 86 | 0 / 1 / 86 | 100.0% | 100.0% | 100.0% |
| [ChLineNurbs.h](ChLineNurbs.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChLinePath.h](ChLinePath.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [ChLinePoly.h](ChLinePoly.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChLineSegment.h](ChLineSegment.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChProperty.h](ChProperty.h.tsv) | 25 | 0 | 2 | 23 | 0 / 2 / 23 | 0 / 2 / 23 | 0 / 2 / 23 | 100.0% | 100.0% | 100.0% |
| [ChRoundedBox.h](ChRoundedBox.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [ChRoundedCylinder.h](ChRoundedCylinder.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChSphere.h](ChSphere.h.tsv) | 23 | 0 | 1 | 22 | 0 / 1 / 22 | 0 / 1 / 22 | 0 / 1 / 22 | 100.0% | 100.0% | 100.0% |
| [ChSurface.h](ChSurface.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChSurfaceNurbs.h](ChSurfaceNurbs.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChTriangle.h](ChTriangle.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [ChTriangleMesh.h](ChTriangleMesh.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChTriangleMeshConnected.h](ChTriangleMeshConnected.h.tsv) | 62 | 0 | 2 | 60 | 0 / 2 / 60 | 0 / 2 / 60 | 0 / 2 / 60 | 100.0% | 100.0% | 100.0% |
| [ChTriangleMeshSoup.h](ChTriangleMeshSoup.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChVolume.h](ChVolume.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChGpuPrimitives.h](ChGpuPrimitives.h.tsv) | 35 | 0 | 35 | 0 | 0 / 35 / 0 | 0 / 35 / 0 | 0 / 35 / 0 | — | — | — |
| [ChGpuRuntime.h](ChGpuRuntime.h.tsv) | 119 | 0 | 119 | 0 | 0 / 119 / 0 | 0 / 119 / 0 | 0 / 119 / 0 | — | — | — |
| [ChCheckpoint.h](ChCheckpoint.h.tsv) | 52 | 0 | 1 | 51 | 0 / 1 / 51 | 0 / 1 / 51 | 0 / 1 / 51 | 100.0% | 100.0% | 100.0% |
| [ChCheckpointASCII.h](ChCheckpointASCII.h.tsv) | 41 | 0 | 1 | 40 | 0 / 1 / 40 | 0 / 1 / 40 | 0 / 1 / 40 | 100.0% | 100.0% | 100.0% |
| [ChCheckpointBlock.h](ChCheckpointBlock.h.tsv) | 29 | 0 | 0 | 29 | 0 / 0 / 29 | 0 / 0 / 29 | 0 / 0 / 29 | 100.0% | 100.0% | 100.0% |
| [ChOutput.h](ChOutput.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChOutputASCII.h](ChOutputASCII.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChOutputHDF5.h](ChOutputHDF5.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChUtilsHDF5.h](ChUtilsHDF5.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChUtilsInputOutput.h](ChUtilsInputOutput.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChUtilsJSON.h](ChUtilsJSON.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [ChUtilsYAML.h](ChUtilsYAML.h.tsv) | 30 | 0 | 0 | 30 | 0 / 0 / 30 | 0 / 0 / 30 | 0 / 0 / 30 | 100.0% | 100.0% | 100.0% |
| [ChWriterCSV.h](ChWriterCSV.h.tsv) | 16 | 0 | 0 | 16 | 0 / 0 / 16 | 0 / 0 / 16 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [matrix.h](matrix.h.tsv) | 87 | 0 | 44 | 43 | 0 / 44 / 43 | 0 / 44 / 43 | 0 / 44 / 43 | 100.0% | 100.0% | 100.0% |
| [real.h](real.h.tsv) | 28 | 0 | 13 | 15 | 0 / 13 / 15 | 0 / 13 / 15 | 0 / 13 / 15 | 100.0% | 100.0% | 100.0% |
| [real2.h](real2.h.tsv) | 33 | 0 | 4 | 29 | 0 / 4 / 29 | 0 / 4 / 29 | 0 / 4 / 29 | 100.0% | 100.0% | 100.0% |
| [real3.h](real3.h.tsv) | 67 | 0 | 12 | 55 | 0 / 12 / 55 | 0 / 12 / 55 | 0 / 12 / 55 | 100.0% | 100.0% | 100.0% |
| [real4.h](real4.h.tsv) | 84 | 0 | 36 | 48 | 0 / 36 / 48 | 0 / 36 / 48 | 0 / 36 / 48 | 100.0% | 100.0% | 100.0% |
| [simd.h](simd.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [simd_avx.h](simd_avx.h.tsv) | 38 | 0 | 36 | 2 | 0 / 36 / 2 | 0 / 36 / 2 | 0 / 36 / 2 | 100.0% | 100.0% | 100.0% |
| [simd_non.h](simd_non.h.tsv) | 57 | 0 | 52 | 5 | 0 / 52 / 5 | 0 / 52 / 5 | 0 / 52 / 5 | 100.0% | 100.0% | 100.0% |
| [simd_sse.h](simd_sse.h.tsv) | 38 | 0 | 36 | 2 | 0 / 36 / 2 | 0 / 36 / 2 | 0 / 36 / 2 | 100.0% | 100.0% | 100.0% |
| [thrust.h](thrust.h.tsv) | 20 | 0 | 19 | 1 | 0 / 19 / 1 | 0 / 19 / 1 | 0 / 19 / 1 | 100.0% | 100.0% | 100.0% |
| [types.h](types.h.tsv) | 59 | 0 | 45 | 14 | 0 / 45 / 14 | 0 / 45 / 14 | 0 / 45 / 14 | 100.0% | 100.0% | 100.0% |
| [utility.h](utility.h.tsv) | 11 | 0 | 8 | 3 | 0 / 8 / 3 | 0 / 8 / 3 | 0 / 8 / 3 | 100.0% | 100.0% | 100.0% |
| [ChParticleEmitter.h](ChParticleEmitter.h.tsv) | 22 | 0 | 0 | 22 | 0 / 0 / 22 | 0 / 0 / 22 | 0 / 0 / 22 | 100.0% | 100.0% | 100.0% |
| [ChParticleEventTrigger.h](ChParticleEventTrigger.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [ChParticleProcessEvent.h](ChParticleProcessEvent.h.tsv) | 23 | 0 | 1 | 22 | 0 / 1 / 22 | 0 / 1 / 22 | 0 / 1 / 22 | 100.0% | 100.0% | 100.0% |
| [ChParticleProcessor.h](ChParticleProcessor.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChParticleRemover.h](ChParticleRemover.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChRandomParticleAlignment.h](ChRandomParticleAlignment.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChRandomParticlePosition.h](ChRandomParticlePosition.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChRandomParticleVelocity.h](ChRandomParticleVelocity.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChRandomShapeCreator.h](ChRandomShapeCreator.h.tsv) | 57 | 0 | 1 | 56 | 0 / 1 / 56 | 0 / 1 / 56 | 0 / 1 / 56 | 100.0% | 100.0% | 100.0% |
| [ChAssembly.h](ChAssembly.h.tsv) | 110 | 0 | 24 | 86 | 0 / 24 / 86 | 0 / 24 / 86 | 0 / 24 / 86 | 100.0% | 100.0% | 100.0% |
| [ChBody.h](ChBody.h.tsv) | 92 | 0 | 12 | 80 | 0 / 12 / 80 | 0 / 14 / 78 | 0 / 14 / 78 | 100.0% | 100.0% | 100.0% |
| [ChBodyAuxRef.h](ChBodyAuxRef.h.tsv) | 31 | 0 | 1 | 30 | 0 / 1 / 30 | 0 / 2 / 29 | 0 / 2 / 29 | 100.0% | 100.0% | 100.0% |
| [ChBodyEasy.h](ChBodyEasy.h.tsv) | 44 | 0 | 0 | 44 | 0 / 0 / 44 | 0 / 0 / 44 | 0 / 0 / 44 | 100.0% | 100.0% | 100.0% |
| [ChBodyFrame.h](ChBodyFrame.h.tsv) | 17 | 0 | 2 | 15 | 0 / 2 / 15 | 0 / 2 / 15 | 0 / 2 / 15 | 100.0% | 100.0% | 100.0% |
| [ChContact.h](ChContact.h.tsv) | 28 | 0 | 1 | 27 | 0 / 1 / 27 | 0 / 1 / 27 | 0 / 1 / 27 | 100.0% | 100.0% | 100.0% |
| [ChContactContainer.h](ChContactContainer.h.tsv) | 23 | 0 | 4 | 19 | 0 / 4 / 19 | 0 / 4 / 19 | 0 / 4 / 19 | 100.0% | 100.0% | 100.0% |
| [ChContactContainerNSC.h](ChContactContainerNSC.h.tsv) | 32 | 0 | 13 | 19 | 0 / 13 / 19 | 0 / 13 / 19 | 0 / 13 / 19 | 100.0% | 100.0% | 100.0% |
| [ChContactContainerSMC.h](ChContactContainerSMC.h.tsv) | 23 | 0 | 7 | 16 | 0 / 7 / 16 | 0 / 7 / 16 | 0 / 7 / 16 | 100.0% | 100.0% | 100.0% |
| [ChContactForcePhysicalSMC.h](ChContactForcePhysicalSMC.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChContactMaterial.h](ChContactMaterial.h.tsv) | 55 | 0 | 2 | 53 | 0 / 2 / 53 | 0 / 4 / 51 | 0 / 4 / 51 | 100.0% | 100.0% | 100.0% |
| [ChContactMaterialNSC.h](ChContactMaterialNSC.h.tsv) | 42 | 0 | 1 | 41 | 0 / 1 / 41 | 0 / 3 / 39 | 0 / 3 / 39 | 100.0% | 100.0% | 100.0% |
| [ChContactMaterialSMC.h](ChContactMaterialSMC.h.tsv) | 51 | 0 | 1 | 50 | 0 / 1 / 50 | 0 / 3 / 48 | 0 / 3 / 48 | 100.0% | 100.0% | 100.0% |
| [ChContactNSC.h](ChContactNSC.h.tsv) | 31 | 0 | 1 | 30 | 0 / 1 / 30 | 0 / 1 / 30 | 0 / 1 / 30 | 100.0% | 100.0% | 100.0% |
| [ChContactNSCrolling.h](ChContactNSCrolling.h.tsv) | 29 | 0 | 1 | 28 | 0 / 1 / 28 | 0 / 1 / 28 | 0 / 1 / 28 | 100.0% | 100.0% | 100.0% |
| [ChContactSMC.h](ChContactSMC.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChContactable.h](ChContactable.h.tsv) | 29 | 0 | 4 | 25 | 0 / 4 / 25 | 0 / 4 / 25 | 0 / 4 / 25 | 100.0% | 100.0% | 100.0% |
| [ChConveyor.h](ChConveyor.h.tsv) | 61 | 0 | 35 | 26 | 0 / 35 / 26 | 0 / 35 / 26 | 0 / 35 / 26 | 100.0% | 100.0% | 100.0% |
| [ChExternalDynamicsDAE.h](ChExternalDynamicsDAE.h.tsv) | 56 | 0 | 6 | 50 | 0 / 6 / 50 | 0 / 6 / 50 | 0 / 6 / 50 | 100.0% | 100.0% | 100.0% |
| [ChExternalDynamicsODE.h](ChExternalDynamicsODE.h.tsv) | 37 | 0 | 14 | 23 | 0 / 14 / 23 | 0 / 14 / 23 | 0 / 14 / 23 | 100.0% | 100.0% | 100.0% |
| [ChFeeder.h](ChFeeder.h.tsv) | 24 | 0 | 4 | 20 | 0 / 4 / 20 | 0 / 4 / 20 | 0 / 4 / 20 | 100.0% | 100.0% | 100.0% |
| [ChForce.h](ChForce.h.tsv) | 48 | 0 | 3 | 45 | 0 / 3 / 45 | 0 / 3 / 45 | 0 / 3 / 45 | 100.0% | 100.0% | 100.0% |
| [ChHydraulicActuator.h](ChHydraulicActuator.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChHydraulicCircuit.h](ChHydraulicCircuit.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChIndexedNodes.h](ChIndexedNodes.h.tsv) | 8 | 0 | 2 | 6 | 0 / 2 / 6 | 0 / 2 / 6 | 0 / 2 / 6 | 100.0% | 100.0% | 100.0% |
| [ChIndexedParticles.h](ChIndexedParticles.h.tsv) | 21 | 0 | 6 | 15 | 0 / 6 / 15 | 0 / 6 / 15 | 0 / 6 / 15 | 100.0% | 100.0% | 100.0% |
| [ChJoint.h](ChJoint.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [ChLink.h](ChLink.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChLinkBase.h](ChLinkBase.h.tsv) | 22 | 0 | 2 | 20 | 0 / 2 / 20 | 0 / 2 / 20 | 0 / 2 / 20 | 100.0% | 100.0% | 100.0% |
| [ChLinkBushing.h](ChLinkBushing.h.tsv) | 12 | 0 | 2 | 10 | 0 / 2 / 10 | 0 / 2 / 10 | 0 / 2 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLinkDistance.h](ChLinkDistance.h.tsv) | 37 | 0 | 1 | 36 | 0 / 1 / 36 | 0 / 1 / 36 | 0 / 1 / 36 | 100.0% | 100.0% | 100.0% |
| [ChLinkForce.h](ChLinkForce.h.tsv) | 24 | 0 | 2 | 22 | 0 / 2 / 22 | 0 / 3 / 21 | 0 / 3 / 21 | 100.0% | 100.0% | 100.0% |
| [ChLinkLimit.h](ChLinkLimit.h.tsv) | 40 | 0 | 3 | 37 | 0 / 3 / 37 | 0 / 3 / 37 | 0 / 3 / 37 | 100.0% | 100.0% | 100.0% |
| [ChLinkLock.h](ChLinkLock.h.tsv) | 130 | 0 | 22 | 108 | 0 / 22 / 108 | 0 / 22 / 108 | 0 / 22 / 108 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockBrake.h](ChLinkLockBrake.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockClearance.h](ChLinkLockClearance.h.tsv) | 26 | 0 | 3 | 23 | 0 / 3 / 23 | 0 / 3 / 23 | 0 / 3 / 23 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockGear.h](ChLinkLockGear.h.tsv) | 49 | 0 | 3 | 46 | 0 / 3 / 46 | 0 / 3 / 46 | 0 / 3 / 46 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockLinActuator.h](ChLinkLockLinActuator.h.tsv) | 12 | 0 | 3 | 9 | 0 / 3 / 9 | 0 / 3 / 9 | 0 / 3 / 9 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockPointSpline.h](ChLinkLockPointSpline.h.tsv) | 10 | 0 | 3 | 7 | 0 / 3 / 7 | 0 / 3 / 7 | 0 / 3 / 7 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockPulley.h](ChLinkLockPulley.h.tsv) | 34 | 0 | 3 | 31 | 0 / 3 / 31 | 0 / 3 / 31 | 0 / 3 / 31 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockScrew.h](ChLinkLockScrew.h.tsv) | 15 | 0 | 4 | 11 | 0 / 4 / 11 | 0 / 4 / 11 | 0 / 4 / 11 | 100.0% | 100.0% | 100.0% |
| [ChLinkLockTrajectory.h](ChLinkLockTrajectory.h.tsv) | 13 | 0 | 3 | 10 | 0 / 3 / 10 | 0 / 3 / 10 | 0 / 3 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLinkMarkers.h](ChLinkMarkers.h.tsv) | 32 | 0 | 3 | 29 | 0 / 3 / 29 | 0 / 3 / 29 | 0 / 3 / 29 | 100.0% | 100.0% | 100.0% |
| [ChLinkMask.h](ChLinkMask.h.tsv) | 36 | 0 | 1 | 35 | 0 / 1 / 35 | 0 / 1 / 35 | 0 / 1 / 35 | 100.0% | 100.0% | 100.0% |
| [ChLinkMate.h](ChLinkMate.h.tsv) | 16 | 0 | 2 | 14 | 0 / 2 / 14 | 0 / 2 / 14 | 0 / 2 / 14 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotionImposed.h](ChLinkMotionImposed.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotor.h](ChLinkMotor.h.tsv) | 10 | 0 | 3 | 7 | 0 / 3 / 7 | 0 / 3 / 7 | 0 / 3 / 7 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorAll.h](ChLinkMotorAll.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorLinear.h](ChLinkMotorLinear.h.tsv) | 15 | 0 | 2 | 13 | 0 / 2 / 13 | 0 / 2 / 13 | 0 / 2 / 13 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorLinearDriveline.h](ChLinkMotorLinearDriveline.h.tsv) | 53 | 0 | 33 | 20 | 0 / 33 / 20 | 0 / 33 / 20 | 0 / 33 / 20 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorLinearForce.h](ChLinkMotorLinearForce.h.tsv) | 12 | 0 | 5 | 7 | 0 / 5 / 7 | 0 / 5 / 7 | 0 / 5 / 7 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorLinearPosition.h](ChLinkMotorLinearPosition.h.tsv) | 14 | 0 | 4 | 10 | 0 / 4 / 10 | 0 / 4 / 10 | 0 / 4 / 10 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorLinearSpeed.h](ChLinkMotorLinearSpeed.h.tsv) | 22 | 0 | 8 | 14 | 0 / 8 / 14 | 0 / 8 / 14 | 0 / 8 / 14 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorRotation.h](ChLinkMotorRotation.h.tsv) | 20 | 0 | 2 | 18 | 0 / 2 / 18 | 0 / 2 / 18 | 0 / 2 / 18 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorRotationAngle.h](ChLinkMotorRotationAngle.h.tsv) | 16 | 0 | 4 | 12 | 0 / 4 / 12 | 0 / 4 / 12 | 0 / 4 / 12 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorRotationDriveline.h](ChLinkMotorRotationDriveline.h.tsv) | 49 | 0 | 33 | 16 | 0 / 33 / 16 | 0 / 33 / 16 | 0 / 33 / 16 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorRotationSpeed.h](ChLinkMotorRotationSpeed.h.tsv) | 19 | 0 | 8 | 11 | 0 / 8 / 11 | 0 / 8 / 11 | 0 / 8 / 11 | 100.0% | 100.0% | 100.0% |
| [ChLinkMotorRotationTorque.h](ChLinkMotorRotationTorque.h.tsv) | 12 | 0 | 5 | 7 | 0 / 5 / 7 | 0 / 5 / 7 | 0 / 5 / 7 | 100.0% | 100.0% | 100.0% |
| [ChLinkRSDA.h](ChLinkRSDA.h.tsv) | 33 | 0 | 2 | 31 | 0 / 2 / 31 | 0 / 2 / 31 | 0 / 2 / 31 | 100.0% | 100.0% | 100.0% |
| [ChLinkRevolute.h](ChLinkRevolute.h.tsv) | 24 | 0 | 10 | 14 | 0 / 10 / 14 | 0 / 10 / 14 | 0 / 10 / 14 | 100.0% | 100.0% | 100.0% |
| [ChLinkRevoluteSpherical.h](ChLinkRevoluteSpherical.h.tsv) | 26 | 0 | 4 | 22 | 0 / 4 / 22 | 0 / 4 / 22 | 0 / 4 / 22 | 100.0% | 100.0% | 100.0% |
| [ChLinkRevoluteTranslational.h](ChLinkRevoluteTranslational.h.tsv) | 33 | 0 | 9 | 24 | 0 / 9 / 24 | 0 / 9 / 24 | 0 / 9 / 24 | 100.0% | 100.0% | 100.0% |
| [ChLinkTSDA.h](ChLinkTSDA.h.tsv) | 64 | 0 | 13 | 51 | 0 / 13 / 51 | 0 / 13 / 51 | 0 / 13 / 51 | 100.0% | 100.0% | 100.0% |
| [ChLinkUniversal.h](ChLinkUniversal.h.tsv) | 17 | 0 | 3 | 14 | 0 / 3 / 14 | 0 / 3 / 14 | 0 / 3 / 14 | 100.0% | 100.0% | 100.0% |
| [ChLinksAll.h](ChLinksAll.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChLoad.h](ChLoad.h.tsv) | 85 | 0 | 7 | 78 | 0 / 7 / 78 | 0 / 7 / 78 | 0 / 7 / 78 | 100.0% | 100.0% | 100.0% |
| [ChLoadBodyMesh.h](ChLoadBodyMesh.h.tsv) | 24 | 0 | 2 | 22 | 0 / 2 / 22 | 0 / 2 / 22 | 0 / 2 / 22 | 100.0% | 100.0% | 100.0% |
| [ChLoadContainer.h](ChLoadContainer.h.tsv) | 19 | 0 | 4 | 15 | 0 / 4 / 15 | 0 / 4 / 15 | 0 / 4 / 15 | 100.0% | 100.0% | 100.0% |
| [ChLoadHydrodynamics.h](ChLoadHydrodynamics.h.tsv) | 26 | 0 | 6 | 20 | 0 / 6 / 20 | 0 / 6 / 20 | 0 / 6 / 20 | 100.0% | 100.0% | 100.0% |
| [ChLoadable.h](ChLoadable.h.tsv) | 27 | 0 | 5 | 22 | 0 / 5 / 22 | 0 / 5 / 22 | 0 / 5 / 22 | 100.0% | 100.0% | 100.0% |
| [ChLoader.h](ChLoader.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChLoaderU.h](ChLoaderU.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChLoaderUV.h](ChLoaderUV.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChLoaderUVW.h](ChLoaderUVW.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [ChLoadsBody.h](ChLoadsBody.h.tsv) | 88 | 0 | 6 | 82 | 0 / 6 / 82 | 0 / 6 / 82 | 0 / 6 / 82 | 100.0% | 100.0% | 100.0% |
| [ChLoadsNodeXYZ.h](ChLoadsNodeXYZ.h.tsv) | 81 | 0 | 0 | 81 | 0 / 0 / 81 | 0 / 0 / 81 | 0 / 0 / 81 | 100.0% | 100.0% | 100.0% |
| [ChMarker.h](ChMarker.h.tsv) | 37 | 0 | 3 | 34 | 0 / 3 / 34 | 0 / 3 / 34 | 0 / 3 / 34 | 100.0% | 100.0% | 100.0% |
| [ChMassProperties.h](ChMassProperties.h.tsv) | 26 | 0 | 0 | 26 | 0 / 0 / 26 | 0 / 0 / 26 | 0 / 0 / 26 | 100.0% | 100.0% | 100.0% |
| [ChModalAnalysis.h](ChModalAnalysis.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChModalAnalysisDamped.h](ChModalAnalysisDamped.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChModalAnalysisUndamped.h](ChModalAnalysisUndamped.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChNodeBase.h](ChNodeBase.h.tsv) | 35 | 0 | 3 | 32 | 0 / 3 / 32 | 0 / 3 / 32 | 0 / 3 / 32 | 100.0% | 100.0% | 100.0% |
| [ChNodeXYZ.h](ChNodeXYZ.h.tsv) | 34 | 0 | 3 | 31 | 0 / 3 / 31 | 0 / 3 / 31 | 0 / 3 / 31 | 100.0% | 100.0% | 100.0% |
| [ChObject.h](ChObject.h.tsv) | 34 | 0 | 15 | 19 | 0 / 15 / 19 | 0 / 15 / 19 | 0 / 16 / 18 | 100.0% | 100.0% | 100.0% |
| [ChParticleCloud.h](ChParticleCloud.h.tsv) | 109 | 0 | 44 | 65 | 0 / 44 / 65 | 0 / 44 / 65 | 0 / 44 / 65 | 100.0% | 100.0% | 100.0% |
| [ChPhysicsItem.h](ChPhysicsItem.h.tsv) | 75 | 0 | 29 | 46 | 0 / 29 / 46 | 0 / 29 / 46 | 0 / 29 / 46 | 100.0% | 100.0% | 100.0% |
| [ChProximityContainer.h](ChProximityContainer.h.tsv) | 19 | 0 | 2 | 17 | 0 / 2 / 17 | 0 / 2 / 17 | 0 / 2 / 17 | 100.0% | 100.0% | 100.0% |
| [ChShaft.h](ChShaft.h.tsv) | 62 | 0 | 2 | 60 | 0 / 2 / 60 | 0 / 2 / 60 | 0 / 2 / 60 | 100.0% | 100.0% | 100.0% |
| [ChShaftBodyConstraint.h](ChShaftBodyConstraint.h.tsv) | 62 | 0 | 4 | 58 | 0 / 4 / 58 | 0 / 4 / 58 | 0 / 4 / 58 | 100.0% | 100.0% | 100.0% |
| [ChShaftsAppliedTorque.h](ChShaftsAppliedTorque.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChShaftsClutch.h](ChShaftsClutch.h.tsv) | 41 | 0 | 9 | 32 | 0 / 9 / 32 | 0 / 9 / 32 | 0 / 9 / 32 | 100.0% | 100.0% | 100.0% |
| [ChShaftsCouple.h](ChShaftsCouple.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChShaftsFreewheel.h](ChShaftsFreewheel.h.tsv) | 43 | 0 | 11 | 32 | 0 / 11 / 32 | 0 / 11 / 32 | 0 / 11 / 32 | 100.0% | 100.0% | 100.0% |
| [ChShaftsGear.h](ChShaftsGear.h.tsv) | 37 | 0 | 14 | 23 | 0 / 14 / 23 | 0 / 14 / 23 | 0 / 14 / 23 | 100.0% | 100.0% | 100.0% |
| [ChShaftsGearbox.h](ChShaftsGearbox.h.tsv) | 32 | 0 | 4 | 28 | 0 / 4 / 28 | 0 / 4 / 28 | 0 / 4 / 28 | 100.0% | 100.0% | 100.0% |
| [ChShaftsGearboxAngled.h](ChShaftsGearboxAngled.h.tsv) | 35 | 0 | 5 | 30 | 0 / 5 / 30 | 0 / 5 / 30 | 0 / 5 / 30 | 100.0% | 100.0% | 100.0% |
| [ChShaftsLoads.h](ChShaftsLoads.h.tsv) | 38 | 0 | 3 | 35 | 0 / 3 / 35 | 0 / 3 / 35 | 0 / 3 / 35 | 100.0% | 100.0% | 100.0% |
| [ChShaftsMotor.h](ChShaftsMotor.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChShaftsMotorLoad.h](ChShaftsMotorLoad.h.tsv) | 12 | 0 | 3 | 9 | 0 / 3 / 9 | 0 / 3 / 9 | 0 / 3 / 9 | 100.0% | 100.0% | 100.0% |
| [ChShaftsMotorPosition.h](ChShaftsMotorPosition.h.tsv) | 28 | 0 | 14 | 14 | 0 / 14 / 14 | 0 / 14 / 14 | 0 / 14 / 14 | 100.0% | 100.0% | 100.0% |
| [ChShaftsMotorSpeed.h](ChShaftsMotorSpeed.h.tsv) | 43 | 0 | 11 | 32 | 0 / 11 / 32 | 0 / 11 / 32 | 0 / 11 / 32 | 100.0% | 100.0% | 100.0% |
| [ChShaftsPlanetary.h](ChShaftsPlanetary.h.tsv) | 40 | 0 | 14 | 26 | 0 / 14 / 26 | 0 / 14 / 26 | 0 / 14 / 26 | 100.0% | 100.0% | 100.0% |
| [ChShaftsThermalEngine.h](ChShaftsThermalEngine.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChShaftsTorque.h](ChShaftsTorque.h.tsv) | 12 | 0 | 3 | 9 | 0 / 3 / 9 | 0 / 3 / 9 | 0 / 3 / 9 | 100.0% | 100.0% | 100.0% |
| [ChShaftsTorqueConverter.h](ChShaftsTorqueConverter.h.tsv) | 26 | 0 | 3 | 23 | 0 / 3 / 23 | 0 / 3 / 23 | 0 / 3 / 23 | 100.0% | 100.0% | 100.0% |
| [ChShaftsTorsionSpring.h](ChShaftsTorsionSpring.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChSystem.h](ChSystem.h.tsv) | 194 | 1 | 22 | 171 | 1 / 22 / 171 | 1 / 22 / 171 | 1 / 22 / 171 | 99.42% | 99.42% | 99.42% |
| [ChSystemNSC.h](ChSystemNSC.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 4 / 6 | 0 / 4 / 6 | 100.0% | 100.0% | 100.0% |
| [ChSystemSMC.h](ChSystemSMC.h.tsv) | 26 | 0 | 5 | 21 | 0 / 5 / 21 | 0 / 5 / 21 | 0 / 5 / 21 | 100.0% | 100.0% | 100.0% |
| [ChUpdateFlags.h](ChUpdateFlags.h.tsv) | 15 | 0 | 0 | 15 | 0 / 0 / 15 | 0 / 0 / 15 | 0 / 0 / 15 | 100.0% | 100.0% | 100.0% |
| [ChArchive.h](ChArchive.h.tsv) | 189 | 0 | 9 | 180 | 0 / 9 / 180 | 0 / 9 / 180 | 0 / 9 / 180 | 100.0% | 100.0% | 100.0% |
| [ChArchiveASCII.h](ChArchiveASCII.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [ChArchiveBinary.h](ChArchiveBinary.h.tsv) | 40 | 0 | 0 | 40 | 0 / 0 / 40 | 0 / 0 / 40 | 0 / 0 / 40 | 100.0% | 100.0% | 100.0% |
| [ChArchiveJSON.h](ChArchiveJSON.h.tsv) | 43 | 0 | 2 | 41 | 0 / 2 / 41 | 0 / 2 / 41 | 0 / 2 / 41 | 100.0% | 100.0% | 100.0% |
| [ChArchiveUtils.h](ChArchiveUtils.h.tsv) | 50 | 0 | 2 | 48 | 0 / 2 / 48 | 0 / 2 / 48 | 0 / 2 / 48 | 100.0% | 100.0% | 100.0% |
| [ChArchiveXML.h](ChArchiveXML.h.tsv) | 40 | 0 | 0 | 40 | 0 / 0 / 40 | 0 / 0 / 40 | 0 / 0 / 40 | 100.0% | 100.0% | 100.0% |
| [ChObjectExplorer.h](ChObjectExplorer.h.tsv) | 33 | 0 | 1 | 32 | 0 / 1 / 32 | 0 / 1 / 32 | 0 / 1 / 32 | 100.0% | 100.0% | 100.0% |
| [ChConstraint.h](ChConstraint.h.tsv) | 45 | 0 | 3 | 42 | 0 / 3 / 42 | 0 / 3 / 42 | 0 / 3 / 42 | 100.0% | 100.0% | 100.0% |
| [ChConstraintContactNormal.h](ChConstraintContactNormal.h.tsv) | 14 | 0 | 3 | 11 | 0 / 3 / 11 | 0 / 3 / 11 | 0 / 3 / 11 | 100.0% | 100.0% | 100.0% |
| [ChConstraintContactTangential.h](ChConstraintContactTangential.h.tsv) | 7 | 0 | 3 | 4 | 0 / 3 / 4 | 0 / 3 / 4 | 0 / 3 / 4 | 100.0% | 100.0% | 100.0% |
| [ChConstraintNgeneric.h](ChConstraintNgeneric.h.tsv) | 18 | 0 | 3 | 15 | 0 / 3 / 15 | 0 / 3 / 15 | 0 / 3 / 15 | 100.0% | 100.0% | 100.0% |
| [ChConstraintRollingNormal.h](ChConstraintRollingNormal.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [ChConstraintRollingTangential.h](ChConstraintRollingTangential.h.tsv) | 7 | 0 | 3 | 4 | 0 / 3 / 4 | 0 / 3 / 4 | 0 / 3 / 4 | 100.0% | 100.0% | 100.0% |
| [ChConstraintThree.h](ChConstraintThree.h.tsv) | 16 | 0 | 2 | 14 | 0 / 2 / 14 | 0 / 2 / 14 | 0 / 2 / 14 | 100.0% | 100.0% | 100.0% |
| [ChConstraintThreeBBShaft.h](ChConstraintThreeBBShaft.h.tsv) | 22 | 0 | 3 | 19 | 0 / 3 / 19 | 0 / 3 / 19 | 0 / 3 / 19 | 100.0% | 100.0% | 100.0% |
| [ChConstraintThreeGeneric.h](ChConstraintThreeGeneric.h.tsv) | 22 | 0 | 3 | 19 | 0 / 3 / 19 | 0 / 3 / 19 | 0 / 3 / 19 | 100.0% | 100.0% | 100.0% |
| [ChConstraintTuple.h](ChConstraintTuple.h.tsv) | 45 | 0 | 1 | 44 | 0 / 1 / 44 | 0 / 1 / 44 | 0 / 1 / 44 | 100.0% | 100.0% | 100.0% |
| [ChConstraintTwo.h](ChConstraintTwo.h.tsv) | 13 | 0 | 2 | 11 | 0 / 2 / 11 | 0 / 2 / 11 | 0 / 2 / 11 | 100.0% | 100.0% | 100.0% |
| [ChConstraintTwoBodies.h](ChConstraintTwoBodies.h.tsv) | 20 | 0 | 3 | 17 | 0 / 3 / 17 | 0 / 3 / 17 | 0 / 3 / 17 | 100.0% | 100.0% | 100.0% |
| [ChConstraintTwoGeneric.h](ChConstraintTwoGeneric.h.tsv) | 20 | 0 | 3 | 17 | 0 / 3 / 17 | 0 / 3 / 17 | 0 / 3 / 17 | 100.0% | 100.0% | 100.0% |
| [ChConstraintTwoGenericBoxed.h](ChConstraintTwoGenericBoxed.h.tsv) | 13 | 0 | 3 | 10 | 0 / 3 / 10 | 0 / 3 / 10 | 0 / 3 / 10 | 100.0% | 100.0% | 100.0% |
| [ChConstraintTwoTuples.h](ChConstraintTwoTuples.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [ChDirectSolverLS.h](ChDirectSolverLS.h.tsv) | 50 | 0 | 3 | 47 | 0 / 3 / 47 | 0 / 3 / 47 | 0 / 3 / 47 | 100.0% | 100.0% | 100.0% |
| [ChDirectSolverLScomplex.h](ChDirectSolverLScomplex.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [ChGeneralizedEigenSolver.h](ChGeneralizedEigenSolver.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChGeneralizedEigenSolverBase.h](ChGeneralizedEigenSolverBase.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [ChGeneralizedEigenSolverSym.h](ChGeneralizedEigenSolverSym.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChIterativeSolver.h](ChIterativeSolver.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChIterativeSolverLS.h](ChIterativeSolverLS.h.tsv) | 31 | 0 | 4 | 27 | 0 / 4 / 27 | 0 / 4 / 27 | 0 / 4 / 27 | 100.0% | 100.0% | 100.0% |
| [ChIterativeSolverVI.h](ChIterativeSolverVI.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChKRMBlock.h](ChKRMBlock.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChKrylovSchurEig.h](ChKrylovSchurEig.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [ChModalProblem.h](ChModalProblem.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChModeSearch.h](ChModeSearch.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChNlsolver.h](ChNlsolver.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChRigidBodyModes.h](ChRigidBodyModes.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChSolver.h](ChSolver.h.tsv) | 18 | 0 | 2 | 16 | 0 / 2 / 16 | 0 / 2 / 16 | 0 / 2 / 16 | 100.0% | 100.0% | 100.0% |
| [ChSolverADMM.h](ChSolverADMM.h.tsv) | 34 | 0 | 0 | 34 | 0 / 0 / 34 | 0 / 0 / 34 | 0 / 0 / 34 | 100.0% | 100.0% | 100.0% |
| [ChSolverAPGD.h](ChSolverAPGD.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChSolverBB.h](ChSolverBB.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChSolverLS.h](ChSolverLS.h.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [ChSolverLumped.h](ChSolverLumped.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChSolverLumpedPSOR.h](ChSolverLumpedPSOR.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChSolverPJacobi.h](ChSolverPJacobi.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChSolverPSOR.h](ChSolverPSOR.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChSolverVI.h](ChSolverVI.h.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [ChSystemDescriptor.h](ChSystemDescriptor.h.tsv) | 51 | 0 | 1 | 50 | 0 / 1 / 50 | 0 / 1 / 50 | 0 / 1 / 50 | 100.0% | 100.0% | 100.0% |
| [ChVariables.h](ChVariables.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChVariablesBody.h](ChVariablesBody.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChVariablesBodyOwnMass.h](ChVariablesBodyOwnMass.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [ChVariablesBodySharedMass.h](ChVariablesBodySharedMass.h.tsv) | 31 | 0 | 1 | 30 | 0 / 1 / 30 | 0 / 1 / 30 | 0 / 1 / 30 | 100.0% | 100.0% | 100.0% |
| [ChVariablesGeneric.h](ChVariablesGeneric.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChVariablesGenericDiagonalMass.h](ChVariablesGenericDiagonalMass.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChVariablesNode.h](ChVariablesNode.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChVariablesShaft.h](ChVariablesShaft.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChAssemblyAnalysis.h](ChAssemblyAnalysis.h.tsv) | 21 | 0 | 0 | 21 | 0 / 0 / 21 | 0 / 0 / 21 | 0 / 0 / 21 | 100.0% | 100.0% | 100.0% |
| [ChIntegrable.h](ChIntegrable.h.tsv) | 46 | 0 | 0 | 46 | 0 / 0 / 46 | 0 / 0 / 46 | 0 / 0 / 46 | 100.0% | 100.0% | 100.0% |
| [ChState.h](ChState.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChStaticAnalysis.h](ChStaticAnalysis.h.tsv) | 46 | 0 | 0 | 46 | 0 / 0 / 46 | 0 / 0 / 46 | 0 / 0 / 46 | 100.0% | 100.0% | 100.0% |
| [ChTimestepper.h](ChTimestepper.h.tsv) | 34 | 0 | 3 | 31 | 0 / 3 / 31 | 0 / 3 / 31 | 0 / 3 / 31 | 100.0% | 100.0% | 100.0% |
| [ChTimestepperExplicit.h](ChTimestepperExplicit.h.tsv) | 52 | 0 | 0 | 52 | 0 / 0 / 52 | 0 / 0 / 52 | 0 / 0 / 52 | 100.0% | 100.0% | 100.0% |
| [ChTimestepperHHT.h](ChTimestepperHHT.h.tsv) | 13 | 0 | 0 | 13 | 0 / 0 / 13 | 0 / 0 / 13 | 0 / 0 / 13 | 100.0% | 100.0% | 100.0% |
| [ChTimestepperImplicit.h](ChTimestepperImplicit.h.tsv) | 81 | 0 | 0 | 81 | 0 / 0 / 81 | 0 / 0 / 81 | 0 / 0 / 81 | 100.0% | 100.0% | 100.0% |
| [ChBenchmark.h](ChBenchmark.h.tsv) | 25 | 0 | 2 | 23 | 0 / 2 / 23 | 0 / 2 / 23 | 0 / 2 / 23 | 100.0% | 100.0% | 100.0% |
| [ChBodyGeometry.h](ChBodyGeometry.h.tsv) | 69 | 0 | 0 | 69 | 0 / 0 / 69 | 0 / 0 / 69 | 0 / 0 / 69 | 100.0% | 100.0% | 100.0% |
| [ChConstants.h](ChConstants.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [ChControllers.h](ChControllers.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChConvexHull.h](ChConvexHull.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChFilters.h](ChFilters.h.tsv) | 136 | 0 | 2 | 134 | 0 / 2 / 134 | 0 / 2 / 134 | 0 / 2 / 134 | 100.0% | 100.0% | 100.0% |
| [ChForceFunctors.h](ChForceFunctors.h.tsv) | 97 | 0 | 0 | 97 | 0 / 0 / 97 | 0 / 0 / 97 | 0 / 0 / 97 | 100.0% | 100.0% | 100.0% |
| [ChOpenMP.h](ChOpenMP.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChProfiler.h](ChProfiler.h.tsv) | 40 | 0 | 3 | 37 | 0 / 3 / 37 | 0 / 3 / 37 | 0 / 3 / 37 | 100.0% | 100.0% | 100.0% |
| [ChSocket.h](ChSocket.h.tsv) | 66 | 0 | 66 | 0 | 0 / 66 / 0 | 0 / 66 / 0 | 0 / 66 / 0 | — | — | — |
| [ChSocketCommunication.h](ChSocketCommunication.h.tsv) | 6 | 0 | 6 | 0 | 0 / 6 / 0 | 0 / 6 / 0 | 0 / 6 / 0 | — | — | — |
| [ChUtils.h](ChUtils.h.tsv) | 9 | 0 | 3 | 6 | 0 / 3 / 6 | 0 / 3 / 6 | 0 / 3 / 6 | 100.0% | 100.0% | 100.0% |
| [ChUtilsChaseCamera.h](ChUtilsChaseCamera.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChUtilsCreators.h](ChUtilsCreators.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChUtilsGenerators.h](ChUtilsGenerators.h.tsv) | 38 | 0 | 4 | 34 | 0 / 4 / 34 | 0 / 4 / 34 | 0 / 4 / 34 | 100.0% | 100.0% | 100.0% |
| [ChUtilsGeometry.h](ChUtilsGeometry.h.tsv) | 10 | 0 | 4 | 6 | 0 / 4 / 6 | 0 / 4 / 6 | 0 / 4 / 6 | 100.0% | 100.0% | 100.0% |
| [ChUtilsSamplers.h](ChUtilsSamplers.h.tsv) | 45 | 0 | 1 | 44 | 0 / 1 / 44 | 0 / 1 / 44 | 0 / 1 / 44 | 100.0% | 100.0% | 100.0% |
| [ChValidation.h](ChValidation.h.tsv) | 33 | 0 | 1 | 32 | 0 / 1 / 32 | 0 / 1 / 32 | 0 / 1 / 32 | 100.0% | 100.0% | 100.0% |
| [ChApiCASCADE.h](ChApiCASCADE.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChBodyEasyCascade.h](ChBodyEasyCascade.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChCascadeDoc.h](ChCascadeDoc.h.tsv) | 12 | 0 | 4 | 8 | 0 / 4 / 8 | 0 / 4 / 8 | 0 / 4 / 8 | 100.0% | 100.0% | 100.0% |
| [ChCascadeIrrMeshTools.h](ChCascadeIrrMeshTools.h.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [ChCascadeMeshTools.h](ChCascadeMeshTools.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChCascadeTriangulate.h](ChCascadeTriangulate.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChVisualShapeCascade.h](ChVisualShapeCascade.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChApiDem.h](ChApiDem.h.tsv) | 6 | 0 | 5 | 1 | 0 / 5 / 1 | 0 / 5 / 1 | 0 / 5 / 1 | 100.0% | 100.0% | 100.0% |
| [ChDemDefines.h](ChDemDefines.h.tsv) | 38 | 0 | 6 | 32 | 0 / 6 / 32 | 0 / 6 / 32 | 0 / 6 / 32 | 100.0% | 100.0% | 100.0% |
| [ChDemBoundaryConditions.cuh](ChDemBoundaryConditions.cuh.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChDemBoxTriangle.cuh](ChDemBoxTriangle.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChDemCollision.cuh](ChDemCollision.cuh.tsv) | 4 | 0 | 2 | 2 | 0 / 2 / 2 | 0 / 2 / 2 | 0 / 2 / 2 | 100.0% | 100.0% | 100.0% |
| [ChDemGpuAlloc.h](ChDemGpuAlloc.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChDemGpuMathUtils.cuh](ChDemGpuMathUtils.cuh.tsv) | 11 | 0 | 11 | 0 | 0 / 11 / 0 | 0 / 11 / 0 | 0 / 11 / 0 | — | — | — |
| [ChDemHelpers.cuh](ChDemHelpers.cuh.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChDemSMC.cu](ChDemSMC.cu.tsv) | 15 | 0 | 4 | 11 | 0 / 4 / 11 | 0 / 4 / 11 | 0 / 4 / 11 | 100.0% | 100.0% | 100.0% |
| [ChDemSMC.cuh](ChDemSMC.cuh.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChDemSMCtrimesh.cu](ChDemSMCtrimesh.cu.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChDemSMCtrimesh.cuh](ChDemSMCtrimesh.cuh.tsv) | 8 | 0 | 7 | 1 | 0 / 7 / 1 | 0 / 7 / 1 | 0 / 7 / 1 | 100.0% | 100.0% | 100.0% |
| [ChDemBoundaryConditions.h](ChDemBoundaryConditions.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [ChSystemDem.h](ChSystemDem.h.tsv) | 139 | 0 | 9 | 130 | 0 / 9 / 130 | 0 / 9 / 130 | 0 / 9 / 130 | 100.0% | 100.0% | 100.0% |
| [ChSystemDemMesh_impl.h](ChSystemDemMesh_impl.h.tsv) | 16 | 0 | 6 | 10 | 0 / 6 / 10 | 0 / 6 / 10 | 0 / 6 / 10 | 100.0% | 100.0% | 100.0% |
| [ChSystemDem_impl.h](ChSystemDem_impl.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChDemJsonParser.h](ChDemJsonParser.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChDemSphereDecomp.h](ChDemSphereDecomp.h.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [ChDemUtilities.h](ChDemUtilities.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChDemVisualizationVSG.h](ChDemVisualizationVSG.h.tsv) | 41 | 0 | 5 | 36 | 0 / 5 / 36 | 0 / 5 / 36 | 0 / 5 / 36 | 100.0% | 100.0% | 100.0% |
| [ChApiFMI.h](ChApiFMI.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChExternalFmu.h](ChExternalFmu.h.tsv) | 28 | 0 | 0 | 28 | 0 / 0 / 28 | 0 / 0 / 28 | 0 / 0 / 28 | 100.0% | 100.0% | 100.0% |
| [ChFmuForgeExport.h](fmi2.ChFmuForgeExport.h.tsv) | 37 | 0 | 2 | 35 | 0 / 2 / 35 | 0 / 2 / 35 | 0 / 2 / 35 | 100.0% | 100.0% | 100.0% |
| [ChFmuForgeImport.h](fmi2.ChFmuForgeImport.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFmuForgeExport.h](fmi3.ChFmuForgeExport.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFmuForgeImport.h](fmi3.ChFmuForgeImport.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChApiFsi.h](ChApiFsi.h.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [ChFsiBenchmark.h](ChFsiBenchmark.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChFsiDefinitions.h](ChFsiDefinitions.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChFsiFluidSystem.h](ChFsiFluidSystem.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [ChFsiInterface.h](ChFsiInterface.h.tsv) | 41 | 0 | 0 | 41 | 0 / 0 / 41 | 0 / 0 / 41 | 0 / 0 / 41 | 100.0% | 100.0% | 100.0% |
| [ChFsiSystem.h](ChFsiSystem.h.tsv) | 45 | 0 | 0 | 45 | 0 / 0 / 45 | 0 / 0 / 45 | 0 / 0 / 45 | 100.0% | 100.0% | 100.0% |
| [ChFsiDataTypesSPH.h](ChFsiDataTypesSPH.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFsiDefinitionsSPH.h](ChFsiDefinitionsSPH.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChFsiFluidSystemSPH.h](ChFsiFluidSystemSPH.h.tsv) | 153 | 0 | 6 | 147 | 0 / 6 / 147 | 0 / 6 / 147 | 0 / 6 / 147 | 100.0% | 100.0% | 100.0% |
| [ChFsiInterfaceSPH.h](ChFsiInterfaceSPH.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFsiParamsSPH.h](ChFsiParamsSPH.h.tsv) | 60 | 0 | 0 | 60 | 0 / 0 / 60 | 0 / 0 / 60 | 0 / 0 / 60 | 100.0% | 100.0% | 100.0% |
| [ChFsiPrintUtilsSPH.h](ChFsiPrintUtilsSPH.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChFsiProblemSPH.h](ChFsiProblemSPH.h.tsv) | 91 | 0 | 1 | 90 | 0 / 1 / 90 | 0 / 1 / 90 | 0 / 1 / 90 | 100.0% | 100.0% | 100.0% |
| [ChFsiSplashsurfSPH.h](ChFsiSplashsurfSPH.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChFsiSystemSPH.h](ChFsiSystemSPH.h.tsv) | 14 | 0 | 2 | 12 | 0 / 2 / 12 | 0 / 2 / 12 | 0 / 2 / 12 | 100.0% | 100.0% | 100.0% |
| [SphCustomMath.cuh](SphCustomMath.cuh.tsv) | 388 | 0 | 297 | 91 | 0 / 297 / 91 | 0 / 297 / 91 | 0 / 297 / 91 | 100.0% | 100.0% | 100.0% |
| [SphExactLinearSolvers.cuh](SphExactLinearSolvers.cuh.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [SphLinearSolver.h](SphLinearSolver.h.tsv) | 15 | 0 | 0 | 15 | 0 / 0 / 15 | 0 / 0 / 15 | 0 / 0 / 15 | 100.0% | 100.0% | 100.0% |
| [SphLinearSolverBiCGStab.h](SphLinearSolverBiCGStab.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [SphLinearSolverGMRES.h](SphLinearSolverGMRES.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [SphBceManager.cu](SphBceManager.cu.tsv) | 15 | 0 | 0 | 15 | 0 / 0 / 15 | 0 / 0 / 15 | 0 / 0 / 15 | 100.0% | 100.0% | 100.0% |
| [SphBceManager.cuh](SphBceManager.cuh.tsv) | 37 | 0 | 12 | 25 | 0 / 12 / 25 | 0 / 12 / 25 | 0 / 12 / 25 | 100.0% | 100.0% | 100.0% |
| [SphCollisionSystem.cu](SphCollisionSystem.cu.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [SphCollisionSystem.cuh](SphCollisionSystem.cuh.tsv) | 13 | 0 | 9 | 4 | 0 / 9 / 4 | 0 / 9 / 4 | 0 / 9 / 4 | 100.0% | 100.0% | 100.0% |
| [SphDataManager.cu](SphDataManager.cu.tsv) | 65 | 0 | 19 | 46 | 0 / 19 / 46 | 0 / 19 / 46 | 0 / 19 / 46 | 100.0% | 100.0% | 100.0% |
| [SphDataManager.cuh](SphDataManager.cuh.tsv) | 209 | 0 | 43 | 166 | 0 / 43 / 166 | 0 / 43 / 166 | 0 / 43 / 166 | 100.0% | 100.0% | 100.0% |
| [SphFluidDynamics.cu](SphFluidDynamics.cu.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [SphFluidDynamics.cuh](SphFluidDynamics.cuh.tsv) | 26 | 0 | 11 | 15 | 0 / 11 / 15 | 0 / 11 / 15 | 0 / 11 / 15 | 100.0% | 100.0% | 100.0% |
| [SphForce.cu](SphForce.cu.tsv) | 7 | 0 | 2 | 5 | 0 / 2 / 5 | 0 / 2 / 5 | 0 / 2 / 5 | 100.0% | 100.0% | 100.0% |
| [SphForce.cuh](SphForce.cuh.tsv) | 48 | 0 | 4 | 44 | 0 / 4 / 44 | 0 / 4 / 44 | 0 / 4 / 44 | 100.0% | 100.0% | 100.0% |
| [SphForceISPH.cu](SphForceISPH.cu.tsv) | 16 | 0 | 2 | 14 | 0 / 2 / 14 | 0 / 2 / 14 | 0 / 2 / 14 | 100.0% | 100.0% | 100.0% |
| [SphForceISPH.cuh](SphForceISPH.cuh.tsv) | 26 | 0 | 2 | 24 | 0 / 2 / 24 | 0 / 2 / 24 | 0 / 2 / 24 | 100.0% | 100.0% | 100.0% |
| [SphForceWCSPH.cu](SphForceWCSPH.cu.tsv) | 21 | 0 | 0 | 21 | 0 / 0 / 21 | 0 / 0 / 21 | 0 / 0 / 21 | 100.0% | 100.0% | 100.0% |
| [SphForceWCSPH.cuh](SphForceWCSPH.cuh.tsv) | 16 | 0 | 5 | 11 | 0 / 5 / 11 | 0 / 5 / 11 | 0 / 5 / 11 | 100.0% | 100.0% | 100.0% |
| [SphFsiInterface.cu](SphFsiInterface.cu.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [SphFsiInterface.cuh](SphFsiInterface.cuh.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [SphGeneral.cu](SphGeneral.cu.tsv) | 11 | 0 | 2 | 9 | 0 / 2 / 9 | 0 / 2 / 9 | 0 / 2 / 9 | 100.0% | 100.0% | 100.0% |
| [SphGeneral.cuh](SphGeneral.cuh.tsv) | 55 | 0 | 11 | 44 | 0 / 11 / 44 | 0 / 11 / 44 | 0 / 11 / 44 | 100.0% | 100.0% | 100.0% |
| [SphMarkerType.cuh](SphMarkerType.cuh.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [SphParticleRelocator.cu](SphParticleRelocator.cu.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [SphParticleRelocator.cuh](SphParticleRelocator.cuh.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [SphUtilsDevice.cu](SphUtilsDevice.cu.tsv) | 6 | 0 | 6 | 0 | 0 / 6 / 0 | 0 / 6 / 0 | 0 / 6 / 0 | — | — | — |
| [SphUtilsDevice.cuh](SphUtilsDevice.cuh.tsv) | 46 | 0 | 44 | 2 | 0 / 44 / 2 | 0 / 44 / 2 | 0 / 44 / 2 | 100.0% | 100.0% | 100.0% |
| [SphUtilsLogging.cuh](SphUtilsLogging.cuh.tsv) | 42 | 0 | 2 | 40 | 0 / 2 / 40 | 0 / 2 / 40 | 0 / 2 / 40 | 100.0% | 100.0% | 100.0% |
| [SphUtilsPrint.cu](SphUtilsPrint.cu.tsv) | 15 | 0 | 0 | 15 | 0 / 0 / 15 | 0 / 0 / 15 | 0 / 0 / 15 | 100.0% | 100.0% | 100.0% |
| [SphUtilsPrint.cuh](SphUtilsPrint.cuh.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [SphUtilsTypeConvert.cuh](SphUtilsTypeConvert.cuh.tsv) | 15 | 0 | 12 | 3 | 0 / 12 / 3 | 0 / 12 / 3 | 0 / 12 / 3 | 100.0% | 100.0% | 100.0% |
| [ChSphVisualizationVSG.h](ChSphVisualizationVSG.h.tsv) | 106 | 0 | 19 | 87 | 0 / 19 / 87 | 0 / 19 / 87 | 0 / 19 / 87 | 100.0% | 100.0% | 100.0% |
| [ChFsiFluidSystemTDPF.h](ChFsiFluidSystemTDPF.h.tsv) | 30 | 0 | 2 | 28 | 0 / 2 / 28 | 0 / 2 / 28 | 0 / 2 / 28 | 100.0% | 100.0% | 100.0% |
| [ChFsiInterfaceTDPF.h](ChFsiInterfaceTDPF.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChFsiSystemTDPF.h](ChFsiSystemTDPF.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChFsiTdpfTypes.h](ChFsiTdpfTypes.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChFsiFluidSystemTDPF_impl.h](ChFsiFluidSystemTDPF_impl.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChTdpfVisualizationVSG.h](ChTdpfVisualizationVSG.h.tsv) | 34 | 0 | 8 | 26 | 0 / 8 / 26 | 0 / 8 / 26 | 0 / 8 / 26 | 100.0% | 100.0% | 100.0% |
| [ChApiIrr.h](ChApiIrr.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChIrrCamera.h](ChIrrCamera.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChIrrEffects.h](ChIrrEffects.h.tsv) | 162 | 0 | 162 | 0 | 0 / 162 / 0 | 0 / 162 / 0 | 0 / 162 / 0 | — | — | — |
| [ChIrrGUI.h](ChIrrGUI.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChIrrMacOS.h](ChIrrMacOS.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChIrrMeshTools.h](ChIrrMeshTools.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [ChIrrNodeModel.h](ChIrrNodeModel.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChIrrNodeShape.h](ChIrrNodeShape.h.tsv) | 5 | 0 | 3 | 2 | 0 / 3 / 2 | 0 / 3 / 2 | 0 / 3 / 2 | 100.0% | 100.0% | 100.0% |
| [ChIrrSkyBoxSceneNode.h](ChIrrSkyBoxSceneNode.h.tsv) | 9 | 0 | 9 | 0 | 0 / 9 / 0 | 0 / 9 / 0 | 0 / 9 / 0 | — | — | — |
| [ChIrrTools.h](ChIrrTools.h.tsv) | 35 | 0 | 35 | 0 | 0 / 35 / 0 | 0 / 35 / 0 | 0 / 35 / 0 | — | — | — |
| [ChModalVisualSystemIrrlicht.h](ChModalVisualSystemIrrlicht.h.tsv) | 30 | 0 | 11 | 19 | 0 / 11 / 19 | 0 / 11 / 19 | 0 / 11 / 19 | 100.0% | 100.0% | 100.0% |
| [ChVisualSystemIrrlicht.h](ChVisualSystemIrrlicht.h.tsv) | 77 | 0 | 77 | 0 | 0 / 77 / 0 | 0 / 77 / 0 | 0 / 77 / 0 | — | — | — |
| [ChApiModal.h](ChApiModal.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChCmsAssembly.h](ChCmsAssembly.h.tsv) | 142 | 0 | 22 | 120 | 0 / 22 / 120 | 0 / 24 / 118 | 0 / 24 / 118 | 100.0% | 100.0% | 100.0% |
| [ChCmsDamping.h](ChCmsDamping.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [ChApiModels.h](ChApiModels.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChRobotActuation.h](ChRobotActuation.h.tsv) | 21 | 0 | 3 | 18 | 0 / 3 / 18 | 0 / 3 / 18 | 0 / 3 / 18 | 100.0% | 100.0% | 100.0% |
| [Copter.h](Copter.h.tsv) | 32 | 0 | 1 | 31 | 0 / 1 / 31 | 0 / 1 / 31 | 0 / 1 / 31 | 100.0% | 100.0% | 100.0% |
| [Little_Hexy.h](Little_Hexy.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [Curiosity.h](Curiosity.h.tsv) | 89 | 0 | 0 | 89 | 0 / 0 / 89 | 0 / 1 / 88 | 0 / 0 / 89 | 100.0% | 100.0% | 100.0% |
| [IndustrialKinematics.h](IndustrialKinematics.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [IndustrialKinematics6dofSpherical.h](IndustrialKinematics6dofSpherical.h.tsv) | 13 | 0 | 2 | 11 | 0 / 2 / 11 | 0 / 2 / 11 | 0 / 2 / 11 | 100.0% | 100.0% | 100.0% |
| [IndustrialKinematicsNdofNumerical.h](IndustrialKinematicsNdofNumerical.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [IndustrialKinematicsSCARA.h](IndustrialKinematicsSCARA.h.tsv) | 9 | 0 | 2 | 7 | 0 / 2 / 7 | 0 / 2 / 7 | 0 / 2 / 7 | 100.0% | 100.0% | 100.0% |
| [IndustrialRobot.h](IndustrialRobot.h.tsv) | 34 | 0 | 1 | 33 | 0 / 1 / 33 | 0 / 1 / 33 | 0 / 1 / 33 | 100.0% | 100.0% | 100.0% |
| [IndustrialRobot6dof.h](IndustrialRobot6dof.h.tsv) | 30 | 0 | 0 | 30 | 0 / 0 / 30 | 0 / 0 / 30 | 0 / 0 / 30 | 100.0% | 100.0% | 100.0% |
| [IndustrialRobot6dofCAD.h](IndustrialRobot6dofCAD.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [IndustrialRobotSCARA.h](IndustrialRobotSCARA.h.tsv) | 24 | 0 | 0 | 24 | 0 / 0 / 24 | 0 / 0 / 24 | 0 / 0 / 24 | 100.0% | 100.0% | 100.0% |
| [IndustrialRobotSCARA_CAD.h](IndustrialRobotSCARA_CAD.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [TrajectoryInterpolator.h](TrajectoryInterpolator.h.tsv) | 34 | 0 | 3 | 31 | 0 / 3 / 31 | 0 / 3 / 31 | 0 / 3 / 31 | 100.0% | 100.0% | 100.0% |
| [RoboSimian.h](RoboSimian.h.tsv) | 97 | 0 | 0 | 97 | 0 / 0 / 97 | 0 / 0 / 97 | 0 / 0 / 97 | 100.0% | 100.0% | 100.0% |
| [RoboSimianURDF.h](RoboSimianURDF.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [Turtlebot.h](Turtlebot.h.tsv) | 77 | 0 | 9 | 68 | 0 / 9 / 68 | 0 / 9 / 68 | 0 / 9 / 68 | 100.0% | 100.0% | 100.0% |
| [Viper.h](Viper.h.tsv) | 109 | 0 | 12 | 97 | 0 / 12 / 97 | 0 / 13 / 96 | 0 / 12 / 97 | 100.0% | 100.0% | 100.0% |
| [ChVehicleModelDefs.h](ChVehicleModelDefs.h.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [ARTcar.h](ARTcar.h.tsv) | 33 | 0 | 2 | 31 | 0 / 2 / 31 | 0 / 2 / 31 | 0 / 2 / 31 | 100.0% | 100.0% | 100.0% |
| [ARTcar_AutomaticTransmissionSimpleMap.h](ARTcar_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ARTcar_BrakeShafts.h](ARTcar_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ARTcar_BrakeSimple.h](ARTcar_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ARTcar_Chassis.h](ARTcar_Chassis.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ARTcar_DoubleWishbone.h](ARTcar_DoubleWishbone.h.tsv) | 50 | 0 | 2 | 48 | 0 / 2 / 48 | 0 / 2 / 48 | 0 / 2 / 48 | 100.0% | 100.0% | 100.0% |
| [ARTcar_Driveline4WD.h](ARTcar_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ARTcar_EngineSimpleMap.h](ARTcar_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ARTcar_PitmanArm.h](ARTcar_PitmanArm.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ARTcar_RigidTire.h](ARTcar_RigidTire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ARTcar_TMeasyTire.h](ARTcar_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ARTcar_Vehicle.h](ARTcar_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ARTcar_Wheel.h](ARTcar_Wheel.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [BMW_E90.h](BMW_E90.h.tsv) | 32 | 0 | 2 | 30 | 0 / 2 / 30 | 0 / 2 / 30 | 0 / 2 / 30 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_AntiRollBarFront.h](BMW_E90_AntiRollBarFront.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_AntiRollBarRear.h](BMW_E90_AntiRollBarRear.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_AutomaticTransmissionSimpleMap.h](BMW_E90_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_BrakeShafts.h](BMW_E90_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_Chassis.h](BMW_E90_Chassis.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_DoubleWishbone.h](BMW_E90_DoubleWishbone.h.tsv) | 28 | 0 | 1 | 27 | 0 / 1 / 27 | 0 / 1 / 27 | 0 / 1 / 27 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_Driveline.h](BMW_E90_Driveline.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_EngineSimpleMap.h](BMW_E90_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_FrontWheel.h](BMW_E90_FrontWheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_MacPhersonStrut.h](BMW_E90_MacPhersonStrut.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_RearWheel.h](BMW_E90_RearWheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_Steering.h](BMW_E90_Steering.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_TMeasyTireFront.h](BMW_E90_TMeasyTireFront.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_TMeasyTireRear.h](BMW_E90_TMeasyTireRear.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_TMsimpleTireFront.h](BMW_E90_TMsimpleTireFront.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_TMsimpleTireRear.h](BMW_E90_TMsimpleTireRear.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [BMW_E90_Vehicle.h](BMW_E90_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [CityBus.h](CityBus.h.tsv) | 30 | 0 | 2 | 28 | 0 / 2 / 28 | 0 / 2 / 28 | 0 / 2 / 28 | 100.0% | 100.0% | 100.0% |
| [CityBus_AutomaticTransmissionSimpleMap.h](CityBus_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [CityBus_BrakeShafts.h](CityBus_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [CityBus_BrakeSimple.h](CityBus_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [CityBus_Chassis.h](CityBus_Chassis.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [CityBus_Driveline2WD.h](CityBus_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [CityBus_EngineSimpleMap.h](CityBus_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [CityBus_LeafspringAxle.h](CityBus_LeafspringAxle.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [CityBus_Pac02Tire.h](CityBus_Pac02Tire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [CityBus_RackPinion.h](CityBus_RackPinion.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [CityBus_RigidTire.h](CityBus_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [CityBus_RotaryArm.h](CityBus_RotaryArm.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [CityBus_SolidAxle.h](CityBus_SolidAxle.h.tsv) | 64 | 0 | 2 | 62 | 0 / 2 / 62 | 0 / 2 / 62 | 0 / 2 / 62 | 100.0% | 100.0% | 100.0% |
| [CityBus_TMeasyTire.h](CityBus_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [CityBus_ToeBarLeafspringAxle.h](CityBus_ToeBarLeafspringAxle.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [CityBus_Vehicle.h](CityBus_Vehicle.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [CityBus_Wheel.h](CityBus_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Duro.h](Duro.h.tsv) | 34 | 0 | 2 | 32 | 0 / 2 / 32 | 0 / 2 / 32 | 0 / 2 / 32 | 100.0% | 100.0% | 100.0% |
| [Duro_AutomaticTransmissionShafts.h](Duro_AutomaticTransmissionShafts.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [Duro_BrakeShafts.h](Duro_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Duro_Chassis.h](Duro_Chassis.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Duro_DeDionAxle.h](Duro_DeDionAxle.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [Duro_Driveline4WD.h](Duro_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Duro_EngineShafts.h](Duro_EngineShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Duro_RigidTire.h](Duro_RigidTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Duro_RotaryArm.h](Duro_RotaryArm.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Duro_TMeasyTire.h](Duro_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Duro_TMsimpleTire.h](Duro_TMsimpleTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Duro_ToeBarDeDionAxle.h](Duro_ToeBarDeDionAxle.h.tsv) | 32 | 0 | 1 | 31 | 0 / 1 / 31 | 0 / 1 / 31 | 0 / 1 / 31 | 100.0% | 100.0% | 100.0% |
| [Duro_Vehicle.h](Duro_Vehicle.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [Duro_Wheel.h](Duro_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [FEDA.h](FEDA.h.tsv) | 40 | 0 | 2 | 38 | 0 / 2 / 38 | 0 / 2 / 38 | 0 / 2 / 38 | 100.0% | 100.0% | 100.0% |
| [FEDA_AntirollBarRSD.h](FEDA_AntirollBarRSD.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [FEDA_AutomaticTransmissionSimpleMap.h](FEDA_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [FEDA_BrakeShafts.h](FEDA_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [FEDA_BrakeSimple.h](FEDA_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [FEDA_Chassis.h](FEDA_Chassis.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [FEDA_DoubleWishbone.h](FEDA_DoubleWishbone.h.tsv) | 60 | 0 | 2 | 58 | 0 / 2 / 58 | 0 / 2 / 58 | 0 / 2 / 58 | 100.0% | 100.0% | 100.0% |
| [FEDA_Driveline4WD.h](FEDA_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [FEDA_EngineSimpleMap.h](FEDA_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [FEDA_Pac02Tire.h](FEDA_Pac02Tire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FEDA_PitmanArm.h](FEDA_PitmanArm.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [FEDA_RigidTire.h](FEDA_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [FEDA_TMeasyTire.h](FEDA_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FEDA_TMsimpleTire.h](FEDA_TMsimpleTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FEDA_Vehicle.h](FEDA_Vehicle.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [FEDA_Wheel.h](FEDA_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Gator.h](Gator.h.tsv) | 33 | 0 | 2 | 31 | 0 / 2 / 31 | 0 / 2 / 31 | 0 / 2 / 31 | 100.0% | 100.0% | 100.0% |
| [Gator_AutomaticTransmissionSimple.h](Gator_AutomaticTransmissionSimple.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Gator_AutomaticTransmissionSimpleMap.h](Gator_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Gator_BrakeShafts.h](Gator_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Gator_BrakeSimple.h](Gator_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Gator_Chassis.h](Gator_Chassis.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Gator_Driveline2WD.h](Gator_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Gator_EngineSimple.h](Gator_EngineSimple.h.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [Gator_EngineSimpleMap.h](Gator_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Gator_RackPinion.h](Gator_RackPinion.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Gator_RigidSuspension.h](Gator_RigidSuspension.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Gator_RigidTire.h](Gator_RigidTire.h.tsv) | 12 | 0 | 2 | 10 | 0 / 2 / 10 | 0 / 2 / 10 | 0 / 2 / 10 | 100.0% | 100.0% | 100.0% |
| [Gator_SimpleDriveline.h](Gator_SimpleDriveline.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [Gator_SingleWishbone.h](Gator_SingleWishbone.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [Gator_TMeasyTire.h](Gator_TMeasyTire.h.tsv) | 18 | 0 | 2 | 16 | 0 / 2 / 16 | 0 / 2 / 16 | 0 / 2 / 16 | 100.0% | 100.0% | 100.0% |
| [Gator_Vehicle.h](Gator_Vehicle.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [Gator_Wheel.h](Gator_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [G500.h](G500.h.tsv) | 35 | 0 | 2 | 33 | 0 / 2 / 33 | 0 / 2 / 33 | 0 / 2 / 33 | 100.0% | 100.0% | 100.0% |
| [G500_AutomaticTransmissionSimpleMap.h](G500_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [G500_BrakeShafts.h](G500_BrakeShafts.h.tsv) | 8 | 0 | 2 | 6 | 0 / 2 / 6 | 0 / 2 / 6 | 0 / 2 / 6 | 100.0% | 100.0% | 100.0% |
| [G500_BrakeSimple.h](G500_BrakeSimple.h.tsv) | 6 | 0 | 2 | 4 | 0 / 2 / 4 | 0 / 2 / 4 | 0 / 2 / 4 | 100.0% | 100.0% | 100.0% |
| [G500_Chassis.h](G500_Chassis.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [G500_Driveline4WD.h](G500_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [G500_EngineSimpleMap.h](G500_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [G500_FrontAxle.h](G500_FrontAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [G500_RearAxle.h](G500_RearAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [G500_RigidTire.h](G500_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [G500_RotaryArm.h](G500_RotaryArm.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [G500_TMeasyTire.h](G500_TMeasyTire.h.tsv) | 18 | 0 | 2 | 16 | 0 / 2 / 16 | 0 / 2 / 16 | 0 / 2 / 16 | 100.0% | 100.0% | 100.0% |
| [G500_Vehicle.h](G500_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [G500_Wheel.h](G500_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Generic_AntirollBarRSD.h](Generic_AntirollBarRSD.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [Generic_Chassis.h](Generic_Chassis.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Generic_Vehicle.h](Generic_Vehicle.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Generic_Wheel.h](Generic_Wheel.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Generic_BrakeShafts.h](Generic_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Generic_BrakeSimple.h](Generic_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Generic_Driveline2WD.h](Generic_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Generic_Driveline4WD.h](Generic_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Generic_SimpleDriveline.h](Generic_SimpleDriveline.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Generic_AutomaticTransmissionShafts.h](Generic_AutomaticTransmissionShafts.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Generic_AutomaticTransmissionSimpleMap.h](Generic_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Generic_EngineShafts.h](Generic_EngineShafts.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Generic_EngineSimple.h](Generic_EngineSimple.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [Generic_EngineSimpleMap.h](Generic_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Generic_ManualTransmissionShafts.h](Generic_ManualTransmissionShafts.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Generic_PitmanArm.h](Generic_PitmanArm.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [Generic_RackPinion.h](Generic_RackPinion.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Generic_DoubleWishbone.h](Generic_DoubleWishbone.h.tsv) | 81 | 0 | 3 | 78 | 0 / 3 / 78 | 0 / 3 / 78 | 0 / 3 / 78 | 100.0% | 100.0% | 100.0% |
| [Generic_DoubleWishboneReduced.h](Generic_DoubleWishboneReduced.h.tsv) | 30 | 0 | 2 | 28 | 0 / 2 / 28 | 0 / 2 / 28 | 0 / 2 / 28 | 100.0% | 100.0% | 100.0% |
| [Generic_HendricksonPRIMAXX.h](Generic_HendricksonPRIMAXX.h.tsv) | 29 | 0 | 1 | 28 | 0 / 1 / 28 | 0 / 1 / 28 | 0 / 1 / 28 | 100.0% | 100.0% | 100.0% |
| [Generic_MacPhersonStrut.h](Generic_MacPhersonStrut.h.tsv) | 23 | 0 | 1 | 22 | 0 / 1 / 22 | 0 / 1 / 22 | 0 / 1 / 22 | 100.0% | 100.0% | 100.0% |
| [Generic_MultiLink.h](Generic_MultiLink.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [Generic_RigidPinnedAxle.h](Generic_RigidPinnedAxle.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [Generic_RigidSuspension.h](Generic_RigidSuspension.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Generic_SolidAxle.h](Generic_SolidAxle.h.tsv) | 38 | 0 | 1 | 37 | 0 / 1 / 37 | 0 / 1 / 37 | 0 / 1 / 37 | 100.0% | 100.0% | 100.0% |
| [Generic_FialaTire.h](Generic_FialaTire.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [Generic_Pac02Tire.h](Generic_Pac02Tire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [Generic_Pac89Tire.h](Generic_Pac89Tire.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [Generic_RigidMeshTire.h](Generic_RigidMeshTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Generic_RigidTire.h](Generic_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Generic_TMeasyTire.h](Generic_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Generic_TMsimpleTire.h](Generic_TMsimpleTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [HMMWV.h](HMMWV.h.tsv) | 46 | 1 | 2 | 43 | 0 / 2 / 44 | 0 / 2 / 44 | 1 / 2 / 43 | 100.0% | 100.0% | 97.7% |
| [HMMWV_Chassis.h](HMMWV_Chassis.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [HMMWV_Vehicle.h](HMMWV_Vehicle.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [HMMWV_VehicleFull.h](HMMWV_VehicleFull.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [HMMWV_VehicleReduced.h](HMMWV_VehicleReduced.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [HMMWV_Wheel.h](HMMWV_Wheel.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [HMMWV_BrakeShafts.h](HMMWV_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [HMMWV_BrakeSimple.h](HMMWV_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [HMMWV_Driveline2WD.h](HMMWV_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [HMMWV_Driveline4WD.h](HMMWV_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [HMMWV_SimpleDriveline.h](HMMWV_SimpleDriveline.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [HMMWV_AutomaticTransmissionShafts.h](HMMWV_AutomaticTransmissionShafts.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [HMMWV_AutomaticTransmissionSimpleCVT.h](HMMWV_AutomaticTransmissionSimpleCVT.h.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [HMMWV_AutomaticTransmissionSimpleMap.h](HMMWV_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [HMMWV_EngineShafts.h](HMMWV_EngineShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [HMMWV_EngineSimple.h](HMMWV_EngineSimple.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [HMMWV_EngineSimpleMap.h](HMMWV_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [HMMWV_PitmanArm.h](HMMWV_PitmanArm.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [HMMWV_PitmanArmShafts.h](HMMWV_PitmanArmShafts.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [HMMWV_RackPinion.h](HMMWV_RackPinion.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [HMMWV_DoubleWishbone.h](HMMWV_DoubleWishbone.h.tsv) | 58 | 0 | 2 | 56 | 0 / 2 / 56 | 0 / 2 / 56 | 0 / 2 / 56 | 100.0% | 100.0% | 100.0% |
| [HMMWV_DoubleWishboneReduced.h](HMMWV_DoubleWishboneReduced.h.tsv) | 28 | 0 | 2 | 26 | 0 / 2 / 26 | 0 / 2 / 26 | 0 / 2 / 26 | 100.0% | 100.0% | 100.0% |
| [HMMWV_ANCF4LumpedTire.h](HMMWV_ANCF4LumpedTire.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [HMMWV_ANCFTire.h](HMMWV_ANCFTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [HMMWV_FialaTire.h](HMMWV_FialaTire.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [HMMWV_Pac02Tire.h](HMMWV_Pac02Tire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [HMMWV_Pac89Tire.h](HMMWV_Pac89Tire.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [HMMWV_ReissnerTire.h](HMMWV_ReissnerTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [HMMWV_RigidTire.h](HMMWV_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [HMMWV_TMeasyTire.h](HMMWV_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [HMMWV_TMsimpleTire.h](HMMWV_TMsimpleTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Cherokee.h](Cherokee.h.tsv) | 32 | 0 | 2 | 30 | 0 / 2 / 30 | 0 / 2 / 30 | 0 / 2 / 30 | 100.0% | 100.0% | 100.0% |
| [Cherokee_AutomaticTransmissionSimpleMap.h](Cherokee_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Cherokee_AutomaticTransmissionStafts.h](Cherokee_AutomaticTransmissionStafts.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Cherokee_BrakeShafts.h](Cherokee_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Cherokee_Chassis.h](Cherokee_Chassis.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Cherokee_Driveline4WD.h](Cherokee_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Cherokee_EngineShafts.h](Cherokee_EngineShafts.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Cherokee_EngineSimpleMap.h](Cherokee_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Cherokee_RigidTire.h](Cherokee_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Cherokee_SolidAxleFront.h](Cherokee_SolidAxleFront.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Cherokee_SolidAxleRear.h](Cherokee_SolidAxleRear.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Cherokee_Steering.h](Cherokee_Steering.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Cherokee_TMeasyTire.h](Cherokee_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Cherokee_Vehicle.h](Cherokee_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [Cherokee_Wheel.h](Cherokee_Wheel.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Kraz.h](Kraz.h.tsv) | 25 | 0 | 2 | 23 | 0 / 2 / 23 | 0 / 2 / 23 | 0 / 2 / 23 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor.h](Kraz_tractor.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_AutomaticTransmissionSimpleMap.h](Kraz_tractor_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_Brake.h](Kraz_tractor_Brake.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_Chassis.h](Kraz_tractor_Chassis.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_Driveline.h](Kraz_tractor_Driveline.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_EngineSimpleMap.h](Kraz_tractor_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_FrontSuspension.h](Kraz_tractor_FrontSuspension.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_RearSuspension.h](Kraz_tractor_RearSuspension.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_Steering.h](Kraz_tractor_Steering.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_Tire.h](Kraz_tractor_Tire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Kraz_tractor_Wheel.h](Kraz_tractor_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Kraz_trailer.h](Kraz_trailer.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [Kraz_trailer_Brake.h](Kraz_trailer_Brake.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Kraz_trailer_Chassis.h](Kraz_trailer_Chassis.h.tsv) | 8 | 0 | 2 | 6 | 0 / 2 / 6 | 0 / 2 / 6 | 0 / 2 / 6 | 100.0% | 100.0% | 100.0% |
| [Kraz_trailer_Suspension.h](Kraz_trailer_Suspension.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [Kraz_trailer_Tire.h](Kraz_trailer_Tire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Kraz_trailer_Wheel.h](Kraz_trailer_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [M113.h](M113.h.tsv) | 41 | 0 | 2 | 39 | 0 / 2 / 39 | 0 / 2 / 39 | 0 / 2 / 39 | 100.0% | 100.0% | 100.0% |
| [M113_BrakeShafts.h](M113_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [M113_BrakeSimple.h](M113_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [M113_Chassis.h](M113_Chassis.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [M113_Idler.h](M113_Idler.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [M113_IdlerWheel.h](M113_IdlerWheel.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [M113_RoadWheel.h](M113_RoadWheel.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [M113_Suspension.h](M113_Suspension.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [M113_Vehicle.h](M113_Vehicle.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [M113_DrivelineBDS.h](M113_DrivelineBDS.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [M113_SimpleDriveline.h](M113_SimpleDriveline.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [M113_AutomaticTransmissionShafts.h](M113_AutomaticTransmissionShafts.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [M113_AutomaticTransmissionSimple.h](M113_AutomaticTransmissionSimple.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [M113_AutomaticTransmissionSimpleMap.h](M113_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [M113_EngineShafts.h](M113_EngineShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [M113_EngineSimple.h](M113_EngineSimple.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [M113_EngineSimpleMap.h](M113_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [M113_SprocketBand.h](M113_SprocketBand.h.tsv) | 24 | 0 | 3 | 21 | 0 / 3 / 21 | 0 / 3 / 21 | 0 / 3 / 21 | 100.0% | 100.0% | 100.0% |
| [M113_SprocketDoublePin.h](M113_SprocketDoublePin.h.tsv) | 23 | 0 | 3 | 20 | 0 / 3 / 20 | 0 / 3 / 20 | 0 / 3 / 20 | 100.0% | 100.0% | 100.0% |
| [M113_SprocketSinglePin.h](M113_SprocketSinglePin.h.tsv) | 22 | 0 | 3 | 19 | 0 / 3 / 19 | 0 / 3 / 19 | 0 / 3 / 19 | 100.0% | 100.0% | 100.0% |
| [M113_TrackAssemblyBandANCF.h](M113_TrackAssemblyBandANCF.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [M113_TrackAssemblyBandBushing.h](M113_TrackAssemblyBandBushing.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [M113_TrackAssemblyDoublePin.h](M113_TrackAssemblyDoublePin.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [M113_TrackAssemblySinglePin.h](M113_TrackAssemblySinglePin.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [M113_TrackShoeBandANCF.h](M113_TrackShoeBandANCF.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [M113_TrackShoeBandBushing.h](M113_TrackShoeBandBushing.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [M113_TrackShoeDoublePin.h](M113_TrackShoeDoublePin.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [M113_TrackShoeSinglePin.h](M113_TrackShoeSinglePin.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [MAN_10t.h](MAN_10t.h.tsv) | 33 | 0 | 2 | 31 | 0 / 2 / 31 | 0 / 2 / 31 | 0 / 2 / 31 | 100.0% | 100.0% | 100.0% |
| [MAN_10t_Chassis.h](MAN_10t_Chassis.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [MAN_10t_RotaryArm2.h](MAN_10t_RotaryArm2.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [MAN_10t_Vehicle.h](MAN_10t_Vehicle.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [MAN_5t.h](MAN_5t.h.tsv) | 32 | 0 | 2 | 30 | 0 / 2 / 30 | 0 / 2 / 30 | 0 / 2 / 30 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_BrakeShafts.h](MAN_5t_BrakeShafts.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_BrakeSimple.h](MAN_5t_BrakeSimple.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_Chassis.h](MAN_5t_Chassis.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_Driveline4WD.h](MAN_5t_Driveline4WD.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_RotaryArm.h](MAN_5t_RotaryArm.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_SimpleDriveline.h](MAN_5t_SimpleDriveline.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_SimpleDrivelineXWD.h](MAN_5t_SimpleDrivelineXWD.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_Vehicle.h](MAN_5t_Vehicle.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_Wheel.h](MAN_5t_Wheel.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [MAN_7t.h](MAN_7t.h.tsv) | 33 | 0 | 2 | 31 | 0 / 2 / 31 | 0 / 2 / 31 | 0 / 2 / 31 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_Chassis.h](MAN_7t_Chassis.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_Vehicle.h](MAN_7t_Vehicle.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_AutomaticTransmissionSimple.h](MAN_5t_AutomaticTransmissionSimple.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_AutomaticTransmissionSimpleMap.h](MAN_5t_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_EngineSimple.h](MAN_5t_EngineSimple.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_EngineSimpleMap.h](MAN_5t_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_AutomaticTransmissionSimple.h](MAN_7t_AutomaticTransmissionSimple.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_AutomaticTransmissionSimpleMap.h](MAN_7t_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_EngineSimple.h](MAN_7t_EngineSimple.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_EngineSimpleMap.h](MAN_7t_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [MAN_10t_Front1Axle.h](MAN_10t_Front1Axle.h.tsv) | 27 | 0 | 1 | 26 | 0 / 1 / 26 | 0 / 1 / 26 | 0 / 1 / 26 | 100.0% | 100.0% | 100.0% |
| [MAN_10t_Front2Axle.h](MAN_10t_Front2Axle.h.tsv) | 27 | 0 | 1 | 26 | 0 / 1 / 26 | 0 / 1 / 26 | 0 / 1 / 26 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_BellcrankSolid3LinkAxle.h](MAN_5t_BellcrankSolid3LinkAxle.h.tsv) | 27 | 0 | 1 | 26 | 0 / 1 / 26 | 0 / 1 / 26 | 0 / 1 / 26 | 100.0% | 100.0% | 100.0% |
| [MAN_5t_Solid3LinkAxle.h](MAN_5t_Solid3LinkAxle.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [MAN_7t_Solid3LinkAxle.h](MAN_7t_Solid3LinkAxle.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [MAN_RigidTire.h](MAN_RigidTire.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [MAN_TMeasyTire.h](MAN_TMeasyTire.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [MAN_TMsimpleTire.h](MAN_TMsimpleTire.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [Marder.h](Marder.h.tsv) | 32 | 0 | 2 | 30 | 0 / 2 / 30 | 0 / 2 / 30 | 0 / 2 / 30 | 100.0% | 100.0% | 100.0% |
| [Marder_BrakeShafts.h](Marder_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Marder_BrakeSimple.h](Marder_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Marder_Chassis.h](Marder_Chassis.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Marder_Idler.h](Marder_Idler.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Marder_IdlerWheel.h](Marder_IdlerWheel.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [Marder_RoadWheel.h](Marder_RoadWheel.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [Marder_SimpleDriveline.h](Marder_SimpleDriveline.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Marder_SprocketSinglePin.h](Marder_SprocketSinglePin.h.tsv) | 22 | 0 | 3 | 19 | 0 / 3 / 19 | 0 / 3 / 19 | 0 / 3 / 19 | 100.0% | 100.0% | 100.0% |
| [Marder_SupportRoller.h](Marder_SupportRoller.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [Marder_Suspension.h](Marder_Suspension.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Marder_TrackAssemblySinglePin.h](Marder_TrackAssemblySinglePin.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [Marder_TrackShoeSinglePin.h](Marder_TrackShoeSinglePin.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [Marder_Vehicle.h](Marder_Vehicle.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Marder_AutomaticTransmissionShafts.h](Marder_AutomaticTransmissionShafts.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [Marder_AutomaticTransmissionSimple.h](Marder_AutomaticTransmissionSimple.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Marder_AutomaticTransmissionSimpleMap.h](Marder_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Marder_EngineShafts.h](Marder_EngineShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Marder_EngineSimple.h](Marder_EngineSimple.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [Marder_EngineSimpleMap.h](Marder_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [mrole_Driveline2WD.h](mrole_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [mrole_Driveline4WD.h](mrole_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [mrole_Driveline6WD.h](mrole_Driveline6WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [mrole_Driveline8WD.h](mrole_Driveline8WD.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [mrole_SimpleDriveline.h](mrole_SimpleDriveline.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [mrole_SimpleDrivelineXWD.h](mrole_SimpleDrivelineXWD.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [mrole.h](mrole.h.tsv) | 46 | 0 | 3 | 43 | 0 / 3 / 43 | 0 / 3 / 43 | 0 / 3 / 43 | 100.0% | 100.0% | 100.0% |
| [mrole_BrakeShafts.h](mrole_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [mrole_BrakeSimple.h](mrole_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [mrole_Chassis.h](mrole_Chassis.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [mrole_DoubleWishbone.h](mrole_DoubleWishbone.h.tsv) | 48 | 0 | 2 | 46 | 0 / 2 / 46 | 0 / 2 / 46 | 0 / 2 / 46 | 100.0% | 100.0% | 100.0% |
| [mrole_DoubleWishboneReduced.h](mrole_DoubleWishboneReduced.h.tsv) | 28 | 0 | 2 | 26 | 0 / 2 / 26 | 0 / 2 / 26 | 0 / 2 / 26 | 100.0% | 100.0% | 100.0% |
| [mrole_PitmanArm.h](mrole_PitmanArm.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [mrole_PitmanArmShafts.h](mrole_PitmanArmShafts.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [mrole_RackPinion.h](mrole_RackPinion.h.tsv) | 18 | 0 | 2 | 16 | 0 / 2 / 16 | 0 / 2 / 16 | 0 / 2 / 16 | 100.0% | 100.0% | 100.0% |
| [mrole_RigidTire.h](mrole_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [mrole_TMeasyTire.h](mrole_TMeasyTire.h.tsv) | 27 | 0 | 3 | 24 | 0 / 3 / 24 | 0 / 3 / 24 | 0 / 3 / 24 | 100.0% | 100.0% | 100.0% |
| [mrole_Vehicle.h](mrole_Vehicle.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [mrole_VehicleFull.h](mrole_VehicleFull.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [mrole_VehicleReduced.h](mrole_VehicleReduced.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [mrole_Wheel.h](mrole_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [mrole_AutomaticTransmissionShafts.h](mrole_AutomaticTransmissionShafts.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [mrole_AutomaticTransmissionSimpleMap.h](mrole_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [mrole_EngineShafts.h](mrole_EngineShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [mrole_EngineSimple.h](mrole_EngineSimple.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [mrole_EngineSimpleMap.h](mrole_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [FMTV_AntiRollBar.h](FMTV_AntiRollBar.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [FMTV_BrakeShafts.h](FMTV_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [FMTV_BrakeSimple.h](FMTV_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [FMTV_ChassisFront.h](FMTV_ChassisFront.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [FMTV_Driveline4WD.h](FMTV_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [FMTV_RigidTire.h](FMTV_RigidTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FMTV_RotaryArm.h](FMTV_RotaryArm.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FMTV_SimpleDriveline.h](FMTV_SimpleDriveline.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [FMTV_TMeasyTire.h](FMTV_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FMTV_ToebarLeafspringAxle.h](FMTV_ToebarLeafspringAxle.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [FMTV_Wheel.h](FMTV_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [LMTV.h](LMTV.h.tsv) | 35 | 0 | 2 | 33 | 0 / 2 / 33 | 0 / 2 / 33 | 0 / 2 / 33 | 100.0% | 100.0% | 100.0% |
| [LMTV_ChassisRear.h](LMTV_ChassisRear.h.tsv) | 9 | 0 | 2 | 7 | 0 / 2 / 7 | 0 / 2 / 7 | 0 / 2 / 7 | 100.0% | 100.0% | 100.0% |
| [LMTV_LeafspringAxle.h](LMTV_LeafspringAxle.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [LMTV_Vehicle.h](LMTV_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [MTV.h](MTV.h.tsv) | 37 | 0 | 2 | 35 | 0 / 2 / 35 | 0 / 2 / 35 | 0 / 2 / 35 | 100.0% | 100.0% | 100.0% |
| [MTV_Balancer.h](MTV_Balancer.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [MTV_ChassisRear.h](MTV_ChassisRear.h.tsv) | 9 | 0 | 2 | 7 | 0 / 2 / 7 | 0 / 2 / 7 | 0 / 2 / 7 | 100.0% | 100.0% | 100.0% |
| [MTV_LeafspringAxle1.h](MTV_LeafspringAxle1.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [MTV_LeafspringAxle2.h](MTV_LeafspringAxle2.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [MTV_Solid3LinkAxle1.h](MTV_Solid3LinkAxle1.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [MTV_Solid3LinkAxle2.h](MTV_Solid3LinkAxle2.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [MTV_SpringDamper.h](MTV_SpringDamper.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [MTV_Vehicle.h](MTV_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [FMTV_AutomaticTransmissionShafts.h](FMTV_AutomaticTransmissionShafts.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [FMTV_AutomaticTransmissionSimple.h](FMTV_AutomaticTransmissionSimple.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [FMTV_AutomaticTransmissionSimpleMap.h](FMTV_AutomaticTransmissionSimpleMap.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [FMTV_EngineShafts.h](FMTV_EngineShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [FMTV_EngineSimple.h](FMTV_EngineSimple.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [FMTV_EngineSimpleMap.h](FMTV_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Sedan.h](Sedan.h.tsv) | 31 | 0 | 2 | 29 | 0 / 2 / 29 | 0 / 2 / 29 | 0 / 2 / 29 | 100.0% | 100.0% | 100.0% |
| [Sedan_AIDriver.h](Sedan_AIDriver.h.tsv) | 5 | 0 | 2 | 3 | 0 / 2 / 3 | 0 / 2 / 3 | 0 / 2 / 3 | 100.0% | 100.0% | 100.0% |
| [Sedan_AutomaticTransmissionSimpleMap.h](Sedan_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Sedan_BrakeShafts.h](Sedan_BrakeShafts.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [Sedan_BrakeSimple.h](Sedan_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [Sedan_Chassis.h](Sedan_Chassis.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [Sedan_DoubleWishbone.h](Sedan_DoubleWishbone.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [Sedan_Driveline2WD.h](Sedan_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Sedan_EngineSimpleMap.h](Sedan_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [Sedan_MultiLink.h](Sedan_MultiLink.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| [Sedan_Pac02Tire.h](Sedan_Pac02Tire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [Sedan_RackPinion.h](Sedan_RackPinion.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Sedan_RigidTire.h](Sedan_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [Sedan_TMeasyTire.h](Sedan_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Sedan_TMsimpleTire.h](Sedan_TMsimpleTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [Sedan_Vehicle.h](Sedan_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [Sedan_Wheel.h](Sedan_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [UAZBUS.h](UAZBUS.h.tsv) | 34 | 0 | 2 | 32 | 0 / 2 / 32 | 0 / 2 / 32 | 0 / 2 / 32 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_AutomaticTransmissionSimpleMap.h](UAZBUS_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_BrakeShafts.h](UAZBUS_BrakeShafts.h.tsv) | 8 | 0 | 2 | 6 | 0 / 2 / 6 | 0 / 2 / 6 | 0 / 2 / 6 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_BrakeSimple.h](UAZBUS_BrakeSimple.h.tsv) | 6 | 0 | 2 | 4 | 0 / 2 / 4 | 0 / 2 / 4 | 0 / 2 / 4 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_Chassis.h](UAZBUS_Chassis.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_Driveline2WD.h](UAZBUS_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_Driveline4WD.h](UAZBUS_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_EngineSimpleMap.h](UAZBUS_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_LeafspringAxle.h](UAZBUS_LeafspringAxle.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_Pac02Tire.h](UAZBUS_Pac02Tire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_RigidTire.h](UAZBUS_RigidTire.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_RotaryArm.h](UAZBUS_RotaryArm.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_SAE.h](UAZBUS_SAE.h.tsv) | 30 | 0 | 2 | 28 | 0 / 2 / 28 | 0 / 2 / 28 | 0 / 2 / 28 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_SAELeafspringAxle.h](UAZBUS_SAELeafspringAxle.h.tsv) | 29 | 0 | 1 | 28 | 0 / 1 / 28 | 0 / 1 / 28 | 0 / 1 / 28 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_SAEToeBarLeafspringAxle.h](UAZBUS_SAEToeBarLeafspringAxle.h.tsv) | 38 | 0 | 1 | 37 | 0 / 1 / 37 | 0 / 1 / 37 | 0 / 1 / 37 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_SAEVehicle.h](UAZBUS_SAEVehicle.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_TMeasyTire.h](UAZBUS_TMeasyTire.h.tsv) | 18 | 0 | 2 | 16 | 0 / 2 / 16 | 0 / 2 / 16 | 0 / 2 / 16 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_ToeBarLeafspringAxle.h](UAZBUS_ToeBarLeafspringAxle.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_Vehicle.h](UAZBUS_Vehicle.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [UAZBUS_Wheel.h](UAZBUS_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [U401.h](U401.h.tsv) | 34 | 0 | 2 | 32 | 0 / 2 / 32 | 0 / 2 / 32 | 0 / 2 / 32 | 100.0% | 100.0% | 100.0% |
| [U401_AutomaticTransmissionSimpleMap.h](U401_AutomaticTransmissionSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [U401_BrakeShafts.h](U401_BrakeShafts.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [U401_BrakeSimple.h](U401_BrakeSimple.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [U401_Chassis.h](U401_Chassis.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [U401_Driveline2WD.h](U401_Driveline2WD.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [U401_Driveline4WD.h](U401_Driveline4WD.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [U401_EngineSimpleMap.h](U401_EngineSimpleMap.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [U401_FialaTire.h](U401_FialaTire.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [U401_PushPipeAxle.h](U401_PushPipeAxle.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [U401_RigidTire.h](U401_RigidTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [U401_RotaryArm.h](U401_RotaryArm.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [U401_TMeasyTire.h](U401_TMeasyTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [U401_TMsimpleTire.h](U401_TMsimpleTire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [U401_ToeBarPushPipeAxle.h](U401_ToeBarPushPipeAxle.h.tsv) | 30 | 0 | 1 | 29 | 0 / 1 / 29 | 0 / 1 / 29 | 0 / 1 / 29 | 100.0% | 100.0% | 100.0% |
| [U401_Vehicle.h](U401_Vehicle.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [U401_Wheel.h](U401_Wheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChApiMulticore.h](ChApiMulticore.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChDataManager.h](ChDataManager.h.tsv) | 136 | 0 | 52 | 84 | 0 / 52 / 84 | 0 / 52 / 84 | 0 / 52 / 84 | 100.0% | 100.0% | 100.0% |
| [ChMeasures.h](ChMeasures.h.tsv) | 37 | 0 | 0 | 37 | 0 / 0 / 37 | 0 / 0 / 37 | 0 / 0 / 37 | 100.0% | 100.0% | 100.0% |
| [ChMulticoreDefines.h](ChMulticoreDefines.h.tsv) | 40 | 0 | 3 | 37 | 0 / 3 / 37 | 0 / 3 / 37 | 0 / 3 / 37 | 100.0% | 100.0% | 100.0% |
| [ChSettings.h](ChSettings.h.tsv) | 52 | 0 | 0 | 52 | 0 / 0 / 52 | 0 / 0 / 52 | 0 / 0 / 52 | 100.0% | 100.0% | 100.0% |
| [ChTimerMulticore.h](ChTimerMulticore.h.tsv) | 22 | 0 | 2 | 20 | 0 / 2 / 20 | 0 / 2 / 20 | 0 / 2 / 20 | 100.0% | 100.0% | 100.0% |
| [ChCollisionSystemChronoMulticore.h](ChCollisionSystemChronoMulticore.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChContactContainerMulticore.h](ChContactContainerMulticore.h.tsv) | 17 | 0 | 4 | 13 | 0 / 4 / 13 | 0 / 4 / 13 | 0 / 4 / 13 | 100.0% | 100.0% | 100.0% |
| [ChContactContainerMulticoreNSC.h](ChContactContainerMulticoreNSC.h.tsv) | 9 | 0 | 3 | 6 | 0 / 3 / 6 | 0 / 3 / 6 | 0 / 3 / 6 | 100.0% | 100.0% | 100.0% |
| [ChContactContainerMulticoreSMC.h](ChContactContainerMulticoreSMC.h.tsv) | 9 | 0 | 3 | 6 | 0 / 3 / 6 | 0 / 3 / 6 | 0 / 3 / 6 | 100.0% | 100.0% | 100.0% |
| [ChConstraintBilateral.h](ChConstraintBilateral.h.tsv) | 9 | 0 | 3 | 6 | 0 / 3 / 6 | 0 / 3 / 6 | 0 / 3 / 6 | 100.0% | 100.0% | 100.0% |
| [ChConstraintRigidRigid.h](ChConstraintRigidRigid.h.tsv) | 21 | 0 | 1 | 20 | 0 / 1 / 20 | 0 / 1 / 20 | 0 / 1 / 20 | 100.0% | 100.0% | 100.0% |
| [ChConstraintUtils.h](ChConstraintUtils.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [Ch3DOFContainer.h](Ch3DOFContainer.h.tsv) | 134 | 0 | 3 | 131 | 0 / 3 / 131 | 0 / 4 / 130 | 0 / 3 / 131 | 100.0% | 100.0% | 100.0% |
| [ChFluidKernels.h](ChFluidKernels.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChSystemMulticore.h](ChSystemMulticore.h.tsv) | 82 | 0 | 2 | 80 | 0 / 2 / 80 | 0 / 7 / 75 | 0 / 2 / 80 | 100.0% | 100.0% | 100.0% |
| [ChIterativeSolverMulticore.h](ChIterativeSolverMulticore.h.tsv) | 35 | 0 | 4 | 31 | 0 / 4 / 31 | 0 / 4 / 31 | 0 / 4 / 31 | 100.0% | 100.0% | 100.0% |
| [ChSolverMulticore.h](ChSolverMulticore.h.tsv) | 92 | 0 | 49 | 43 | 0 / 49 / 43 | 0 / 49 / 43 | 0 / 49 / 43 | 100.0% | 100.0% | 100.0% |
| [ChMulticoreVisualizationVSG.h](ChMulticoreVisualizationVSG.h.tsv) | 50 | 0 | 21 | 29 | 0 / 21 / 29 | 0 / 21 / 29 | 0 / 21 / 29 | 100.0% | 100.0% | 100.0% |
| [ChApiMumps.h](ChApiMumps.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChMumpsEngine.h](ChMumpsEngine.h.tsv) | 20 | 0 | 12 | 8 | 0 / 12 / 8 | 0 / 12 / 8 | 0 / 12 / 8 | 100.0% | 100.0% | 100.0% |
| [ChSolverMumps.h](ChSolverMumps.h.tsv) | 9 | 0 | 4 | 5 | 0 / 4 / 5 | 0 / 4 / 5 | 0 / 4 / 5 | 100.0% | 100.0% | 100.0% |
| [ChApiPardisoMKL.h](ChApiPardisoMKL.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChSolverPardisoMKL.h](ChSolverPardisoMKL.h.tsv) | 13 | 0 | 7 | 6 | 0 / 7 / 6 | 0 / 7 / 6 | 0 / 7 / 6 | 100.0% | 100.0% | 100.0% |
| [ChApiParsers.h](ChApiParsers.h.tsv) | 3 | 0 | 2 | 1 | 0 / 2 / 1 | 0 / 2 / 1 | 0 / 2 / 1 | 100.0% | 100.0% | 100.0% |
| [ChParserAdams.h](ChParserAdams.h.tsv) | 20 | 0 | 4 | 16 | 0 / 4 / 16 | 0 / 4 / 16 | 0 / 4 / 16 | 100.0% | 100.0% | 100.0% |
| [ChParserOpenSim.h](ChParserOpenSim.h.tsv) | 24 | 0 | 0 | 24 | 0 / 0 / 24 | 0 / 0 / 24 | 0 / 0 / 24 | 100.0% | 100.0% | 100.0% |
| [ChParserPython.h](ChParserPython.h.tsv) | 19 | 0 | 19 | 0 | 0 / 19 / 0 | 0 / 19 / 0 | 0 / 19 / 0 | — | — | — |
| [ChSwigutils.h](ChSwigutils.h.tsv) | 442 | 0 | 442 | 0 | 0 / 442 / 0 | 0 / 442 / 0 | 0 / 442 / 0 | — | — | — |
| [ChParserURDF.h](ChParserURDF.h.tsv) | 36 | 0 | 1 | 35 | 0 / 1 / 35 | 0 / 1 / 35 | 0 / 1 / 35 | 100.0% | 100.0% | 100.0% |
| [ChParserURDFVisualizationVSG.h](ChParserURDFVisualizationVSG.h.tsv) | 9 | 0 | 9 | 0 | 0 / 9 / 0 | 0 / 9 / 0 | 0 / 9 / 0 | — | — | — |
| [ChParserCfdYAML.h](ChParserCfdYAML.h.tsv) | 9 | 0 | 2 | 7 | 0 / 2 / 7 | 0 / 2 / 7 | 0 / 2 / 7 | 100.0% | 100.0% | 100.0% |
| [ChParserFsiYAML.h](ChParserFsiYAML.h.tsv) | 17 | 1 | 0 | 16 | 0 / 0 / 17 | 0 / 0 / 17 | 1 / 0 / 16 | 100.0% | 100.0% | 94.1% |
| [ChParserMbsYAML.h](ChParserMbsYAML.h.tsv) | 84 | 1 | 3 | 80 | 0 / 3 / 81 | 0 / 3 / 81 | 1 / 3 / 80 | 100.0% | 100.0% | 98.8% |
| [ChParserSphYAML.h](ChParserSphYAML.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChParserTdpfYAML.h](ChParserTdpfYAML.h.tsv) | 13 | 0 | 0 | 13 | 0 / 0 / 13 | 0 / 0 / 13 | 0 / 0 / 13 | 100.0% | 100.0% | 100.0% |
| [ChParserVehicleYAML.h](ChParserVehicleYAML.h.tsv) | 15 | 1 | 1 | 13 | 0 / 1 / 14 | 0 / 1 / 14 | 1 / 1 / 13 | 100.0% | 100.0% | 92.9% |
| [ChParserWheelRigYAML.h](ChParserWheelRigYAML.h.tsv) | 29 | 0 | 2 | 27 | 0 / 2 / 27 | 0 / 2 / 27 | 0 / 2 / 27 | 100.0% | 100.0% | 100.0% |
| [ChParserYAML.h](ChParserYAML.h.tsv) | 23 | 0 | 0 | 23 | 0 / 0 / 23 | 0 / 0 / 23 | 0 / 0 / 23 | 100.0% | 100.0% | 100.0% |
| [ChApiPeridynamics.h](ChApiPeridynamics.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChMatterPeriBB.h](ChMatterPeriBB.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChMatterPeriBBimplicit.h](ChMatterPeriBBimplicit.h.tsv) | 33 | 0 | 2 | 31 | 0 / 2 / 31 | 0 / 2 / 31 | 0 / 2 / 31 | 100.0% | 100.0% | 100.0% |
| [ChMatterPeriLinearElastic.h](ChMatterPeriLinearElastic.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [ChMatterPeriLiquid.h](ChMatterPeriLiquid.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChMatterPeriSprings.h](ChMatterPeriSprings.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [ChMatterPeridynamics.h](ChMatterPeridynamics.h.tsv) | 47 | 0 | 15 | 32 | 0 / 15 / 32 | 0 / 15 / 32 | 0 / 15 / 32 | 100.0% | 100.0% | 100.0% |
| [ChNodePeri.h](ChNodePeri.h.tsv) | 38 | 0 | 12 | 26 | 0 / 12 / 26 | 0 / 12 / 26 | 0 / 12 / 26 | 100.0% | 100.0% | 100.0% |
| [ChPeridynamics.h](ChPeridynamics.h.tsv) | 57 | 0 | 23 | 34 | 0 / 23 / 34 | 0 / 23 / 34 | 0 / 23 / 34 | 100.0% | 100.0% | 100.0% |
| [ChApiPostProcess.h](ChApiPostProcess.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChBlender.h](ChBlender.h.tsv) | 50 | 0 | 1 | 49 | 0 / 1 / 49 | 0 / 1 / 49 | 0 / 1 / 49 | 100.0% | 100.0% | 100.0% |
| [ChGnuPlot.h](ChGnuPlot.h.tsv) | 44 | 0 | 0 | 44 | 0 / 0 / 44 | 0 / 0 / 44 | 0 / 0 / 44 | 100.0% | 100.0% | 100.0% |
| [ChPostProcessBase.h](ChPostProcessBase.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChPovRay.h](ChPovRay.h.tsv) | 46 | 0 | 1 | 45 | 0 / 1 / 45 | 0 / 1 / 45 | 0 / 1 / 45 | 100.0% | 100.0% | 100.0% |
| [ChApiPrecice.h](ChApiPrecice.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChPreciceAdapter.h](ChPreciceAdapter.h.tsv) | 127 | 0 | 4 | 123 | 0 / 4 / 123 | 0 / 4 / 123 | 0 / 4 / 123 | 100.0% | 100.0% | 100.0% |
| [ChPreciceAdapterMbs.h](ChPreciceAdapterMbs.h.tsv) | 81 | 0 | 3 | 78 | 0 / 3 / 78 | 0 / 4 / 77 | 0 / 3 / 78 | 100.0% | 100.0% | 100.0% |
| [ChPreciceAdapterSph.h](ChPreciceAdapterSph.h.tsv) | 47 | 0 | 4 | 43 | 0 / 4 / 43 | 0 / 4 / 43 | 0 / 4 / 43 | 100.0% | 100.0% | 100.0% |
| [ChPreciceAdapterTdpf.h](ChPreciceAdapterTdpf.h.tsv) | 32 | 0 | 4 | 28 | 0 / 4 / 28 | 0 / 4 / 28 | 0 / 4 / 28 | 100.0% | 100.0% | 100.0% |
| [ChApiROS.h](ChApiROS.h.tsv) | 3 | 0 | 2 | 1 | 0 / 2 / 1 | 0 / 2 / 1 | 0 / 2 / 1 | 100.0% | 100.0% | 100.0% |
| [ChROSBridge.h](ChROSBridge.h.tsv) | 21 | 0 | 3 | 18 | 0 / 3 / 18 | 0 / 3 / 18 | 0 / 3 / 18 | 100.0% | 100.0% | 100.0% |
| [ChROSHandler.h](ChROSHandler.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChROSManager.h](ChROSManager.h.tsv) | 11 | 0 | 3 | 8 | 0 / 3 / 8 | 0 / 3 / 8 | 0 / 3 / 8 | 100.0% | 100.0% | 100.0% |
| [ChROSMessage.h](ChROSMessage.h.tsv) | 33 | 0 | 0 | 33 | 0 / 0 / 33 | 0 / 0 / 33 | 0 / 0 / 33 | 100.0% | 100.0% | 100.0% |
| [ChROSNodeProcess.h](ChROSNodeProcess.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChROSPublisher.h](ChROSPublisher.h.tsv) | 11 | 0 | 3 | 8 | 0 / 3 / 8 | 0 / 3 / 8 | 0 / 3 / 8 | 100.0% | 100.0% | 100.0% |
| [ChROSQoS.h](ChROSQoS.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChROSSubscription.h](ChROSSubscription.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChROSCdr.h](ChROSCdr.h.tsv) | 47 | 0 | 0 | 47 | 0 / 0 / 47 | 0 / 0 / 47 | 0 / 0 / 47 | 100.0% | 100.0% | 100.0% |
| [ChROSControl.h](ChROSControl.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChROSFrame.h](ChROSFrame.h.tsv) | 12 | 0 | 12 | 0 | 0 / 12 / 0 | 0 / 12 / 0 | 0 / 12 / 0 | — | — | — |
| [ChROSMessageCodec.h](ChROSMessageCodec.h.tsv) | 60 | 0 | 4 | 56 | 0 / 4 / 56 | 0 / 4 / 56 | 0 / 4 / 56 | 100.0% | 100.0% | 100.0% |
| [ChROSQoSSpec.h](ChROSQoSSpec.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChROSSchema.h](ChROSSchema.h.tsv) | 32 | 0 | 0 | 32 | 0 / 0 / 32 | 0 / 0 / 32 | 0 / 0 / 32 | 100.0% | 100.0% | 100.0% |
| [ChROSChannel.h](ChROSChannel.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChROSRingBuffer.h](ChROSRingBuffer.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChROSSharedMemory.h](ChROSSharedMemory.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChROSBodyHandler.h](ChROSBodyHandler.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChROSClockHandler.h](ChROSClockHandler.h.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [ChROSTFHandler.h](ChROSTFHandler.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChROSRobotModelHandler.h](ChROSRobotModelHandler.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChROSViperDCMotorControlHandler.h](ChROSViperDCMotorControlHandler.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChROSAccelerometerHandler.h](ChROSAccelerometerHandler.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChROSCameraHandler.h](ChROSCameraHandler.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChROSGPSHandler.h](ChROSGPSHandler.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChROSGyroscopeHandler.h](ChROSGyroscopeHandler.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChROSIMUHandler.h](ChROSIMUHandler.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChROSLidarHandler.h](ChROSLidarHandler.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChROSMagnetometerHandler.h](ChROSMagnetometerHandler.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChROSSensorHandlerUtilities.h](ChROSSensorHandlerUtilities.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChROSDriverInputsHandler.h](ChROSDriverInputsHandler.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [ChROSNodeTypeSupport.h](ChROSNodeTypeSupport.h.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [ChROSTestUtils.h](ChROSTestUtils.h.tsv) | 11 | 0 | 11 | 0 | 0 / 11 / 0 | 0 / 11 / 0 | 0 / 11 / 0 | — | — | — |
| [ChApiSensor.h](ChApiSensor.h.tsv) | 3 | 0 | 2 | 1 | 0 / 2 / 1 | 0 / 2 / 1 | 0 / 2 / 1 | 100.0% | 100.0% | 100.0% |
| [ChDynamicsManager.h](ChDynamicsManager.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFsiSphRender.h](ChFsiSphRender.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChSensorManager.h](ChSensorManager.h.tsv) | 73 | 0 | 3 | 70 | 0 / 3 / 70 | 0 / 3 / 70 | 0 / 3 / 70 | 100.0% | 100.0% | 100.0% |
| [ChSensorRenderTypes.h](ChSensorRenderTypes.h.tsv) | 46 | 0 | 8 | 38 | 0 / 8 / 38 | 0 / 8 / 38 | 0 / 8 / 38 | 100.0% | 100.0% | 100.0% |
| [camera_noise.cu](camera_noise.cu.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [camera_noise.cuh](camera_noise.cuh.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [cuda_utils.cu](cuda_utils.cu.tsv) | 22 | 0 | 22 | 0 | 0 / 22 / 0 | 0 / 22 / 0 | 0 / 22 / 0 | — | — | — |
| [cuda_utils.cuh](cuda_utils.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [curand_utils.cu](curand_utils.cu.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [curand_utils.cuh](curand_utils.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [fsi_sph_render.cu](fsi_sph_render.cu.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [fsi_sph_render.cuh](fsi_sph_render.cuh.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [grayscale.cu](grayscale.cu.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [grayscale.cuh](grayscale.cuh.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [image_ops.cu](image_ops.cu.tsv) | 26 | 0 | 0 | 26 | 0 / 0 / 26 | 0 / 0 / 26 | 0 / 0 / 26 | 100.0% | 100.0% | 100.0% |
| [image_ops.cuh](image_ops.cuh.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [lidar_clip.cu](lidar_clip.cu.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [lidar_clip.cuh](lidar_clip.cuh.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [lidar_noise.cu](lidar_noise.cu.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [lidar_noise.cuh](lidar_noise.cuh.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [lidar_reduce.cu](lidar_reduce.cu.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [lidar_reduce.cuh](lidar_reduce.cuh.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [nn_prep.cu](nn_prep.cu.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [nn_prep.cuh](nn_prep.cuh.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [phys_cam_ops.cu](phys_cam_ops.cu.tsv) | 16 | 0 | 0 | 16 | 0 / 0 / 16 | 0 / 0 / 16 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [phys_cam_ops.cuh](phys_cam_ops.cuh.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [pointcloud.cu](pointcloud.cu.tsv) | 4 | 0 | 0 | 4 | 0 / 0 / 4 | 0 / 0 / 4 | 0 / 0 / 4 | 100.0% | 100.0% | 100.0% |
| [pointcloud.cuh](pointcloud.cuh.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [radarprocess.cu](radarprocess.cu.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [radarprocess.cuh](radarprocess.cuh.tsv) | 3 | 0 | 2 | 1 | 0 / 2 / 1 | 0 / 2 / 1 | 0 / 2 / 1 | 100.0% | 100.0% | 100.0% |
| [ChFilter.h](ChFilter.h.tsv) | 12 | 0 | 2 | 10 | 0 / 2 / 10 | 0 / 2 / 10 | 0 / 2 / 10 | 100.0% | 100.0% | 100.0% |
| [ChFilterAccess.h](ChFilterAccess.h.tsv) | 40 | 0 | 1 | 39 | 0 / 1 / 39 | 0 / 1 / 39 | 0 / 1 / 39 | 100.0% | 100.0% | 100.0% |
| [ChFilterCameraExposure.h](ChFilterCameraExposure.h.tsv) | 17 | 0 | 2 | 15 | 0 / 2 / 15 | 0 / 2 / 15 | 0 / 2 / 15 | 100.0% | 100.0% | 100.0% |
| [ChFilterCameraNoise.h](ChFilterCameraNoise.h.tsv) | 30 | 0 | 11 | 19 | 0 / 11 / 19 | 0 / 11 / 19 | 0 / 11 / 19 | 100.0% | 100.0% | 100.0% |
| [ChFilterGPSUpdate.h](ChFilterGPSUpdate.h.tsv) | 7 | 0 | 3 | 4 | 0 / 3 / 4 | 0 / 3 / 4 | 0 / 3 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFilterGrayscale.h](ChFilterGrayscale.h.tsv) | 9 | 0 | 5 | 4 | 0 / 5 / 4 | 0 / 5 / 4 | 0 / 5 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFilterIMUUpdate.h](ChFilterIMUUpdate.h.tsv) | 20 | 0 | 5 | 15 | 0 / 5 / 15 | 0 / 5 / 15 | 0 / 5 / 15 | 100.0% | 100.0% | 100.0% |
| [ChFilterImageOps.h](ChFilterImageOps.h.tsv) | 70 | 0 | 35 | 35 | 0 / 35 / 35 | 0 / 35 / 35 | 0 / 35 / 35 | 100.0% | 100.0% | 100.0% |
| [ChFilterLidarIntensityClip.h](ChFilterLidarIntensityClip.h.tsv) | 9 | 0 | 3 | 6 | 0 / 3 / 6 | 0 / 3 / 6 | 0 / 3 / 6 | 100.0% | 100.0% | 100.0% |
| [ChFilterLidarNoise.h](ChFilterLidarNoise.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFilterLidarReduce.h](ChFilterLidarReduce.h.tsv) | 8 | 0 | 4 | 4 | 0 / 4 / 4 | 0 / 4 / 4 | 0 / 4 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFilterPCfromDepth.h](ChFilterPCfromDepth.h.tsv) | 11 | 0 | 4 | 7 | 0 / 4 / 7 | 0 / 4 / 7 | 0 / 4 / 7 | 100.0% | 100.0% | 100.0% |
| [ChFilterPhysCameraAggregator.h](ChFilterPhysCameraAggregator.h.tsv) | 16 | 0 | 3 | 13 | 0 / 3 / 13 | 0 / 3 / 13 | 0 / 3 / 13 | 100.0% | 100.0% | 100.0% |
| [ChFilterPhysCameraDefocusBlur.h](ChFilterPhysCameraDefocusBlur.h.tsv) | 17 | 0 | 4 | 13 | 0 / 4 / 13 | 0 / 4 / 13 | 0 / 4 / 13 | 100.0% | 100.0% | 100.0% |
| [ChFilterPhysCameraExpsrToDV.h](ChFilterPhysCameraExpsrToDV.h.tsv) | 16 | 0 | 4 | 12 | 0 / 4 / 12 | 0 / 4 / 12 | 0 / 4 / 12 | 100.0% | 100.0% | 100.0% |
| [ChFilterPhysCameraNoise.h](ChFilterPhysCameraNoise.h.tsv) | 17 | 0 | 4 | 13 | 0 / 4 / 13 | 0 / 4 / 13 | 0 / 4 / 13 | 100.0% | 100.0% | 100.0% |
| [ChFilterPhysCameraVignetting.h](ChFilterPhysCameraVignetting.h.tsv) | 13 | 0 | 3 | 10 | 0 / 3 / 10 | 0 / 3 / 10 | 0 / 3 / 10 | 100.0% | 100.0% | 100.0% |
| [ChFilterRadarProcess.h](ChFilterRadarProcess.h.tsv) | 12 | 0 | 4 | 8 | 0 / 4 / 8 | 0 / 4 / 8 | 0 / 4 / 8 | 100.0% | 100.0% | 100.0% |
| [ChFilterRadarSavePC.h](ChFilterRadarSavePC.h.tsv) | 7 | 0 | 3 | 4 | 0 / 3 / 4 | 0 / 3 / 4 | 0 / 3 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFilterRadarVisualizeCluster.h](ChFilterRadarVisualizeCluster.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChFilterRadarXYZReturn.h](ChFilterRadarXYZReturn.h.tsv) | 11 | 0 | 5 | 6 | 0 / 5 / 6 | 0 / 5 / 6 | 0 / 5 / 6 | 100.0% | 100.0% | 100.0% |
| [ChFilterRadarXYZVisualize.h](ChFilterRadarXYZVisualize.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChFilterSave.h](ChFilterSave.h.tsv) | 7 | 0 | 2 | 5 | 0 / 2 / 5 | 0 / 2 / 5 | 0 / 2 / 5 | 100.0% | 100.0% | 100.0% |
| [ChFilterSavePtCloud.h](ChFilterSavePtCloud.h.tsv) | 7 | 0 | 3 | 4 | 0 / 3 / 4 | 0 / 3 / 4 | 0 / 3 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFilterTachometerUpdate.h](ChFilterTachometerUpdate.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChFilterVisualize.h](ChFilterVisualize.h.tsv) | 9 | 0 | 6 | 3 | 0 / 6 / 3 | 0 / 6 / 3 | 0 / 6 / 3 | 100.0% | 100.0% | 100.0% |
| [ChFilterVisualizeGuards.h](ChFilterVisualizeGuards.h.tsv) | 9 | 0 | 9 | 0 | 0 / 9 / 0 | 0 / 9 / 0 | 0 / 9 / 0 | — | — | — |
| [ChFilterVisualizePointCloud.h](ChFilterVisualizePointCloud.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChFilterMetalRTRender.h](ChFilterMetalRTRender.h.tsv) | 5 | 0 | 4 | 1 | 0 / 4 / 1 | 0 / 4 / 1 | 0 / 4 / 1 | 100.0% | 100.0% | 100.0% |
| [ChFilterMetalVisualize.h](ChFilterMetalVisualize.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChFilterMetalVisualizePointCloud.h](ChFilterMetalVisualizePointCloud.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChMetalPerfOverlay.h](ChMetalPerfOverlay.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChMetalPhysCamOps.h](ChMetalPhysCamOps.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChMetalRTDefinitions.h](ChMetalRTDefinitions.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChMetalRTDevice.h](ChMetalRTDevice.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChMetalRTEngine.h](ChMetalRTEngine.h.tsv) | 8 | 0 | 6 | 2 | 0 / 6 / 2 | 0 / 6 / 2 | 0 / 6 / 2 | 100.0% | 100.0% | 100.0% |
| [ChMetalRTRenderer.h](ChMetalRTRenderer.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [ChMetalRTScene.h](ChMetalRTScene.h.tsv) | 53 | 0 | 18 | 35 | 0 / 18 / 35 | 0 / 18 / 35 | 0 / 18 / 35 | 100.0% | 100.0% | 100.0% |
| [ChMetalRenderTypes.h](ChMetalRenderTypes.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChMetalSceneBuilder.h](ChMetalSceneBuilder.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChOrbitCameraControl.h](ChOrbitCameraControl.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChMetalPhysCamOpsMSL.h](ChMetalPhysCamOpsMSL.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChMetalRTShaderMSL.h](ChMetalRTShaderMSL.h.tsv) | 18 | 0 | 16 | 2 | 0 / 16 / 2 | 0 / 16 / 2 | 0 / 16 / 2 | 100.0% | 100.0% | 100.0% |
| [ChFilterOptixRender.h](ChFilterOptixRender.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChNVDBVolume.h](ChNVDBVolume.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChOptixDefinitions.h](ChOptixDefinitions.h.tsv) | 32 | 0 | 25 | 7 | 0 / 25 / 7 | 0 / 25 / 7 | 0 / 25 / 7 | 100.0% | 100.0% | 100.0% |
| [ChOptixEngine.h](ChOptixEngine.h.tsv) | 26 | 0 | 18 | 8 | 0 / 18 / 8 | 0 / 18 / 8 | 0 / 18 / 8 | 100.0% | 100.0% | 100.0% |
| [ChOptixGeometry.h](ChOptixGeometry.h.tsv) | 24 | 0 | 16 | 8 | 0 / 16 / 8 | 0 / 16 / 8 | 0 / 16 / 8 | 100.0% | 100.0% | 100.0% |
| [ChOptixPipeline.h](ChOptixPipeline.h.tsv) | 31 | 0 | 30 | 1 | 0 / 30 / 1 | 0 / 30 / 1 | 0 / 30 / 1 | 100.0% | 100.0% | 100.0% |
| [ChOptixScene.h](ChOptixScene.h.tsv) | 47 | 0 | 11 | 36 | 0 / 11 / 36 | 0 / 11 / 36 | 0 / 11 / 36 | 100.0% | 100.0% | 100.0% |
| [ChOptixUtils.h](ChOptixUtils.h.tsv) | 12 | 0 | 12 | 0 | 0 / 12 / 0 | 0 / 12 / 0 | 0 / 12 / 0 | — | — | — |
| [ChVisualSystemOptix.h](ChVisualSystemOptix.h.tsv) | 11 | 0 | 9 | 2 | 0 / 9 / 2 | 0 / 9 / 2 | 0 / 9 / 2 | 100.0% | 100.0% | 100.0% |
| [ChOptixDirectionalLight.cuh](ChOptixDirectionalLight.cuh.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChOptixDiskLight.cuh](ChOptixDiskLight.cuh.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChOptixEnvironmentLight.cuh](ChOptixEnvironmentLight.cuh.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChOptixLightHubs.cuh](ChOptixLightHubs.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChOptixLightStructs.h](ChOptixLightStructs.h.tsv) | 12 | 0 | 11 | 1 | 0 / 11 / 1 | 0 / 11 / 1 | 0 / 11 / 1 | 100.0% | 100.0% | 100.0% |
| [ChOptixPointLight.cuh](ChOptixPointLight.cuh.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChOptixRectangleLight.cuh](ChOptixRectangleLight.cuh.tsv) | 3 | 0 | 3 | 0 | 0 / 3 / 0 | 0 / 3 / 0 | 0 / 3 / 0 | — | — | — |
| [ChOptixSpotLight.cuh](ChOptixSpotLight.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [box.cu](box.cu.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [camera_hapke_shader.cuh](camera_hapke_shader.cuh.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [camera_legacy_shader.cuh](camera_legacy_shader.cuh.tsv) | 6 | 0 | 6 | 0 | 0 / 6 / 0 | 0 / 6 / 0 | 0 / 6 / 0 | — | — | — |
| [camera_path_shader.cuh](camera_path_shader.cuh.tsv) | 3 | 0 | 3 | 0 | 0 / 3 / 0 | 0 / 3 / 0 | 0 / 3 / 0 | — | — | — |
| [camera_raygen.cu](camera_raygen.cu.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [camera_shader.cuh](camera_shader.cuh.tsv) | 3 | 0 | 2 | 1 | 0 / 2 / 1 | 0 / 2 / 1 | 0 / 2 / 1 | 100.0% | 100.0% | 100.0% |
| [camera_utils.cuh](camera_utils.cuh.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [camera_volumetric_shader.cuh](camera_volumetric_shader.cuh.tsv) | 6 | 0 | 5 | 1 | 0 / 5 / 1 | 0 / 5 / 1 | 0 / 5 / 1 | 100.0% | 100.0% | 100.0% |
| [cylinder.cu](cylinder.cu.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [depth_cam_raygen.cu](depth_cam_raygen.cu.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [depth_cam_shader.cuh](depth_cam_shader.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [device_utils.cuh](device_utils.cuh.tsv) | 27 | 0 | 27 | 0 | 0 / 27 / 0 | 0 / 27 / 0 | 0 / 27 / 0 | — | — | — |
| [lidar_raygen.cu](lidar_raygen.cu.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [lidar_shader.cuh](lidar_shader.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [material_shaders.cu](material_shaders.cu.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [miss.cu](miss.cu.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [normal_cam_raygen.cu](normal_cam_raygen.cu.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [normal_cam_shader.cuh](normal_cam_shader.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [nvdb_vol_intersect.cu](nvdb_vol_intersect.cu.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [phys_cam_raygen.cu](phys_cam_raygen.cu.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [radar_raygen.cu](radar_raygen.cu.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [radar_shader.cuh](radar_shader.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [segment_cam_raygen.cu](segment_cam_raygen.cu.tsv) | 2 | 0 | 1 | 1 | 0 / 1 / 1 | 0 / 1 / 1 | 0 / 1 / 1 | 100.0% | 100.0% | 100.0% |
| [segment_cam_shader.cuh](segment_cam_shader.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [shader_utils.cuh](shader_utils.cuh.tsv) | 23 | 0 | 23 | 0 | 0 / 23 / 0 | 0 / 23 / 0 | 0 / 23 / 0 | — | — | — |
| [shadow_shader.cuh](shadow_shader.cuh.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [sphere.cu](sphere.cu.tsv) | 1 | 0 | 0 | 1 | 0 / 0 / 1 | 0 / 0 / 1 | 0 / 0 / 1 | 100.0% | 100.0% | 100.0% |
| [ChCameraSensor.h](ChCameraSensor.h.tsv) | 43 | 0 | 5 | 38 | 0 / 5 / 38 | 0 / 5 / 38 | 0 / 5 / 38 | 100.0% | 100.0% | 100.0% |
| [ChDepthCamera.h](ChDepthCamera.h.tsv) | 19 | 0 | 5 | 14 | 0 / 5 / 14 | 0 / 5 / 14 | 0 / 5 / 14 | 100.0% | 100.0% | 100.0% |
| [ChGPSSensor.h](ChGPSSensor.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChIMUSensor.h](ChIMUSensor.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [ChLidarSensor.h](ChLidarSensor.h.tsv) | 38 | 0 | 5 | 33 | 0 / 5 / 33 | 0 / 5 / 33 | 0 / 5 / 33 | 100.0% | 100.0% | 100.0% |
| [ChMetalSensor.h](ChMetalSensor.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChNoiseModel.h](ChNoiseModel.h.tsv) | 27 | 0 | 5 | 22 | 0 / 5 / 22 | 0 / 5 / 22 | 0 / 5 / 22 | 100.0% | 100.0% | 100.0% |
| [ChNormalCamera.h](ChNormalCamera.h.tsv) | 15 | 0 | 5 | 10 | 0 / 5 / 10 | 0 / 5 / 10 | 0 / 5 / 10 | 100.0% | 100.0% | 100.0% |
| [ChOptixSensor.h](ChOptixSensor.h.tsv) | 11 | 0 | 3 | 8 | 0 / 3 / 8 | 0 / 3 / 8 | 0 / 3 / 8 | 100.0% | 100.0% | 100.0% |
| [ChPhysCameraSensor.h](ChPhysCameraSensor.h.tsv) | 85 | 0 | 5 | 80 | 0 / 5 / 80 | 0 / 5 / 80 | 0 / 5 / 80 | 100.0% | 100.0% | 100.0% |
| [ChRadarSensor.h](ChRadarSensor.h.tsv) | 21 | 0 | 5 | 16 | 0 / 5 / 16 | 0 / 5 / 16 | 0 / 5 / 16 | 100.0% | 100.0% | 100.0% |
| [ChSegmentationCamera.h](ChSegmentationCamera.h.tsv) | 15 | 0 | 5 | 10 | 0 / 5 / 10 | 0 / 5 / 10 | 0 / 5 / 10 | 100.0% | 100.0% | 100.0% |
| [ChSensor.h](ChSensor.h.tsv) | 56 | 0 | 2 | 54 | 0 / 2 / 54 | 0 / 2 / 54 | 0 / 2 / 54 | 100.0% | 100.0% | 100.0% |
| [ChSensorBuffer.h](ChSensorBuffer.h.tsv) | 32 | 0 | 1 | 31 | 0 / 1 / 31 | 0 / 1 / 31 | 0 / 1 / 31 | 100.0% | 100.0% | 100.0% |
| [ChTachometerSensor.h](ChTachometerSensor.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChVulkanCameraSensor.h](ChVulkanCameraSensor.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [ChVulkanSensor.h](ChVulkanSensor.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [Sensor.h](Sensor.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChGPSUtils.h](ChGPSUtils.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChSensorImageCompare.h](ChSensorImageCompare.h.tsv) | 19 | 0 | 0 | 19 | 0 / 0 / 19 | 0 / 0 / 19 | 0 / 0 / 19 | 100.0% | 100.0% | 100.0% |
| [ChSensorUtils.h](ChSensorUtils.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChSensorUtilsJSON.h](ChSensorUtilsJSON.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 0 / 12 | 100.0% | 100.0% | 100.0% |
| [CudaMallocHelper.h](CudaMallocHelper.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [Dbscan.h](Dbscan.h.tsv) | 17 | 0 | 2 | 15 | 0 / 2 / 15 | 0 / 2 / 15 | 0 / 2 / 15 | 100.0% | 100.0% | 100.0% |
| [Kdtree.h](Kdtree.h.tsv) | 19 | 0 | 3 | 16 | 0 / 3 / 16 | 0 / 3 / 16 | 0 / 3 / 16 | 100.0% | 100.0% | 100.0% |
| [ChFilterVulkanRTRender.h](ChFilterVulkanRTRender.h.tsv) | 5 | 0 | 4 | 1 | 0 / 4 / 1 | 0 / 4 / 1 | 0 / 4 / 1 | 100.0% | 100.0% | 100.0% |
| [ChVulkanRTBuffer.h](ChVulkanRTBuffer.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [ChVulkanRTDefinitions.h](ChVulkanRTDefinitions.h.tsv) | 3 | 0 | 3 | 0 | 0 / 3 / 0 | 0 / 3 / 0 | 0 / 3 / 0 | — | — | — |
| [ChVulkanRTDevice.h](ChVulkanRTDevice.h.tsv) | 15 | 0 | 15 | 0 | 0 / 15 / 0 | 0 / 15 / 0 | 0 / 15 / 0 | — | — | — |
| [ChVulkanRTEngine.h](ChVulkanRTEngine.h.tsv) | 8 | 0 | 6 | 2 | 0 / 6 / 2 | 0 / 6 / 2 | 0 / 6 / 2 | 100.0% | 100.0% | 100.0% |
| [ChVulkanRTScene.h](ChVulkanRTScene.h.tsv) | 33 | 0 | 14 | 19 | 0 / 14 / 19 | 0 / 14 / 19 | 0 / 14 / 19 | 100.0% | 100.0% | 100.0% |
| [ChVulkanRTUtils.h](ChVulkanRTUtils.h.tsv) | 3 | 0 | 3 | 0 | 0 / 3 / 0 | 0 / 3 / 0 | 0 / 3 / 0 | — | — | — |
| [ChChronoCsharp.h](ChChronoCsharp.h.tsv) | 1 | 0 | 1 | 0 | 0 / 1 / 0 | 0 / 1 / 0 | 0 / 1 / 0 | — | — | — |
| [ChSystem.i](ChSystem.i.tsv) | 22 | 0 | 2 | 20 | 0 / 2 / 20 | 0 / 2 / 20 | 0 / 2 / 20 | 100.0% | 100.0% | 100.0% |
| [SynApi.h](SynApi.h.tsv) | 3 | 0 | 2 | 1 | 0 / 2 / 1 | 0 / 2 / 1 | 0 / 2 / 1 | 100.0% | 100.0% | 100.0% |
| [SynChronoManager.h](SynChronoManager.h.tsv) | 40 | 0 | 2 | 38 | 0 / 2 / 38 | 0 / 2 / 38 | 0 / 2 / 38 | 100.0% | 100.0% | 100.0% |
| [SynAgent.h](SynAgent.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [SynAgentFactory.h](SynAgentFactory.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [SynCopterAgent.h](SynCopterAgent.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [SynEnvironmentAgent.h](SynEnvironmentAgent.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [SynSCMTerrainAgent.h](SynSCMTerrainAgent.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [SynTrackedVehicleAgent.h](SynTrackedVehicleAgent.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [SynWheeledVehicleAgent.h](SynWheeledVehicleAgent.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [SynCommunicator.h](SynCommunicator.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [SynDDSCommunicator.h](SynDDSCommunicator.h.tsv) | 18 | 0 | 18 | 0 | 0 / 18 / 0 | 0 / 18 / 0 | 0 / 18 / 0 | — | — | — |
| [SynDDSListener.h](SynDDSListener.h.tsv) | 22 | 0 | 22 | 0 | 0 / 22 / 0 | 0 / 22 / 0 | 0 / 22 / 0 | — | — | — |
| [SynDDSPublisher.h](SynDDSPublisher.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [SynDDSSubscriber.h](SynDDSSubscriber.h.tsv) | 12 | 0 | 12 | 0 | 0 / 12 / 0 | 0 / 12 / 0 | 0 / 12 / 0 | — | — | — |
| [SynDDSTopic.h](SynDDSTopic.h.tsv) | 10 | 0 | 10 | 0 | 0 / 10 / 0 | 0 / 10 / 0 | 0 / 10 / 0 | — | — | — |
| [SynDDSMessage.h](SynDDSMessage.h.tsv) | 27 | 0 | 27 | 0 | 0 / 27 / 0 | 0 / 27 / 0 | 0 / 27 / 0 | — | — | — |
| [SynDDSMessagePubSubTypes.h](SynDDSMessagePubSubTypes.h.tsv) | 13 | 0 | 13 | 0 | 0 / 13 / 0 | 0 / 13 / 0 | 0 / 13 / 0 | — | — | — |
| [SynMPICommunicator.h](SynMPICommunicator.h.tsv) | 16 | 0 | 7 | 9 | 0 / 7 / 9 | 0 / 7 / 9 | 0 / 7 / 9 | 100.0% | 100.0% | 100.0% |
| [SynControllerFunctions.h](SynControllerFunctions.h.tsv) | 9 | 0 | 0 | 9 | 0 / 0 / 9 | 0 / 0 / 9 | 0 / 0 / 9 | 100.0% | 100.0% | 100.0% |
| [SynMultiPathDriver.h](SynMultiPathDriver.h.tsv) | 22 | 0 | 1 | 21 | 0 / 1 / 21 | 0 / 1 / 21 | 0 / 1 / 21 | 100.0% | 100.0% | 100.0% |
| [SynFlatBuffersManager.h](SynFlatBuffersManager.h.tsv) | 15 | 0 | 3 | 12 | 0 / 3 / 12 | 0 / 3 / 12 | 0 / 3 / 12 | 100.0% | 100.0% | 100.0% |
| [SynApproachMessage.h](SynApproachMessage.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [SynCopterMessage.h](SynCopterMessage.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [SynEnvironmentMessage.h](SynEnvironmentMessage.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [SynFlatBuffers_generated.h](SynFlatBuffers_generated.h.tsv) | 629 | 0 | 96 | 533 | 0 / 96 / 533 | 0 / 96 / 533 | 0 / 96 / 533 | 100.0% | 100.0% | 100.0% |
| [SynMAPMessage.h](SynMAPMessage.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [SynMessage.h](SynMessage.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [SynMessageFactory.h](SynMessageFactory.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [SynMessageUtils.h](SynMessageUtils.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [SynSCMMessage.h](SynSCMMessage.h.tsv) | 5 | 0 | 0 | 5 | 0 / 0 / 5 | 0 / 0 / 5 | 0 / 0 / 5 | 100.0% | 100.0% | 100.0% |
| [SynSPATMessage.h](SynSPATMessage.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [SynSimulationMessage.h](SynSimulationMessage.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [SynTrackedVehicleMessage.h](SynTrackedVehicleMessage.h.tsv) | 30 | 0 | 0 | 30 | 0 / 0 / 30 | 0 / 0 / 30 | 0 / 0 / 30 | 100.0% | 100.0% | 100.0% |
| [SynWheeledVehicleMessage.h](SynWheeledVehicleMessage.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [SynDataPath.h](SynDataPath.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [SynGPSTools.h](SynGPSTools.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [SynLog.h](SynLog.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChApiVehicle.h](ChApiVehicle.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChChassis.h](ChChassis.h.tsv) | 66 | 0 | 11 | 55 | 0 / 11 / 55 | 0 / 11 / 55 | 0 / 11 / 55 | 100.0% | 100.0% | 100.0% |
| [ChDriveline.h](ChDriveline.h.tsv) | 8 | 0 | 2 | 6 | 0 / 2 / 6 | 0 / 2 / 6 | 0 / 2 / 6 | 100.0% | 100.0% | 100.0% |
| [ChDriver.h](ChDriver.h.tsv) | 18 | 0 | 4 | 14 | 0 / 4 / 14 | 0 / 4 / 14 | 0 / 4 / 14 | 100.0% | 100.0% | 100.0% |
| [ChEngine.h](ChEngine.h.tsv) | 11 | 0 | 4 | 7 | 0 / 4 / 7 | 0 / 4 / 7 | 0 / 4 / 7 | 100.0% | 100.0% | 100.0% |
| [ChPart.h](ChPart.h.tsv) | 43 | 0 | 6 | 37 | 0 / 6 / 37 | 0 / 6 / 37 | 0 / 6 / 37 | 100.0% | 100.0% | 100.0% |
| [ChPowertrainAssembly.h](ChPowertrainAssembly.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChSubsysDefs.h](ChSubsysDefs.h.tsv) | 45 | 0 | 3 | 42 | 0 / 3 / 42 | 0 / 3 / 42 | 0 / 3 / 42 | 100.0% | 100.0% | 100.0% |
| [ChTerrain.h](ChTerrain.h.tsv) | 25 | 0 | 7 | 18 | 0 / 7 / 18 | 0 / 7 / 18 | 0 / 7 / 18 | 100.0% | 100.0% | 100.0% |
| [ChTransmission.h](ChTransmission.h.tsv) | 52 | 0 | 2 | 50 | 0 / 2 / 50 | 0 / 2 / 50 | 0 / 2 / 50 | 100.0% | 100.0% | 100.0% |
| [ChVehicle.h](ChVehicle.h.tsv) | 70 | 0 | 3 | 67 | 0 / 3 / 67 | 0 / 3 / 67 | 0 / 3 / 67 | 100.0% | 100.0% | 100.0% |
| [ChVehicleDataPath.h](ChVehicleDataPath.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChVehicleOutput.h](ChVehicleOutput.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChVehicleVisualSystem.h](ChVehicleVisualSystem.h.tsv) | 24 | 0 | 16 | 8 | 0 / 16 / 8 | 0 / 16 / 8 | 0 / 16 / 8 | 100.0% | 100.0% | 100.0% |
| [ChWorldFrame.h](ChWorldFrame.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChChassisConnectorArticulated.h](ChChassisConnectorArticulated.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChChassisConnectorFifthWheel.h](ChChassisConnectorFifthWheel.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChChassisConnectorHitch.h](ChChassisConnectorHitch.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChChassisConnectorTorsion.h](ChChassisConnectorTorsion.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChRigidChassis.h](ChRigidChassis.h.tsv) | 23 | 0 | 2 | 21 | 0 / 2 / 21 | 0 / 2 / 21 | 0 / 2 / 21 | 100.0% | 100.0% | 100.0% |
| [ChassisConnectorArticulated.h](ChassisConnectorArticulated.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChassisConnectorFifthWheel.h](ChassisConnectorFifthWheel.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChassisConnectorHitch.h](ChassisConnectorHitch.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChassisConnectorTorsion.h](ChassisConnectorTorsion.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [RigidChassis.h](RigidChassis.h.tsv) | 10 | 0 | 2 | 8 | 0 / 2 / 8 | 0 / 2 / 8 | 0 / 2 / 8 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimBaseNode.h](ChVehicleCosimBaseNode.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimDBPRig.h](ChVehicleCosimDBPRig.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 0 / 18 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimOtherNode.h](ChVehicleCosimOtherNode.h.tsv) | 2 | 0 | 0 | 2 | 0 / 0 / 2 | 0 / 0 / 2 | 0 / 0 / 2 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNode.h](ChVehicleCosimTerrainNode.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 0 / 11 | 0 / 0 / 11 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTireNode.h](ChVehicleCosimTireNode.h.tsv) | 16 | 0 | 0 | 16 | 0 / 0 / 16 | 0 / 0 / 16 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTrackedMBSNode.h](ChVehicleCosimTrackedMBSNode.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimWheeledMBSNode.h](ChVehicleCosimWheeledMBSNode.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimCuriosityNode.h](ChVehicleCosimCuriosityNode.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimRigNode.h](ChVehicleCosimRigNode.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTrackedVehicleNode.h](ChVehicleCosimTrackedVehicleNode.h.tsv) | 25 | 2 | 1 | 22 | 2 / 1 / 22 | 2 / 2 / 21 | 2 / 2 / 21 | 91.7% | 91.3% | 91.3% |
| [ChVehicleCosimViperNode.h](ChVehicleCosimViperNode.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimWheeledVehicleNode.h](ChVehicleCosimWheeledVehicleNode.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNodeChrono.h](ChVehicleCosimTerrainNodeChrono.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNodeGranularDEM.h](ChVehicleCosimTerrainNodeGranularDEM.h.tsv) | 32 | 0 | 3 | 29 | 0 / 3 / 29 | 0 / 3 / 29 | 0 / 3 / 29 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNodeGranularOMP.h](ChVehicleCosimTerrainNodeGranularOMP.h.tsv) | 39 | 0 | 1 | 38 | 0 / 1 / 38 | 0 / 1 / 38 | 0 / 1 / 38 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNodeGranularSPH.h](ChVehicleCosimTerrainNodeGranularSPH.h.tsv) | 24 | 0 | 5 | 19 | 0 / 5 / 19 | 0 / 5 / 19 | 0 / 5 / 19 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNodeRigid.h](ChVehicleCosimTerrainNodeRigid.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTerrainNodeSCM.h](ChVehicleCosimTerrainNodeSCM.h.tsv) | 20 | 0 | 2 | 18 | 0 / 2 / 18 | 0 / 2 / 18 | 0 / 2 / 18 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTireNodeBypass.h](ChVehicleCosimTireNodeBypass.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTireNodeFlexible.h](ChVehicleCosimTireNodeFlexible.h.tsv) | 20 | 0 | 4 | 16 | 0 / 4 / 16 | 0 / 4 / 16 | 0 / 4 / 16 | 100.0% | 100.0% | 100.0% |
| [ChVehicleCosimTireNodeRigid.h](ChVehicleCosimTireNodeRigid.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [AIDriver.h](AIDriver.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ChAIDriver.h](ChAIDriver.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChDataDriver.h](ChDataDriver.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChHumanDriver.h](ChHumanDriver.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChInteractiveDriver.h](ChInteractiveDriver.h.tsv) | 29 | 0 | 2 | 27 | 0 / 2 / 27 | 0 / 2 / 27 | 0 / 2 / 27 | 100.0% | 100.0% | 100.0% |
| [ChPathFollowerACCDriver.h](ChPathFollowerACCDriver.h.tsv) | 13 | 0 | 0 | 13 | 0 / 0 / 13 | 0 / 0 / 13 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChPathFollowerDriver.h](ChPathFollowerDriver.h.tsv) | 49 | 0 | 6 | 43 | 0 / 6 / 43 | 0 / 6 / 43 | 0 / 6 / 43 | 100.0% | 100.0% | 100.0% |
| [FMU_ForceElementTire.h](FMU_ForceElementTire.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [FMU_PathFollowerDriver.h](cosim.FMU_PathFollowerDriver.h.tsv) | 17 | 0 | 4 | 13 | 0 / 4 / 13 | 0 / 4 / 13 | 0 / 4 / 13 | 100.0% | 100.0% | 100.0% |
| [FMU_Powertrain.h](FMU_Powertrain.h.tsv) | 7 | 0 | 0 | 7 | 0 / 0 / 7 | 0 / 0 / 7 | 0 / 0 / 7 | 100.0% | 100.0% | 100.0% |
| [FMU_WheeledVehicle.h](FMU_WheeledVehicle.h.tsv) | 14 | 0 | 3 | 11 | 0 / 3 / 11 | 0 / 3 / 11 | 0 / 3 / 11 | 100.0% | 100.0% | 100.0% |
| [FMU_WheeledVehiclePtrain.h](FMU_WheeledVehiclePtrain.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [FMU_PathFollowerDriver.h](modex.FMU_PathFollowerDriver.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [AutomaticTransmissionShafts.h](AutomaticTransmissionShafts.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [AutomaticTransmissionSimpleCVT.h](AutomaticTransmissionSimpleCVT.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [AutomaticTransmissionSimpleMap.h](AutomaticTransmissionSimpleMap.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChAutomaticTransmissionShafts.h](ChAutomaticTransmissionShafts.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChAutomaticTransmissionSimpleCVT.h](ChAutomaticTransmissionSimpleCVT.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChAutomaticTransmissionSimpleMap.h](ChAutomaticTransmissionSimpleMap.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChEngineShafts.h](ChEngineShafts.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChEngineSimple.h](ChEngineSimple.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChEngineSimpleMap.h](ChEngineSimpleMap.h.tsv) | 16 | 0 | 0 | 16 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 0 / 16 | 100.0% | 100.0% | 100.0% |
| [ChManualTransmissionShafts.h](ChManualTransmissionShafts.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [EngineShafts.h](EngineShafts.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [EngineSimple.h](EngineSimple.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [EngineSimpleMap.h](EngineSimpleMap.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ManualTransmissionShafts.h](ManualTransmissionShafts.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [CRGTerrain.h](CRGTerrain.h.tsv) | 33 | 0 | 1 | 32 | 0 / 1 / 32 | 0 / 1 / 32 | 0 / 1 / 32 | 100.0% | 100.0% | 100.0% |
| [CRMTerrain.h](CRMTerrain.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [FEATerrain.h](FEATerrain.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [FlatTerrain.h](FlatTerrain.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [GranularTerrain.h](GranularTerrain.h.tsv) | 25 | 0 | 1 | 24 | 0 / 1 / 24 | 0 / 1 / 24 | 0 / 1 / 24 | 100.0% | 100.0% | 100.0% |
| [ObsModTerrain.h](ObsModTerrain.h.tsv) | 11 | 0 | 0 | 11 | 0 / 0 / 11 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [RandomSurfaceTerrain.h](RandomSurfaceTerrain.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [RigidTerrain.h](RigidTerrain.h.tsv) | 31 | 0 | 1 | 30 | 0 / 1 / 30 | 0 / 1 / 30 | 0 / 1 / 30 | 100.0% | 100.0% | 100.0% |
| [SCMGpu.h](SCMGpu.h.tsv) | 11 | 0 | 11 | 0 | 0 / 11 / 0 | 0 / 11 / 0 | 0 / 11 / 0 | — | — | — |
| [SCMGpuTypes.h](SCMGpuTypes.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [SCMRaycastGpu.h](SCMRaycastGpu.h.tsv) | 6 | 0 | 6 | 0 | 0 / 6 / 0 | 0 / 6 / 0 | 0 / 6 / 0 | — | — | — |
| [SCMRaycastGpuTypes.h](SCMRaycastGpuTypes.h.tsv) | 6 | 0 | 6 | 0 | 0 / 6 / 0 | 0 / 6 / 0 | 0 / 6 / 0 | — | — | — |
| [SCMTerrain.h](SCMTerrain.h.tsv) | 68 | 0 | 2 | 66 | 0 / 2 / 66 | 0 / 2 / 66 | 0 / 2 / 66 | 100.0% | 100.0% | 100.0% |
| [SCMGpuKernels.cu](SCMGpuKernels.cu.tsv) | 8 | 0 | 5 | 3 | 0 / 5 / 3 | 0 / 5 / 3 | 0 / 5 / 3 | 100.0% | 100.0% | 100.0% |
| [SCMRaycastGpuKernels.cu](SCMRaycastGpuKernels.cu.tsv) | 20 | 0 | 16 | 4 | 0 / 16 / 4 | 0 / 16 / 4 | 0 / 16 / 4 | 100.0% | 100.0% | 100.0% |
| [ChDrivelineTV.h](ChDrivelineTV.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChIdler.h](ChIdler.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChSprocket.h](ChSprocket.h.tsv) | 32 | 0 | 1 | 31 | 0 / 1 / 31 | 0 / 1 / 31 | 0 / 1 / 31 | 100.0% | 100.0% | 100.0% |
| [ChTrackAssembly.h](ChTrackAssembly.h.tsv) | 52 | 0 | 1 | 51 | 0 / 1 / 51 | 0 / 1 / 51 | 0 / 1 / 51 | 100.0% | 100.0% | 100.0% |
| [ChTrackBrake.h](ChTrackBrake.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChTrackContactManager.h](ChTrackContactManager.h.tsv) | 29 | 0 | 2 | 27 | 0 / 2 / 27 | 0 / 2 / 27 | 0 / 2 / 27 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoe.h](ChTrackShoe.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChTrackSuspension.h](ChTrackSuspension.h.tsv) | 28 | 0 | 1 | 27 | 0 / 1 / 27 | 0 / 1 / 27 | 0 / 1 / 27 | 100.0% | 100.0% | 100.0% |
| [ChTrackWheel.h](ChTrackWheel.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChTrackedVehicle.h](ChTrackedVehicle.h.tsv) | 52 | 0 | 1 | 51 | 0 / 1 / 51 | 0 / 1 / 51 | 0 / 1 / 51 | 100.0% | 100.0% | 100.0% |
| [ChTrackedVehicleVisualSystemIrrlicht.h](ChTrackedVehicleVisualSystemIrrlicht.h.tsv) | 9 | 0 | 9 | 0 | 0 / 9 / 0 | 0 / 9 / 0 | 0 / 9 / 0 | — | — | — |
| [ChTrackedVehicleVisualSystemVSG.h](ChTrackedVehicleVisualSystemVSG.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChTrackBrakeShafts.h](ChTrackBrakeShafts.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChTrackBrakeSimple.h](ChTrackBrakeSimple.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [TrackBrakeShafts.h](TrackBrakeShafts.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [TrackBrakeSimple.h](TrackBrakeSimple.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChSimpleTrackDriveline.h](ChSimpleTrackDriveline.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChTrackDrivelineBDS.h](ChTrackDrivelineBDS.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [SimpleTrackDriveline.h](SimpleTrackDriveline.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [TrackDrivelineBDS.h](TrackDrivelineBDS.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChDistanceIdler.h](ChDistanceIdler.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [ChTranslationalIdler.h](ChTranslationalIdler.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [DistanceIdler.h](DistanceIdler.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [TranslationalIdler.h](TranslationalIdler.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChSprocketBand.h](ChSprocketBand.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChSprocketDoublePin.h](ChSprocketDoublePin.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChSprocketSinglePin.h](ChSprocketSinglePin.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [SprocketBand.h](SprocketBand.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [SprocketDoublePin.h](SprocketDoublePin.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [SprocketSinglePin.h](SprocketSinglePin.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [ChRotationalDamperSuspension.h](ChRotationalDamperSuspension.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChTranslationalDamperSuspension.h](ChTranslationalDamperSuspension.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [RotationalDamperSuspension.h](RotationalDamperSuspension.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [TranslationalDamperSuspension.h](TranslationalDamperSuspension.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChTrackTestRig.h](ChTrackTestRig.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChTrackTestRigDataDriver.h](ChTrackTestRigDataDriver.h.tsv) | 5 | 0 | 1 | 4 | 0 / 1 / 4 | 0 / 1 / 4 | 0 / 1 / 4 | 100.0% | 100.0% | 100.0% |
| [ChTrackTestRigDriver.h](ChTrackTestRigDriver.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChTrackTestRigInteractiveDriver.h](ChTrackTestRigInteractiveDriver.h.tsv) | 12 | 0 | 1 | 11 | 0 / 1 / 11 | 0 / 1 / 11 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChTrackTestRigRoadDriver.h](ChTrackTestRigRoadDriver.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChTrackTestRigVisualSystemIRR.h](ChTrackTestRigVisualSystemIRR.h.tsv) | 12 | 0 | 12 | 0 | 0 / 12 / 0 | 0 / 12 / 0 | 0 / 12 / 0 | — | — | — |
| [ChTrackTestRigVisualSystemVSG.h](ChTrackTestRigVisualSystemVSG.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChTrackAssemblyBand.h](ChTrackAssemblyBand.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChTrackAssemblyBandANCF.h](ChTrackAssemblyBandANCF.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [ChTrackAssemblyBandBushing.h](ChTrackAssemblyBandBushing.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChTrackAssemblyDoublePin.h](ChTrackAssemblyDoublePin.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChTrackAssemblySegmented.h](ChTrackAssemblySegmented.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChTrackAssemblySinglePin.h](ChTrackAssemblySinglePin.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [TrackAssemblyBandANCF.h](TrackAssemblyBandANCF.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [TrackAssemblyBandBushing.h](TrackAssemblyBandBushing.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [TrackAssemblyDoublePin.h](TrackAssemblyDoublePin.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [TrackAssemblySinglePin.h](TrackAssemblySinglePin.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoeBand.h](ChTrackShoeBand.h.tsv) | 42 | 0 | 1 | 41 | 0 / 1 / 41 | 0 / 1 / 41 | 0 / 1 / 41 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoeBandANCF.h](ChTrackShoeBandANCF.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoeBandBushing.h](ChTrackShoeBandBushing.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoeDoublePin.h](ChTrackShoeDoublePin.h.tsv) | 27 | 0 | 1 | 26 | 0 / 1 / 26 | 0 / 1 / 26 | 0 / 1 / 26 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoeSegmented.h](ChTrackShoeSegmented.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChTrackShoeSinglePin.h](ChTrackShoeSinglePin.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [TrackShoeBandANCF.h](TrackShoeBandANCF.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [TrackShoeBandBushing.h](TrackShoeBandBushing.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [TrackShoeDoublePin.h](TrackShoeDoublePin.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [TrackShoeSinglePin.h](TrackShoeSinglePin.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChDoubleTrackWheel.h](ChDoubleTrackWheel.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChSingleTrackWheel.h](ChSingleTrackWheel.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [DoubleTrackWheel.h](DoubleTrackWheel.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [SingleTrackWheel.h](SingleTrackWheel.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [TrackedVehicle.h](TrackedVehicle.h.tsv) | 6 | 1 | 1 | 4 | 1 / 1 / 4 | 1 / 1 / 4 | 1 / 1 / 4 | 80.0% | 80.0% | 80.0% |
| [ChAdaptiveSpeedController.h](ChAdaptiveSpeedController.h.tsv) | 12 | 0 | 0 | 12 | 0 / 0 / 12 | 0 / 0 / 12 | 0 / 1 / 11 | 100.0% | 100.0% | 100.0% |
| [ChSpeedController.h](ChSpeedController.h.tsv) | 18 | 0 | 0 | 18 | 0 / 0 / 18 | 0 / 0 / 18 | 0 / 2 / 16 | 100.0% | 100.0% | 100.0% |
| [ChSteeringController.h](ChSteeringController.h.tsv) | 48 | 0 | 1 | 47 | 0 / 5 / 43 | 0 / 1 / 47 | 0 / 7 / 41 | 100.0% | 100.0% | 100.0% |
| [ChVehiclePath.h](ChVehiclePath.h.tsv) | 3 | 0 | 0 | 3 | 0 / 0 / 3 | 0 / 0 / 3 | 0 / 0 / 3 | 100.0% | 100.0% | 100.0% |
| [ChVehicleUtilsJSON.h](ChVehicleUtilsJSON.h.tsv) | 19 | 0 | 0 | 19 | 0 / 0 / 19 | 0 / 0 / 19 | 0 / 0 / 19 | 100.0% | 100.0% | 100.0% |
| [ChScmVisualizationVSG.h](ChScmVisualizationVSG.h.tsv) | 13 | 0 | 13 | 0 | 0 / 13 / 0 | 0 / 13 / 0 | 0 / 13 / 0 | — | — | — |
| [ChVehicleVisualSystemIrrlicht.h](ChVehicleVisualSystemIrrlicht.h.tsv) | 14 | 0 | 14 | 0 | 0 / 14 / 0 | 0 / 14 / 0 | 0 / 14 / 0 | — | — | — |
| [ChVehicleVisualSystemVSG.h](ChVehicleVisualSystemVSG.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChAntirollBar.h](ChAntirollBar.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChAxle.h](ChAxle.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ChBrake.h](ChBrake.h.tsv) | 12 | 0 | 2 | 10 | 0 / 2 / 10 | 0 / 2 / 10 | 0 / 2 / 10 | 100.0% | 100.0% | 100.0% |
| [ChDrivelineWV.h](ChDrivelineWV.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChSpindle.h](ChSpindle.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ChSteering.h](ChSteering.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ChSubchassis.h](ChSubchassis.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChSuspension.h](ChSuspension.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChTire.h](ChTire.h.tsv) | 51 | 0 | 1 | 50 | 0 / 1 / 50 | 0 / 1 / 50 | 0 / 1 / 50 | 100.0% | 100.0% | 100.0% |
| [ChWheel.h](ChWheel.h.tsv) | 33 | 0 | 1 | 32 | 0 / 1 / 32 | 0 / 1 / 32 | 0 / 1 / 32 | 100.0% | 100.0% | 100.0% |
| [ChWheeledTrailer.h](ChWheeledTrailer.h.tsv) | 16 | 0 | 1 | 15 | 0 / 1 / 15 | 0 / 1 / 15 | 0 / 1 / 15 | 100.0% | 100.0% | 100.0% |
| [ChWheeledVehicle.h](ChWheeledVehicle.h.tsv) | 51 | 0 | 1 | 50 | 0 / 1 / 50 | 0 / 1 / 50 | 0 / 1 / 50 | 100.0% | 100.0% | 100.0% |
| [ChWheeledVehicleVisualSystemIrrlicht.h](ChWheeledVehicleVisualSystemIrrlicht.h.tsv) | 4 | 0 | 4 | 0 | 0 / 4 / 0 | 0 / 4 / 0 | 0 / 4 / 0 | — | — | — |
| [ChWheeledVehicleVisualSystemVSG.h](ChWheeledVehicleVisualSystemVSG.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [AntirollBarRSD.h](AntirollBarRSD.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChAntirollBarRSD.h](ChAntirollBarRSD.h.tsv) | 23 | 0 | 1 | 22 | 0 / 1 / 22 | 0 / 1 / 22 | 0 / 1 / 22 | 100.0% | 100.0% | 100.0% |
| [BrakeShafts.h](BrakeShafts.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [BrakeSimple.h](BrakeSimple.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [ChBrakeShafts.h](ChBrakeShafts.h.tsv) | 13 | 0 | 2 | 11 | 0 / 2 / 11 | 0 / 2 / 11 | 0 / 2 / 11 | 100.0% | 100.0% | 100.0% |
| [ChBrakeSimple.h](ChBrakeSimple.h.tsv) | 14 | 0 | 1 | 13 | 0 / 1 / 13 | 0 / 1 / 13 | 0 / 1 / 13 | 100.0% | 100.0% | 100.0% |
| [ChShaftsDriveline2WD.h](ChShaftsDriveline2WD.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChShaftsDriveline4WD.h](ChShaftsDriveline4WD.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChShaftsDriveline6WD.h](ChShaftsDriveline6WD.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChShaftsDriveline8WD.h](ChShaftsDriveline8WD.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChSimpleDriveline.h](ChSimpleDriveline.h.tsv) | 10 | 0 | 1 | 9 | 0 / 1 / 9 | 0 / 1 / 9 | 0 / 1 / 9 | 100.0% | 100.0% | 100.0% |
| [ChSimpleDrivelineXWD.h](ChSimpleDrivelineXWD.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ShaftsDriveline2WD.h](ShaftsDriveline2WD.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [ShaftsDriveline4WD.h](ShaftsDriveline4WD.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [SimpleDriveline.h](SimpleDriveline.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [SimpleDrivelineXWD.h](SimpleDrivelineXWD.h.tsv) | 4 | 0 | 1 | 3 | 0 / 1 / 3 | 0 / 1 / 3 | 0 / 1 / 3 | 100.0% | 100.0% | 100.0% |
| [ChPitmanArm.h](ChPitmanArm.h.tsv) | 27 | 0 | 1 | 26 | 0 / 1 / 26 | 0 / 1 / 26 | 0 / 1 / 26 | 100.0% | 100.0% | 100.0% |
| [ChPitmanArmShafts.h](ChPitmanArmShafts.h.tsv) | 30 | 0 | 1 | 29 | 0 / 1 / 29 | 0 / 1 / 29 | 0 / 1 / 29 | 100.0% | 100.0% | 100.0% |
| [ChRackPinion.h](ChRackPinion.h.tsv) | 19 | 0 | 1 | 18 | 0 / 1 / 18 | 0 / 1 / 18 | 0 / 1 / 18 | 100.0% | 100.0% | 100.0% |
| [ChRotaryArm.h](ChRotaryArm.h.tsv) | 23 | 0 | 1 | 22 | 0 / 1 / 22 | 0 / 1 / 22 | 0 / 1 / 22 | 100.0% | 100.0% | 100.0% |
| [PitmanArm.h](PitmanArm.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [RackPinion.h](RackPinion.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [RotaryArm.h](RotaryArm.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [Balancer.h](Balancer.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChBalancer.h](ChBalancer.h.tsv) | 23 | 0 | 1 | 22 | 0 / 1 / 22 | 0 / 1 / 22 | 0 / 1 / 22 | 100.0% | 100.0% | 100.0% |
| [ChDeDionAxle.h](ChDeDionAxle.h.tsv) | 35 | 0 | 0 | 35 | 0 / 0 / 35 | 0 / 0 / 35 | 0 / 0 / 35 | 100.0% | 100.0% | 100.0% |
| [ChDoubleWishbone.h](ChDoubleWishbone.h.tsv) | 38 | 0 | 0 | 38 | 0 / 0 / 38 | 0 / 0 / 38 | 0 / 0 / 38 | 100.0% | 100.0% | 100.0% |
| [ChDoubleWishboneReduced.h](ChDoubleWishboneReduced.h.tsv) | 20 | 0 | 0 | 20 | 0 / 0 / 20 | 0 / 0 / 20 | 0 / 0 / 20 | 100.0% | 100.0% | 100.0% |
| [ChGenericWheeledSuspension.h](ChGenericWheeledSuspension.h.tsv) | 29 | 0 | 1 | 28 | 0 / 1 / 28 | 0 / 1 / 28 | 0 / 1 / 28 | 100.0% | 100.0% | 100.0% |
| [ChHendricksonPRIMAXX.h](ChHendricksonPRIMAXX.h.tsv) | 45 | 0 | 0 | 45 | 0 / 0 / 45 | 0 / 0 / 45 | 0 / 0 / 45 | 100.0% | 100.0% | 100.0% |
| [ChLeafspringAxle.h](ChLeafspringAxle.h.tsv) | 42 | 0 | 1 | 41 | 0 / 1 / 41 | 0 / 1 / 41 | 0 / 1 / 41 | 100.0% | 100.0% | 100.0% |
| [ChMacPhersonStrut.h](ChMacPhersonStrut.h.tsv) | 41 | 0 | 0 | 41 | 0 / 0 / 41 | 0 / 0 / 41 | 0 / 0 / 41 | 100.0% | 100.0% | 100.0% |
| [ChMultiLink.h](ChMultiLink.h.tsv) | 49 | 0 | 1 | 48 | 0 / 1 / 48 | 0 / 1 / 48 | 0 / 1 / 48 | 100.0% | 100.0% | 100.0% |
| [ChPushPipeAxle.h](ChPushPipeAxle.h.tsv) | 34 | 0 | 0 | 34 | 0 / 0 / 34 | 0 / 0 / 34 | 0 / 0 / 34 | 100.0% | 100.0% | 100.0% |
| [ChRigidPanhardAxle.h](ChRigidPanhardAxle.h.tsv) | 38 | 0 | 0 | 38 | 0 / 0 / 38 | 0 / 0 / 38 | 0 / 0 / 38 | 100.0% | 100.0% | 100.0% |
| [ChRigidPinnedAxle.h](ChRigidPinnedAxle.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChRigidSuspension.h](ChRigidSuspension.h.tsv) | 10 | 0 | 0 | 10 | 0 / 0 / 10 | 0 / 0 / 10 | 0 / 0 / 10 | 100.0% | 100.0% | 100.0% |
| [ChSAELeafspringAxle.h](ChSAELeafspringAxle.h.tsv) | 45 | 0 | 0 | 45 | 0 / 0 / 45 | 0 / 0 / 45 | 0 / 0 / 45 | 100.0% | 100.0% | 100.0% |
| [ChSAEToeBarLeafspringAxle.h](ChSAEToeBarLeafspringAxle.h.tsv) | 54 | 0 | 0 | 54 | 0 / 0 / 54 | 0 / 0 / 54 | 0 / 0 / 54 | 100.0% | 100.0% | 100.0% |
| [ChSemiTrailingArm.h](ChSemiTrailingArm.h.tsv) | 36 | 0 | 1 | 35 | 0 / 1 / 35 | 0 / 1 / 35 | 0 / 1 / 35 | 100.0% | 100.0% | 100.0% |
| [ChSingleWishbone.h](ChSingleWishbone.h.tsv) | 40 | 0 | 1 | 39 | 0 / 1 / 39 | 0 / 1 / 39 | 0 / 1 / 39 | 100.0% | 100.0% | 100.0% |
| [ChSolidAxle.h](ChSolidAxle.h.tsv) | 51 | 0 | 0 | 51 | 0 / 0 / 51 | 0 / 0 / 51 | 0 / 0 / 51 | 100.0% | 100.0% | 100.0% |
| [ChSolidBellcrankThreeLinkAxle.h](ChSolidBellcrankThreeLinkAxle.h.tsv) | 42 | 0 | 0 | 42 | 0 / 0 / 42 | 0 / 0 / 42 | 0 / 0 / 42 | 100.0% | 100.0% | 100.0% |
| [ChSolidThreeLinkAxle.h](ChSolidThreeLinkAxle.h.tsv) | 34 | 0 | 0 | 34 | 0 / 0 / 34 | 0 / 0 / 34 | 0 / 0 / 34 | 100.0% | 100.0% | 100.0% |
| [ChThreeLinkIRS.h](ChThreeLinkIRS.h.tsv) | 46 | 0 | 1 | 45 | 0 / 1 / 45 | 0 / 1 / 45 | 0 / 1 / 45 | 100.0% | 100.0% | 100.0% |
| [ChToeBarDeDionAxle.h](ChToeBarDeDionAxle.h.tsv) | 45 | 0 | 0 | 45 | 0 / 0 / 45 | 0 / 0 / 45 | 0 / 0 / 45 | 100.0% | 100.0% | 100.0% |
| [ChToeBarLeafspringAxle.h](ChToeBarLeafspringAxle.h.tsv) | 39 | 0 | 0 | 39 | 0 / 0 / 39 | 0 / 0 / 39 | 0 / 0 / 39 | 100.0% | 100.0% | 100.0% |
| [ChToeBarPushPipeAxle.h](ChToeBarPushPipeAxle.h.tsv) | 43 | 0 | 0 | 43 | 0 / 0 / 43 | 0 / 0 / 43 | 0 / 0 / 43 | 100.0% | 100.0% | 100.0% |
| [ChToeBarRigidPanhardAxle.h](ChToeBarRigidPanhardAxle.h.tsv) | 47 | 0 | 0 | 47 | 0 / 0 / 47 | 0 / 0 / 47 | 0 / 0 / 47 | 100.0% | 100.0% | 100.0% |
| [DeDionAxle.h](DeDionAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [DoubleWishbone.h](DoubleWishbone.h.tsv) | 33 | 0 | 1 | 32 | 0 / 1 / 32 | 0 / 1 / 32 | 0 / 1 / 32 | 100.0% | 100.0% | 100.0% |
| [DoubleWishboneReduced.h](DoubleWishboneReduced.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [GenericWheeledSuspension.h](GenericWheeledSuspension.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [HendricksonPRIMAXX.h](HendricksonPRIMAXX.h.tsv) | 34 | 0 | 1 | 33 | 0 / 1 / 33 | 0 / 1 / 33 | 0 / 1 / 33 | 100.0% | 100.0% | 100.0% |
| [LeafspringAxle.h](LeafspringAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [MacPhersonStrut.h](MacPhersonStrut.h.tsv) | 29 | 0 | 1 | 28 | 0 / 1 / 28 | 0 / 1 / 28 | 0 / 1 / 28 | 100.0% | 100.0% | 100.0% |
| [MultiLink.h](MultiLink.h.tsv) | 31 | 0 | 1 | 30 | 0 / 1 / 30 | 0 / 1 / 30 | 0 / 1 / 30 | 100.0% | 100.0% | 100.0% |
| [PushPipeAxle.h](PushPipeAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [RigidPanhardAxle.h](RigidPanhardAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [RigidPinnedAxle.h](RigidPinnedAxle.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [RigidSuspension.h](RigidSuspension.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [SAELeafspringAxle.h](SAELeafspringAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [SAEToeBarLeafspringAxle.h](SAEToeBarLeafspringAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [SemiTrailingArm.h](SemiTrailingArm.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [SingleWishbone.h](SingleWishbone.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [SolidAxle.h](SolidAxle.h.tsv) | 39 | 0 | 1 | 38 | 0 / 1 / 38 | 0 / 1 / 38 | 0 / 1 / 38 | 100.0% | 100.0% | 100.0% |
| [SolidBellcrankThreeLinkAxle.h](SolidBellcrankThreeLinkAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [SolidThreeLinkAxle.h](SolidThreeLinkAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ThreeLinkIRS.h](ThreeLinkIRS.h.tsv) | 28 | 0 | 1 | 27 | 0 / 1 / 27 | 0 / 1 / 27 | 0 / 1 / 27 | 100.0% | 100.0% | 100.0% |
| [ToeBarDeDionAxle.h](ToeBarDeDionAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ToeBarLeafspringAxle.h](ToeBarLeafspringAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ToeBarPushPipeAxle.h](ToeBarPushPipeAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ToeBarRigidPanhardAxle.h](ToeBarRigidPanhardAxle.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ChSuspensionTestRig.h](ChSuspensionTestRig.h.tsv) | 41 | 0 | 3 | 38 | 0 / 3 / 38 | 0 / 3 / 38 | 0 / 3 / 38 | 100.0% | 100.0% | 100.0% |
| [ChSuspensionTestRigDataDriver.h](ChSuspensionTestRigDataDriver.h.tsv) | 3 | 0 | 1 | 2 | 0 / 1 / 2 | 0 / 1 / 2 | 0 / 1 / 2 | 100.0% | 100.0% | 100.0% |
| [ChSuspensionTestRigDriver.h](ChSuspensionTestRigDriver.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChSuspensionTestRigInteractiveDriver.h](ChSuspensionTestRigInteractiveDriver.h.tsv) | 15 | 0 | 1 | 14 | 0 / 1 / 14 | 0 / 1 / 14 | 0 / 1 / 14 | 100.0% | 100.0% | 100.0% |
| [ChSuspensionTestRigVisualSystemIRR.h](ChSuspensionTestRigVisualSystemIRR.h.tsv) | 8 | 0 | 8 | 0 | 0 / 8 / 0 | 0 / 8 / 0 | 0 / 8 / 0 | — | — | — |
| [ChSuspensionTestRigVisualSystemVSG.h](ChSuspensionTestRigVisualSystemVSG.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [ChWheelTestRig.h](ChWheelTestRig.h.tsv) | 52 | 0 | 1 | 51 | 0 / 1 / 51 | 0 / 1 / 51 | 0 / 1 / 51 | 100.0% | 100.0% | 100.0% |
| [ANCFTire.h](ANCFTire.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ANCFToroidalTire.h](ANCFToroidalTire.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [ChANCFTire.h](ChANCFTire.h.tsv) | 8 | 0 | 0 | 8 | 0 / 0 / 8 | 0 / 0 / 8 | 0 / 0 / 8 | 100.0% | 100.0% | 100.0% |
| [ChDeformableTire.h](ChDeformableTire.h.tsv) | 21 | 0 | 2 | 19 | 0 / 2 / 19 | 0 / 2 / 19 | 0 / 2 / 19 | 100.0% | 100.0% | 100.0% |
| [ChFEATire.h](ChFEATire.h.tsv) | 20 | 0 | 1 | 19 | 0 / 1 / 19 | 0 / 1 / 19 | 0 / 1 / 19 | 100.0% | 100.0% | 100.0% |
| [ChFialaTire.h](ChFialaTire.h.tsv) | 28 | 0 | 1 | 27 | 0 / 1 / 27 | 0 / 1 / 27 | 0 / 1 / 27 | 100.0% | 100.0% | 100.0% |
| [ChForceElementTire.h](ChForceElementTire.h.tsv) | 33 | 0 | 3 | 30 | 0 / 3 / 30 | 0 / 3 / 30 | 0 / 3 / 30 | 100.0% | 100.0% | 100.0% |
| [ChPac02Tire.h](ChPac02Tire.h.tsv) | 34 | 0 | 1 | 33 | 0 / 1 / 33 | 0 / 1 / 33 | 0 / 1 / 33 | 100.0% | 100.0% | 100.0% |
| [ChPac89Tire.h](ChPac89Tire.h.tsv) | 18 | 0 | 1 | 17 | 0 / 1 / 17 | 0 / 1 / 17 | 0 / 1 / 17 | 100.0% | 100.0% | 100.0% |
| [ChReissnerTire.h](ChReissnerTire.h.tsv) | 6 | 0 | 0 | 6 | 0 / 0 / 6 | 0 / 0 / 6 | 0 / 0 / 6 | 100.0% | 100.0% | 100.0% |
| [ChRigidTire.h](ChRigidTire.h.tsv) | 20 | 0 | 3 | 17 | 0 / 3 / 17 | 0 / 3 / 17 | 0 / 3 / 17 | 100.0% | 100.0% | 100.0% |
| [ChSolidFEATire.h](ChSolidFEATire.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [ChTMeasyTire.h](ChTMeasyTire.h.tsv) | 50 | 0 | 3 | 47 | 0 / 3 / 47 | 0 / 3 / 47 | 0 / 3 / 47 | 100.0% | 100.0% | 100.0% |
| [ChTMsimpleTire.h](ChTMsimpleTire.h.tsv) | 32 | 0 | 1 | 31 | 0 / 1 / 31 | 0 / 1 / 31 | 0 / 1 / 31 | 100.0% | 100.0% | 100.0% |
| [FialaTire.h](FialaTire.h.tsv) | 26 | 0 | 1 | 25 | 0 / 1 / 25 | 0 / 1 / 25 | 0 / 1 / 25 | 100.0% | 100.0% | 100.0% |
| [Pac02Tire.h](Pac02Tire.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [Pac89Tire.h](Pac89Tire.h.tsv) | 9 | 0 | 1 | 8 | 0 / 1 / 8 | 0 / 1 / 8 | 0 / 1 / 8 | 100.0% | 100.0% | 100.0% |
| [ReissnerTire.h](ReissnerTire.h.tsv) | 11 | 0 | 1 | 10 | 0 / 1 / 10 | 0 / 1 / 10 | 0 / 1 / 10 | 100.0% | 100.0% | 100.0% |
| [ReissnerToroidalTire.h](ReissnerToroidalTire.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [RigidTire.h](RigidTire.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [SolidFEATire.h](SolidFEATire.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [TMeasyTire.h](TMeasyTire.h.tsv) | 17 | 0 | 1 | 16 | 0 / 1 / 16 | 0 / 1 / 16 | 0 / 1 / 16 | 100.0% | 100.0% | 100.0% |
| [TMsimpleTire.h](TMsimpleTire.h.tsv) | 7 | 0 | 1 | 6 | 0 / 1 / 6 | 0 / 1 / 6 | 0 / 1 / 6 | 100.0% | 100.0% | 100.0% |
| [WheeledTrailer.h](WheeledTrailer.h.tsv) | 6 | 0 | 1 | 5 | 0 / 1 / 5 | 0 / 1 / 5 | 0 / 1 / 5 | 100.0% | 100.0% | 100.0% |
| [WheeledVehicle.h](WheeledVehicle.h.tsv) | 8 | 0 | 1 | 7 | 0 / 1 / 7 | 0 / 1 / 7 | 0 / 1 / 7 | 100.0% | 100.0% | 100.0% |
| [Wheel.h](Wheel.h.tsv) | 13 | 0 | 1 | 12 | 0 / 1 / 12 | 0 / 1 / 12 | 0 / 1 / 12 | 100.0% | 100.0% | 100.0% |
| [ChApiVSG.h](ChApiVSG.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [ChEventHandlerVSG.h](ChEventHandlerVSG.h.tsv) | 11 | 0 | 11 | 0 | 0 / 11 / 0 | 0 / 11 / 0 | 0 / 11 / 0 | — | — | — |
| [ChGuiComponentVSG.h](ChGuiComponentVSG.h.tsv) | 12 | 0 | 12 | 0 | 0 / 12 / 0 | 0 / 12 / 0 | 0 / 12 / 0 | — | — | — |
| [ChVisualSystemVSG.h](ChVisualSystemVSG.h.tsv) | 108 | 0 | 108 | 0 | 0 / 108 / 0 | 0 / 108 / 0 | 0 / 108 / 0 | — | — | — |
| [BaseEventHandlers.h](BaseEventHandlers.h.tsv) | 3 | 0 | 3 | 0 | 0 / 3 / 0 | 0 / 3 / 0 | 0 / 3 / 0 | — | — | — |
| [BaseGuiComponents.h](BaseGuiComponents.h.tsv) | 10 | 0 | 10 | 0 | 0 / 10 / 0 | 0 / 10 / 0 | 0 / 10 / 0 | — | — | — |
| [VSGnodes.h](VSGnodes.h.tsv) | 2 | 0 | 2 | 0 | 0 / 2 / 0 | 0 / 2 / 0 | 0 / 2 / 0 | — | — | — |
| [VSGvisitors.h](VSGvisitors.h.tsv) | 19 | 0 | 19 | 0 | 0 / 19 / 0 | 0 / 19 / 0 | 0 / 19 / 0 | — | — | — |
| [cubemapShaders.h](cubemapShaders.h.tsv) | 10 | 0 | 10 | 0 | 0 / 10 / 0 | 0 / 10 / 0 | 0 / 10 / 0 | — | — | — |
| [pcShader_frag.h](pcShader_frag.h.tsv) | 5 | 0 | 5 | 0 | 0 / 5 / 0 | 0 / 5 / 0 | 0 / 5 / 0 | — | — | — |
| [pcShader_vert.h](pcShader_vert.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [pcShaders.h](pcShaders.h.tsv) | 12 | 0 | 12 | 0 | 0 / 12 / 0 | 0 / 12 / 0 | 0 / 12 / 0 | — | — | — |
| [quadmapShaders.h](quadmapShaders.h.tsv) | 11 | 0 | 11 | 0 | 0 / 11 / 0 | 0 / 11 / 0 | 0 / 11 / 0 | — | — | — |
| [ChFfrfVisualizationVSG.h](ChFfrfVisualizationVSG.h.tsv) | 14 | 0 | 0 | 14 | 0 / 0 / 14 | 0 / 0 / 14 | 0 / 0 / 14 | 100.0% | 100.0% | 100.0% |
| [ChForceNetworkVSG.h](ChForceNetworkVSG.h.tsv) | 22 | 0 | 0 | 22 | 0 / 0 / 22 | 0 / 0 / 22 | 0 / 0 / 22 | 100.0% | 100.0% | 100.0% |
| [ChModalVisualizationVSG.h](ChModalVisualizationVSG.h.tsv) | 17 | 0 | 0 | 17 | 0 / 0 / 17 | 0 / 0 / 17 | 0 / 0 / 17 | 100.0% | 100.0% | 100.0% |
| [ChDataUtilsVSG.h](ChDataUtilsVSG.h.tsv) | 22 | 0 | 22 | 0 | 0 / 22 / 0 | 0 / 22 / 0 | 0 / 22 / 0 | — | — | — |
| [ChInstancedShapesVSG.h](ChInstancedShapesVSG.h.tsv) | 32 | 0 | 32 | 0 | 0 / 32 / 0 | 0 / 32 / 0 | 0 / 32 / 0 | — | — | — |
| [ChShaderUtilsVSG.h](ChShaderUtilsVSG.h.tsv) | 7 | 0 | 7 | 0 | 0 / 7 / 0 | 0 / 7 / 0 | 0 / 7 / 0 | — | — | — |
| [ChShapeBuilderVSG.h](ChShapeBuilderVSG.h.tsv) | 24 | 0 | 1 | 23 | 0 / 1 / 23 | 0 / 1 / 23 | 0 / 1 / 23 | 100.0% | 100.0% | 100.0% |
| **All reviewed declarations** | 33762 | 8 | 5611 | 28143 | 4 / 5616 / 28142 | 4 / 5647 / 28111 | 8 / 5643 / 28111 | 99.99% | 99.99% | 99.97% |

Run `node rust/check-parity.mjs --declarations > declarations.csv` to
export all entries. Update the TSV files and run `node rust/check-parity.mjs --write`
to regenerate this report. See [maintaining the inventory](../PARITY.md#maintaining-the-inventory)
for the file and area tracking rules.

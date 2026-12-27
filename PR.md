# Port the rest of Chrono::FSI, its views and the exchange of SynChrono

This lane ports the parts of Chrono::FSI that were open: the loggers, the parameter checks, the interface with finite element meshes, the implicit operators, the marker functions and the output files. It also ports the VSG and Irrlicht views without a window, the thin lens of the Metal camera, the preCICE and FMU parts, the STEP bodies and the message exchange of SynChrono. Each part has a Rust module, a WebAssembly export and a JavaScript function.

The lane adds 53 audits. The open rows of its folders fall from 93 to 3.

| Part | Reference | Rows | Largest error |
|---|---|---|---|
| Loggers of SPH | sph-logging | 232 | text is equal |
| Parameter checks and container | sph-check | 735 | text is equal, 0 m |
| FSI interface with meshes | fsi-interface | 629 | 3.8e-13 |
| SPH steps | sph-run | 67391 | 7.3e-13 without meshes |
| SPH steps with meshes | sph-fea-run | 10803 | 1.2e-11, pressure only |
| Implicit operators | sph-parts | 13635 | 1.5e-13 |
| Marker functions | sph-markers | 634 | 0 |
| Output files | sph-output | 505 | text is equal |
| Fluid view | sph-view | 1112 | boxes 8.9e-16, colors 1.5e-7 |
| Wave view | tdpf-view | 1171 | colors 1.8e-9 |
| Meshes of the VSG builder | vsg-builder | 1050 | 6.0e-8, single precision |
| Modal view of Irrlicht | irrlicht-modes | 102 | 2.6e-15 |
| STEP bodies and profiles | cascade-body | 389 | mass 5.1e-13, drawn area and volume 1.7e-2 |
| External FMU, output of an FMU | fmi-winch | 59 | 0 |
| Thin lens | metal-lens | 48 | 2.9e-7, single precision |
| Cylinder texture and tangent | ray-cylinder | 161 | 1.1e-6, single precision |
| Complex direct solver | pardiso-complex | 7 | 2.5e-16 |
| preCICE with meshes | precice-beam | 303 | position 1.1e-16, acceleration 8.0e-11 |
| C interface, Python and C# | binding-callback | 61 | 6.5e-12 |
| Manager and MPI communicator | synchrono-exchange | 224 | exact |
| FlatBuffers checks | synchrono-schema | 23808 | exact |
| Average of gray images | sensor-cuda | 6 new | exact |

Most references compile the real source over stand-ins for CUDA, VSG, Metal, MPI or preCICE. The header of each generator names its stand-ins.

## Where the port differs from the C++ code

The default follows the documentation. The option `compiled_quirks` gives the compiled result where it exists.

- A node sends its description once. The C++ sends it twice.
- A message of an unknown source is counted. The C++ inserts a null zombie.
- A tracked vehicle state carries its time. The C++ always sends 0.
- `SetValue` of the logger replaces the last value, as its comment says. The C++ appends.
- The fluid view draws the active box with the rotation of its body.
- A hole of a profile gives the same mass for each direction of its wire.
- A repeated `Initialize` without a `Synchronize` keeps at most 4 MiB of messages.
- Drawn STEP bodies use another triangulation than CASCADE.

These differences have no option yet: materials for each face, normals and tangents of a cylinder, the symmetric lens, the angles of radar rays, the limit of the arc cosine, a black image for a uniform depth, and the limits of 8-bit tensors.

## C++ defects

- `SynTrackedVehicleMessage.cpp:39`: `time = time` sets the parameter to itself. A state at 1.5 s arrives with the time 0.
- `SynChronoManager.cpp:128-179`: `Initialize` does not reset the communicator. The next exchange sends each description again.
- `SynMPICommunicator.cpp:73-87`: the code reserves the memory and then writes past the size 0 of the vector.
- `SphUtilsLogging.cuh:215-221`: `SetValue` appends. After 1 and `SetValue(2)` the logger has two values.
- `ChTdpfVisualizationVSG.cpp:141`: the waves start hidden, with 20 updates per second. The header states 30.
- `ChTdpfVisualizationVSG.cpp:441`: the first update writes the alpha 0.4, so a wave surface of opacity 0.5 is drawn with 0.2.
- `SphGeneral.cu:118`, `:153`: the code writes with a stride of 9 and reads with a stride of 27.
- `ChModalVisualSystemIrrlicht.h:373`, `:389-390`: `UpdateModes` clears the damping ratios that it got.
- `ChExternalFmu.cpp:453`: `SetDebugLogging(false)` has no effect.
- `ChContactContainerNSC.h:149`: `min_bounce_speed` has no first value in the class.
- `cylinder.cu:35`, `:52`: the end disks report the normal (0, 1, 0).
- `camera_raygen.cu:78`: the lens leaves out rays with a negative `uv.x` on the middle row.
- `lidar_raygen.cu:97-115`: the elliptical and the rectangular beam are exchanged.

## Not ported

- `ChSystem.i` lines 27 to 29: GMRES, BiCGSTAB and MINRES as the solver of a system step. The solvers exist; the step does not call them.
- A window, fonts and menus of VSG and Irrlicht.

junior chain run: no. Independent review with a fresh context instead.

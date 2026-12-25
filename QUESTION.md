OPEN: Do two facts change the "n/a" of camera_volumetric_shader.cuh: SchlickPhase compiles, and a VDBVOL material reaches the shader?

Facts:
1. SchlickPhase (camera_volumetric_shader.cuh:22-26) stands outside `#ifdef USE_SENSOR_NVDB`, so it compiles in every build and needs no shim. Its only call (:159) is inside the block that does not compile. The general rule in LEAD.md says to port when only one of its two facts is true.
2. camera_shader.cuh:78-85 calls CameraVolumetricShader for a material with `BSDFType::VDBVOL` on any object, not only on a volume. In the default build the body is empty, so the C++ leaves the payload of the ray at its defaults. The ray-traced material of the port (`rays::Reflectance`) has no such case.

Present decision: all six rows are "n/a", as ordered, and the reason of each row states what is true for it.

What an answer changes: for 1, one function with a table of 20 values from the compiled header. For 2, one case of `Reflectance` on the CPU and in rays.wgsl, with a scene of optix-camera.sh. Both are small and need no NanoVDB. A later lane can do them.

---

ANSWERED: Port CameraVolumetricShader against a shimmed reference build, and leave ChSensorManager m_num_keyframes as n/a?

Facts, CameraVolumetricShader (src/chrono_sensor/optix/shaders/camera_volumetric_shader.cuh:39):
- Its body is under USE_SENSOR_NVDB and needs the NanoVDB headers, which are not in this repository.
- It names a type `Light` and the material members absorption_coefficient and scattering_coefficient, which no C++ header of the tree defines, so it does not compile as it stands.
- ContextParameters::density_grid_ptr (ChOptixDefinitions.h:330) is assigned nowhere.
- Its hit group uses __intersection__nvdb_vol_intersect (nvdb_vol_intersect.cu:63), which never calls optixReportIntersection. No ray reaches the shader.
- Ubuntu has the NanoVDB 10.0.1 headers (libnanovdb-dev). They have no CudaPointsToGrid.cuh, so only the shader function can be compiled for the host, not the conversion of particles to a grid.

Facts, m_num_keyframes (src/chrono_sensor/ChSensorManager.h:291):
- The private field is never initialized, read or written.

Present decision:
- Compile the shader function with a shim for the missing names and port it with its CSV, as the last header of the lane. If the shim does not build, the header stays open and the report says why.
- m_num_keyframes stays open: none of the accepted reasons for "n/a" covers an unused field.

What an answer changes:
- "Leave the shader": its header stays open or becomes n/a with your reason.
- "n/a for m_num_keyframes": one audit row closes.

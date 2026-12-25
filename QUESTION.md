OPEN: Port CameraVolumetricShader against a shimmed reference build, and leave ChSensorManager m_num_keyframes as n/a?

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

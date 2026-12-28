# Issue 360 review manifest

Both histories include the merge commits. The base and head names below reproduce the exact diffs with `git diff --numstat BASE..HEAD`. Paths link to the current counterparts. “Later” compares the original head to the review baseline `1877b8c3cd`. “Here” marks edits in this review.

## e695e23479..249b0db252

- `c3dc568d56` Port the random creators, emitter and processors of particlefactory
- `c0850147e9` Merge the remote rust-core-rest and restore its lost parity rows
- `249b0db252` Test that a wider margin does not reach back to the last particle scan

25 files changed, 4245 insertions(+), 155 deletions(-).

| Path | Added | Deleted | Later | Here |
| --- | ---: | ---: | --- | --- |
| [rust/PARITY.md](../../rust/PARITY.md) | 21 | 11 | yes | yes |
| [rust/README.md](../../rust/README.md) | 17 | 1 | yes |  |
| [rust/audits/ChParticleEmitter.h.tsv](../../rust/audits/ChParticleEmitter.h.tsv) | 2 | 2 |  |  |
| [rust/audits/ChParticleEventTrigger.h.tsv](../../rust/audits/ChParticleEventTrigger.h.tsv) | 6 | 6 |  |  |
| [rust/audits/ChParticleProcessEvent.h.tsv](../../rust/audits/ChParticleProcessEvent.h.tsv) | 11 | 11 |  |  |
| [rust/audits/ChParticleProcessor.h.tsv](../../rust/audits/ChParticleProcessor.h.tsv) | 2 | 2 |  |  |
| [rust/audits/ChParticleRemover.h.tsv](../../rust/audits/ChParticleRemover.h.tsv) | 1 | 1 |  |  |
| [rust/audits/ChRandomParticlePosition.h.tsv](../../rust/audits/ChRandomParticlePosition.h.tsv) | 4 | 4 |  |  |
| [rust/audits/ChRandomParticleVelocity.h.tsv](../../rust/audits/ChRandomParticleVelocity.h.tsv) | 7 | 7 |  |  |
| [rust/audits/ChRandomShapeCreator.h.tsv](../../rust/audits/ChRandomShapeCreator.h.tsv) | 40 | 40 |  |  |
| [rust/audits/README.md](../../rust/audits/README.md) | 11 | 11 | yes |  |
| [rust/src/particle.rs](../../rust/src/particle.rs) | 3 | 0 |  |  |
| [rust/src/particle/creator.rs](../../rust/src/particle/creator.rs) | 635 | 0 |  |  |
| [rust/src/particle/event.rs](../../rust/src/particle/event.rs) | 65 | 35 |  | yes |
| [rust/src/particle/processor.rs](../../rust/src/particle/processor.rs) | 234 | 0 |  | yes |
| [rust/src/particle/random.rs](../../rust/src/particle/random.rs) | 19 | 24 |  |  |
| [rust/src/particle/source.rs](../../rust/src/particle/source.rs) | 449 | 0 |  |  |
| [rust/src/wasm.rs](../../rust/src/wasm.rs) | 1 | 0 | yes |  |
| [rust/src/wasm/particle_factory.rs](../../rust/src/wasm/particle_factory.rs) | 737 | 0 |  |  |
| [rust/tests/particle-factory.csv](../../rust/tests/particle-factory.csv) | 329 | 0 |  |  |
| [rust/tests/particle_factory.mjs](../../rust/tests/particle_factory.mjs) | 315 | 0 |  | yes |
| [rust/tests/particle_factory.rs](../../rust/tests/particle_factory.rs) | 669 | 0 |  | yes |
| [rust/web/chrono.mjs](../../rust/web/chrono.mjs) | 257 | 0 | yes | yes |
| [src/tests/rust/particle-factory.sh](../../src/tests/rust/particle-factory.sh) | 409 | 0 |  | yes |
| [src/tests/rust/regen-map.tsv](../../src/tests/rust/regen-map.tsv) | 1 | 0 | yes |  |

## fe6e083dd5..404ecb8acf

- `563fca1d70` Keep the settings of the ray-traced sensors with their getters and setters
- `7af84043e9` Queue the buffers of ray-traced sensors until their lag has passed
- `33cd0832f8` Merge origin/rust-sensor-rest into rust-sensor-rest
- `83f9896ab1` Hold the lag queues of a rendered sensor in one box
- `404ecb8acf` Port the image conversions of ChFilterImageOps and the view of a sensor

85 files changed, 6057 insertions(+), 598 deletions(-).

| Path | Added | Deleted | Later | Here |
| --- | ---: | ---: | --- | --- |
| [rust/PARITY.md](../../rust/PARITY.md) | 7 | 4 | yes | yes |
| [rust/README.md](../../rust/README.md) | 3 | 0 | yes |  |
| [rust/audits/ChApiSensor.h.tsv](../../rust/audits/ChApiSensor.h.tsv) | 2 | 2 |  |  |
| [rust/audits/ChCameraSensor.h.tsv](../../rust/audits/ChCameraSensor.h.tsv) | 23 | 23 |  |  |
| [rust/audits/ChDepthCamera.h.tsv](../../rust/audits/ChDepthCamera.h.tsv) | 14 | 14 |  |  |
| [rust/audits/ChFilterAccess.h.tsv](../../rust/audits/ChFilterAccess.h.tsv) | 29 | 29 |  | yes |
| [rust/audits/ChFilterCameraExposure.h.tsv](../../rust/audits/ChFilterCameraExposure.h.tsv) | 2 | 2 | yes |  |
| [rust/audits/ChFilterCameraNoise.h.tsv](../../rust/audits/ChFilterCameraNoise.h.tsv) | 6 | 6 | yes |  |
| [rust/audits/ChFilterGPSUpdate.h.tsv](../../rust/audits/ChFilterGPSUpdate.h.tsv) | 3 | 3 |  |  |
| [rust/audits/ChFilterGrayscale.h.tsv](../../rust/audits/ChFilterGrayscale.h.tsv) | 1 | 1 |  |  |
| [rust/audits/ChFilterIMUUpdate.h.tsv](../../rust/audits/ChFilterIMUUpdate.h.tsv) | 5 | 5 |  |  |
| [rust/audits/ChFilterImageOps.h.tsv](../../rust/audits/ChFilterImageOps.h.tsv) | 31 | 31 | yes |  |
| [rust/audits/ChFilterLidarIntensityClip.h.tsv](../../rust/audits/ChFilterLidarIntensityClip.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChFilterLidarReduce.h.tsv](../../rust/audits/ChFilterLidarReduce.h.tsv) | 1 | 1 |  |  |
| [rust/audits/ChFilterPCfromDepth.h.tsv](../../rust/audits/ChFilterPCfromDepth.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChFilterPhysCameraAggregator.h.tsv](../../rust/audits/ChFilterPhysCameraAggregator.h.tsv) | 6 | 6 | yes |  |
| [rust/audits/ChFilterPhysCameraDefocusBlur.h.tsv](../../rust/audits/ChFilterPhysCameraDefocusBlur.h.tsv) | 6 | 6 | yes |  |
| [rust/audits/ChFilterPhysCameraExpsrToDV.h.tsv](../../rust/audits/ChFilterPhysCameraExpsrToDV.h.tsv) | 5 | 5 |  |  |
| [rust/audits/ChFilterPhysCameraNoise.h.tsv](../../rust/audits/ChFilterPhysCameraNoise.h.tsv) | 4 | 4 | yes |  |
| [rust/audits/ChFilterPhysCameraVignetting.h.tsv](../../rust/audits/ChFilterPhysCameraVignetting.h.tsv) | 3 | 3 | yes |  |
| [rust/audits/ChFilterRadarProcess.h.tsv](../../rust/audits/ChFilterRadarProcess.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChFilterRadarSavePC.h.tsv](../../rust/audits/ChFilterRadarSavePC.h.tsv) | 2 | 2 | yes |  |
| [rust/audits/ChFilterRadarVisualizeCluster.h.tsv](../../rust/audits/ChFilterRadarVisualizeCluster.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChFilterRadarXYZReturn.h.tsv](../../rust/audits/ChFilterRadarXYZReturn.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChFilterRadarXYZVisualize.h.tsv](../../rust/audits/ChFilterRadarXYZVisualize.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChFilterSave.h.tsv](../../rust/audits/ChFilterSave.h.tsv) | 2 | 2 | yes |  |
| [rust/audits/ChFilterSavePtCloud.h.tsv](../../rust/audits/ChFilterSavePtCloud.h.tsv) | 2 | 2 | yes |  |
| [rust/audits/ChFilterTachometerUpdate.h.tsv](../../rust/audits/ChFilterTachometerUpdate.h.tsv) | 1 | 1 |  |  |
| [rust/audits/ChFilterVisualize.h.tsv](../../rust/audits/ChFilterVisualize.h.tsv) | 8 | 8 | yes |  |
| [rust/audits/ChFilterVisualizeGuards.h.tsv](../../rust/audits/ChFilterVisualizeGuards.h.tsv) | 9 | 9 |  |  |
| [rust/audits/ChFilterVisualizePointCloud.h.tsv](../../rust/audits/ChFilterVisualizePointCloud.h.tsv) | 1 | 1 | yes |  |
| [rust/audits/ChGPSSensor.h.tsv](../../rust/audits/ChGPSSensor.h.tsv) | 5 | 5 |  |  |
| [rust/audits/ChIMUSensor.h.tsv](../../rust/audits/ChIMUSensor.h.tsv) | 13 | 13 |  |  |
| [rust/audits/ChLidarSensor.h.tsv](../../rust/audits/ChLidarSensor.h.tsv) | 17 | 17 |  |  |
| [rust/audits/ChMetalSensor.h.tsv](../../rust/audits/ChMetalSensor.h.tsv) | 8 | 8 |  |  |
| [rust/audits/ChNoiseModel.h.tsv](../../rust/audits/ChNoiseModel.h.tsv) | 16 | 16 |  |  |
| [rust/audits/ChNormalCamera.h.tsv](../../rust/audits/ChNormalCamera.h.tsv) | 12 | 12 |  |  |
| [rust/audits/ChOptixSensor.h.tsv](../../rust/audits/ChOptixSensor.h.tsv) | 9 | 9 |  |  |
| [rust/audits/ChPhysCameraSensor.h.tsv](../../rust/audits/ChPhysCameraSensor.h.tsv) | 49 | 49 |  |  |
| [rust/audits/ChRadarSensor.h.tsv](../../rust/audits/ChRadarSensor.h.tsv) | 13 | 13 |  |  |
| [rust/audits/ChSegmentationCamera.h.tsv](../../rust/audits/ChSegmentationCamera.h.tsv) | 12 | 12 |  |  |
| [rust/audits/ChSensor.h.tsv](../../rust/audits/ChSensor.h.tsv) | 1 | 1 |  |  |
| [rust/audits/ChSensorBuffer.h.tsv](../../rust/audits/ChSensorBuffer.h.tsv) | 13 | 13 | yes |  |
| [rust/audits/ChSensorRenderTypes.h.tsv](../../rust/audits/ChSensorRenderTypes.h.tsv) | 22 | 22 |  |  |
| [rust/audits/ChTachometerSensor.h.tsv](../../rust/audits/ChTachometerSensor.h.tsv) | 5 | 5 |  |  |
| [rust/audits/ChVulkanCameraSensor.h.tsv](../../rust/audits/ChVulkanCameraSensor.h.tsv) | 7 | 7 |  |  |
| [rust/audits/ChVulkanSensor.h.tsv](../../rust/audits/ChVulkanSensor.h.tsv) | 8 | 8 |  |  |
| [rust/audits/CudaMallocHelper.h.tsv](../../rust/audits/CudaMallocHelper.h.tsv) | 4 | 4 |  |  |
| [rust/audits/README.md](../../rust/audits/README.md) | 52 | 52 | yes |  |
| [rust/check-parity.mjs](../../rust/check-parity.mjs) | 12 | 0 | yes |  |
| [rust/src/camera.rs](../../rust/src/camera.rs) | 1 | 1 | yes |  |
| [rust/src/camera/lens.rs](../../rust/src/camera/lens.rs) | 49 | 18 |  |  |
| [rust/src/camera/physical.rs](../../rust/src/camera/physical.rs) | 9 | 0 | yes |  |
| [rust/src/lidar.rs](../../rust/src/lidar.rs) | 30 | 0 | yes |  |
| [rust/src/lidar/beam.rs](../../rust/src/lidar/beam.rs) | 19 | 10 |  |  |
| [rust/src/radar.rs](../../rust/src/radar.rs) | 25 | 0 |  |  |
| [rust/src/rays/camera.rs](../../rust/src/rays/camera.rs) | 1 | 1 | yes |  |
| [rust/src/sensor.rs](../../rust/src/sensor.rs) | 5 | 0 | yes |  |
| [rust/src/sensor/access.rs](../../rust/src/sensor/access.rs) | 200 | 0 | yes |  |
| [rust/src/sensor/base.rs](../../rust/src/sensor/base.rs) | 2 | 2 |  |  |
| [rust/src/sensor/convert.rs](../../rust/src/sensor/convert.rs) | 362 | 0 | yes |  |
| [rust/src/sensor/dynamic.rs](../../rust/src/sensor/dynamic.rs) | 15 | 29 |  |  |
| [rust/src/sensor/json.rs](../../rust/src/sensor/json.rs) | 2 | 8 |  |  |
| [rust/src/sensor/manager.rs](../../rust/src/sensor/manager.rs) | 170 | 3 | yes |  |
| [rust/src/sensor/ray.rs](../../rust/src/sensor/ray.rs) | 435 | 0 |  |  |
| [rust/src/wasm/camera.rs](../../rust/src/wasm/camera.rs) | 49 | 42 | yes |  |
| [rust/src/wasm/image.rs](../../rust/src/wasm/image.rs) | 90 | 1 | yes |  |
| [rust/src/wasm/sensor_manager.rs](../../rust/src/wasm/sensor_manager.rs) | 496 | 4 | yes | yes |
| [rust/tests/runtime-browser.cjs](../../rust/tests/runtime-browser.cjs) | 8 | 3 |  |  |
| [rust/tests/sensor-access.csv](../../rust/tests/sensor-access.csv) | 1188 | 0 |  |  |
| [rust/tests/sensor-image-ops.csv](../../rust/tests/sensor-image-ops.csv) | 208 | 0 | yes |  |
| [rust/tests/sensor-settings.csv](../../rust/tests/sensor-settings.csv) | 100 | 0 |  |  |
| [rust/tests/sensor_access.mjs](../../rust/tests/sensor_access.mjs) | 104 | 0 | yes | yes |
| [rust/tests/sensor_access.rs](../../rust/tests/sensor_access.rs) | 215 | 0 | yes | yes |
| [rust/tests/sensor_dynamics.mjs](../../rust/tests/sensor_dynamics.mjs) | 4 | 0 |  |  |
| [rust/tests/sensor_dynamics.rs](../../rust/tests/sensor_dynamics.rs) | 30 | 0 |  | yes |
| [rust/tests/sensor_image_ops.mjs](../../rust/tests/sensor_image_ops.mjs) | 89 | 0 | yes | yes |
| [rust/tests/sensor_image_ops.rs](../../rust/tests/sensor_image_ops.rs) | 175 | 0 | yes |  |
| [rust/tests/sensor_settings.mjs](../../rust/tests/sensor_settings.mjs) | 131 | 0 | yes | yes |
| [rust/tests/sensor_settings.rs](../../rust/tests/sensor_settings.rs) | 593 | 0 | yes |  |
| [rust/web/chrono.mjs](../../rust/web/chrono.mjs) | 150 | 5 | yes | yes |
| [rust/web/image.mjs](../../rust/web/image.mjs) | 101 | 28 | yes |  |
| [src/tests/rust/regen-map.tsv](../../src/tests/rust/regen-map.tsv) | 3 | 0 | yes |  |
| [src/tests/rust/sensor-graph.sh](../../src/tests/rust/sensor-graph.sh) | 331 | 1 | yes | yes |
| [src/tests/rust/sensor-image-ops.sh](../../src/tests/rust/sensor-image-ops.sh) | 207 | 0 | yes |  |

## Declaration evidence

The 307 newly closed rows below are grouped by their original C++ declaration line and the assertion that checks the behavior. Each header link opens its current audit, including the Rust item and Web API. Tests exercise some declarations through the public operation using them. A shared assertion checks the observable result of that operation. The two other categories are listed separately.

### Newly closed (307)

| Header | Declaration lines | Evidence or reason |
| --- | --- | --- |
| [ChCameraSensor.h](../../rust/audits/ChCameraSensor.h.tsv) | 97, 98, 103, 146, 149, 152, 153, 154, 155, 156, 157, 158, 159, 160, 161, 162, 163 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChDepthCamera.h](../../rust/audits/ChDepthCamera.h.tsv) | 66, 70, 75, 89, 92, 93, 94, 95 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChFilterAccess.h](../../rust/audits/ChFilterAccess.h.tsv) | 172 | [`lag_threshold_uses_the_two_adjacent_f32_times`](../tests/sensor_access.rs#L231) checks capacity and threshold |
| [ChFilterAccess.h](../../rust/audits/ChFilterAccess.h.tsv) | 50, 55, 60, 69, 170, 180, 182, 184, 186, 188, 190, 192, 194, 196, 198, 200, 206, 208, 210, 212, 214, 216, 218, 220, 222, 224, 226 | [`queues_match_the_access_filters`](../tests/sensor_access.rs#L131) checks delivered launch, metadata, byte count and contents |
| [ChFilterCameraExposure.h](../../rust/audits/ChFilterCameraExposure.h.tsv) | 60, 61 | [`exposure_correction_matches_the_kernels`](../tests/sensor_formulas.rs#L364) checks exposure-corrected bytes |
| [ChFilterCameraNoise.h](../../rust/audits/ChFilterCameraNoise.h.tsv) | 52, 64, 65, 85, 97, 98 | [`camera_filters_match_both_branches`](../tests/sensor_formulas.rs#L194) checks noise and grayscale bytes |
| [ChFilterImageOps.h](../../rust/audits/ChFilterImageOps.h.tsv) | 61, 65, 68, 82, 86, 89, 113, 117, 120, 179, 185, 188, 201, 202, 232 | [`conversions_match_the_filters`](../tests/sensor_image_ops.rs#L16) checks exact channels and matching NaNs |
| [ChFilterPhysCameraAggregator.h](../../rust/audits/ChFilterPhysCameraAggregator.h.tsv) | 77, 78, 79, 80, 81, 82 | [`physical_filters_match_the_kernels`](../tests/sensor_formulas.rs#L320) checks aggregated, blurred, noisy and converted pixels |
| [ChFilterPhysCameraDefocusBlur.h](../../rust/audits/ChFilterPhysCameraDefocusBlur.h.tsv) | 72, 73, 74, 75, 76, 77 | [`physical_filters_match_the_kernels`](../tests/sensor_formulas.rs#L320) checks aggregated, blurred, noisy and converted pixels |
| [ChFilterPhysCameraExpsrToDV.h](../../rust/audits/ChFilterPhysCameraExpsrToDV.h.tsv) | 79, 80, 81, 82, 83 | [`physical_filters_match_the_kernels`](../tests/sensor_formulas.rs#L320) checks aggregated, blurred, noisy and converted pixels |
| [ChFilterPhysCameraNoise.h](../../rust/audits/ChFilterPhysCameraNoise.h.tsv) | 82, 83, 84, 85 | [`physical_filters_match_the_kernels`](../tests/sensor_formulas.rs#L320) checks aggregated, blurred, noisy and converted pixels |
| [ChFilterPhysCameraVignetting.h](../../rust/audits/ChFilterPhysCameraVignetting.h.tsv) | 67, 68, 69 | [`physical_filters_match_the_kernels`](../tests/sensor_formulas.rs#L320) checks aggregated, blurred, noisy and converted pixels |
| [ChFilterVisualize.h](../../rust/audits/ChFilterVisualize.h.tsv) | 53, 67 | [`conversions_match_the_filters`](../tests/sensor_image_ops.rs#L16) checks exact channels and matching NaNs |
| [ChGPSSensor.h](../../rust/audits/ChGPSSensor.h.tsv) | 58, 59, 70 | [`dynamic_sensors_match_cpp`](../tests/sensor_dynamics.rs#L162) checks launch counts and readings |
| [ChGPSSensor.h](../../rust/audits/ChGPSSensor.h.tsv) | 62 | [`sensors_keep_their_reference_and_plain_noise_calls`](../tests/sensor_dynamics.rs#L219) checks GPS and magnetic references, plain noise output |
| [ChIMUSensor.h](../../rust/audits/ChIMUSensor.h.tsv) | 51, 52, 56, 78, 79, 84, 108, 109, 118 | [`dynamic_sensors_match_cpp`](../tests/sensor_dynamics.rs#L162) checks launch counts and readings |
| [ChIMUSensor.h](../../rust/audits/ChIMUSensor.h.tsv) | 112 | [`sensors_keep_their_reference_and_plain_noise_calls`](../tests/sensor_dynamics.rs#L219) checks GPS and magnetic references, plain noise output |
| [ChLidarSensor.h](../../rust/audits/ChLidarSensor.h.tsv) | 90, 110, 114, 118, 122, 126, 130, 134, 138, 142, 143 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChMetalSensor.h](../../rust/audits/ChMetalSensor.h.tsv) | 40, 48 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChNoiseModel.h](../../rust/audits/ChNoiseModel.h.tsv) | 42, 58, 75, 94, 98, 143 | [`noise_models_match_cpp`](../tests/sensor_dynamics.rs#L203) checks values after interval and drift updates |
| [ChNoiseModel.h](../../rust/audits/ChNoiseModel.h.tsv) | 36, 55, 72, 91, 140 | [`sensors_keep_their_reference_and_plain_noise_calls`](../tests/sensor_dynamics.rs#L219) checks GPS and magnetic references, plain noise output |
| [ChNormalCamera.h](../../rust/audits/ChNormalCamera.h.tsv) | 65, 69, 73, 82, 83, 84 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChOptixSensor.h](../../rust/audits/ChOptixSensor.h.tsv) | 52, 59 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChParticleEmitter.h](../../rust/audits/ChParticleEmitter.h.tsv) | 174, 203 | [`emission_matches_chrono`](../tests/particle_factory.rs#L461) checks births, mode, counters, mass and pose |
| [ChParticleEventTrigger.h](../../rust/audits/ChParticleEventTrigger.h.tsv) | 41, 44, 84, 142, 159, 162 | [`processors_match_chrono`](../tests/particle_factory.rs#L544) checks event count, retained bodies, UV and mass bins |
| [ChParticleProcessEvent.h](../../rust/audits/ChParticleProcessEvent.h.tsv) | 41, 130, 132, 135, 152 | [`processors_match_chrono`](../tests/particle_factory.rs#L544) checks event count, retained bodies, UV and mass bins |
| [ChParticleRemover.h](../../rust/audits/ChParticleRemover.h.tsv) | 43 | [`processors_match_chrono`](../tests/particle_factory.rs#L544) checks event count, retained bodies, UV and mass bins |
| [ChPhysCameraSensor.h](../../rust/audits/ChPhysCameraSensor.h.tsv) | 137, 141, 173, 216, 220, 223, 224, 225, 226, 227, 228, 229, 230, 231, 234, 235, 236, 237, 238, 239, 240, 241, 242, 245, 246, 247, 248, 249, 252, 253, 254, 256, 257, 258, 259, 260, 261, 262, 265, 266, 267, 268, 269 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChPhysCameraSensor.h](../../rust/audits/ChPhysCameraSensor.h.tsv) | 255 | [`the_chain_matches_the_compiled_sensor`](../tests/phys_camera.rs#L179) checks held model fields and image values |
| [ChRadarSensor.h](../../rust/audits/ChRadarSensor.h.tsv) | 69, 83, 87, 91, 95, 99, 103 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChRandomParticlePosition.h](../../rust/audits/ChRandomParticlePosition.h.tsv) | 82, 84, 88, 106 | [`samplers_match_chrono`](../tests/particle_factory.rs#L367) checks vector components and next draw |
| [ChRandomParticleVelocity.h](../../rust/audits/ChRandomParticleVelocity.h.tsv) | 45, 47, 54, 57, 60, 62, 86 | [`samplers_match_chrono`](../tests/particle_factory.rs#L367) checks vector components and next draw |
| [ChRandomShapeCreator.h](../../rust/audits/ChRandomShapeCreator.h.tsv) | 66, 73, 78, 83, 88, 120, 160, 162, 164, 194, 205, 207, 210, 223, 225, 238, 273, 275, 277, 279, 282, 300, 302, 316, 366, 368, 370, 372, 374, 376 | [`creators_match_chrono`](../tests/particle_factory.rs#L166) checks geometry, mass, flags and callback effects |
| [ChRandomShapeCreator.h](../../rust/audits/ChRandomShapeCreator.h.tsv) | 463, 507, 512 | [`mixtures_match_chrono`](../tests/particle_factory.rs#L257) checks family id, shares and next draw |
| [ChSegmentationCamera.h](../../rust/audits/ChSegmentationCamera.h.tsv) | 62, 66, 71, 80, 81, 82 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChSensor.h](../../rust/audits/ChSensor.h.tsv) | 183 | [`queues_match_the_access_filters`](../tests/sensor_access.rs#L131) checks delivered launch, metadata, byte count and contents |
| [ChSensorBuffer.h](../../rust/audits/ChSensorBuffer.h.tsv) | 169 | [`conversions_match_the_filters`](../tests/sensor_image_ops.rs#L16) checks exact channels and matching NaNs |
| [ChSensorBuffer.h](../../rust/audits/ChSensorBuffer.h.tsv) | 42, 46, 61, 63, 71, 72, 93, 109, 180, 202, 215 | [`queues_match_the_access_filters`](../tests/sensor_access.rs#L131) checks delivered launch, metadata, byte count and contents |
| [ChSensorRenderTypes.h](../../rust/audits/ChSensorRenderTypes.h.tsv) | 76, 77, 78, 79, 80, 81, 82, 83, 84, 85, 91, 92, 93, 94 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChTachometerSensor.h](../../rust/audits/ChTachometerSensor.h.tsv) | 49, 50, 53, 56 | [`dynamic_sensors_match_cpp`](../tests/sensor_dynamics.rs#L162) checks launch counts and readings |
| [ChVulkanCameraSensor.h](../../rust/audits/ChVulkanCameraSensor.h.tsv) | 31, 44, 45, 47, 48, 50, 51 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |
| [ChVulkanSensor.h](../../rust/audits/ChVulkanSensor.h.tsv) | 43, 46, 47, 50, 51, 52 | [`settings_match_the_sensor_classes`](../tests/sensor_settings.rs#L434) checks class, launch size, filter order and setting values |

### Existing evidence updated (29)

| Header | Declaration lines | Evidence or reason |
| --- | --- | --- |
| [ChCameraSensor.h](../../rust/audits/ChCameraSensor.h.tsv) | 73 | The current audit gives the updated evidence. |
| [ChDepthCamera.h](../../rust/audits/ChDepthCamera.h.tsv) | 52 | The current audit gives the updated evidence. |
| [ChLidarSensor.h](../../rust/audits/ChLidarSensor.h.tsv) | 89 | The current audit gives the updated evidence. |
| [ChMetalSensor.h](../../rust/audits/ChMetalSensor.h.tsv) | 42, 43, 46, 47 | The current audit gives the updated evidence. |
| [ChNormalCamera.h](../../rust/audits/ChNormalCamera.h.tsv) | 51 | The current audit gives the updated evidence. |
| [ChOptixSensor.h](../../rust/audits/ChOptixSensor.h.tsv) | 54, 55, 62, 63 | The current audit gives the updated evidence. |
| [ChParticleProcessEvent.h](../../rust/audits/ChParticleProcessEvent.h.tsv) | 28, 35, 93, 96, 112, 115 | The current audit gives the updated evidence. |
| [ChParticleProcessor.h](../../rust/audits/ChParticleProcessor.h.tsv) | 39, 53 | The current audit gives the updated evidence. |
| [ChRadarSensor.h](../../rust/audits/ChRadarSensor.h.tsv) | 68 | The current audit gives the updated evidence. |
| [ChRandomShapeCreator.h](../../rust/audits/ChRandomShapeCreator.h.tsv) | 41, 52, 56, 111, 149, 413, 484 | The current audit gives the updated evidence. |
| [ChSegmentationCamera.h](../../rust/audits/ChSegmentationCamera.h.tsv) | 48 | The current audit gives the updated evidence. |

### Inapplicable in C++ port (123)

| Header | Declaration lines | Evidence or reason |
| --- | --- | --- |
| [ChApiSensor.h](../../rust/audits/ChApiSensor.h.tsv) | 30, 32 | header guard/export macro |
| [ChCameraSensor.h](../../rust/audits/ChCameraSensor.h.tsv) | 88 | destructor |
| [ChCameraSensor.h](../../rust/audits/ChCameraSensor.h.tsv) | 42, 44, 46, 48 | handle of a replaced back-end |
| [ChDepthCamera.h](../../rust/audits/ChDepthCamera.h.tsv) | 61 | destructor |
| [ChDepthCamera.h](../../rust/audits/ChDepthCamera.h.tsv) | 28, 30, 32, 34 | handle of a replaced back-end |
| [ChFilterAccess.h](../../rust/audits/ChFilterAccess.h.tsv) | 91 | destructor |
| [ChFilterGPSUpdate.h](../../rust/audits/ChFilterGPSUpdate.h.tsv) | 30, 31, 32 | header guard/export macro |
| [ChFilterGrayscale.h](../../rust/audits/ChFilterGrayscale.h.tsv) | 33 | header guard/export macro |
| [ChFilterIMUUpdate.h](../../rust/audits/ChFilterIMUUpdate.h.tsv) | 32, 33, 34, 35, 36 | header guard/export macro |
| [ChFilterImageOps.h](../../rust/audits/ChFilterImageOps.h.tsv) | 27, 76, 77, 78, 107, 108, 109, 128, 129, 130, 196, 197, 198, 199, 200 | handle of a replaced back-end |
| [ChFilterImageOps.h](../../rust/audits/ChFilterImageOps.h.tsv) | 34 | header guard/export macro |
| [ChFilterLidarIntensityClip.h](../../rust/audits/ChFilterLidarIntensityClip.h.tsv) | 31 | header guard/export macro |
| [ChFilterLidarReduce.h](../../rust/audits/ChFilterLidarReduce.h.tsv) | 32 | header guard/export macro |
| [ChFilterPCfromDepth.h](../../rust/audits/ChFilterPCfromDepth.h.tsv) | 31 | header guard/export macro |
| [ChFilterRadarProcess.h](../../rust/audits/ChFilterRadarProcess.h.tsv) | 32 | header guard/export macro |
| [ChFilterRadarSavePC.h](../../rust/audits/ChFilterRadarSavePC.h.tsv) | 47 | destructor |
| [ChFilterRadarSavePC.h](../../rust/audits/ChFilterRadarSavePC.h.tsv) | 32 | header guard/export macro |
| [ChFilterRadarVisualizeCluster.h](../../rust/audits/ChFilterRadarVisualizeCluster.h.tsv) | 22 | destructor |
| [ChFilterRadarXYZReturn.h](../../rust/audits/ChFilterRadarXYZReturn.h.tsv) | 31 | header guard/export macro |
| [ChFilterRadarXYZVisualize.h](../../rust/audits/ChFilterRadarXYZVisualize.h.tsv) | 37 | destructor |
| [ChFilterSave.h](../../rust/audits/ChFilterSave.h.tsv) | 48 | destructor |
| [ChFilterSave.h](../../rust/audits/ChFilterSave.h.tsv) | 34 | header guard/export macro |
| [ChFilterSavePtCloud.h](../../rust/audits/ChFilterSavePtCloud.h.tsv) | 47 | destructor |
| [ChFilterSavePtCloud.h](../../rust/audits/ChFilterSavePtCloud.h.tsv) | 32 | header guard/export macro |
| [ChFilterTachometerUpdate.h](../../rust/audits/ChFilterTachometerUpdate.h.tsv) | 11 | header guard/export macro |
| [ChFilterVisualize.h](../../rust/audits/ChFilterVisualize.h.tsv) | 63 | destructor |
| [ChFilterVisualize.h](../../rust/audits/ChFilterVisualize.h.tsv) | 76, 80, 81, 115, 118 | handle of a replaced back-end |
| [ChFilterVisualizeGuards.h](../../rust/audits/ChFilterVisualizeGuards.h.tsv) | 54, 59, 64, 73, 89, 114, 137, 204, 210 | handle of a replaced back-end |
| [ChFilterVisualizePointCloud.h](../../rust/audits/ChFilterVisualizePointCloud.h.tsv) | 49 | destructor |
| [ChGPSSensor.h](../../rust/audits/ChGPSSensor.h.tsv) | 56 | destructor |
| [ChIMUSensor.h](../../rust/audits/ChIMUSensor.h.tsv) | 49, 76, 106 | destructor |
| [ChLidarSensor.h](../../rust/audits/ChLidarSensor.h.tsv) | 105 | destructor |
| [ChLidarSensor.h](../../rust/audits/ChLidarSensor.h.tsv) | 39, 41, 43, 45 | handle of a replaced back-end |
| [ChMetalSensor.h](../../rust/audits/ChMetalSensor.h.tsv) | 38 | destructor |
| [ChMetalSensor.h](../../rust/audits/ChMetalSensor.h.tsv) | 41 | handle of a replaced back-end |
| [ChNoiseModel.h](../../rust/audits/ChNoiseModel.h.tsv) | 32, 52, 69, 88, 137 | destructor |
| [ChNormalCamera.h](../../rust/audits/ChNormalCamera.h.tsv) | 60 | destructor |
| [ChNormalCamera.h](../../rust/audits/ChNormalCamera.h.tsv) | 28, 30, 32, 34 | handle of a replaced back-end |
| [ChOptixSensor.h](../../rust/audits/ChOptixSensor.h.tsv) | 50 | destructor |
| [ChOptixSensor.h](../../rust/audits/ChOptixSensor.h.tsv) | 56, 64 | handle of a replaced back-end |
| [ChPhysCameraSensor.h](../../rust/audits/ChPhysCameraSensor.h.tsv) | 102 | destructor |
| [ChPhysCameraSensor.h](../../rust/audits/ChPhysCameraSensor.h.tsv) | 45, 47, 49, 51 | handle of a replaced back-end |
| [ChRadarSensor.h](../../rust/audits/ChRadarSensor.h.tsv) | 78 | destructor |
| [ChRadarSensor.h](../../rust/audits/ChRadarSensor.h.tsv) | 38, 40, 42, 44 | handle of a replaced back-end |
| [ChSegmentationCamera.h](../../rust/audits/ChSegmentationCamera.h.tsv) | 56 | destructor |
| [ChSegmentationCamera.h](../../rust/audits/ChSegmentationCamera.h.tsv) | 24, 26, 28, 30 | handle of a replaced back-end |
| [ChSensorBuffer.h](../../rust/audits/ChSensorBuffer.h.tsv) | 48 | destructor |
| [ChSensorRenderTypes.h](../../rust/audits/ChSensorRenderTypes.h.tsv) | 35, 36, 37, 38, 39, 40, 41, 42 | handle of a replaced back-end |
| [ChTachometerSensor.h](../../rust/audits/ChTachometerSensor.h.tsv) | 47 | destructor |
| [ChVulkanSensor.h](../../rust/audits/ChVulkanSensor.h.tsv) | 41 | destructor |
| [ChVulkanSensor.h](../../rust/audits/ChVulkanSensor.h.tsv) | 44 | handle of a replaced back-end |
| [CudaMallocHelper.h](../../rust/audits/CudaMallocHelper.h.tsv) | 40, 50, 58, 68 | handle of a replaced back-end |

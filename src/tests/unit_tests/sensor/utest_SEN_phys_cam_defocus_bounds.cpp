// =============================================================================
// PROJECT CHRONO - http://projectchrono.org
//
// Copyright (c) 2026 projectchrono.org
// All rights reserved.
//
// Use of this source code is governed by a BSD-style license that can be found
// in the LICENSE file at the top level of the distribution and at
// http://projectchrono.org/license-chrono.txt.
//
// =============================================================================
//
// Unit test for cuda_phys_cam_defocus_blur border clamping (#1022):
//   - Right-border pixels must clamp x_max to img_w - 1 (not wrap into row y+1)
//   - Bottom-border pixels must clamp y_max to img_h - 1 (no OOB global read)
//
// =============================================================================

#include <cmath>
#include <vector>
#include <cuda_runtime.h>
#include <cuda_fp16.h>
#include <gtest/gtest.h>

#include "chrono_sensor/filters/ChFilterPhysCameraDefocusBlur.h"
#include "chrono_sensor/utils/CudaMallocHelper.h"

using namespace chrono;
using namespace chrono::sensor;

TEST(PhysCamDefocusBlur, BorderClampingNoWrapOrOOB) {
    const unsigned int img_w = 4;
    const unsigned int img_h = 4;
    const size_t num_pixels = static_cast<size_t>(img_w) * img_h;

    // Put a bright impulse solely at (x=0, y=1). With kernel_size == 3 (radius 1),
    // pixel (x=3, y=0) has valid neighborhood x in [2, 3], y in [0, 1], which does
    // not include (x=0, y=1). If x_max is mistakenly clamped to img_w instead of
    // img_w - 1, x=4, y=0 aliases linear index (0 * 4 + 4) == (x=0, y=1) and bleeds
    // the bright impulse into (x=3, y=0). Likewise, bottom-row pixels with y_max
    // clamped to img_h read one full row past the end of the device input buffer.
    std::vector<PixelRGBDHalf4> h_in(num_pixels);
    for (size_t i = 0; i < num_pixels; ++i) {
        h_in[i].R = __float2half(0.0f);
        h_in[i].G = __float2half(0.0f);
        h_in[i].B = __float2half(0.0f);
        h_in[i].D = __float2half(2.0f);  // depth d = 2.0 m
    }
    const size_t impulse_idx = 1 * img_w + 0;
    h_in[impulse_idx].R = __float2half(10.0f);
    h_in[impulse_idx].G = __float2half(10.0f);
    h_in[impulse_idx].B = __float2half(10.0f);

    auto in_buf = chrono_types::make_shared<SensorDeviceRGBDHalf4Buffer>();
    in_buf->Width = img_w;
    in_buf->Height = img_h;
    in_buf->Buffer = DeviceRGBDHalf4BufferPtr(cudaMallocHelper<PixelRGBDHalf4>(num_pixels), cudaFreeHelper<PixelRGBDHalf4>);
    ASSERT_EQ(cudaMemcpy(in_buf->Buffer.get(), h_in.data(), num_pixels * sizeof(PixelRGBDHalf4), cudaMemcpyHostToDevice),
              cudaSuccess);

    // Parameters yielding kernel_size = 3 (ceil(0.01^2 * 1 / (2 * 2e-5 * 2 * 0.99)) = 2 -> odd 3).
    ChFilterPhysCameraDefocusBlur filter(0.01f, 1.0f, 2.0f, 2e-5f, 1.0f, 0.0f);
    std::shared_ptr<SensorBuffer> buf_inout = in_buf;
    filter.Initialize(nullptr, buf_inout);
    filter.Apply();
    ASSERT_EQ(cudaGetLastError(), cudaSuccess);

    auto out_buf = std::dynamic_pointer_cast<SensorDeviceHalf4Buffer>(buf_inout);
    ASSERT_NE(out_buf, nullptr);

    std::vector<PixelHalf4> h_out(num_pixels);
    ASSERT_EQ(cudaMemcpy(h_out.data(), out_buf->Buffer.get(), num_pixels * sizeof(PixelHalf4), cudaMemcpyDeviceToHost),
              cudaSuccess);

    // Pixel (x=3, y=0) must receive zero energy from (x=0, y=1).
    const size_t right_border_idx = 0 * img_w + 3;
    EXPECT_FLOAT_EQ(__half2float(h_out[right_border_idx].R), 0.0f);
    EXPECT_FLOAT_EQ(__half2float(h_out[right_border_idx].G), 0.0f);
    EXPECT_FLOAT_EQ(__half2float(h_out[right_border_idx].B), 0.0f);
    EXPECT_FLOAT_EQ(__half2float(h_out[right_border_idx].A), 1.0f);

    // Pixel (x=0, y=1) itself must remain positive and finite.
    EXPECT_GT(__half2float(h_out[impulse_idx].R), 0.0f);
    EXPECT_TRUE(std::isfinite(__half2float(h_out[impulse_idx].R)));
}

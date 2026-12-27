#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include "common.h"
#include <hls_stream.h>
#include <ap_axi_sdata.h>



typedef ap_axiu<256, 0, 0, 0> axis_256_t;
typedef ap_axiu<128, 0, 0, 0> axis_128_t;

void sensor_fusion(
    hls::stream<axis_256_t>& imu_in,
    hls::stream<axis_128_t>& fusion_out,
    q16_t *roll,
    q16_t *pitch,
    q16_t *yaw,
    q16_t *dt
);

#endif
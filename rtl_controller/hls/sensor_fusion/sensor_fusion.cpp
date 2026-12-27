#include "sensor_fusion.h"
#include "comp_filter.h" 
// #include "6-state_mekf.h"

// Timing constants (100 MHz clock)
const float CLK_PERIOD_SEC = 1.0f / 100000000.0f;


// Existing AK09916 calibration constants
const float MAG_OFFSET[3] = {
    -16.20789032f,
    207.28027244f,
    -125.18073657f
};

const float MAG_CORR[3][3] = {
    {  0.0030367234f,  0.0000357002f,  0.0000265373f },
    {  0.0000357002f,  0.0028971143f, -0.0000524754f },
    {  0.0000265373f, -0.0000524754f,  0.0029865925f }
};


void sensor_fusion(
    hls::stream<axis_256_t>& imu_in,
    hls::stream<axis_128_t>& fusion_out,
    q16_t *roll,
    q16_t *pitch,
    q16_t *yaw,
    q16_t *dt
) {
    #pragma HLS TOP
    #pragma HLS INTERFACE axis port=imu_in
    #pragma HLS INTERFACE axis port=fusion_out
    #pragma HLS INTERFACE ap_none port=roll
    #pragma HLS INTERFACE ap_none port=pitch
    #pragma HLS INTERFACE ap_none port=yaw
    #pragma HLS INTERFACE ap_none port=dt
    #pragma HLS ARRAY_PARTITION variable=MAG_OFFSET complete dim=1
    #pragma HLS ARRAY_PARTITION variable=MAG_CORR complete dim=0

    // Read one 256-bit AXI4-Stream measurement packet
    axis_256_t packet_in;
    imu_in.read(packet_in);

    ap_int<16> ax_raw = packet_in.data.range(15, 0);
    ap_int<16> ay_raw = packet_in.data.range(31, 16);
    ap_int<16> az_raw = packet_in.data.range(47, 32);

    ap_int<16> gx_raw = packet_in.data.range(63, 48);
    ap_int<16> gy_raw = packet_in.data.range(79, 64);
    ap_int<16> gz_raw = packet_in.data.range(95, 80);

    ap_int<16> mx_raw = packet_in.data.range(111, 96);
    ap_int<16> my_raw = packet_in.data.range(127, 112);
    ap_int<16> mz_raw = packet_in.data.range(143, 128);

    // Bits 159:144 temperature
    ap_uint<32> dt_cycles_raw = packet_in.data.range(191, 160);

    *dt = (q16_t)(dt_cycles_raw * CLK_PERIOD_SEC);

    float acc_meas[3] = {
        (float)ax_raw * ACCEL_SCALE,
        (float)ay_raw * ACCEL_SCALE,
        (float)az_raw * ACCEL_SCALE
    };

    float gyro_meas[3] = {
        (float)gx_raw * GYRO_SCALE * DEG_TO_RAD,
        (float)gy_raw * GYRO_SCALE * DEG_TO_RAD,
        (float)gz_raw * GYRO_SCALE * DEG_TO_RAD
    };

    float m_raw[3] = {
        (float)mx_raw,
        (float)my_raw,
        (float)mz_raw
    };
    float m_centered[3];
    float m_cal[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < 3; i++) {
        #pragma HLS UNROLL
        m_centered[i] = m_raw[i] - MAG_OFFSET[i];
    }
    for (int r = 0; r < 3; r++) {
        #pragma HLS UNROLL
        float s = 0.0f;
        for (int c = 0; c < 3; c++) {
            #pragma HLS UNROLL
            s += MAG_CORR[r][c] * m_centered[c];
        }
        m_cal[r] = s;
    }
    float mag_meas[3] = {
        m_cal[0],
        -m_cal[1],
        -m_cal[2]
    };

    comp_filter(acc_meas, gyro_meas, mag_meas, *dt, *roll, *pitch, *yaw);
    // six_state_mekf(acc_meas, gyro_meas, mag_meas, *dt, *roll, *pitch, *yaw);
    
    axis_128_t packet_out;
    packet_out.data.range(31, 0)   = (ap_uint<32>)roll->range(31, 0);
    packet_out.data.range(63, 32)  = (ap_uint<32>)pitch->range(31, 0);
    packet_out.data.range(95, 64)  = (ap_uint<32>)yaw->range(31, 0);
    packet_out.data.range(127, 96) = 0;
    packet_out.keep = 0xFFFF;
    packet_out.strb = 0xFFFF;
    packet_out.last = packet_in.last;

    fusion_out.write(packet_out);
}
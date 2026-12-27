 #ifndef COMMON_H
#define COMMON_H

#include <ap_fixed.h>
#include <ap_int.h>
#include <hls_math.h>

typedef ap_fixed<32, 16> q16_t;

// ICM-20948 sensor scaling factors
const float GYRO_SCALE     = 1.0f / 131.0f;   // LSB / (deg/s)
const float ACCEL_SCALE    = 1.0f / 16384.0f; // LSB / g

// Angular conversion constants
const float DEG_TO_RAD     = 0.017453292519943295f;
const float RAD_TO_DEG     = 57.2957795f;

// Math 
const float PI_F = 3.14159265f;
const float TWO_PI_F       = 6.283185307179586f;
const float EPS_F          = 1.0e-7f;


#endif
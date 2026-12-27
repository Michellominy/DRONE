#ifndef COMP_FILTER_H
#define COMP_FILTER_H

#include "common.h"

void comp_filter(float acc_meas[3], float gyro_meas[3], float mag_meas[3], float dt,
                 q16_t &roll_deg, q16_t &pitch_deg, q16_t &yaw_deg);

#endif   
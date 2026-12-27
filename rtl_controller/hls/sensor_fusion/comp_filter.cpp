#include "comp_filter.h"

const float ALPHA = 0.98f; 
const float ONE_MINUS_ALPHA = 1.0f - ALPHA;
const float ALPHA_YAW = 0.98f; 
const float ONE_MINUS_ALPHA_YAW = 1.0f - ALPHA_YAW;


void comp_filter(float acc_meas[3], float gyro_meas[3], float mag_meas[3], float dt,
                q16_t &roll_deg, q16_t &pitch_deg, q16_t &yaw_deg){
    
    static float roll_est_rad = 0.0f;
    static float pitch_est_rad = 0.0f;
    static float yaw_est_rad = 0.0f;
    static bool first_time = true;

    float ax = acc_meas[0], ay = acc_meas[1], az = acc_meas[2];
    float gx = gyro_meas[0], gy = gyro_meas[1], gz = gyro_meas[2];
    float mx = mag_meas[0], my = mag_meas[1], mz = mag_meas[2];
    
    float norm_sq = ax*ax + ay*ay + az*az;
    float inv_norm = (norm_sq > 0.0001f) ? hls::rsqrt(norm_sq) : 1.0f;

    ax *= inv_norm;
    ay *= inv_norm;
    az *= inv_norm;

    if (ay > 1.0f) ay = 1.0f;
    if (ay < -1.0f) ay = -1.0f;
    
    float accel_pitch = hls::asin(ay);
    float accel_roll = hls::atan2(-ax, az);
    

    float M_flat_x = mx * az - mz * ax;
    float M_flat_y = -mx * ax * ay + my * (1.0f - ay * ay) - mz * ay * az;
    float mag_yaw = hls::atan2(M_flat_x, M_flat_y);

    float pitch_rate, roll_rate, yaw_rate;

    if (first_time) {
        roll_est_rad = accel_roll;
        pitch_est_rad = accel_pitch;
        yaw_est_rad = mag_yaw;
        
        pitch_rate = 0.0f;
        roll_rate = 0.0f;
        yaw_rate = 0.0f;
        
        first_time = false;
    } else {
        float sin_roll = hls::sin(roll_est_rad);
        float cos_roll = hls::cos(roll_est_rad);
        float cos_pitch = hls::cos(pitch_est_rad);
        float tan_pitch = hls::tan(pitch_est_rad);
        float factor = gz * cos_roll - gx * sin_roll;

        pitch_rate = gx * cos_roll + gz * sin_roll;
        roll_rate = gy + tan_pitch * (factor);
        
        yaw_rate = 0.0f;
        if (hls::abs(cos_pitch) > 0.01f) {
            yaw_rate = (factor) / cos_pitch;
        }

        roll_est_rad  = ALPHA * (roll_est_rad + roll_rate * dt) + ONE_MINUS_ALPHA * accel_roll;
        pitch_est_rad = ALPHA * (pitch_est_rad + pitch_rate * dt) + ONE_MINUS_ALPHA * accel_pitch;

        float yaw_gyro = yaw_est_rad + yaw_rate * dt;
        float yaw_err = mag_yaw - yaw_gyro;
        
        if (yaw_err > PI_F) yaw_err -= 2.0f * PI_F;
        else if (yaw_err < -PI_F) yaw_err += 2.0f * PI_F;

        yaw_est_rad = yaw_gyro + ONE_MINUS_ALPHA_YAW * yaw_err;

        if (yaw_est_rad > PI_F) yaw_est_rad -= 2.0f * PI_F;
        else if (yaw_est_rad < -PI_F) yaw_est_rad += 2.0f * PI_F;
    }

    roll_deg = roll_est_rad * RAD_TO_DEG;
    pitch_deg = pitch_est_rad * RAD_TO_DEG;
    yaw_deg = yaw_est_rad * RAD_TO_DEG;
}
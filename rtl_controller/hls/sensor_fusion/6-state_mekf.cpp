#include "6-state_mekf.h"


// EKF process and measurement noise parameters
// Gyro values come from the Allan deviation measurement in "Gyro Calibration.ipynb"
// (4.6e-4 and 4.0e-5), with margin on the noise for vibrations.
// In flight the accelerometer measures thrust, not tilt, so it must only correct slowly (~seconds).
const float GYRO_NOISE_STD   = 0.001f;   // rad/s/sqrt(Hz)
const float GYRO_BIAS_RW_STD = 0.00004f;  // rad/s^(3/2)
const float ACC_NOISE_STD    = 0.30f;    // normalized gravity observation noise
const float MAG_NOISE_STD    = 0.50f;    // heading observation noise (rad)

// Measurement validity thresholds
const float ACC_NORM_MIN     = 0.85f;    // g
const float ACC_NORM_MAX     = 1.15f;    // g
const float MAG_NORM_MIN     = 0.50f;
const float MAG_NORM_MAX     = 2.00f;
const float MAG_HORIZ_MIN_SQ = 1.0e-3f;  // horizontal field too small to give a heading

// Initial covariance diagonal values
const float INIT_ATT_VAR     = 0.1f;     // rad^2
const float INIT_BIAS_VAR    = 0.01f;    // (rad/s)^2


namespace {

// Quaternion multiplication: q_out = a * b, q = [w, x, y, z]
void quat_mul(const float a[4], const float b[4], float out[4]) {
    #pragma HLS INLINE
    float aw = a[0], ax = a[1], ay = a[2], az = a[3];
    float bw = b[0], bx = b[1], by = b[2], bz = b[3];

    out[0] = aw * bw - ax * bx - ay * by - az * bz;
    out[1] = aw * bx + ax * bw + ay * bz - az * by;
    out[2] = aw * by - ax * bz + ay * bw + az * bx;
    out[3] = aw * bz + ax * by - ay * bx + az * bw;
}

// Normalize quaternion in place safely
void quat_normalize(float q[4]) {
    #pragma HLS INLINE
    float n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (n2 > EPS_F) {
        float inv_n = hls::rsqrt(n2);
        for (int i = 0; i < 4; i++) {
            // #pragma HLS UNROLL
            q[i] *= inv_n;
        }
        if (q[0] < 0.0f) {
            for (int i = 0; i < 4; i++) {
                // #pragma HLS UNROLL
                q[i] = -q[i];
            }
        }
    } else {
        q[0] = 1.0f;
        q[1] = 0.0f;
        q[2] = 0.0f;
        q[3] = 0.0f;
    }
}

// Body-to-World rotation matrix R_WB(q) for q = [w, x, y, z]
void quat_to_rot_bw(const float q[4], float R[3][3]) {
    #pragma HLS INLINE
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float xx = x * x, yy = y * y, zz = z * z;
    float xy = x * y, xz = x * z, yz = y * z;
    float wx = w * x, wy = w * y, wz = w * z;

    R[0][0] = 1.0f - 2.0f * (yy + zz);
    R[0][1] = 2.0f * (xy - wz);
    R[0][2] = 2.0f * (xz + wy);

    R[1][0] = 2.0f * (xy + wz);
    R[1][1] = 1.0f - 2.0f * (xx + zz);
    R[1][2] = 2.0f * (yz - wx);

    R[2][0] = 2.0f * (xz - wy);
    R[2][1] = 2.0f * (yz + wx);
    R[2][2] = 1.0f - 2.0f * (xx + yy);
}

// Rotate world vector v_w into body frame: v_b = R_BW * v_w = R_WB^T * v_w
void world_to_body_vec(const float R_bw[3][3], const float v_w[3], float v_b[3]) {
    #pragma HLS INLINE
    for (int r = 0; r < 3; r++) {
        // #pragma HLS UNROLL
        float sum = 0.0f;
        for (int c = 0; c < 3; c++) {
            // #pragma HLS UNROLL
            sum += R_bw[c][r] * v_w[c]; // R_WB^T[r][c] = R_WB[c][r]
        }
        v_b[r] = sum;
    }
}

// Skew-symmetric matrix [v]_x such that [v]_x * u = v x u
void skew_symmetric(const float v[3], float S[3][3]) {
    #pragma HLS INLINE
    S[0][0] =  0.0f;  S[0][1] = -v[2];  S[0][2] =  v[1];
    S[1][0] =  v[2];  S[1][1] =  0.0f;  S[1][2] = -v[0];
    S[2][0] = -v[1];  S[2][1] =  v[0];  S[2][2] =  0.0f;
}

// Compute P_out = A * P * A^T for 6x6 matrices.
// LUT OPTIMIZATION:
// Keep the first product in AP, then calculate only the upper triangle of
// the symmetric result and mirror it. AP is complete before P_out is written,
// so P_out may safely alias P and avoid a separate 6x6 result buffer.
// Keeping this helper non-inlined allows Vitis HLS to consider sharing its
// arithmetic across the sequential prediction, update, and reset calls.
void transform_cov_6x6(const float A[6][6], const float P[6][6], float P_out[6][6]) {
    float AP[6][6];
    // #pragma HLS ARRAY_PARTITION variable=AP complete dim=0

    for (int r = 0; r < 6; r++) {
        // #pragma HLS UNROLL
        for (int c = 0; c < 6; c++) {
            // #pragma HLS UNROLL
            float acc = 0.0f;
            for (int k = 0; k < 6; k++) {
                // #pragma HLS UNROLL
                acc += A[r][k] * P[k][c];
            }
            AP[r][c] = acc;
        }
    }

    // LUT OPTIMIZATION:
    // P is symmetric, so A*P*A^T is symmetric. Calculate each off-diagonal
    // result once and mirror it, avoiding the duplicated lower-triangle dot
    // products while preserving the covariance symmetry explicitly.
    for (int r = 0; r < 6; r++) {
        // #pragma HLS UNROLL
        for (int c = r; c < 6; c++) {
            // #pragma HLS UNROLL
            float acc = 0.0f;
            for (int k = 0; k < 6; k++) {
                // #pragma HLS UNROLL
                acc += AP[r][k] * A[c][k]; // (A^T)[k][c] = A[c][k]
            }
            P_out[r][c] = acc;
            P_out[c][r] = acc;
        }
    }
}

// Apply the MEKF error-state covariance reset after an attitude correction.
// LUT OPTIMIZATION:
// Both sensors use the same reset matrix diag(I - [dtheta/2]x, I). Construct
// it once in this shared helper and transform P in place, avoiding duplicated
// reset-matrix construction and separate reset-result arrays.
void reset_cov_6x6(const float dtheta[3], float P[6][6]) {
    float G_reset[6][6];

    for (int r = 0; r < 6; r++) {
        // #pragma HLS UNROLL
        for (int c = 0; c < 6; c++) {
            // #pragma HLS UNROLL
            G_reset[r][c] = (r == c) ? 1.0f : 0.0f;
        }
    }

    float half_x = 0.5f * dtheta[0];
    float half_y = 0.5f * dtheta[1];
    float half_z = 0.5f * dtheta[2];
    G_reset[0][1] = half_z;
    G_reset[0][2] = -half_y;
    G_reset[1][0] = -half_z;
    G_reset[1][2] = half_x;
    G_reset[2][0] = half_y;
    G_reset[2][1] = -half_x;

    // The shared transform reads all of P into AP before overwriting it.
    transform_cov_6x6(G_reset, P, P);
}

// Invert 3x3 matrix with singularity protection; returns false if singular
bool invert_3x3(const float M[3][3], float invM[3][3]) {
    #pragma HLS INLINE
    float c00 =  (M[1][1] * M[2][2] - M[1][2] * M[2][1]);
    float c01 = -(M[1][0] * M[2][2] - M[1][2] * M[2][0]);
    float c02 =  (M[1][0] * M[2][1] - M[1][1] * M[2][0]);

    float c10 = -(M[0][1] * M[2][2] - M[0][2] * M[2][1]);
    float c11 =  (M[0][0] * M[2][2] - M[0][2] * M[2][0]);
    float c12 = -(M[0][0] * M[2][1] - M[0][1] * M[2][0]);

    float c20 =  (M[0][1] * M[1][2] - M[0][2] * M[1][1]);
    float c21 = -(M[0][0] * M[1][2] - M[0][2] * M[1][0]);
    float c22 =  (M[0][0] * M[1][1] - M[0][1] * M[1][0]);

    float det = M[0][0] * c00 + M[0][1] * c01 + M[0][2] * c02;
    if (hls::abs(det) < 1.0e-12f) {
        return false;
    }

    float inv_det = 1.0f / det;
    invM[0][0] = c00 * inv_det; invM[0][1] = c10 * inv_det; invM[0][2] = c20 * inv_det;
    invM[1][0] = c01 * inv_det; invM[1][1] = c11 * inv_det; invM[1][2] = c21 * inv_det;
    invM[2][0] = c02 * inv_det; invM[2][1] = c12 * inv_det; invM[2][2] = c22 * inv_det;
    return true;
}

// 3-dimensional vector observation EKF update. H is the 3x3 nonzero block of
// the full measurement Jacobian [H 0], r is 3x1, and meas_var is scalar.
// LUT OPTIMIZATION:
// Used by the accelerometer only; the magnetometer uses a scalar heading update.
void ekf_vector_update(
    const float H[3][3],
    const float r[3],
    float meas_var,
    float P[6][6],
    float dx[6]
) {
    float PHt[6][3];
    float S[3][3];
    float invS[3][3];
    float K[6][3];
    float I_KH[6][6];

    // #pragma HLS ARRAY_PARTITION variable=PHt complete dim=0
    // #pragma HLS ARRAY_PARTITION variable=S complete dim=0
    // #pragma HLS ARRAY_PARTITION variable=invS complete dim=0
    // #pragma HLS ARRAY_PARTITION variable=K complete dim=0
    // #pragma HLS ARRAY_PARTITION variable=I_KH complete dim=0

    // LUT OPTIMIZATION:
    // The final three columns of the full Jacobian are zero. Only the leading
    // 3x3 block contributes to P*H^T, reducing each dot product from six terms
    // to three without changing the measurement model.
    for (int i = 0; i < 6; i++) {
        // #pragma HLS UNROLL
        for (int j = 0; j < 3; j++) {
            // #pragma HLS UNROLL
            float acc = 0.0f;
            for (int k = 0; k < 3; k++) {
                // #pragma HLS UNROLL
                acc += P[i][k] * H[j][k]; // H^T[k][j] = H[j][k]
            }
            PHt[i][j] = acc;
        }
    }

    // LUT OPTIMIZATION:
    // H's last three columns are zero, so H*PHt uses only the first three
    // rows of PHt; no products with bias-state columns are formed.
    for (int i = 0; i < 3; i++) {
        // #pragma HLS UNROLL
        for (int j = 0; j < 3; j++) {
            // #pragma HLS UNROLL
            float acc = 0.0f;
            for (int k = 0; k < 3; k++) {
                // #pragma HLS UNROLL
                acc += H[i][k] * PHt[k][j];
            }
            if (i == j) {
                acc += meas_var;
            }
            S[i][j] = acc;
        }
    }

    for (int i = 0; i < 6; i++) {
        dx[i] = 0.0f;
    }

    if (!invert_3x3(S, invS)) {
        return;
    }
    
    // Kalman Gain K
    // K = PHt * invS  (6x3 * 3x3 -> 6x3)
    for (int i = 0; i < 6; i++) {
        // #pragma HLS UNROLL
        for (int j = 0; j < 3; j++) {
            // #pragma HLS UNROLL
            float acc = 0.0f;
            for (int k = 0; k < 3; k++) {
                // #pragma HLS UNROLL
                acc += PHt[i][k] * invS[k][j];
            }
            K[i][j] = acc;
        }
    }

    // dx = K * r  (6x3 * 3x1 -> 6x1)
    for (int i = 0; i < 6; i++) {
        // #pragma HLS UNROLL
        float acc = 0.0f;
        for (int j = 0; j < 3; j++) {
            // #pragma HLS UNROLL
            acc += K[i][j] * r[j];
        }
        dx[i] = acc;
    }

    // LUT OPTIMIZATION:
    // Form I-KH directly rather than storing KH separately. Since H's last
    // three columns are zero, only the leading three columns need dot products;
    // the remaining columns are the corresponding identity-matrix columns.
    for (int i = 0; i < 6; i++) {
        // #pragma HLS UNROLL
        for (int j = 0; j < 3; j++) {
            // #pragma HLS UNROLL
            float acc = 0.0f;
            for (int k = 0; k < 3; k++) {
                // #pragma HLS UNROLL
                acc += K[i][k] * H[k][j];
            }
            I_KH[i][j] = ((i == j) ? 1.0f : 0.0f) - acc;
        }
        for (int j = 3; j < 6; j++) {
            I_KH[i][j] = (i == j) ? 1.0f : 0.0f;
        }
    }

    // Joseph stabilized update: (I - K*H) * P * (I - K*H)^T + K * R * K^T
    // LUT OPTIMIZATION:
    // Transform P in place only after PHt, K, dx, and I-KH are complete.
    // transform_cov_6x6 finishes its AP intermediate before writing P, so this
    // aliasing is safe and removes a separate 6x6 Joseph temporary.
    transform_cov_6x6(I_KH, P, P);

    // LUT OPTIMIZATION:
    // K*R*K^T is symmetric. Add only its upper triangle and mirror the final
    // covariance, eliminating the second Joseph result array and duplicate
    // lower-triangle arithmetic.
    for (int i = 0; i < 6; i++) {
        // #pragma HLS UNROLL
        for (int j = i; j < 6; j++) {
            // #pragma HLS UNROLL
            float krkt = 0.0f;
            for (int k = 0; k < 3; k++) {
                // #pragma HLS UNROLL
                krkt += K[i][k] * meas_var * K[j][k];
            }
            float value = P[i][j] + krkt;
            P[i][j] = value;
            P[j][i] = value;
        }
    }
}

float wrap_angle_deg(float deg) {
    #pragma HLS INLINE
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg < -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

void quat_to_euler_deg(const float q[4], q16_t &roll_deg, q16_t &pitch_deg, q16_t &yaw_deg) {
    #pragma HLS INLINE
    float R[3][3];
    // #pragma HLS ARRAY_PARTITION variable=R complete dim=0
    quat_to_rot_bw(q, R);

    // ZYX rotation sequence: R[2][0] = -sin(pitch)
    float sin_p = -R[2][0];
    if (sin_p > 1.0f) sin_p = 1.0f;
    if (sin_p < -1.0f) sin_p = -1.0f;

    float pitch_rad = hls::asin(sin_p);
    float cos_p = hls::cos(pitch_rad);

    float roll_rad = 0.0f;
    float yaw_rad = 0.0f;

    if (hls::abs(cos_p) > 1.0e-4f) {
        roll_rad = hls::atan2(R[2][1], R[2][2]);
        yaw_rad  = hls::atan2(R[1][0], R[0][0]);
    } else {
        // Near +/-90 deg pitch singularity: fold heading into yaw and zero roll
        roll_rad = 0.0f;
        yaw_rad  = hls::atan2(-R[0][1], R[1][1]);
    }

    roll_deg  = wrap_angle_deg(pitch_rad * RAD_TO_DEG);
    pitch_deg = wrap_angle_deg(roll_rad * RAD_TO_DEG);
    yaw_deg   = wrap_angle_deg(yaw_rad * RAD_TO_DEG);

    // roll_deg  = wrap_angle_deg(roll_rad * RAD_TO_DEG);
    // pitch_deg = wrap_angle_deg(pitch_rad * RAD_TO_DEG);
    // yaw_deg   = wrap_angle_deg(yaw_rad * RAD_TO_DEG);
}

} // namespace




void six_state_mekf(float acc_meas[3], float gyro_meas[3], float mag_meas[3], float dt,
                q16_t &roll_deg, q16_t &pitch_deg, q16_t &yaw_deg){

    // Persistent 6-state MEKF state: nominal quaternion q, gyro bias bg, and 6x6 covariance P
    static float q_nom[4]  = {1.0f, 0.0f, 0.0f, 0.0f};
    static float bg_nom[3] = {0.0f, 0.0f, 0.0f};
    static float P[6][6]   = {
        {INIT_ATT_VAR, 0.0f,         0.0f,         0.0f,          0.0f,          0.0f},
        {0.0f,         INIT_ATT_VAR, 0.0f,         0.0f,          0.0f,          0.0f},
        {0.0f,         0.0f,         INIT_ATT_VAR, 0.0f,          0.0f,          0.0f},
        {0.0f,         0.0f,         0.0f,         INIT_BIAS_VAR, 0.0f,          0.0f},
        {0.0f,         0.0f,         0.0f,         0.0f,          INIT_BIAS_VAR, 0.0f},
        {0.0f,         0.0f,         0.0f,         0.0f,          0.0f,          INIT_BIAS_VAR}
    };
    // #pragma HLS ARRAY_PARTITION variable=q_nom complete dim=1
    // #pragma HLS ARRAY_PARTITION variable=bg_nom complete dim=1
    // #pragma HLS ARRAY_PARTITION variable=P complete dim=0

    // Step 2: Gyroscope quaternion prediction
    float omega[3]; // holds estimated angular velocity
    for (int i = 0; i < 3; i++) {
        // #pragma HLS UNROLL
        omega[i] = gyro_meas[i] - bg_nom[i];
    }

    float w_norm_sq = omega[0]*omega[0] + omega[1]*omega[1] + omega[2]*omega[2]; // norm of omega
    float dtheta_mag = hls::sqrt(w_norm_sq) * dt;
    float dq_pred[4];
    // #pragma HLS ARRAY_PARTITION variable=dq_pred complete dim=1

    if (dtheta_mag > 1.0e-4f) {
        float half_angle = 0.5f * dtheta_mag;
        float s = hls::sin(half_angle) / dtheta_mag * dt;
        dq_pred[0] = hls::cos(half_angle);
        dq_pred[1] = omega[0] * s;
        dq_pred[2] = omega[1] * s;
        dq_pred[3] = omega[2] * s;
    } else {  // use approximation for very small rotation to avoid numerical issue
        dq_pred[0] = 1.0f;
        dq_pred[1] = 0.5f * omega[0] * dt;
        dq_pred[2] = 0.5f * omega[1] * dt;
        dq_pred[3] = 0.5f * omega[2] * dt;
    }

    float q_pred[4];
    // #pragma HLS ARRAY_PARTITION variable=q_pred complete dim=1
    quat_mul(q_nom, dq_pred, q_pred);
    quat_normalize(q_pred);

    for (int i = 0; i < 4; i++) {
        // #pragma HLS UNROLL
        q_nom[i] = q_pred[i];
    }

    // Step 3: 6-state error-state covariance prediction
    float W_skew[3][3];
    // #pragma HLS ARRAY_PARTITION variable=W_skew complete dim=0
    skew_symmetric(omega, W_skew);

    float Phi[6][6];
    // #pragma HLS ARRAY_PARTITION variable=Phi complete dim=0

    float vg_var = GYRO_NOISE_STD * GYRO_NOISE_STD * dt;
    float bg_var = GYRO_BIAS_RW_STD * GYRO_BIAS_RW_STD * dt;
    // Phi
    for (int r = 0; r < 6; r++) {
        // #pragma HLS UNROLL
        for (int c = 0; c < 6; c++) {
            // #pragma HLS UNROLL
            float phi_val = (r == c) ? 1.0f : 0.0f;

            if (r < 3 && c < 3) {
                phi_val += -W_skew[r][c] * dt;
            } else if (r < 3 && c >= 3) {
                if (r == (c - 3)) phi_val = -dt;
            }

            Phi[r][c] = phi_val;
        }
    }

    // LUT OPTIMIZATION:
    // Apply the covariance transformation in place after its AP intermediate
    // is complete. Qd is diagonal, so add its two repeated variances directly
    // to the final diagonal instead of materializing Qd and P_pred arrays.
    transform_cov_6x6(Phi, P, P);
    for (int r = 0; r < 6; r++) {
        P[r][r] += (r < 3) ? vg_var : bg_var;
    }

    float R_bw[3][3];
    // #pragma HLS ARRAY_PARTITION variable=R_bw complete dim=0

    // Step 4: Accelerometer correction (gravity vector observation)
    float acc_norm_sq = acc_meas[0]*acc_meas[0] + acc_meas[1]*acc_meas[1] + acc_meas[2]*acc_meas[2];
    float acc_norm = (acc_norm_sq > EPS_F) ? hls::sqrt(acc_norm_sq) : 0.0f;

    if (acc_norm >= ACC_NORM_MIN && acc_norm <= ACC_NORM_MAX) {
        // z_acc ==> normalize accel measurement (unit vector)
        float inv_a = 1.0f / acc_norm;
        float z_acc[3] = {
            acc_meas[0] * inv_a,
            acc_meas[1] * inv_a,
            acc_meas[2] * inv_a
        };

        quat_to_rot_bw(q_nom, R_bw);
        const float g_world[3] = {0.0f, 0.0f, 1.0f};
        float g_pred_body[3];
        world_to_body_vec(R_bw, g_world, g_pred_body);

        float r_acc[3] = {
            z_acc[0] - g_pred_body[0],
            z_acc[1] - g_pred_body[1],
            z_acc[2] - g_pred_body[2]
        };

        float G_skew[3][3];
        // #pragma HLS ARRAY_PARTITION variable=G_skew complete dim=0
        skew_symmetric(g_pred_body, G_skew);

        float dx_acc[6];
        // #pragma HLS ARRAY_PARTITION variable=dx_acc complete dim=1
        ekf_vector_update(G_skew, r_acc, ACC_NOISE_STD * ACC_NOISE_STD, P, dx_acc);

        // Step 6a: Error injection, quaternion normalization & covariance reset for accel update
        float dtheta_a[3] = {dx_acc[0], dx_acc[1], dx_acc[2]};
        float dq_a[4] = {1.0f, 0.5f * dtheta_a[0], 0.5f * dtheta_a[1], 0.5f * dtheta_a[2]};
        quat_normalize(dq_a);

        float q_upd_a[4];
        quat_mul(q_nom, dq_a, q_upd_a);
        quat_normalize(q_upd_a);
        for (int i = 0; i < 4; i++) {
            // #pragma HLS UNROLL
            q_nom[i] = q_upd_a[i];
        }
        for (int i = 0; i < 3; i++) {
            // #pragma HLS UNROLL
            bg_nom[i] += dx_acc[i + 3];
        }

        // LUT OPTIMIZATION:
        // Reuse the shared symmetric reset calculation; its completed AP
        // intermediate makes overwriting P safe and avoids reset temporaries.
        reset_cov_6x6(dtheta_a, P);
    }

    // Step 5: Magnetometer correction (heading only)
    float mag_norm_sq = mag_meas[0]*mag_meas[0] + mag_meas[1]*mag_meas[1] + mag_meas[2]*mag_meas[2];
    float mag_norm = (mag_norm_sq > EPS_F) ? hls::sqrt(mag_norm_sq) : 0.0f;

    if (mag_norm >= MAG_NORM_MIN && mag_norm <= MAG_NORM_MAX) {
        // The magnetometer only corrects heading. Using the full 3D vector would turn any error in
        // the local magnetic dip, or any field from the motor wires, into a false roll/pitch angle.
        quat_to_rot_bw(q_nom, R_bw);

        // Horizontal field in world frame. World X is magnetic north, so hy should be 0.
        float hx = R_bw[0][0]*mag_meas[0] + R_bw[0][1]*mag_meas[1] + R_bw[0][2]*mag_meas[2];
        float hy = R_bw[1][0]*mag_meas[0] + R_bw[1][1]*mag_meas[1] + R_bw[1][2]*mag_meas[2];
        float h_norm_sq = hx*hx + hy*hy;

        // yaw_err = -sin(heading error), saturated when the error is larger than 90 degrees
        float yaw_err = 0.0f;
        if (h_norm_sq > MAG_HORIZ_MIN_SQ) {
            if (hx > 0.0f) yaw_err = -hy * hls::rsqrt(h_norm_sq);
            else           yaw_err = (hy > 0.0f) ? -1.0f : 1.0f;
        }

        // Scalar Kalman update. H = [up 0], where up is the world vertical axis in body frame.
        float up[3] = {R_bw[2][0], R_bw[2][1], R_bw[2][2]};
        float PHt[6];
        for (int i = 0; i < 6; i++) {
            PHt[i] = P[i][0]*up[0] + P[i][1]*up[1] + P[i][2]*up[2];
        }
        float S = up[0]*PHt[0] + up[1]*PHt[1] + up[2]*PHt[2] + MAG_NOISE_STD*MAG_NOISE_STD;
        float inv_S = 1.0f / S;

        float dx_mag[6];
        for (int i = 0; i < 6; i++) {
            dx_mag[i] = PHt[i] * inv_S * yaw_err;
        }
        for (int r = 0; r < 6; r++) {
            for (int c = r; c < 6; c++) {
                float value = P[r][c] - PHt[r] * PHt[c] * inv_S;
                P[r][c] = value;
                P[c][r] = value;
            }
        }

        // Keep only the rotation about the vertical axis, so roll and pitch are untouched
        float dpsi = dx_mag[0]*up[0] + dx_mag[1]*up[1] + dx_mag[2]*up[2];
        for (int i = 0; i < 3; i++) {
            dx_mag[i] = dpsi * up[i];
        }

        // Step 6b: Error injection, quaternion normalization & covariance reset for mag update
        float dtheta_m[3] = {dx_mag[0], dx_mag[1], dx_mag[2]};
        float dq_m[4] = {1.0f, 0.5f * dtheta_m[0], 0.5f * dtheta_m[1], 0.5f * dtheta_m[2]};
        quat_normalize(dq_m);

        float q_upd_m[4];
        quat_mul(q_nom, dq_m, q_upd_m);
        quat_normalize(q_upd_m);
        for (int i = 0; i < 4; i++) {
            // #pragma HLS UNROLL
            q_nom[i] = q_upd_m[i];
        }
        for (int i = 0; i < 3; i++) {
            // #pragma HLS UNROLL
            bg_nom[i] += dx_mag[i + 3];
        }

        // LUT OPTIMIZATION:
        // Reuse the same covariance-reset implementation as the accelerometer.
        reset_cov_6x6(dtheta_m, P);
    }

    // Step 7: Final quaternion normalization and Euler-angle output conversion
    quat_normalize(q_nom);

    quat_to_euler_deg(q_nom, roll_deg, pitch_deg, yaw_deg);

}
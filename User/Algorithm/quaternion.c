#include "quaternion.h"
#include "clamp.h"
#include "kalman_filter.h"
#include "matrix.h"
#include <string.h>
#include "config.h"
#include <math.h>

/* 模块职责：使用陀螺与加速度观测更新四元数 EKF，输出姿态及解算故障状态。
 * 初始化/更新接口接收实例和测量值，但当前仍读取 config.h 的 GRAVITY_ACCEL；
 * 跨项目移植时须核对重力值、输入单位和坐标约定，不在这里访问传感器硬件。 */

static bool quaternion_normalize(float q[4]);

static bool quaternion_finite(float value)
{
    /* AC6 默认浮点模式不保证 NaN 算术语义，用 IEEE-754 指数位识别输入。 */
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & UINT32_C(0x7f800000)) != UINT32_C(0x7f800000);
}

static bool quaternion_filter_valid(const QuaternionInfo *quat)
{
    if (!quaternion_finite(quat->Q1) || quat->Q1 < 0.0f
        || !quaternion_finite(quat->Q2) || quat->Q2 < 0.0f
        || !quaternion_finite(quat->R) || quat->R < 0.0f)
    {
        return false;
    }
    const KalmanFilterInfo *kf = &quat->quaternion_ekf;
    for (uint8_t i = 0; i < 6U; i++)
    {
        if (!quaternion_finite(kf->data.xhat[i]) || kf->data.P[i * 6U + i] < 0.0f)
        {
            return false;
        }
    }
    for (uint8_t i = 0; i < 36U; i++)
    {
        if (!quaternion_finite(kf->data.P[i]))
        {
            return false;
        }
    }
    return true;
}

static void quaternion_ekf_a_update(KalmanFilterInfo *kf);

static void quaternion_ekf_h_update(KalmanFilterInfo *kf);

static bool quaternion_ekf_chi_sqrt_test(KalmanFilterInfo *kf, float *gain_scale);

static void quaternion_ekf_xhat_update(KalmanFilterInfo *kf);

QuaternionInfo quaternion_info;

void quaternion_ekf_init(QuaternionInfo *quat, float process_noise1, float process_noise2,
                         float measure_noise, float *quaternion_ekf_a_data,
                         float *quaternion_ekf_p_data)
{
    quat->init = false;
    quat->fault = false;
    memset(quat->deviate, 0, sizeof(quat->deviate));
    quat->Q1 = process_noise1;
    quat->Q2 = process_noise2;
    quat->R  = measure_noise;

    quat->quaternion_ekf_a_data = quaternion_ekf_a_data;
    quat->quaternion_ekf_p_data = quaternion_ekf_p_data;

    kalman_filter_init(&quat->quaternion_ekf, 6, 0, 3);

    quat->quaternion_ekf.chi_square_test.test_flag                  = false;
    quat->quaternion_ekf.chi_square_test.result                     = false;
    quat->quaternion_ekf.chi_square_test.chi_square_test_thresholds = 1e-8f;
    quat->quaternion_ekf.chi_square_test.chi_square_cnt             = 0;

    quat->quaternion_ekf.data.xhat[0] = 1.f;
    quat->quaternion_ekf.data.xhat[1] = 0.f;
    quat->quaternion_ekf.data.xhat[2] = 0.f;
    quat->quaternion_ekf.data.xhat[3] = 0.f;

    quat->quaternion_ekf.user_function1 = quaternion_ekf_a_update;
    quat->quaternion_ekf.user_function2 = quaternion_ekf_h_update;
    quat->quaternion_ekf.user_function3 = quaternion_ekf_xhat_update;

    quat->quaternion_ekf.skip_step3 = true;
    quat->quaternion_ekf.skip_step4 = true;

    memcpy(quat->quaternion_ekf.data.A, quat->quaternion_ekf_a_data,
           quat->quaternion_ekf.sizeof_float * quat->quaternion_ekf.xhat_size
               * quat->quaternion_ekf.xhat_size);
    memcpy(quat->quaternion_ekf.data.P, quat->quaternion_ekf_p_data,
           quat->quaternion_ekf.sizeof_float * quat->quaternion_ekf.xhat_size
               * quat->quaternion_ekf.xhat_size);
}

void quaternion_ekf_update(QuaternionInfo *quat, float gyro[3], float accel[3], float dt)
{
    if (quat->fault)
    {
        return;
    }
    if (!quaternion_filter_valid(quat))
    {
        quat->fault = true;
        return;
    }
    float accel_norm2 = 0.0f;
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        if (!quaternion_finite(gyro[axis]) || !quaternion_finite(accel[axis]))
        {
            quat->fault = true;
            return;
        }
        accel_norm2 += accel[axis] * accel[axis];
    }
    if (!quaternion_finite(dt) || dt <= 0.0f || !quaternion_finite(accel_norm2)
        || accel_norm2 < 1e-6f)
    {
        quat->fault = true;
        return;
    }
    if (!quat->init)
    {
        /* 由重力确定启动倾角，航向从 0 开始；避免静止斜放时从单位姿态缓慢收敛。 */
        float roll = atan2f(accel[1], accel[2]);
        float pitch = atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));
        float cr = cosf(0.5f * roll), sr = sinf(0.5f * roll);
        float cp = cosf(0.5f * pitch), sp = sinf(0.5f * pitch);
        quat->quaternion_ekf.data.xhat[0] = cr * cp;
        quat->quaternion_ekf.data.xhat[1] = sr * cp;
        quat->quaternion_ekf.data.xhat[2] = cr * sp;
        quat->quaternion_ekf.data.xhat[3] = -sr * sp;
        quat->init = true;
    }
    /* update cycle */
    quat->quaternion_ekf.dt = dt;

    /* Apply accelerometer feedback to gyroscope */
    quat->gyro[0] = gyro[0] - quat->deviate[0];
    quat->gyro[1] = gyro[1] - quat->deviate[1];
    quat->gyro[2] = gyro[2] - quat->deviate[2];

    quat->gyro_inv_norm =
        1.0f / sqrtf(quat->gyro[0] * quat->gyro[0] + quat->gyro[1] * quat->gyro[1]
                     + quat->gyro[2] * quat->gyro[2] + 1e-20f);

    /* Convert gyroscope to radians per second scaled by 0.5 */
    quat->half_gyro_dt[0] = 0.5f * quat->gyro[0] * quat->quaternion_ekf.dt;
    quat->half_gyro_dt[1] = 0.5f * quat->gyro[1] * quat->quaternion_ekf.dt;
    quat->half_gyro_dt[2] = 0.5f * quat->gyro[2] * quat->quaternion_ekf.dt;

    /**
   * @brief A = \frac{\partial f}{\partial x}
   *        (1,        -halfgxdt,  -halfgydt,  -halfgzdt,)   0.5f*q1*dt,  0.5f*q2*dt
   *        (halfgxdt,  1,          halfgzdt,  -halfgydt,)  -0.5f*q0*dt,  0.5f*q3*dt
   *        (halfgydt, -halfgzdt,   1,          halfgxdt,)  -0.5f*q3*dt, -0.5f*q0*dt
   *        (halfgzdt,  halfgydt,  -halfgxdt,   1,       )   0.5f*q2*dt, -0.5f*q1*dt
   *        (0,         0,          0,          0,         1,            0 )
   *        (0,         0,          0,          0,         0,            1 )
 */

    memcpy(quat->quaternion_ekf.data.A, quat->quaternion_ekf_a_data,
           quat->quaternion_ekf.sizeof_float * quat->quaternion_ekf.xhat_size
               * quat->quaternion_ekf.xhat_size);

    quat->quaternion_ekf.data.A[1] = -quat->half_gyro_dt[0];
    quat->quaternion_ekf.data.A[2] = -quat->half_gyro_dt[1];
    quat->quaternion_ekf.data.A[3] = -quat->half_gyro_dt[2];

    quat->quaternion_ekf.data.A[6] = quat->half_gyro_dt[0];
    quat->quaternion_ekf.data.A[8] = quat->half_gyro_dt[2];
    quat->quaternion_ekf.data.A[9] = -quat->half_gyro_dt[1];

    quat->quaternion_ekf.data.A[12] = quat->half_gyro_dt[1];
    quat->quaternion_ekf.data.A[13] = -quat->half_gyro_dt[2];
    quat->quaternion_ekf.data.A[15] = quat->half_gyro_dt[0];

    quat->quaternion_ekf.data.A[18] = quat->half_gyro_dt[2];
    quat->quaternion_ekf.data.A[19] = quat->half_gyro_dt[1];
    quat->quaternion_ekf.data.A[20] = -quat->half_gyro_dt[0];

    memcpy(quat->accel, accel, sizeof(quat->accel));

    /* Calculate direction of gravity indicated by measurement */
    quat->accel_inv_norm = 1.0f / sqrtf(accel_norm2);

    quat->quaternion_ekf.measured_vector[0] = quat->accel[0] * quat->accel_inv_norm;
    quat->quaternion_ekf.measured_vector[1] = quat->accel[1] * quat->accel_inv_norm;
    quat->quaternion_ekf.measured_vector[2] = quat->accel[2] * quat->accel_inv_norm;

    /* chi square test */
    if (1.f / quat->gyro_inv_norm < 0.3f && 1.f / quat->accel_inv_norm > (GRAVITY_ACCEL - 0.5f)
        && 1.f / quat->accel_inv_norm < (GRAVITY_ACCEL + 0.5f))
    {
        quat->quaternion_ekf.chi_square_test.test_flag = true;
    }
    else
    {
        quat->quaternion_ekf.chi_square_test.test_flag = false;
    }

    /* update the process/measurement noise covariance matrix */
    quat->quaternion_ekf.data.Q[0]  = quat->Q1 * quat->quaternion_ekf.dt;
    quat->quaternion_ekf.data.Q[7]  = quat->Q1 * quat->quaternion_ekf.dt;
    quat->quaternion_ekf.data.Q[14] = quat->Q1 * quat->quaternion_ekf.dt;
    quat->quaternion_ekf.data.Q[21] = quat->Q1 * quat->quaternion_ekf.dt;
    quat->quaternion_ekf.data.Q[28] = quat->Q2 * quat->quaternion_ekf.dt;
    quat->quaternion_ekf.data.Q[35] = quat->Q2 * quat->quaternion_ekf.dt;
    quat->quaternion_ekf.data.R[0]  = quat->R;
    quat->quaternion_ekf.data.R[4]  = quat->R;
    quat->quaternion_ekf.data.R[8]  = quat->R;

    /* update the kalman filter */
    if (kalman_filter_update(&quat->quaternion_ekf) == NULL || !quaternion_filter_valid(quat))
    {
        quat->fault = true;
        return;
    }
    /* 欧拉角公式要求单位四元数；观测修正后也必须归一化。 */
    if (!quaternion_normalize(quat->quaternion_ekf.data.xhat))
    {
        quat->fault = true;
        return;
    }
    memcpy(quat->quaternion_ekf.output, quat->quaternion_ekf.data.xhat,
           4U * sizeof(float));

    /* Update the Euler angle in radians */
    quat->quat[0]    = quat->quaternion_ekf.output[0];
    quat->quat[1]    = quat->quaternion_ekf.output[1];
    quat->quat[2]    = quat->quaternion_ekf.output[2];
    quat->quat[3]    = quat->quaternion_ekf.output[3];
    quat->deviate[0] = quat->quaternion_ekf.output[4];
    quat->deviate[1] = quat->quaternion_ekf.output[5];
    quat->deviate[2] = 0.f;

    /* Update the Euler angle in radians */
    quat->euler_angle[0] =
        atan2f(2.f * (quat->quat[0] * quat->quat[3] + quat->quat[1] * quat->quat[2]),
               1.f - 2.f * (quat->quat[2] * quat->quat[2] + quat->quat[3] * quat->quat[3]));

    float arg = 2.f * (quat->quat[0] * quat->quat[2]) - 2.f * (quat->quat[1] * quat->quat[3]);
    arg       = fminf(1.0f, fmaxf(-1.0f, arg));
    quat->euler_angle[1] = asinf(arg);
    quat->euler_angle[2] =
        atan2f(2.f * (quat->quat[0] * quat->quat[1] + quat->quat[2] * quat->quat[3]),
               1.f - 2.f * (quat->quat[1] * quat->quat[1] + quat->quat[2] * quat->quat[2]));
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        if (!quaternion_finite(quat->euler_angle[axis]) || !quaternion_finite(quat->deviate[axis]))
        {
            quat->fault = true;
        }
    }
}

static void quaternion_ekf_a_update(KalmanFilterInfo *kf)
{
    /* Normalise quaternion */
    if (!quaternion_normalize(kf->data.xhatminus))
    {
        kf->mat_status = MATRIX_INVALID_DATA;
        return;
    }

    kf->data.A[4] = 0.5f * kf->data.xhatminus[1] * kf->dt;
    kf->data.A[5] = 0.5f * kf->data.xhatminus[2] * kf->dt;

    kf->data.A[10] = -0.5f * kf->data.xhatminus[0] * kf->dt;
    kf->data.A[11] = 0.5f * kf->data.xhatminus[3] * kf->dt;

    kf->data.A[16] = -0.5f * kf->data.xhatminus[3] * kf->dt;
    kf->data.A[17] = -0.5f * kf->data.xhatminus[0] * kf->dt;

    kf->data.A[22] = 0.5f * kf->data.xhatminus[2] * kf->dt;
    kf->data.A[23] = -0.5f * kf->data.xhatminus[1] * kf->dt;

    /* Limit the P data */
    kf->data.P[28] = clamp_float(kf->data.P[28], -10000.0f, 10000.0f);
    kf->data.P[35] = clamp_float(kf->data.P[35], -10000.0f, 10000.0f);
}

static void quaternion_ekf_h_update(KalmanFilterInfo *kf)
{
    memset(kf->data.H, 0, kf->sizeof_float * kf->z_size * kf->xhat_size);

    kf->data.H[0] = -2.f * kf->data.xhatminus[2];
    kf->data.H[1] = 2.f * kf->data.xhatminus[3];
    kf->data.H[2] = -2.f * kf->data.xhatminus[0];
    kf->data.H[3] = 2.f * kf->data.xhatminus[1];

    kf->data.H[6] = 2.f * kf->data.xhatminus[1];
    kf->data.H[7] = 2.f * kf->data.xhatminus[0];
    kf->data.H[8] = 2.f * kf->data.xhatminus[3];
    kf->data.H[9] = 2.f * kf->data.xhatminus[2];

    kf->data.H[12] = 2.f * kf->data.xhatminus[0];
    kf->data.H[13] = -2.f * kf->data.xhatminus[1];
    kf->data.H[14] = -2.f * kf->data.xhatminus[2];
    kf->data.H[15] = 2.f * kf->data.xhatminus[3];
}

static bool quaternion_ekf_chi_sqrt_test(KalmanFilterInfo *kf, float *gain_scale)
{
    /* 连续拒绝后强制恢复观测的分支也必须有确定的增益，不能复用残差缓存。 */
    *gain_scale = 1.0f;
    // cache_matrix[0] = inverse(H·pminus·HT + R)·(z(k) - h(xhatminus))
    kf->mat.cache_matrix[0].num_rows = kf->mat.cache_matrix[1].num_rows;
    kf->mat.cache_matrix[0].num_cols = 1;
    kf->mat_status =
        matrix_mult(&kf->mat.cache_matrix[1], &kf->mat.cache_vector[1], &kf->mat.cache_matrix[0]);

    // cache_vector[0] = (z(k) - h(xhatminus)'
    /* 转置的是残差 cache_vector[1]（3×1）。以前转置的是 3×3 的 S⁻¹（cache_matrix[1]），
	   往 6 个 float 的 cache_vector[0] 里写了 9 个（堆越界），卡方值也算错 */
    kf->mat.cache_vector[0].num_rows = 1;
    kf->mat.cache_vector[0].num_cols = kf->mat.cache_vector[1].num_rows;
    kf->mat_status = matrix_trans(&kf->mat.cache_vector[1], &kf->mat.cache_vector[0]);

    // chi_square_matrix = (z(k) - h(xhatminus)'·inverse(H·pminus·HT + R)·(z(k) - h(xhatminus)) */
    kf->mat_status = matrix_mult(&kf->mat.cache_vector[0], &kf->mat.cache_matrix[0],
                                 &kf->chi_square_test.chi_square_matrix);

    if (kf->chi_square_test.chi_square_data[0]
        < 0.5f * kf->chi_square_test.chi_square_test_thresholds)
    {
        kf->chi_square_test.result = true;
    }

    if (kf->chi_square_test.chi_square_data[0] > kf->chi_square_test.chi_square_test_thresholds
        && kf->chi_square_test.result)
    {
        if (kf->chi_square_test.test_flag)
        {
            kf->chi_square_test.chi_square_cnt++;
        }
        else
        {
            kf->chi_square_test.chi_square_cnt = 0;
        }

        if (kf->chi_square_test.chi_square_cnt > 50)
        {
            kf->chi_square_test.result = 0;
            kf->skip_step5             = false; // step-5 is cov mat P updating
        }
        else
        {
            /* xhat(k) = xhat'(k) */
            /* P(k) = P'(k) */
            memcpy(kf->data.xhat, kf->data.xhatminus, kf->sizeof_float * kf->xhat_size);
            memcpy(kf->data.P, kf->data.pminus, kf->sizeof_float * kf->xhat_size * kf->xhat_size);

            /* skip the P update */
            kf->skip_step5 = true;
            return true;
        }
    }
    else
    {
        /* The smaller the rk , the greater the gain */
        if (kf->chi_square_test.chi_square_data[0]
                > 0.1f * kf->chi_square_test.chi_square_test_thresholds
            && kf->chi_square_test.result)
        {
            *gain_scale = (kf->chi_square_test.chi_square_test_thresholds
                                           - kf->chi_square_test.chi_square_data[0])
                                          / (0.9f * kf->chi_square_test.chi_square_test_thresholds);
        }
        else
        {
            *gain_scale = 1.f;
        }

        kf->chi_square_test.chi_square_cnt = 0;
        kf->skip_step5                     = false;
    }
    return false;
}

static void quaternion_ekf_xhat_update(KalmanFilterInfo *kf)
{
    /* HT */
    kf->mat_status = matrix_trans(&kf->mat.H, &kf->mat.HT);

    /* cache_matrix[0] = H·pminus */
    kf->mat.cache_matrix[0].num_rows = kf->mat.H.num_rows;
    kf->mat.cache_matrix[0].num_cols = kf->mat.pminus.num_cols;
    kf->mat_status = matrix_mult(&kf->mat.H, &kf->mat.pminus, &kf->mat.cache_matrix[0]);

    /* cache_matrix[1] = H·pminus·HT */
    kf->mat.cache_matrix[1].num_rows = kf->mat.cache_matrix[0].num_rows;
    kf->mat.cache_matrix[1].num_cols = kf->mat.HT.num_cols;
    kf->mat_status = matrix_mult(&kf->mat.cache_matrix[0], &kf->mat.HT, &kf->mat.cache_matrix[1]);

    /* k_denominator = H pminus HT + R */
    kf->mat.k_denominator.num_rows = kf->mat.R.num_rows;
    kf->mat.k_denominator.num_cols = kf->mat.R.num_cols;
    kf->mat_status = matrix_add(&kf->mat.cache_matrix[1], &kf->mat.R, &kf->mat.k_denominator);

    /* cache_matrix[1] = inverse(H·pminus·HT + R) */
    kf->mat_status = matrix_inverse(&kf->mat.k_denominator, &kf->mat.cache_matrix[1]);
    if (kf->mat_status != MATRIX_OK)
    {
        return;
    }

    kf->mat.cache_vector[0].num_rows = kf->mat.H.num_rows;
    kf->mat.cache_vector[0].num_cols = 1;
    kf->data.cache_vector[0][0]      = 2.f
                                       * (kf->data.xhatminus[1] * kf->data.xhatminus[3]
                                          - kf->data.xhatminus[0] * kf->data.xhatminus[2]);
    kf->data.cache_vector[0][1]      = 2.f
                                       * (kf->data.xhatminus[0] * kf->data.xhatminus[1]
                                          + kf->data.xhatminus[2] * kf->data.xhatminus[3]);
    kf->data.cache_vector[0][2]      = kf->data.xhatminus[0] * kf->data.xhatminus[0]
                                       - kf->data.xhatminus[1] * kf->data.xhatminus[1]
                                       - kf->data.xhatminus[2] * kf->data.xhatminus[2]
                                       + kf->data.xhatminus[3] * kf->data.xhatminus[3];

    /* the cosine of three axis orientation */
    float orientation_cosine[3];

    /* calculate the cosine of three axis orientation */
    for (uint8_t i = 0; i < 3; i++)
    {
        orientation_cosine[i] = acosf(fminf(1.0f, fabsf(kf->data.cache_vector[0][i])));
    }

    /* cache_vector[1] = z(k) - h(xhat'(k)) */
    kf->mat.cache_vector[1].num_rows = kf->mat.Z.num_rows;
    kf->mat.cache_vector[1].num_cols = 1;
    kf->mat_status = matrix_sub(&kf->mat.Z, &kf->mat.cache_vector[0], &kf->mat.cache_vector[1]);

    /* Chi Square root Test */
    float gain_scale;
    if (quaternion_ekf_chi_sqrt_test(kf, &gain_scale) == true)
    {
        return;
    }

    /* cache_matrix[0] = pminus·HT */
    kf->mat.cache_matrix[0].num_rows = kf->mat.pminus.num_rows;
    kf->mat.cache_matrix[0].num_cols = kf->mat.HT.num_cols;
    kf->mat_status = matrix_mult(&kf->mat.pminus, &kf->mat.HT, &kf->mat.cache_matrix[0]);

    /* k = pminus·HT·inverse(H·pminus·HT + R) */
    kf->mat_status = matrix_mult(&kf->mat.cache_matrix[0], &kf->mat.cache_matrix[1], &kf->mat.K);

    /* The smaller the rk , the greater the gain */
    for (uint8_t i = 0; i < kf->mat.K.num_cols * kf->mat.K.num_rows; i++)
    {
        kf->data.K[i] *= gain_scale;
    }

    /**
   * @brief K = \frac {P·minus·HT}{H·pminus·HT + V·R·VT}
   *          = [  0,  1,  2,
   *               3,  4,  5,
   *               6,  7,  8,
   *               9, 10, 11, 
   *             (12, 13, 14,)
   *             (15, 16, 17,)]
   * @note  K[12..17] *=  cos(axis)/(PI/2.f)
   */
    for (uint8_t i = 4; i < 6; i++)
    {
        for (uint8_t j = 0; j < 3; j++)
        {
            kf->data.K[i * 3 + j] *= orientation_cosine[i - 4] / 1.5707963f; // 1 rad
        }
    }

    /* cache_vector[0] = K(k)·(z(k) - H·xhat'(k)) */
    kf->mat.cache_vector[0].num_rows = kf->mat.K.num_rows;
    kf->mat.cache_vector[0].num_cols = 1;
    kf->mat_status = matrix_mult(&kf->mat.K, &kf->mat.cache_vector[1], &kf->mat.cache_vector[0]);

    if (kf->chi_square_test.result)
    {
        kf->data.cache_vector[0][4] = clamp_float(kf->data.cache_vector[0][4], -1e-2f * kf->dt, 1e-2f * kf->dt);
        kf->data.cache_vector[0][5] = clamp_float(kf->data.cache_vector[0][5], -1e-2f * kf->dt, 1e-2f * kf->dt);
    }
    kf->data.cache_vector[0][3] = 0;

    kf->mat_status = matrix_add(&kf->mat.xhatminus, &kf->mat.cache_vector[0], &kf->mat.xhat);
}

static bool quaternion_normalize(float q[4])
{
    float norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (!quaternion_finite(norm2) || norm2 <= 1e-12f)
    {
        return false;
    }
    float inv_norm = 1.0f / sqrtf(norm2);
    for (uint8_t i = 0; i < 4U; i++)
    {
        q[i] *= inv_norm;
    }
    return true;
}

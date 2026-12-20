#include "kalman_filter.h"
#include <stdlib.h>
#include <string.h>

void kalman_filter_init(KalmanFilterInfo *kf, uint8_t xhat_size, uint8_t u_size, uint8_t z_size)
{
    kf->mat_status = MATRIX_OK;
    /* Update the size of float/float */
    kf->sizeof_float  = sizeof(float);
    kf->sizeof_double = sizeof(double);

    /* judge the length of vector */
    if (xhat_size == 0 || z_size == 0)
    {
        kf->mat_status = MATRIX_SIZE_ERROR;
        return;
    }

    /* Initializes the state vector dimension */
    kf->xhat_size = xhat_size;

    /* Initializes the control vector dimension */
    kf->u_size = u_size;

    /**< Initializes the measurement vector dimension */
    kf->z_size = z_size;

    /* Initializes the ChiSquare matrix */
    memset(kf->chi_square_test.chi_square_data, 0, sizeof(kf->chi_square_test.chi_square_data));
    matrix_init(&kf->chi_square_test.chi_square_matrix, 1, 1,
                (float *) kf->chi_square_test.chi_square_data);

    /* Initializes the external measure vector */
    kf->measured_vector = (float *) malloc(kf->sizeof_float * z_size);
    memset(kf->measured_vector, 0, kf->sizeof_float * z_size);

    /* Initializes the xhat */
    kf->data.xhat = (float *) malloc(kf->sizeof_float * xhat_size);
    memset(kf->data.xhat, 0, kf->sizeof_float * xhat_size);
    matrix_init(&kf->mat.xhat, kf->xhat_size, 1, (float *) kf->data.xhat);

    /* Initializes the xhatminus */
    kf->data.xhatminus = (float *) malloc(kf->sizeof_float * xhat_size);
    memset(kf->data.xhatminus, 0, kf->sizeof_float * xhat_size);
    matrix_init(&kf->mat.xhatminus, kf->xhat_size, 1, (float *) kf->data.xhatminus);

    /* Initializes the measurement vector */
    kf->data.Z = (float *) malloc(kf->sizeof_float * z_size);
    memset(kf->data.Z, 0, kf->sizeof_float * z_size);
    matrix_init(&kf->mat.Z, kf->z_size, 1, (float *) kf->data.Z);

    if (kf->u_size != 0)
    {
        /* Initializes the external control vector */
        kf->control_vector = (float *) malloc(kf->sizeof_float * u_size);
        memset(kf->control_vector, 0, kf->sizeof_float * u_size);

        /* Initializes the control vector */
        kf->data.U = (float *) malloc(kf->sizeof_float * u_size);
        memset(kf->data.U, 0, kf->sizeof_float * u_size);
        matrix_init(&kf->mat.U, kf->u_size, 1, (float *) kf->data.U);

        /* Initializes the control Matrix */
        kf->data.B = (float *) malloc(kf->sizeof_float * xhat_size * u_size);
        memset(kf->data.B, 0, kf->sizeof_float * xhat_size * u_size);
        matrix_init(&kf->mat.B, kf->xhat_size, kf->u_size, (float *) kf->data.B);
    }

    /* Initializes the state transition Matrix */
    kf->data.A = (float *) malloc(kf->sizeof_float * xhat_size * xhat_size);
    memset(kf->data.A, 0, kf->sizeof_float * xhat_size * xhat_size);
    matrix_init(&kf->mat.A, kf->xhat_size, kf->xhat_size, (float *) kf->data.A);

    kf->data.AT = (float *) malloc(kf->sizeof_float * xhat_size * xhat_size);
    memset(kf->data.AT, 0, kf->sizeof_float * xhat_size * xhat_size);
    matrix_init(&kf->mat.AT, kf->xhat_size, kf->xhat_size, (float *) kf->data.AT);

    /* Initializes the measurement Matrix */
    kf->data.H = (float *) malloc(kf->sizeof_float * z_size * xhat_size);
    memset(kf->data.H, 0, kf->sizeof_float * z_size * xhat_size);
    matrix_init(&kf->mat.H, kf->z_size, kf->xhat_size, (float *) kf->data.H);

    kf->data.HT = (float *) malloc(kf->sizeof_float * xhat_size * z_size);
    memset(kf->data.HT, 0, kf->sizeof_float * xhat_size * z_size);
    matrix_init(&kf->mat.HT, kf->xhat_size, kf->z_size, (float *) kf->data.HT);

    /* Initializes the posteriori covariance Matrix */
    kf->data.P = (float *) malloc(kf->sizeof_float * xhat_size * xhat_size);
    memset(kf->data.P, 0, kf->sizeof_float * xhat_size * xhat_size);
    matrix_init(&kf->mat.P, kf->xhat_size, kf->xhat_size, (float *) kf->data.P);

    /* Initializes the priori covariance Matrix */
    kf->data.pminus = (float *) malloc(kf->sizeof_float * xhat_size * xhat_size);
    memset(kf->data.pminus, 0, kf->sizeof_float * xhat_size * xhat_size);
    matrix_init(&kf->mat.pminus, kf->xhat_size, kf->xhat_size, (float *) kf->data.pminus);

    /* Initializes the process noise covariance Matrix */
    kf->data.Q = (float *) malloc(kf->sizeof_float * xhat_size * xhat_size);
    memset(kf->data.Q, 0, kf->sizeof_float * xhat_size * xhat_size);
    matrix_init(&kf->mat.Q, kf->xhat_size, kf->xhat_size, (float *) kf->data.Q);

    /* Initializes the measurement noise covariance Matrix */
    kf->data.R = (float *) malloc(kf->sizeof_float * z_size * z_size);
    memset(kf->data.R, 0, kf->sizeof_float * z_size * z_size);
    matrix_init(&kf->mat.R, kf->z_size, kf->z_size, (float *) kf->data.R);

    /* Initializes the kalman gain */
    kf->data.K = (float *) malloc(kf->sizeof_float * xhat_size * z_size);
    memset(kf->data.K, 0, kf->sizeof_float * xhat_size * z_size);
    matrix_init(&kf->mat.K, kf->xhat_size, kf->z_size, (float *) kf->data.K);

    /* Initializes the k_denominator (k_denominator = H pminus HT + R) */
    kf->data.k_denominator = (float *) malloc(kf->sizeof_float * kf->xhat_size * kf->xhat_size);
    memset(kf->data.k_denominator, 0, kf->sizeof_float * kf->xhat_size * kf->xhat_size);
    matrix_init(&kf->mat.k_denominator, kf->xhat_size, kf->xhat_size,
                (float *) kf->data.k_denominator);

    /* Initializes the calculate cache Matrix */
    kf->data.cache_matrix[0] = (float *) malloc(kf->sizeof_float * kf->xhat_size * kf->xhat_size);
    memset(kf->data.cache_matrix[0], 0, kf->sizeof_float * kf->xhat_size * kf->xhat_size);
    matrix_init(&kf->mat.cache_matrix[0], kf->xhat_size, kf->xhat_size,
                (float *) kf->data.cache_matrix[0]);

    kf->data.cache_matrix[1] = (float *) malloc(kf->sizeof_float * kf->xhat_size * kf->xhat_size);
    memset(kf->data.cache_matrix[1], 0, kf->sizeof_float * kf->xhat_size * kf->xhat_size);
    matrix_init(&kf->mat.cache_matrix[1], kf->xhat_size, kf->xhat_size,
                (float *) kf->data.cache_matrix[1]);

    /* Initializes the calculate cache vector */
    kf->data.cache_vector[0] = (float *) malloc(kf->sizeof_float * kf->xhat_size);
    memset(kf->data.cache_vector[0], 0, kf->sizeof_float * kf->xhat_size);
    matrix_init(&kf->mat.cache_vector[0], kf->xhat_size, 1, (float *) kf->data.cache_vector[0]);

    kf->data.cache_vector[1] = (float *) malloc(kf->sizeof_float * kf->xhat_size);
    memset(kf->data.cache_vector[1], 0, kf->sizeof_float * kf->xhat_size);
    matrix_init(&kf->mat.cache_vector[1], kf->xhat_size, 1, (float *) kf->data.cache_vector[1]);

    /* Initializes the filter output */
    kf->output = (float *) malloc(kf->sizeof_float * xhat_size);
    memset(kf->output, 0, kf->sizeof_float * xhat_size);
}

static void kalman_filter_measurement_update(KalmanFilterInfo *kf)
{
    /* update the measuerment vector from the external measuerment vector */
    memcpy(kf->data.Z, kf->measured_vector, kf->sizeof_float * kf->z_size);

    /* clear the external measuerment vector */
    memset(kf->measured_vector, 0, kf->sizeof_float * kf->z_size);

    if (kf->u_size > 0)
    {
        /* update the control vector from the external control vector */
        memcpy(kf->data.U, kf->control_vector, kf->sizeof_float * kf->u_size);
    }
}

static void kalman_filter_xhatminus_update(KalmanFilterInfo *kf)
{
    /* skip this step,replaced with user function */
    if (kf->skip_step1 == 1)
    {
        return;
    }

    if (kf->u_size > 0)
    {
        /* cache_vector[0] = A xhat(k-1) */
        kf->mat.cache_vector[0].num_rows = kf->xhat_size;
        kf->mat.cache_vector[0].num_cols = 1;
        kf->mat_status = matrix_mult(&kf->mat.A, &kf->mat.xhat, &kf->mat.cache_vector[0]);

        /* cache_vector[1] = B u(k-1) */
        kf->mat.cache_vector[0].num_rows = kf->xhat_size;
        kf->mat.cache_vector[0].num_cols = 1;
        kf->mat_status = matrix_mult(&kf->mat.B, &kf->mat.U, &kf->mat.cache_vector[1]);

        /* xhatminus = A xhat(k-1) + B u(k-1) */
        kf->mat_status =
            matrix_add(&kf->mat.cache_vector[0], &kf->mat.cache_vector[1], &kf->mat.xhatminus);
    }
    /* lack of control vector */
    else
    {
        /* xhatminus = A xhat(k-1) */
        kf->mat_status = matrix_mult(&kf->mat.A, &kf->mat.xhat, &kf->mat.xhatminus);
    }
}

static void kalman_filter_pminus_update(KalmanFilterInfo *kf)
{
    /* skip this step,replaced with user function */
    if (kf->skip_step2 == 1)
    {
        return;
    }

    /* AT */
    kf->mat_status = matrix_trans(&kf->mat.A, &kf->mat.AT);

    /* pminus = A P(k-1) */
    kf->mat_status = matrix_mult(&kf->mat.A, &kf->mat.P, &kf->mat.pminus);

    /* cache_matrix[0] = A P(k-1) AT */
    kf->mat.cache_matrix[0].num_rows = kf->mat.pminus.num_rows;
    kf->mat.cache_matrix[0].num_cols = kf->mat.AT.num_cols;
    kf->mat_status = matrix_mult(&kf->mat.pminus, &kf->mat.AT, &kf->mat.cache_matrix[0]);

    /* pminus = A P(k-1) AT + Q */
    kf->mat_status = matrix_add(&kf->mat.cache_matrix[0], &kf->mat.Q, &kf->mat.pminus);
}

static void kalman_filter_k_update(KalmanFilterInfo *kf)
{
    /* skip this step,replaced with user function */
    if (kf->skip_step3 == 1)
    {
        return;
    }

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

    /* k_denominator = H·pminus·HT + R */
    kf->mat.k_denominator.num_rows = kf->mat.R.num_rows;
    kf->mat.k_denominator.num_cols = kf->mat.R.num_cols;
    kf->mat_status = matrix_add(&kf->mat.cache_matrix[1], &kf->mat.R, &kf->mat.k_denominator);

    /* cache_matrix[1] = inverse(H·pminus·HT + R) */
    kf->mat_status = matrix_inverse(&kf->mat.k_denominator, &kf->mat.cache_matrix[1]);
    if (kf->mat_status != MATRIX_OK)
    {
        return;
    }

    /* cache_matrix[0] = pminus·HT */
    kf->mat.cache_matrix[0].num_rows = kf->mat.pminus.num_rows;
    kf->mat.cache_matrix[0].num_cols = kf->mat.HT.num_cols;
    kf->mat_status = matrix_mult(&kf->mat.pminus, &kf->mat.HT, &kf->mat.cache_matrix[0]);

    /* K = H·pminus / (H·pminus·HT + R) */
    kf->mat_status = matrix_mult(&kf->mat.cache_matrix[0], &kf->mat.cache_matrix[1], &kf->mat.K);
}

static void kalman_filter_xhat_update(KalmanFilterInfo *kf)
{
    /* skip this step,replaced with user function */
    if (kf->skip_step4 == 1)
    {
        return;
    }

    /* cache_vector[0] = H xhatminus */
    kf->mat.cache_vector[0].num_rows = kf->mat.H.num_rows;
    kf->mat.cache_vector[0].num_cols = 1;
    kf->mat_status = matrix_mult(&kf->mat.H, &kf->mat.xhatminus, &kf->mat.cache_vector[0]);

    /* cache_vector[1] = z(k) - H·xhatminus */
    kf->mat.cache_vector[1].num_rows = kf->mat.Z.num_rows;
    kf->mat.cache_vector[1].num_cols = 1;
    kf->mat_status = matrix_sub(&kf->mat.Z, &kf->mat.cache_vector[0], &kf->mat.cache_vector[1]);

    /* cache_vector[0] = K(k)·(z(k) - H·xhatminus) */
    kf->mat.cache_vector[0].num_rows = kf->mat.K.num_rows;
    kf->mat.cache_vector[0].num_cols = 1;
    kf->mat_status = matrix_mult(&kf->mat.K, &kf->mat.cache_vector[1], &kf->mat.cache_vector[0]);

    /* xhat = xhatminus + K(k)·(z(k) - H·xhatminus) */
    kf->mat_status = matrix_add(&kf->mat.xhatminus, &kf->mat.cache_vector[0], &kf->mat.xhat);
}

static void kalman_filter_p_update(KalmanFilterInfo *kf)
{
    /* skip this step,replaced with user function */
    if (kf->skip_step5 == 1)
    {
        return;
    }

    /* cache_vector[0] = K(k)·H */
    kf->mat.cache_matrix[0].num_rows = kf->mat.K.num_rows;
    kf->mat.cache_matrix[0].num_cols = kf->mat.H.num_cols;
    kf->mat_status = matrix_mult(&kf->mat.K, &kf->mat.H, &kf->mat.cache_matrix[0]);

    /* Joseph 形式适用于被缩放的增益：P = (I-KH)Pminus(I-KH)' + KRK'。
     * 只使用初始化时分配的两个缓存，避免运行时申请内存。 */
    const uint16_t n = kf->xhat_size;
    const uint16_t m = kf->z_size;
    for (uint16_t r = 0; r < n; r++)
    {
        for (uint16_t c = 0; c < n; c++)
        {
            kf->data.cache_matrix[0][r * n + c] =
                (r == c ? 1.0f : 0.0f) - kf->data.cache_matrix[0][r * n + c];
        }
    }

    /* cache_matrix[1] = (I-KH)Pminus */
    kf->mat.cache_matrix[1].num_rows = kf->mat.cache_matrix[0].num_rows;
    kf->mat.cache_matrix[1].num_cols = kf->mat.pminus.num_cols;
    kf->mat_status =
        matrix_mult(&kf->mat.cache_matrix[0], &kf->mat.pminus, &kf->mat.cache_matrix[1]);

    /* 方阵缓存原地转置，乘法输入/输出仍保持分离。 */
    for (uint16_t r = 0; r < n; r++)
    {
        for (uint16_t c = r + 1U; c < n; c++)
        {
            float tmp = kf->data.cache_matrix[0][r * n + c];
            kf->data.cache_matrix[0][r * n + c] = kf->data.cache_matrix[0][c * n + r];
            kf->data.cache_matrix[0][c * n + r] = tmp;
        }
    }
    kf->mat_status = matrix_mult(&kf->mat.cache_matrix[1], &kf->mat.cache_matrix[0], &kf->mat.P);

    kf->mat.cache_matrix[0].num_rows = n;
    kf->mat.cache_matrix[0].num_cols = m;
    kf->mat_status = matrix_mult(&kf->mat.K, &kf->mat.R, &kf->mat.cache_matrix[0]);
    for (uint16_t r = 0; r < n; r++)
    {
        for (uint16_t c = 0; c < n; c++)
        {
            float sum = 0.0f;
            for (uint16_t k = 0; k < m; k++)
            {
                sum += kf->data.cache_matrix[0][r * m + k] * kf->data.K[c * m + k];
            }
            kf->data.P[r * n + c] += sum;
        }
    }
    /* 消除运算次序导致的舍入不对称，不改变对角线。 */
    for (uint16_t r = 0; r < n; r++)
    {
        for (uint16_t c = r + 1U; c < n; c++)
        {
            float mean = 0.5f * kf->data.P[r * n + c] + 0.5f * kf->data.P[c * n + r];
            kf->data.P[r * n + c] = mean;
            kf->data.P[c * n + r] = mean;
        }
    }
}

float *kalman_filter_update(KalmanFilterInfo *kf)
{
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }
    /* Update the Measuerment Information */
    kalman_filter_measurement_update(kf);
    /* User Function 0 */
    if (kf->user_function0 != NULL)
    {
        kf->user_function0(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }

    /* Update the Priori EstiMate */
    kalman_filter_xhatminus_update(kf);
    /* User Function 1 */
    if (kf->user_function1 != NULL)
    {
        kf->user_function1(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }

    /* Update the Priori Covariance Matrix */
    kalman_filter_pminus_update(kf);
    /* User Function 2 */
    if (kf->user_function2 != NULL)
    {
        kf->user_function2(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }
    /* Update the kalman filter */
    kalman_filter_k_update(kf);
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }
    /* User Function 3 */
    if (kf->user_function3 != NULL)
    {
        kf->user_function3(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }

    /* Update the Posteriori EstiMate */
    kalman_filter_xhat_update(kf);
    /* User Function 4 */
    if (kf->user_function4 != NULL)
    {
        kf->user_function4(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }

    /* Update the Posteriori Covariance Matrix */
    kalman_filter_p_update(kf);
    /* User Function 5 */
    if (kf->user_function5 != NULL)
    {
        kf->user_function5(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }

    /* User Function 6 */
    if (kf->user_function6 != NULL)
    {
        kf->user_function6(kf);
    }
    if (kf->mat_status != MATRIX_OK)
    {
        return NULL;
    }

    /* Update the kalman filter output */
    memcpy(kf->output, kf->data.xhat, kf->sizeof_float * kf->xhat_size);

    return kf->output;
}

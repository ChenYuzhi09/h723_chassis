#include "rls.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 单输出线性模型 Y = X^T W。参数个数为 x_size，协方差为 x_size 方阵。 */
void rls_deinit(RecursiveLeastSquaresInfo *rls)
{
    if (rls == NULL)
    {
        return;
    }
    float *buffers[] = { rls->data.W,
                         rls->data.X,
                         rls->data.XT,
                         rls->data.lamda,
                         rls->data.P,
                         rls->data.Y,
                         rls->data.U,
                         rls->data.E,
                         rls->data.k_numerator,
                         rls->data.k_denominator,
                         rls->data.K,
                         rls->data.cache_matrix[0],
                         rls->data.cache_matrix[1],
                         rls->data.output };
    for (uint32_t i = 0; i < sizeof(buffers) / sizeof(buffers[0]); i++)
    {
        free(buffers[i]);
    }
    memset(rls, 0, sizeof(*rls));
}

void rls_init(RecursiveLeastSquaresInfo *rls, uint8_t x_size, uint8_t p_size, uint8_t y_size)
{
    if (rls == NULL)
    {
        return;
    }
    memset(rls, 0, sizeof(*rls));
    rls->mat_status = MATRIX_SIZE_ERROR;
    if (x_size == 0U || p_size != x_size || y_size != 1U)
    {
        return;
    }
    rls->sizeof_float  = sizeof(float);
    rls->x_size        = x_size;
    rls->p_size        = p_size;
    rls->y_size        = y_size;
    rls->lamda         = 1.0f;
    uint32_t n         = x_size;
    float  **buffers[] = { &rls->data.W,
                           &rls->data.X,
                           &rls->data.XT,
                           &rls->data.lamda,
                           &rls->data.P,
                           &rls->data.Y,
                           &rls->data.U,
                           &rls->data.E,
                           &rls->data.k_numerator,
                           &rls->data.k_denominator,
                           &rls->data.K,
                           &rls->data.cache_matrix[0],
                           &rls->data.cache_matrix[1],
                           &rls->data.output };
    uint32_t sizes[]   = { n, n, n, 1, n * n, 1, 1, 1, n, 1, n, n * n, n * n, n };
    for (uint32_t i = 0; i < sizeof(buffers) / sizeof(buffers[0]); i++)
    {
        *buffers[i] = calloc(sizes[i], sizeof(float));
        if (*buffers[i] == NULL)
        {
            rls_deinit(rls);
            rls->mat_status = MATRIX_SIZE_ERROR;
            return;
        }
    }
    rls->data.lamda[0] = rls->lamda;
    for (uint32_t i = 0; i < n; i++)
    {
        rls->data.P[i * n + i] = 1000.0f;
    }
    matrix_init(&rls->mat.W, n, 1, rls->data.W);
    matrix_init(&rls->mat.X, n, 1, rls->data.X);
    matrix_init(&rls->mat.XT, 1, n, rls->data.XT);
    matrix_init(&rls->mat.lamda, 1, 1, rls->data.lamda);
    matrix_init(&rls->mat.P, n, n, rls->data.P);
    matrix_init(&rls->mat.Y, 1, 1, rls->data.Y);
    matrix_init(&rls->mat.U, 1, 1, rls->data.U);
    matrix_init(&rls->mat.E, 1, 1, rls->data.E);
    matrix_init(&rls->mat.k_numerator, n, 1, rls->data.k_numerator);
    matrix_init(&rls->mat.k_denominator, 1, 1, rls->data.k_denominator);
    matrix_init(&rls->mat.K, n, 1, rls->data.K);
    matrix_init(&rls->mat.cache_matrix[0], n, n, rls->data.cache_matrix[0]);
    matrix_init(&rls->mat.cache_matrix[1], n, n, rls->data.cache_matrix[1]);
    matrix_init(&rls->mat.output, n, 1, rls->data.output);
    rls->mat_status = MATRIX_OK;
}

void rls_update(RecursiveLeastSquaresInfo *rls)
{
    if (rls == NULL)
    {
        return;
    }
    uint32_t n = rls->x_size;
    if (n == 0U || rls->p_size != n || rls->y_size != 1U || rls->data.P == NULL)
    {
        rls->mat_status = MATRIX_SIZE_ERROR;
        return;
    }
    float lambda    = rls->lamda;
    rls->mat_status = MATRIX_SINGULAR;
    if (!isfinite(lambda) || lambda <= 0.0f || lambda > 1.0f || !isfinite(rls->data.Y[0]))
    {
        return;
    }
    rls->data.lamda[0] = lambda;
    float prediction   = 0.0f;
    for (uint32_t i = 0; i < n; i++)
    {
        if (!isfinite(rls->data.X[i]))
        {
            return;
        }
        prediction += rls->data.X[i] * rls->data.W[i];
        rls->data.XT[i] = rls->data.X[i];
    }
    float denominator = lambda;
    for (uint32_t i = 0; i < n; i++)
    {
        float px = 0.0f, xp = 0.0f;
        for (uint32_t j = 0; j < n; j++)
        {
            px += rls->data.P[i * n + j] * rls->data.X[j];
            xp += rls->data.X[j] * rls->data.P[j * n + i];
        }
        rls->data.k_numerator[i]     = px;
        rls->data.cache_matrix[0][i] = xp;
        denominator += rls->data.X[i] * px;
    }
    if (!isfinite(denominator) || denominator <= 0.0f || !isfinite(prediction))
    {
        return;
    }
    rls->data.k_denominator[0] = denominator;
    rls->data.U[0]             = prediction;
    float error                = rls->data.Y[0] - prediction;
    rls->data.E[0]             = error;
    for (uint32_t i = 0; i < n; i++)
    {
        rls->data.K[i]      = rls->data.k_numerator[i] / denominator;
        rls->data.output[i] = rls->data.W[i] + rls->data.K[i] * error;
        if (!isfinite(rls->data.output[i]))
        {
            return;
        }
        for (uint32_t j = 0; j < n; j++)
        {
            float value =
                (rls->data.P[i * n + j] - rls->data.K[i] * rls->data.cache_matrix[0][j]) / lambda;
            if (!isfinite(value))
            {
                return;
            }
            rls->data.cache_matrix[1][i * n + j] = value;
        }
    }
    memcpy(rls->data.W, rls->data.output, n * sizeof(float));
    memcpy(rls->data.P, rls->data.cache_matrix[1], n * n * sizeof(float));
    rls->mat_status = MATRIX_OK;
}

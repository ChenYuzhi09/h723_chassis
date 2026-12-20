/**
  ******************************************************************************
  * @file           : matrix.c
  * @brief          : 小矩阵运算，见 matrix.h
  ******************************************************************************
  */
#include "matrix.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

static bool matrix_finite(float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    return (bits & UINT32_C(0x7f800000)) != UINT32_C(0x7f800000);
}

void matrix_init(Matrix *m, uint16_t rows, uint16_t cols, float *data)
{
    m->num_rows = rows;
    m->num_cols = cols;
    m->pData    = data;
}

MatrixStatus matrix_add(const Matrix *a, const Matrix *b, Matrix *dst)
{
    const uint32_t n = (uint32_t) a->num_rows * a->num_cols;
    for (uint32_t i = 0; i < n; i++)
    {
        dst->pData[i] = a->pData[i] + b->pData[i];
    }
    return MATRIX_OK;
}

MatrixStatus matrix_sub(const Matrix *a, const Matrix *b, Matrix *dst)
{
    const uint32_t n = (uint32_t) a->num_rows * a->num_cols;
    for (uint32_t i = 0; i < n; i++)
    {
        dst->pData[i] = a->pData[i] - b->pData[i];
    }
    return MATRIX_OK;
}

MatrixStatus matrix_mult(const Matrix *a, const Matrix *b, Matrix *dst)
{
    const uint16_t rows = a->num_rows, cols = b->num_cols, inner = a->num_cols;
    for (uint16_t r = 0; r < rows; r++)
    {
        for (uint16_t c = 0; c < cols; c++)
        {
            float sum = 0.0f;
            for (uint16_t k = 0; k < inner; k++)
            {
                sum += a->pData[r * inner + k] * b->pData[k * cols + c];
            }
            dst->pData[r * cols + c] = sum;
        }
    }
    return MATRIX_OK;
}

MatrixStatus matrix_trans(const Matrix *src, Matrix *dst)
{
    const uint16_t rows = src->num_rows, cols = src->num_cols;
    for (uint16_t r = 0; r < rows; r++)
    {
        for (uint16_t c = 0; c < cols; c++)
        {
            dst->pData[c * rows + r] = src->pData[r * cols + c];
        }
    }
    return MATRIX_OK;
}

MatrixStatus matrix_inverse(Matrix *src, Matrix *dst)
{
    const uint16_t n = src->num_rows;
    if (n == 0U || src->num_cols != n)
    {
        return MATRIX_SIZE_ERROR;
    }

    float *a   = src->pData;
    float *inv = dst->pData;
    for (uint32_t i = 0; i < (uint32_t) n * n; i++)
    {
        if (!matrix_finite(a[i]))
        {
            return MATRIX_INVALID_DATA;
        }
    }

    /* dst 先置单位阵，对 src 做的每一步行变换同样作用到 dst，src 变成单位阵时 dst 就是逆 */
    for (uint32_t i = 0; i < (uint32_t) n * n; i++)
    {
        inv[i] = 0.0f;
    }
    for (uint16_t i = 0; i < n; i++)
    {
        inv[i * n + i] = 1.0f;
    }

    for (uint16_t col = 0; col < n; col++)
    {
        /* 列主元：取这一列绝对值最大的行，减小舍入误差 */
        uint16_t pivot = col;
        for (uint16_t r = col + 1; r < n; r++)
        {
            if (fabsf(a[r * n + col]) > fabsf(a[pivot * n + col]))
            {
                pivot = r;
            }
        }
        if (a[pivot * n + col] == 0.0f)
        {
            return MATRIX_SINGULAR;
        }

        if (pivot != col)
        {
            for (uint16_t c = 0; c < n; c++)
            {
                float t            = a[col * n + c];
                a[col * n + c]     = a[pivot * n + c];
                a[pivot * n + c]   = t;
                t                  = inv[col * n + c];
                inv[col * n + c]   = inv[pivot * n + c];
                inv[pivot * n + c] = t;
            }
        }

        const float scale = 1.0f / a[col * n + col];
        if (!matrix_finite(scale))
        {
            return MATRIX_INVALID_DATA;
        }
        for (uint16_t c = 0; c < n; c++)
        {
            a[col * n + c] *= scale;
            inv[col * n + c] *= scale;
        }

        for (uint16_t r = 0; r < n; r++)
        {
            if (r == col)
            {
                continue;
            }
            const float f = a[r * n + col];
            if (f == 0.0f)
            {
                continue;
            }
            for (uint16_t c = 0; c < n; c++)
            {
                a[r * n + c] -= f * a[col * n + c];
                inv[r * n + c] -= f * inv[col * n + c];
            }
        }
    }
    for (uint32_t i = 0; i < (uint32_t) n * n; i++)
    {
        if (!matrix_finite(a[i]) || !matrix_finite(inv[i]))
        {
            return MATRIX_INVALID_DATA;
        }
    }
    return MATRIX_OK;
}

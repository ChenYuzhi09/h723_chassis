/**
  ******************************************************************************
  * @file           : matrix.h
  * @brief          : 小矩阵运算（行优先 float），代替 CMSIS-DSP 的 arm_mat_*_f32
  ******************************************************************************
  * @attention      : 只实现卡尔曼滤波和 rls 用到的几个函数，面向十几维以内的矩阵。
  *                   结构体字段名和 arm_matrix_instance_f32 相同，旧代码不用改字段访问。
  *                   CubeMX 的 DSP 包只给头文件不给库，自己写一份 AC6 和 GCC 都编同一份源码。
  *                   加减乘转置不检查尺寸：结果的行列取 a（乘法取 a 的行、b 的列），
  *                   不看 dst 记的行列。旧的卡尔曼代码依赖这一点（例如 H·x 写进 n×1 的缓存向量）。
  ******************************************************************************
  */
#ifndef MATRIX_H
#define MATRIX_H

#include <stdint.h>

#ifdef __cplusplus
extern "C"
{
#endif

typedef enum
{
    MATRIX_OK = 0,
    MATRIX_SINGULAR,   /*!< 求逆时矩阵奇异 */
    MATRIX_SIZE_ERROR, /*!< 维度不合法；求逆检查方阵，其他运算由调用方保证尺寸 */
    MATRIX_INVALID_DATA, /*!< 求逆输入或中间结果不是可表示的有限值 */
} MatrixStatus;

typedef struct
{
    uint16_t num_rows;
    uint16_t num_cols;
    float   *pData; /*!< num_rows * num_cols 个元素，行优先 */
} Matrix;

void matrix_init(Matrix *m, uint16_t rows, uint16_t cols, float *data);

/* 按 a 的行列逐元素计算，dst 可以和 a 或 b 是同一个矩阵 */
MatrixStatus matrix_add(const Matrix *a, const Matrix *b, Matrix *dst);
MatrixStatus matrix_sub(const Matrix *a, const Matrix *b, Matrix *dst);

/* 乘法：a 的行 × b 的列，内维取 a 的列；转置按 src 的行列。dst 不能和输入是同一个矩阵 */
MatrixStatus matrix_mult(const Matrix *a, const Matrix *b, Matrix *dst);
MatrixStatus matrix_trans(const Matrix *src, Matrix *dst);

/* 高斯-约当消元（列主元）。src 会被破坏，要保留时先复制。
 * 检查方阵、奇异主元及非有限结果；失败时不得使用 dst。 */
MatrixStatus matrix_inverse(Matrix *src, Matrix *dst);

#ifdef __cplusplus
}
#endif

#endif

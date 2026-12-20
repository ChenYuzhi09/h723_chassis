#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include "stdint.h"
#include "matrix.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef structure that contains the information  for the Chi Square Test.
 */
typedef struct
{
    bool    test_flag;                  /*!< Enable/Disable Flag */
    Matrix  chi_square_matrix;          /*!< chi square test matrix */
    float   chi_square_data[1];         /*!< chi square test matrix data */
    float   chi_square_test_thresholds; /*!< chi square test matrix Thresholds */
    uint8_t chi_square_cnt;             /*!< chi square test count */
    bool    result;                     /*!< chi square test result */
} ChiSquareTest;

typedef struct KfInfo
{
    uint16_t sizeof_float, sizeof_double; /*!< size of float/double */

    uint8_t xhat_size; /*!< state vector dimension */
    uint8_t u_size;    /*!< control vector dimension */
    uint8_t z_size;    /*!< measurement vector dimension */

    float  dt;              /*!< update cycle */
    float *measured_vector; /*!< external measure vector pointer */
    float *control_vector;  /*!< external control vector pointer */

    ChiSquareTest chi_square_test; /*!< Chi Square Test */

    /**
   * @brief Instance structure for the floating-point matrix structure.
   */
    struct
    {
        Matrix xhat;            /*!< posteriori estimate Matrix */
        Matrix xhatminus;       /*!< priori estimate Matrix */
        Matrix U;               /*!< control vector */
        Matrix Z;               /*!< measurement vector */
        Matrix B;               /*!< control Matrix */
        Matrix A, AT;           /*!< state transition Matrix */
        Matrix H, HT;           /*!< measurement Matrix */
        Matrix P;               /*!< posteriori covariance Matrix */
        Matrix pminus;          /*!< priori covariance Matrix */
        Matrix Q;               /*!< process noise covariance Matrix */
        Matrix R;               /*!< measurement noise covariance Matrix */
        Matrix K;               /*!< kalman gain Matrix */
        Matrix k_denominator;   /*!< k_denominator Matrix (k_denominator = H pminus HT + R) */
        Matrix cache_matrix[2]; /*!< calculate cache Matrix */
        Matrix cache_vector[2]; /*!< calculate cache vector */
    } mat;

    MatrixStatus mat_status; /*!< Error status. */

    /**
   * @brief Instance structure for the floating-point matrix data pointer.
   */
    struct
    {
        float *xhat, *xhatminus; /*!< posteriori/priori estimate matrix memory pointer */
        float *U;                /*!< control vector memory pointer */
        float *Z;                /*!< measurement vector memory pointer */
        float *B;                /*!< control matrix memory pointer */
        float *A, *AT;           /*!< state transition matrix memory pointer */
        float *H, *HT;           /*!< measurement matrix memory pointer */
        float *P;                /*!< posteriori covariance matrix memory pointer */
        float *pminus;           /*!< priori covariance matrix memory pointer */
        float *Q;                /*!< process noise covariance matrix memory pointer */
        float *R;                /*!< measurement noise covariance matrix memory pointer */
        float *K;                /*!< kalman gain matrix memory pointer */
        float *k_denominator;    /*!< k_denominator matrix memory pointer */
        float *cache_matrix[2];  /*!< calculate cache matrix memory pointer */
        float *cache_vector[2];  /*!< calculate cache vector memory pointer */
    } data;

    uint8_t skip_step1 : 1; /*!< flag to skip the first step of kalman filter updating */
    uint8_t skip_step2 : 1; /*!< flag to skip the second step of kalman filter updating */
    uint8_t skip_step3 : 1; /*!< flag to skip the third step of kalman filter updating */
    uint8_t skip_step4 : 1; /*!< flag to skip the fourth step of kalman filter updating */
    uint8_t skip_step5 : 1; /*!< flag to skip the fifth step of kalman filter updating */
    uint8_t reserve : 3;

    /**
   * @brief user functions that can replace any step of kalman filter updating.
   */
    void (*user_function0)(struct KfInfo *kf);
    void (*user_function1)(struct KfInfo *kf);
    void (*user_function2)(struct KfInfo *kf);
    void (*user_function3)(struct KfInfo *kf);
    void (*user_function4)(struct KfInfo *kf);
    void (*user_function5)(struct KfInfo *kf);
    void (*user_function6)(struct KfInfo *kf);

    float *output; /*!< kalman filter output */

} KalmanFilterInfo;

/* Exported functions prototypes ---------------------------------------------*/
/**
  * @brief Initializes the kalman filter according to the specified parameters in the KalmanFilterInfo.
  */
extern void kalman_filter_init(KalmanFilterInfo *kf, uint8_t xhat_size, uint8_t u_size,
                               uint8_t z_size);
/**
  * @brief Update the Kalman Filter according to the specified parameters in the KalmanFilterInfo.
  * @return 正常返回 output；矩阵计算失败返回 NULL，保留 mat_status，重新初始化后恢复。
  */
extern float *kalman_filter_update(KalmanFilterInfo *kf);

#ifdef __cplusplus
}
#endif

#endif //KALMAN_FILTER_H

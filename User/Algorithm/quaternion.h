#ifndef QUATERNION_H
#define QUATERNION_H

#include "stdint.h"
#include "stdbool.h"
#include "kalman_filter.h"

#ifdef __cplusplus
extern "C"
{
#endif

typedef struct
{
    bool init;
    bool fault; /*!< 输入或解算无效，锁存至重新初始化；不要继续使用上一份角度 */

    float quat[4];
    float deviate[3];

    float Q1, Q2, R;

    float *quaternion_ekf_a_data;    /*!< pointer to the data of state transition matrix */
    float *quaternion_ekf_p_data;    /*!< pointer to the data of posteriori covariance matrix */
    KalmanFilterInfo quaternion_ekf; /*!< Extended Kalman Filter */

    float accel[3];        /*!< the data of accel measure */
    float gyro[3];         /*!< the data of gyro measure */
    float accel_inv_norm;  /*!< the inverse of accel norm */
    float gyro_inv_norm;   /*!< the inverse of gyro norm */
    float half_gyro_dt[3]; /*!< half gyro dt */
    float euler_angle[3];  /*!< Euler angles in radians: */

} QuaternionInfo;

extern QuaternionInfo quaternion_info;

extern void quaternion_ekf_init(QuaternionInfo *quat, float process_noise1, float process_noise2,
                                float measure_noise, float *quaternion_ekf_a_data,
                                float *quaternion_ekf_p_data);

extern void quaternion_ekf_update(QuaternionInfo *quat, float gyro[3], float accel[3], float dt);

#ifdef __cplusplus
}
#endif

#endif

#ifndef IMU_CALIBRATION_STORE_H
#define IMU_CALIBRATION_STORE_H

/* IMU 业务保存层：调用通用 bsp_flash，管理本板零偏的校验及双槽恢复。
 * 一个有效保存值只是可用的参数记录，是否满足车辆漂移精度还需实测。 */

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

/* INS 单一所有者；启动读取最新有效记录，失败不修改 offset（传感器 XYZ，rad/s）。 */
bool imu_calibration_store_load(float offset[3]);

/* 仅人工停机热态标定完成后调用；阻塞保存并回读验证，失败保留旧槽。 */
bool imu_calibration_store_save(const float offset[3], float temperature_c);

#ifdef __cplusplus
}
#endif

#endif

#ifndef DEVICE_BMI088_H
#define DEVICE_BMI088_H

#include "bmi088_reg.h"
#include "stdint.h"
#include "stdbool.h"

#ifdef __cplusplus
extern "C"
{
#endif

#define BMI088_TEMP_FACTOR 0.125f
#define BMI088_TEMP_OFFSET 23.0f

#define BMI088_WRITE_ACCEL_REG_NUM 6
#define BMI088_WRITE_GYRO_REG_NUM  6

/* 驱动配置与持久记录的兼容性标识共用此定义。 */
#define IMU_GYRO_BANDWIDTH_CONFIG BMI088_GYRO_1000_116_HZ

#define BMI088_GYRO_DATA_READY_BIT       0
#define BMI088_ACCEL_DATA_READY_BIT      1
#define BMI088_ACCEL_TEMP_DATA_READY_BIT 2

#define BMI088_LONG_DELAY_TIME      80
#define BMI088_COM_WAIT_SENSOR_TIME 150

#define BMI088_ACCEL_IIC_ADDRESSE (0x18 << 1)
#define BMI088_GYRO_IIC_ADDRESSE  (0x68 << 1)

#define BMI088_ACCEL_3G_SEN  0.0008974358974f
#define BMI088_ACCEL_6G_SEN  0.00179443359375f
#define BMI088_ACCEL_12G_SEN 0.0035888671875f
#define BMI088_ACCEL_24G_SEN 0.007177734375f

#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f
#define BMI088_GYRO_1000_SEN 0.00053263221801584764920766930190693f
#define BMI088_GYRO_500_SEN  0.00026631610900792382460383465095346f
#define BMI088_GYRO_250_SEN  0.00013315805450396191230191732547673f
#define BMI088_GYRO_125_SEN  0.000066579027251980956150958662738366f

typedef enum
{
    BMI088_NO_ERROR                     = 0x00,
    BMI088_ACCEL_PWR_CTRL_ERROR         = 0x01,
    BMI088_ACCEL_PWR_CONF_ERROR         = 0x02,
    BMI088_ACCEL_CONF_ERROR             = 0x03,
    BMI088_ACCEL_SELF_TEST_ERROR        = 0x04,
    BMI088_ACCEL_RANGE_ERROR            = 0x05,
    BMI088_INT1_IO_CTRL_ERROR           = 0x06,
    BMI088_INT_MAP_DATA_ERROR           = 0x07,
    BMI088_GYRO_RANGE_ERROR             = 0x08,
    BMI088_GYRO_BANDWIDTH_ERROR         = 0x09,
    BMI088_GYRO_LPM1_ERROR              = 0x0A,
    BMI088_GYRO_CTRL_ERROR              = 0x0B,
    BMI088_GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,
    BMI088_GYRO_INT3_INT4_IO_MAP_ERROR  = 0x0D,
    BMI088_CALIBRATION_FAILED           = 0x20, /*!< 与寄存器错误的组合值区分 */

    BMI088_SELF_TEST_ACCEL_ERROR = 0x80,
    BMI088_SELF_TEST_GYRO_ERROR  = 0x40,
    BMI088_NO_SENSOR             = 0xFF,
} Bmi088Status;

/* BMI088 寄存器中的有符号原始计数，尚未换算单位。 */
typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;

    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;

    int16_t temperature;

} MpuInfo;

/**
 * @brief bmi088_init() 最多重试的次数
 */
#define BMI088_INIT_RETRY 10U

typedef struct
{
    bool data_valid; /*!< 只有本次完整采样成功才为 true */
    bool offsets_init; /*!< 已应用陀螺仪零偏。 */

    float accel[3];  /*!< X、Y、Z 轴加速度，m/s²，含重力分量。 */
    float gyro[3];   /*!< X、Y、Z 轴角速度，rad/s，零偏生效后为校正值。 */
    float temperature; /*!< 传感器温度，°C。 */

    MpuInfo mpu_info;

    float offsets_gyro_x; /*!< X 轴零偏，rad/s。 */
    float offsets_gyro_y; /*!< Y 轴零偏，rad/s。 */
    float offsets_gyro_z; /*!< Z 轴零偏，rad/s。 */


    Bmi088Status init_status; /*!< bmi088_init() 的结果，非 BMI088_NO_ERROR 时数据不可信 */
} Bmi088Info;

extern Bmi088Info bmi088_info;

extern void bmi088_init(void);

/* 在设备初始化成功后应用三轴零偏，单位 rad/s；检查失败时不修改任何值。
 * 仅由初始化或 INS 标定任务调用，不与采样并发。复制参数，不保留指针。 */
extern bool bmi088_set_gyro_offset(Bmi088Info *info, const float offset[3]);

/* 采样失败锁存故障并返回 false，需重新初始化后恢复。
 * offsets_init=false 时 gyro 为未扣零偏的读数；姿态可用性看 ins_info.valid。 */
extern bool bmi088_info_update(Bmi088Info *bmi088_info);

#ifdef __cplusplus
}
#endif

#endif

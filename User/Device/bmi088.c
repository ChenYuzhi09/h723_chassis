#include "bmi088.h"
#include "config.h"
#include "bsp_gpio.h"
#include "bsp_spi.h"
#include "bsp_tick.h"
#include <math.h>
#include <string.h>

/* 模块职责：完成 BMI088 硬件检查、寄存器配置、测量换算和传感器轴零偏扣除。
 * 驱动不决定何时标定或保存；INS 层负责温控、请求流程和姿态有效状态。 */

static void bmi088_write_single_reg(uint8_t, uint8_t);

static void bmi088_read_single_reg(uint8_t, uint8_t *);

static void bmi088_read_multi_reg(uint8_t, uint8_t *, uint8_t);

#define BMI088_ACCEL_WRITE_SINGLE_REG(reg, data)                                                   \
    {                                                                                              \
        BMI088_ACCEL_NS_L();                                                                       \
        bmi088_write_single_reg((reg), (data));                                                    \
        BMI088_ACCEL_NS_H();                                                                       \
    }

#define BMI088_ACCEL_READ_SINGLE_REG(reg, data)                                                    \
    {                                                                                              \
        BMI088_ACCEL_NS_L();                                                                       \
        bmi088_read_write_byte((reg) | 0x80);                                                      \
        bmi088_read_write_byte(0x55);                                                              \
        (data) = bmi088_read_write_byte(0x55);                                                     \
        BMI088_ACCEL_NS_H();                                                                       \
    }

#define BMI088_ACCEL_READ_MULTI_REG(reg, data, len)                                                \
    {                                                                                              \
        BMI088_ACCEL_NS_L();                                                                       \
        bmi088_read_write_byte((reg) | 0x80);                                                      \
        bmi088_read_multi_reg(reg, data, len);                                                     \
        BMI088_ACCEL_NS_H();                                                                       \
    }

#define BMI088_GYRO_WRITE_SINGLE_REG(reg, data)                                                    \
    {                                                                                              \
        BMI088_GYRO_NS_L();                                                                        \
        bmi088_write_single_reg((reg), (data));                                                    \
        BMI088_GYRO_NS_H();                                                                        \
    }

#define BMI088_GYRO_READ_SINGLE_REG(reg, data)                                                     \
    {                                                                                              \
        BMI088_GYRO_NS_L();                                                                        \
        bmi088_read_single_reg((reg), &(data));                                                    \
        BMI088_GYRO_NS_H();                                                                        \
    }

#define BMI088_GYRO_READ_MULTI_REG(reg, data, len)                                                 \
    {                                                                                              \
        BMI088_GYRO_NS_L();                                                                        \
        bmi088_read_multi_reg((reg), (data), (len));                                               \
        BMI088_GYRO_NS_H();                                                                        \
    }

static float bmi088_accel_sen = BMI088_ACCEL_6G_SEN;

static float bmi088_gyro_sen = BMI088_GYRO_2000_SEN;

Bmi088Info bmi088_info;

static uint8_t accel_register_configuration_data_error_status[BMI088_WRITE_ACCEL_REG_NUM][3] = {
    /* Turn on accelerometer */
    { BMI088_ACCEL_PWR_CTRL, BMI088_ACCEL_ENABLE_ACCEL_ON, BMI088_ACCEL_PWR_CTRL_ERROR },

    /* Pause mode */
    { BMI088_ACCEL_PWR_CONF, BMI088_ACCEL_PWR_ACTIVE_MODE, BMI088_ACCEL_PWR_CONF_ERROR },

    /* ACCELeleration Configuration */
    { BMI088_ACCEL_CONF, (BMI088_ACCEL_NORMAL | BMI088_ACCEL_1600_HZ | BMI088_ACCEL_CONF_MUST_SET),
      BMI088_ACCEL_CONF_ERROR },

    /* ACCELelerometer setting range */
    { BMI088_ACCEL_RANGE, BMI088_ACCEL_RANGE_6G, BMI088_ACCEL_RANGE_ERROR },

    /* INT1 Configuration input and output pin */
    { BMI088_INT1_IO_CTRL,
      (BMI088_ACCEL_INT1_IO_ENABLE | BMI088_ACCEL_INT1_GPIO_PP | BMI088_ACCEL_INT1_GPIO_LOW),
      BMI088_INT1_IO_CTRL_ERROR },

    /* interrupt map pin */
    { BMI088_INT_MAP_DATA, BMI088_ACCEL_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR }
};

static uint8_t gyro_register_configuration_data_error_status[BMI088_WRITE_GYRO_REG_NUM][3] = {
    /* Angular rate and resolution */
    { BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088_GYRO_RANGE_ERROR },

    /* 1000 Hz output rate / 116 Hz low-pass bandwidth; matches the 1 kHz INS task. */
    { BMI088_GYRO_BANDWIDTH, (IMU_GYRO_BANDWIDTH_CONFIG | BMI088_GYRO_BANDWIDTH_MUST_SET),
      BMI088_GYRO_BANDWIDTH_ERROR },

    /* Power Mode Selection Register */
    { BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088_GYRO_LPM1_ERROR },

    /* Data Interrupt Trigger Register */
    { BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088_GYRO_CTRL_ERROR },

    /* Interrupt Pin Trigger Register */
    { BMI088_GYRO_INT3_INT4_IO_CONF, (BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW),
      BMI088_GYRO_INT3_INT4_IO_CONF_ERROR },

    /* interrupt map register */
    { BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088_GYRO_INT3_INT4_IO_MAP_ERROR }
};

static Bmi088Status bmi088_accel_init(void)
{
    uint8_t res = 0;

    /* check the communication ------------------------------------------------*/
    /* read the accelerator ID address */
    BMI088_ACCEL_READ_SINGLE_REG(BMI088_ACCEL_CHIP_ID, res);
    /* waiting 150us */
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    /* read again */
    BMI088_ACCEL_READ_SINGLE_REG(BMI088_ACCEL_CHIP_ID, res);
    /* waiting 150us */
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    /* ACCELelerator software Reset ------------------------------------------------*/
    /* write 0xB6 to the register ACCEL_SOFTResET that addRess is 0x7E to reset software */
    BMI088_ACCEL_WRITE_SINGLE_REG(BMI088_ACCEL_SOFTRESET, BMI088_ACCEL_SOFTRESET_VALUE);
    /* software reset waiting time, there is 80ms */
    delay_ms(BMI088_LONG_DELAY_TIME);

    /* check the communication again ------------------------------------------------*/
    BMI088_ACCEL_READ_SINGLE_REG(BMI088_ACCEL_CHIP_ID, res);
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_ACCEL_READ_SINGLE_REG(BMI088_ACCEL_CHIP_ID, res);
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    /* if the value of the 0x00 register is not 0x1E,reset failed */
    if (res != BMI088_ACCEL_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    /* config the accelerator sensor */
    for (uint8_t write_reg_num = 0; write_reg_num < BMI088_WRITE_ACCEL_REG_NUM; write_reg_num++)
    {
        BMI088_ACCEL_WRITE_SINGLE_REG(
            accel_register_configuration_data_error_status[write_reg_num][0],
            accel_register_configuration_data_error_status[write_reg_num][1]);
        /* waiting 150us */
        delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        /* read the configuration */
        BMI088_ACCEL_READ_SINGLE_REG(
            accel_register_configuration_data_error_status[write_reg_num][0], res);
        /* waiting 150us */
        delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        /* check the configuration and return the specified error */
        if (res != accel_register_configuration_data_error_status[write_reg_num][1])
        {
            return (Bmi088Status) accel_register_configuration_data_error_status[write_reg_num][2];
        }
    }

    /* no error */
    return BMI088_NO_ERROR;
}

static Bmi088Status bmi088_gyro_init(void)
{
    uint8_t res = 0;

    /* check the communication ------------------------------------------------*/
    /* read the gyro ID address */
    BMI088_GYRO_READ_SINGLE_REG(BMI088_GYRO_CHIP_ID, res);
    /* waiting 150us */
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    /* read again */
    BMI088_GYRO_READ_SINGLE_REG(BMI088_GYRO_CHIP_ID, res);
    /* waiting 150us */
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    /* gyro software reset ------------------------------------------------*/
    /* write 0xB6 to the register GYRO_SOFTRESET that address is 0x14 to reset software */
    BMI088_GYRO_WRITE_SINGLE_REG(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    /* software reset waiting time, there is 80ms */
    delay_ms(BMI088_LONG_DELAY_TIME);

    /* check the communication again ------------------------------------------------*/
    BMI088_GYRO_READ_SINGLE_REG(BMI088_GYRO_CHIP_ID, res);
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_GYRO_READ_SINGLE_REG(BMI088_GYRO_CHIP_ID, res);
    delay_us(BMI088_COM_WAIT_SENSOR_TIME);

    /* if the value of the 0x00 register is not 0x0F,reset failed */
    if (res != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }

    /* config the gyro sensor */
    for (uint8_t write_reg_num = 0; write_reg_num < BMI088_WRITE_GYRO_REG_NUM; write_reg_num++)
    {
        BMI088_GYRO_WRITE_SINGLE_REG(
            gyro_register_configuration_data_error_status[write_reg_num][0],
            gyro_register_configuration_data_error_status[write_reg_num][1]);
        /* waiting 150us */
        delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        /* read the configuration */
        BMI088_GYRO_READ_SINGLE_REG(gyro_register_configuration_data_error_status[write_reg_num][0],
                                    res);
        /* waiting 150us */
        delay_us(BMI088_COM_WAIT_SENSOR_TIME);

        /* check the configuration and return the specified error */
        if (res != gyro_register_configuration_data_error_status[write_reg_num][1])
        {
            return (Bmi088Status) gyro_register_configuration_data_error_status[write_reg_num][2];
        }
    }

    /* no error */
    return BMI088_NO_ERROR;
}

bool bmi088_set_gyro_offset(Bmi088Info *info, const float offset[3])
{
    if (info == NULL || offset == NULL || info->init_status != BMI088_NO_ERROR)
    {
        return false;
    }
    for (uint8_t axis = 0; axis < 3U; axis++)
    {
        if (!isfinite(offset[axis]) || fabsf(offset[axis]) > IMU_CALIBRATION_MAX_GYRO_RAD_S)
        {
            return false;
        }
    }
    /* Copy first so an input pointing into info remains safe. */
    const float next[3] = { offset[0], offset[1], offset[2] };
    if (info->data_valid)
    {
        info->gyro[0] += info->offsets_gyro_x - next[0];
        info->gyro[1] += info->offsets_gyro_y - next[1];
        info->gyro[2] += info->offsets_gyro_z - next[2];
    }
    info->offsets_gyro_x = next[0];
    info->offsets_gyro_y = next[1];
    info->offsets_gyro_z = next[2];
    info->offsets_init = true;
    return true;
}

void bmi088_init(void)
{
    memset(&bmi088_info, 0, sizeof(bmi088_info));
    bmi088_info.init_status = BMI088_NO_SENSOR;
    Bmi088Status status     = BMI088_NO_ERROR;

    /* 最多试 BMI088_INIT_RETRY 次。以前 status 在循环里不清零，失败一次之后永远非 0，整板卡死在这里 */
    for (uint8_t retry = 0; retry < BMI088_INIT_RETRY; retry++)
    {
        bsp_spi_transfer_begin();
        status = bmi088_accel_init();
        status |= bmi088_gyro_init();
        if (!bsp_spi_transfer_ok())
        {
            status = BMI088_NO_SENSOR;
        }
        if (status == BMI088_NO_ERROR)
        {
            break;
        }
        delay_ms(2);
    }
    bmi088_info.init_status = status;
    if (status != BMI088_NO_ERROR)
    {
        return;
    }
    /* 零偏由 INS 启动时加载持久记录；硬件成功不代表姿态已就绪。 */
}

bool bmi088_info_update(Bmi088Info *info)
{
    if (info == NULL)
    {
        return false;
    }
    info->data_valid = false;
    if (info->init_status != BMI088_NO_ERROR)
    {
        return false;
    }
    Bmi088Info next = *info;
    uint8_t    buf[8], accel_id;
    bsp_spi_transfer_begin();
    BMI088_ACCEL_READ_SINGLE_REG(BMI088_ACCEL_CHIP_ID, accel_id);
    if (!bsp_spi_transfer_ok() || accel_id != BMI088_ACCEL_CHIP_ID_VALUE)
    {
        goto fault;
    }
    BMI088_ACCEL_READ_MULTI_REG(BMI088_ACCEL_XOUT_L, buf, 6);
    next.mpu_info.accel_x = (int16_t) ((uint16_t) buf[1] << 8 | buf[0]);
    next.mpu_info.accel_y = (int16_t) ((uint16_t) buf[3] << 8 | buf[2]);
    next.mpu_info.accel_z = (int16_t) ((uint16_t) buf[5] << 8 | buf[4]);
    next.accel[0]         = bmi088_accel_sen * next.mpu_info.accel_x;
    next.accel[1]         = bmi088_accel_sen * next.mpu_info.accel_y;
    next.accel[2]         = bmi088_accel_sen * next.mpu_info.accel_z;
    BMI088_ACCEL_READ_MULTI_REG(BMI088_TEMP_M, buf, 2);
    next.mpu_info.temperature = (int16_t) ((buf[0] << 3) | (buf[1] >> 5));
    if (next.mpu_info.temperature > 1023)
    {
        next.mpu_info.temperature -= 2048;
    }
    next.temperature = next.mpu_info.temperature * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
    BMI088_GYRO_READ_MULTI_REG(BMI088_GYRO_CHIP_ID, buf, 8);
    if (!bsp_spi_transfer_ok() || buf[0] != BMI088_GYRO_CHIP_ID_VALUE)
    {
        goto fault;
    }
    next.mpu_info.gyro_x = (int16_t) ((uint16_t) buf[3] << 8 | buf[2]);
    next.mpu_info.gyro_y = (int16_t) ((uint16_t) buf[5] << 8 | buf[4]);
    next.mpu_info.gyro_z = (int16_t) ((uint16_t) buf[7] << 8 | buf[6]);
    next.gyro[0]         = bmi088_gyro_sen * next.mpu_info.gyro_x - next.offsets_gyro_x;
    next.gyro[1]         = bmi088_gyro_sen * next.mpu_info.gyro_y - next.offsets_gyro_y;
    next.gyro[2]         = bmi088_gyro_sen * next.mpu_info.gyro_z - next.offsets_gyro_z;
    next.data_valid      = true;
    *info                = next;
    return true;
fault:
    info->init_status = BMI088_NO_SENSOR;
    memset(info->accel, 0, sizeof(info->accel));
    memset(info->gyro, 0, sizeof(info->gyro));
    return false;
}

static void bmi088_write_single_reg(uint8_t reg, uint8_t data)
{
    bmi088_read_write_byte(reg);

    bmi088_read_write_byte(data);
}

static void bmi088_read_single_reg(uint8_t reg, uint8_t *return_data)
{
    bmi088_read_write_byte(reg | 0x80);

    *return_data = bmi088_read_write_byte(0x55);
}

static void bmi088_read_multi_reg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    bmi088_read_write_byte(reg | 0x80);

    while (len != 0)
    {
        *buf = bmi088_read_write_byte(0x55);
        buf++;
        len--;
    }
}

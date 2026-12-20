/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : motor.c
  * @brief          : Motor interfaces functions
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <math.h>
#include <stddef.h>

/* 模块职责：解析 DJI/达妙反馈、构造控制报文，并维护电机测量和在线时间。
 * 本文件还包含当前车辆的全局电机实例、CAN ID 和量程示例；改车需同步核对
 * bsp_can 的接收路由及 can_task 的发送配置，协议换算函数通过传入实例工作。 */

/**
 * @brief The structure that contains the Information of yaw motor DJI GM6020.
 * @note  原模板 GM6020 Yaw，当前车辆改用达妙 DM4310，保留备查。
 */
#if 0
DjiMotorInfo dji_yaw_motor =
{
	.type = DJI_GM6020,
	.fdcan_frame = {
		.tx_identifier = 0x1ff,
		.rx_identifier = 0x206,
		}

};
#endif
//------------------------------------------------------------------------------

/**
 * @brief The structure that contains the Information of chassis motor DJI M3508.
 */
DjiMotorInfo chassis_motor[4] = {

    [0] = {
        .type = DJI_M3508,
		.fdcan_frame = {
			.tx_identifier = 0x200,
			.rx_identifier = 0x201,
		}
    },
    [1] = {
        .type = DJI_M3508,
		.fdcan_frame = {
			.tx_identifier = 0x200,
			.rx_identifier = 0x202,
		}
    },
    [2] = {
        .type = DJI_M3508,
		.fdcan_frame = {
			.tx_identifier = 0x200,
			.rx_identifier = 0x203,
			}
	},
    [3] = {
        .type = DJI_M3508,
		.fdcan_frame = {
			.tx_identifier = 0x200,
			.rx_identifier = 0x204,
			}
    },

};
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------

/**
 * @brief The structure that contains the Information of joint motor DM 4310.
 * @note  P/V/T_MAX 是 MIT 协议里浮点和整数互换的量程，必须和达妙上位机里给电机设的 PMAX/VMAX/TMAX 完全一致，
 *        否则位置、速度、力矩都会按错误的比例换算。当前量程依据 doc/yaw/4310.txt；其他电机需按各自实测配置核对。
 */
#define DM_MOTOR_P_MAX 3.14159f /* rad */
#define DM_MOTOR_V_MAX 30.f  /* rad/s */
#define DM_MOTOR_T_MAX 10.f  /* N·m */

/* 2026-11-25 当前只装一台 DM4310 Yaw（CAN2，0x01/0x11），按机构命名单实例。 */
DmMotorInfo dm_yaw_motor = {
    .control_mode = MIT,
    .param_range = {
        .p_max = DM_MOTOR_P_MAX,
        .v_max = DM_MOTOR_V_MAX,
        .t_max = DM_MOTOR_T_MAX,
    },
    .fdcan_frame = {
        .tx_identifier = 0x01,
        .rx_identifier = 0x11,
    },
};

#if 0 /* 原模板四路 DM4310 数组，当前只装 Yaw 一台，保留备查。 */
DmMotorInfo dm_4310_motor[4]= {

    [0] = {
			.control_mode = MIT,
			.param_range ={
			   .p_max = DM_MOTOR_P_MAX,
			   .v_max = DM_MOTOR_V_MAX,
			   .t_max = DM_MOTOR_T_MAX
			},
			.fdcan_frame = {
				 .tx_identifier = 0x01,
				 .rx_identifier = 0x11,
			},
    },

    [1] = {
			.control_mode = MIT,
			.param_range ={
			   .p_max = DM_MOTOR_P_MAX,
			   .v_max = DM_MOTOR_V_MAX,
			   .t_max = DM_MOTOR_T_MAX

			},
		  .fdcan_frame = {
				 .tx_identifier = 0x02,
				 .rx_identifier = 0x12,
			},
    },

    [2] = {
			.control_mode = MIT,
			.param_range ={
			   .p_max = DM_MOTOR_P_MAX,
			   .v_max = DM_MOTOR_V_MAX,
			   .t_max = DM_MOTOR_T_MAX

			},
			.fdcan_frame = {
				 .tx_identifier = 0x03,
				 .rx_identifier = 0x13,
			},
    },

    [3] = {
			.control_mode = MIT,
			.param_range ={
				.p_max = DM_MOTOR_P_MAX,
				.v_max = DM_MOTOR_V_MAX,
				.t_max = DM_MOTOR_T_MAX

			},
			.fdcan_frame = {
				 .tx_identifier = 0x04,
				 .rx_identifier = 0x14,
			},
    },


};
#endif
//------------------------------------------------------------------------------

/**
  * @brief  编码器值转化为角度(累加 最到到float最大值)
  * @brief  编码器值转化为角度(范围 正负180度)
  */
static float dji_motor_encoder_to_angle(DjiMotorData *, float, uint16_t);

float f_loop_constrain(float input, float min_value, float max_value);

static float uint_to_float(int x_int, float x_min, float x_max, int bits);

static int float_to_uint(float x, float x_min, float x_max, int bits);

//------------------------------------------------------------------------------

/**
  * @brief  Update the DJI motor Information
  * @param  identifier  pointer to the specifies the standard identifier.
  * @param  rx_buf  pointer to the can receive data
  * @param  dji_motor pointer to a DJI_Motor_Info_t structure
  *         that contains the information of DJI motor
  * @retval None
  */
void dji_motor_info_update(uint32_t *identifier, uint8_t *rx_buf, DjiMotorInfo *dji_motor)
{
    /* check the Identifier */
    if (*identifier != dji_motor->fdcan_frame.rx_identifier)
    {
        return;
    }
    const uint32_t now = HAL_GetTick();
    /* 在每次有效 CAN 接收中判断间隔，避免把控制任务延迟误认为丢帧。 */
    if (dji_motor->type == DJI_M2006 && dji_motor->data.initlized
        && (uint32_t) (now - dji_motor->data.last_update_ms) >= M2006_POSITION_FEEDBACK_TIMEOUT_MS)
    {
        dji_motor->data.feedback_gap_count++;
    }
    dji_motor->data.last_update_ms = now;

    /* transforms the  general motor data */
    /* C610 的第 6/7 字节为空，不提供 M2006 温度反馈。 */
    dji_motor->data.temperature = dji_motor->type == DJI_M2006 ? 0U : rx_buf[6];
    dji_motor->data.encoder     = ((int16_t) rx_buf[0] << 8 | (int16_t) rx_buf[1]);
    dji_motor->data.velocity    = ((int16_t) rx_buf[2] << 8 | (int16_t) rx_buf[3]);
    dji_motor->data.current     = ((int16_t) rx_buf[4] << 8 | (int16_t) rx_buf[5]);

    /* transform the encoder to angle */
    switch (dji_motor->type)
    {
    case DJI_GM6020:

        dji_motor->data.angle = dji_motor_encoder_to_angle(&dji_motor->data, GM6020_GEAR_RATIO, 8192); //6020电机减速比为1:1 拥有绝对位置
        break;

    case DJI_M3508:
        dji_motor->data.angle = dji_motor_encoder_to_angle(&dji_motor->data, M3508_GEAR_RATIO, 8192);
        break;

    case DJI_M2006:
        dji_motor->data.angle = dji_motor_encoder_to_angle(&dji_motor->data, M2006_GEAR_RATIO, 8192);
        break;

    default:
        break;
    }
}
//------------------------------------------------------------------------------

/**
  * @brief  float loop constrain
  * @param  input    the specified variables
  * @param  minValue minimum number of the specified variables
  * @param  maxValue maximum number of the specified variables
  * @retval variables
  */
float f_loop_constrain(float input, float min_value, float max_value)
{
    if (max_value < min_value)
    {
        return input;
    }

    float len = max_value - min_value;

    if (input > max_value)
    {
        do
        {
            input -= len;
        } while (input > max_value);
    }
    else if (input < min_value)
    {
        do
        {
            input += len;
        } while (input < min_value);
    }
    return input;
}
//------------------------------------------------------------------------------

/**
  * @brief  transform the encoder(0-8192) to angle(-180-180)
  * @param  *data        pointer to a Motor_Data_Typedef structure that
	*					             contains the Data for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  max_encoder   the specified motor max encoder number
  * @retval angle
  */
float dji_motor_encoder_to_angle(DjiMotorData *data, float torque_ratio, uint16_t max_encoder)
{
    float encoder_err = 0.f;

    /* check the motor init */
    if (data->initlized != true)
    {
        /* update the last encoder */
        data->last_encoder = data->encoder;

        /* reset the angle */
        data->angle = data->encoder / (max_encoder * torque_ratio) * 360.f;

        /* config the init flag */
        data->initlized = true;
    }

    encoder_err = data->encoder - data->last_encoder;

    /* 0 -> max_encoder */
    if (encoder_err > max_encoder * 0.5f)
    {
        data->angle += (float) (encoder_err - max_encoder) / (max_encoder * torque_ratio) * 360.f;
    }
    /* max_encoder-> 0 */
    else if (encoder_err < -max_encoder * 0.5f)
    {
        data->angle += (float) (encoder_err + max_encoder) / (max_encoder * torque_ratio) * 360.f;
    }
    else
    {
        data->angle += (float) (encoder_err) / (max_encoder * torque_ratio) * 360.f;
    }

    /* update the last encoder */
    data->last_encoder = data->encoder;

    /* loop constrain */
    data->angle = f_loop_constrain(data->angle, -180.f, 180.f);

    return data->angle;
}

/**
  * @brief  Transmit enable disable save zero position Command to DM motor
  * @param  *fdcan_tx_frame：pointer to the FdcanTxFrame.
  * @param  *dm_motor：pointer to the dm_motor
  * @param  cmd：Transmit Command  (DjiMotorType)
  * @retval None
  */
HAL_StatusTypeDef dm_motor_command(FdcanTxFrame *fdcan_tx_frame, DmMotorInfo *dm_motor, uint8_t cmd)
{
    /* 发往电机自己的 CAN ID，和控制帧同一个 ID（MIT 模式 +0，位置速度 +0x100，速度 +0x200）；
	    以前发到了反馈 ID（rx_identifier），电机收不到 */
    static const uint32_t mode_offset[] = { [MIT]               = 0x000,
                                            [POSITION_VELOCITY] = 0x100,
                                            [VELOCITY]          = 0x200 };
    if (dm_motor->control_mode > VELOCITY)
    {
        return HAL_ERROR;
    }
    fdcan_tx_frame->header.Identifier = dm_motor->fdcan_frame.tx_identifier + mode_offset[dm_motor->control_mode];

    fdcan_tx_frame->data[0] = 0xFF;
    fdcan_tx_frame->data[1] = 0xFF;
    fdcan_tx_frame->data[2] = 0xFF;
    fdcan_tx_frame->data[3] = 0xFF;
    fdcan_tx_frame->data[4] = 0xFF;
    fdcan_tx_frame->data[5] = 0xFF;
    fdcan_tx_frame->data[6] = 0xFF;

    switch (cmd)
    {
    case MOTOR_ENABLE:
        fdcan_tx_frame->data[7] = 0xFC;
        break;

    case MOTOR_DISABLE:
        fdcan_tx_frame->data[7] = 0xFD;
        break;

    case MOTOR_SAVE_ZERO_POSITION:
        fdcan_tx_frame->data[7] = 0xFE;
        break;

    default:
        return HAL_ERROR;
    }

    return user_fdcan_add_message_to_tx_fifo_q(fdcan_tx_frame);
}

/**
  * @brief  CAN Transmit DM motor Information
  * @param  *fdcan_tx_frame  pointer to the FdcanTxFrame.
  * @param  *dm_motor  pointer to the dm_motor
  * @param  postion velocity kp kd Torgue: Target
  * @retval None
  */
void dm_motor_can_tx_message(FdcanTxFrame *fdcan_tx_frame, DmMotorInfo *dm_motor, 
                             float postion, float velocity, float kp, float kd, float torque)
{
    if (dm_motor->control_mode == MIT)
    {
        uint16_t postion_tmp, velocity_tmp, torque_tmp, kp_tmp, kd_tmp;

        postion_tmp =
            float_to_uint(postion, -dm_motor->param_range.p_max, dm_motor->param_range.p_max, 16);
        velocity_tmp =
            float_to_uint(velocity, -dm_motor->param_range.v_max, dm_motor->param_range.v_max, 12);
        torque_tmp =
            float_to_uint(torque, -dm_motor->param_range.t_max, dm_motor->param_range.t_max, 12);
        kp_tmp = float_to_uint(kp, 0, 500, 12);
        kd_tmp = float_to_uint(kd, 0, 5, 12);

        fdcan_tx_frame->header.Identifier = dm_motor->fdcan_frame.tx_identifier;

        fdcan_tx_frame->data[0] = (uint8_t) (postion_tmp >> 8);
        fdcan_tx_frame->data[1] = (uint8_t) (postion_tmp);
        fdcan_tx_frame->data[2] = (uint8_t) (velocity_tmp >> 4);
        fdcan_tx_frame->data[3] = (uint8_t) ((velocity_tmp & 0x0F) << 4) | (uint8_t) (kp_tmp >> 8);
        fdcan_tx_frame->data[4] = (uint8_t) (kp_tmp);
        fdcan_tx_frame->data[5] = (uint8_t) (kd_tmp >> 4);
        fdcan_tx_frame->data[6] = (uint8_t) ((kd_tmp & 0x0F) << 4) | (uint8_t) (torque_tmp >> 8);
        fdcan_tx_frame->data[7] = (uint8_t) (torque_tmp);
    }
    else if (dm_motor->control_mode == POSITION_VELOCITY)
    {
        uint8_t *postion_tmp, *velocity_tmp;

        postion_tmp  = (uint8_t *) &postion;
        velocity_tmp = (uint8_t *) &velocity;

        fdcan_tx_frame->header.Identifier = dm_motor->fdcan_frame.tx_identifier + 0x100;

        fdcan_tx_frame->data[0] = *(postion_tmp);
        fdcan_tx_frame->data[1] = *(postion_tmp + 1);
        fdcan_tx_frame->data[2] = *(postion_tmp + 2);
        fdcan_tx_frame->data[3] = *(postion_tmp + 3);
        fdcan_tx_frame->data[4] = *(velocity_tmp);
        fdcan_tx_frame->data[5] = *(velocity_tmp + 1);
        fdcan_tx_frame->data[6] = *(velocity_tmp + 2);
        fdcan_tx_frame->data[7] = *(velocity_tmp + 3);
    }
    else if (dm_motor->control_mode == VELOCITY)
    {
        uint8_t *velocity_tmp;
        velocity_tmp = (uint8_t *) &velocity;

        fdcan_tx_frame->header.Identifier = dm_motor->fdcan_frame.tx_identifier + 0x200;

        fdcan_tx_frame->data[0] = *(velocity_tmp);
        fdcan_tx_frame->data[1] = *(velocity_tmp + 1);
        fdcan_tx_frame->data[2] = *(velocity_tmp + 2);
        fdcan_tx_frame->data[3] = *(velocity_tmp + 3);
        fdcan_tx_frame->data[4] = 0;
        fdcan_tx_frame->data[5] = 0;
        fdcan_tx_frame->data[6] = 0;
        fdcan_tx_frame->data[7] = 0;
    }

    user_fdcan_add_message_to_tx_fifo_q(fdcan_tx_frame);
}
//------------------------------------------------------------------------------

/**
  * @brief  Update the dm_motor Information
  * @param  identifier:  pointer to the specifies the standard identifier.
  * @param  rx_buf:  pointer to the can receive data
  * @param  dm_motor: pointer to a DmMotorInfo structure that contains the information of dm_motor
  * @retval None
  */
void dm_motor_info_update(uint32_t *identifier, uint8_t *rx_buf, DmMotorInfo *dm_motor)
{
    if (*identifier != dm_motor->fdcan_frame.rx_identifier)
    {
        return;
    }
    dm_motor->data.last_update_ms = HAL_GetTick();

    dm_motor->data.state    = rx_buf[0] >> 4;
    dm_motor->data.p_int    = ((uint16_t) (rx_buf[1]) << 8) | ((uint16_t) (rx_buf[2]));
    dm_motor->data.v_int    = ((uint16_t) (rx_buf[3]) << 4) | ((uint16_t) (rx_buf[4]) >> 4);
    dm_motor->data.t_int    = ((uint16_t) (rx_buf[4] & 0xF) << 8) | ((uint16_t) (rx_buf[5]));
    dm_motor->data.torque   = uint_to_float(dm_motor->data.t_int, -dm_motor->param_range.t_max,
                                            dm_motor->param_range.t_max, 12);
    dm_motor->data.position = uint_to_float(dm_motor->data.p_int, -dm_motor->param_range.p_max,
                                            dm_motor->param_range.p_max, 16);
    dm_motor->data.velocity = uint_to_float(dm_motor->data.v_int, -dm_motor->param_range.v_max,
                                            dm_motor->param_range.v_max, 12);

    dm_motor->data.temperature_mos   = (float) (rx_buf[6]);
    dm_motor->data.temperature_rotor = (float) (rx_buf[7]);
}
//------------------------------------------------------------------------------

static float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span   = x_max - x_min;
    float offset = x_min;
    return ((float) x_int) * span / ((float) ((1 << bits) - 1)) + offset;
}

static int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span   = x_max - x_min;
    float offset = x_min;
    /* 先限幅：超出量程的值换算后会绕回到另一端，变成反方向的指令 */
    if (x > x_max)
    {
        x = x_max;
    }
    else if (x < x_min)
    {
        x = x_min;
    }
    return (int) ((x - offset) * ((float) ((1 << bits) - 1)) / span);
}

//------------------------------------------------------------------------------

/**
  * @brief  电机是否在线：MOTOR_TIMEOUT_MS 内收到过它的反馈帧
  */
bool dji_motor_is_online(const DjiMotorInfo *dji_motor)
{
    return dji_motor->data.last_update_ms != 0U
           && (HAL_GetTick() - dji_motor->data.last_update_ms) < MOTOR_TIMEOUT_MS;
}

bool dm_motor_is_online(const DmMotorInfo *dm_motor)
{
    return dm_motor->data.last_update_ms != 0U
           && (HAL_GetTick() - dm_motor->data.last_update_ms) < MOTOR_TIMEOUT_MS;
}

/* 下面的函数暂未使用，留着备用 ------------------------------------------------*/

/**
  * @brief  transform the encoder(0-8192) to anglesum(3.4E38)
  * @param  *Info        pointer to a Motor_Data_Typedef structure that
	*					             contains the infomation for the specified motor
  * @param  torque_ratio the specified motor torque ratio
  * @param  max_encoder   the specified motor max encoder number
  * @retval anglesum
  */
static __attribute__((unused)) float
dji_motor_encoder_to_anglesum(DjiMotorData *data, float torque_ratio, uint16_t max_encoder)
{
    float res1 = 0, res2 = 0;

    if (data == NULL)
    {
        return 0;
    }

    /* Judge the motor initlized */
    if (data->initlized != true)
    {
        /* update the last encoder */
        data->last_encoder = data->encoder;

        /* reset the angle */
        data->angle = 0;

        /* Set the init flag */
        data->initlized = true;
    }

    /* get the possiable min encoder err */
    if (data->encoder < data->last_encoder)
    {
        res1 = data->encoder - data->last_encoder + max_encoder;
    }
    else if (data->encoder > data->last_encoder)
    {
        res1 = data->encoder - data->last_encoder - max_encoder;
    }
    res2 = data->encoder - data->last_encoder;

    /* update the last encoder */
    data->last_encoder = data->encoder;

    /* transforms the encoder data to tolangle */
    if (fabsf(res1) > fabsf(res2))
    {
        data->angle += (float) res2 / (max_encoder * torque_ratio) * 360.f;
    }
    else
    {
        data->angle += (float) res1 / (max_encoder * torque_ratio) * 360.f;
    }

    return data->angle;
}

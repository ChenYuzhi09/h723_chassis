/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : referee_system_info.c
  * @brief          : referee_system_info interfaces functions 
  * @author         : GrassFan Wang
  * @date           : 2025/1/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : to be tested
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "referee_system.h"
#include "crc.h"
#include "bsp_mcu.h"
#include "bsp_tick.h"
#include "string.h"

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief Referee_System_Info_RxDMA MultiBuffer
 */
DMA_BUFFER uint8_t referee_system_info_multi_rx_buf
    [2][REFEREE_RXFRAME_LENGTH]; /* USART1 RX DMA 循环缓冲，保留原二维存储布局 */

/**
 * @brief Referee structure variable
 */
RefereeSystemInfo referee_system_info;
volatile RefereePowerRx referee_power_rx;
/* Private function prototypes -----------------------------------------------*/
static uint32_t bit8_to_bit32(uint8_t change_info[4]);
static uint64_t bit8_to_bit64(uint8_t change_info[8]);
static float    bit8_to_float32(uint8_t change_info[4]);
static int16_t  bit8_to_bit16(uint8_t change_info[2]);
static void     referee_system_info_update(uint8_t *buff, RefereeSystemInfo *referee_system_info);

/* 单帧最大 256 字节；DMA 回调可以提供任意长度的连续片段。 */
#define REFEREE_MAX_FRAME_LENGTH 256U
static uint8_t  referee_stream[REFEREE_MAX_FRAME_LENGTH];
static uint16_t referee_stream_used;

void referee_system_stream_reset(void)
{
    referee_stream_used = 0;
    referee_power_rx = (RefereePowerRx){ 0 };
}

/* 先检查每个已实现命令实际读取的负载长度，CRC 正确也不能跳过这个边界。 */
static uint16_t referee_payload_min_length(uint16_t command)
{
    switch (command)
    {
    case GAME_STATUS_ID:
        return 11;
    case GAME_RESULT_ID:
        return 1;
    case GAME_ROBOTHP_ID:
        return 32;
    case EVENE_DATA_ID:
        return 4;
    case REFEREE_WARNING_ID:
        return 3;
    case DART_INFO_ID:
        return 3;
    case ROBOT_STATUS_ID:
        return 17; /* 2027 协议 0x0201，电源输出标志在负载偏移 16。 */
    case POWER_HEAT_ID:
        return 14; /* 2027 协议 0x0202，缓冲能量仍在负载偏移 8。 */
    case ROBOT_POSITION_ID:
        return 12;
    case ROBOT_BUFF_ID:
        return 7;
    case ROBOT_HURT_ID:
        return 1;
    case PROJECTILE_ALLOWANCE_ID:
        return 6;
    case RFID_STATUS_ID:
        return 4;
    case DART_CLIENT_CMD_ID:
        return 6;
    case GROUND_ROBOT_POSITION_ID:
        return 32;
    case RADAR_MARAKING_DATA_ID:
        return 1;
    case SENTRY_INFO_ID:
        return 6;
    case RADAR_INFO_ID:
        return 1;
    default:
        return 0;
    }
}

/* DMA 回调可传入半帧或连续多帧。保留未收齐的字节供下一次调用。 */
void referee_system_frame_update(uint8_t *buff, uint16_t length)
{
    if (buff == NULL)
    {
        return;
    }
    for (uint16_t i = 0; i < length; i++)
    {
        referee_stream[referee_stream_used++] = buff[i];
        while (referee_stream_used != 0U)
        {
            if (referee_stream[0] != 0xA5U)
            {
                goto discard_byte;
            }
            if (referee_stream_used < FRAME_HEADER_LENGTH)
            {
                break;
            }
            /* 先校验帧头，再信任帧头中的负载长度。 */
            if (!verify_crc8_check_sum(referee_stream, FRAME_HEADER_LENGTH))
            {
                goto discard_byte;
            }
            uint16_t payload = (uint16_t) referee_stream[1] | ((uint16_t) referee_stream[2] << 8);
            uint32_t total = (uint32_t) payload + FRAME_HEADER_LENGTH + CMDID_LENGTH + CRC16_LENGTH;
            if (total > sizeof(referee_stream))
            {
                goto discard_byte;
            }
            if (referee_stream_used < total)
            {
                break;
            }
            /* 等整帧收齐并通过 CRC16 后，才更新裁判系统数据。 */
            if (!verify_crc16_check_sum(referee_stream, total))
            {
                goto discard_byte;
            }
            uint16_t command = (uint16_t) referee_stream[5] | ((uint16_t) referee_stream[6] << 8);
            if (payload >= referee_payload_min_length(command))
            {
                referee_system_info.index      = 0;
                referee_system_info.DataLength = (uint16_t) total;
                referee_system_info_update(referee_stream, &referee_system_info);
            }
            referee_stream_used -= (uint16_t) total;
            memmove(referee_stream, referee_stream + total, referee_stream_used);
            continue;
        discard_byte:
            /* 坏帧只丢一个字节，继续寻找下一个帧头。 */
            --referee_stream_used;
            memmove(referee_stream, referee_stream + 1, referee_stream_used);
        }
    }
}

/**
  * @brief  Update the referee system data 
  * @param  *buff: pointer to a array that contains the information of the received message
  * @param  *referee_system_info pointer to a array that contains the information of Referee_System
  * @retval None
  */
static void referee_system_info_update(uint8_t *buff, RefereeSystemInfo *referee_system_info)
{
    switch (bit8_to_bit16(&buff[referee_system_info->index + FRAME_HEADER_LENGTH]))
    {
#ifdef GAME_STATUS_ID
    case GAME_STATUS_ID:
        referee_system_info->game_status.game_type =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH] & 0x0F;
        referee_system_info->game_status.game_progress =
            (buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH] & 0xF0) >> 4;
        referee_system_info->game_status.stage_remain_time = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 1]);
        referee_system_info->game_status.sync_time_stamp = bit8_to_bit64(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 3]);
        break;
#endif

#ifdef GAME_RESULT_ID
    case GAME_RESULT_ID:
        referee_system_info->game_result.winner =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        break;
#endif

#ifdef GAME_ROBOTHP_ID
    case GAME_ROBOTHP_ID:
        referee_system_info->game_robot_hp.red_1_robot_hp =
            bit8_to_bit16(&buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH]);
        referee_system_info->game_robot_hp.red_2_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 2]);
        referee_system_info->game_robot_hp.red_3_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        referee_system_info->game_robot_hp.red_4_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 6]);
        referee_system_info->game_robot_hp.red_7_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 10]);
        referee_system_info->game_robot_hp.red_outpost_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 12]);
        referee_system_info->game_robot_hp.red_base_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 14]);

        referee_system_info->game_robot_hp.blue_1_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 16]);
        referee_system_info->game_robot_hp.blue_2_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 18]);
        referee_system_info->game_robot_hp.blue_3_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 20]);
        referee_system_info->game_robot_hp.blue_4_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 22]);
        referee_system_info->game_robot_hp.blue_7_robot_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 26]);
        referee_system_info->game_robot_hp.blue_outpost_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 28]);
        referee_system_info->game_robot_hp.blue_base_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 30]);
        break;
#endif

#ifdef EVENE_DATA_ID
    case EVENE_DATA_ID:
        referee_system_info->event_data.event_data =
            bit8_to_bit32(&buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH]);
        break;
#endif

#ifdef REFEREE_WARNING_ID
    case REFEREE_WARNING_ID:
        referee_system_info->referee_warning.level =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        referee_system_info->referee_warning.offending_robot_id =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 1];
        referee_system_info->referee_warning.count =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 2];
        break;
#endif

#ifdef DART_INFO_ID
    case DART_INFO_ID:
        referee_system_info->dart_info.dart_remaining_time =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        referee_system_info->dart_info.dart_info = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 1]);
        break;
#endif

#ifdef ROBOT_STATUS_ID
    case ROBOT_STATUS_ID:
        referee_system_info->robot_status.robot_id =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        referee_system_info->robot_status.robot_level =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 1];
        referee_system_info->robot_status.current_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 2]);
        referee_system_info->robot_status.maximum_hp = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        referee_system_info->robot_status.chassis_power_limit = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 10]);
        referee_system_info->robot_status.mains_power_gimbal_output =
            (buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 16] & 0x01);
        referee_system_info->robot_status.mains_power_chassis_output =
            (buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 16] & 0x02)
            >> 1;
        referee_power_rx.status_ms = bsp_time_ms();
        referee_power_rx.status_received = 1U;
        break;
#endif

#ifdef POWER_HEAT_ID
    case POWER_HEAT_ID:
        referee_system_info->power_heat_data.buffer_energy = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 8]);
        referee_power_rx.buffer_ms = bsp_time_ms();
        referee_power_rx.buffer_received = 1U;
        break;
#endif

#ifdef ROBOT_POSITION_ID
    case ROBOT_POSITION_ID:
        referee_system_info->robot_pos.x =
            bit8_to_float32(&buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH]);
        referee_system_info->robot_pos.y = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        referee_system_info->robot_pos.angle = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 8]);
        break;
#endif

#ifdef ROBOT_BUFF_ID
    case ROBOT_BUFF_ID:
        referee_system_info->buff.recovery_buff =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        referee_system_info->buff.cooling_buff =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 1];
        referee_system_info->buff.defence_buff =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 2];
        referee_system_info->buff.vulnerability_buff =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 3];
        referee_system_info->buff.attack_buff = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        referee_system_info->buff.remaining_energy =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 6];
        break;
#endif

#ifdef ROBOT_HURT_ID
    case ROBOT_HURT_ID:
        referee_system_info->hurt_data.armor_id =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH] & 0x0F;
        referee_system_info->hurt_data.hp_deduction_reason =
            (buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH] & 0xF0) >> 4;
        break;
#endif

#ifdef PROJECTILE_ALLOWANCE_ID
    case PROJECTILE_ALLOWANCE_ID:
        referee_system_info->projectile_allowance.remaining_gold_coin = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        break;
#endif

#ifdef RFID_STATUS_ID
    case RFID_STATUS_ID:
        referee_system_info->rfid_status.rfid_status =
            bit8_to_bit32(&buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH]);
        break;
#endif

#ifdef DART_CLIENT_CMD_ID
    case DART_CLIENT_CMD_ID:
        referee_system_info->dart_client_cmd.dart_launch_opening_status =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        referee_system_info->dart_client_cmd.reserved =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 1];
        referee_system_info->dart_client_cmd.target_change_time = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 2]);
        referee_system_info->dart_client_cmd.latest_launch_cmd_time = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        break;
#endif

#ifdef GROUND_ROBOT_POSITION_ID
    case GROUND_ROBOT_POSITION_ID:
        referee_system_info->ground_robot_position.hero_x =
            bit8_to_float32(&buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH]);
        referee_system_info->ground_robot_position.hero_y = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);
        referee_system_info->ground_robot_position.engineer_x = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 8]);
        referee_system_info->ground_robot_position.engineer_y = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 12]);
        referee_system_info->ground_robot_position.standard_3_x = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 16]);
        referee_system_info->ground_robot_position.standard_3_y = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 20]);
        referee_system_info->ground_robot_position.standard_4_x = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 24]);
        referee_system_info->ground_robot_position.standard_4_y = bit8_to_float32(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 28]);
        break;
#endif

#ifdef RADAR_MARAKING_DATA_ID
    case RADAR_MARAKING_DATA_ID:
        referee_system_info->radar_mark_data.mark_progress =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];

        break;
#endif

#ifdef SENTRY_INFO_ID
    case SENTRY_INFO_ID:
        referee_system_info->sentry_info.sentry_info =
            bit8_to_bit32(&buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH]);
        referee_system_info->sentry_info.sentry_info_2 = bit8_to_bit16(
            &buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH + 4]);

        break;
#endif
#ifdef RADAR_INFO_ID
    case RADAR_INFO_ID:
        referee_system_info->radar_info.radar_info =
            buff[referee_system_info->index + FRAME_HEADER_LENGTH + CMDID_LENGTH];
        break;
#endif

    default:
        break;
    }
}

/**
 * @brief  transform the bit8 to bit32
*/
static uint32_t bit8_to_bit32(uint8_t change_info[4])
{
    union
    {
        uint32_t bit32;
        uint8_t  byte[4];
    } U32val;

    U32val.byte[0] = change_info[0];
    U32val.byte[1] = change_info[1];
    U32val.byte[2] = change_info[2];
    U32val.byte[3] = change_info[3];

    return U32val.bit32;
}
//------------------------------------------------------------------------------
static uint64_t bit8_to_bit64(uint8_t change_info[8])
{
    uint64_t value = 0;
    for (uint8_t i = 0; i < 8U; i++)
    {
        value |= (uint64_t) change_info[i] << (8U * i);
    }
    return value;
}
/**
 * @brief  transform the bit8 to float32
*/
static float bit8_to_float32(uint8_t change_info[4])
{
    union
    {
        float   float32;
        uint8_t byte[4];
    } U32val;

    U32val.byte[0] = change_info[0];
    U32val.byte[1] = change_info[1];
    U32val.byte[2] = change_info[2];
    U32val.byte[3] = change_info[3];

    return U32val.float32;
}
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------

/**
 * @brief  transform the bit8 to bit16
*/
static int16_t bit8_to_bit16(uint8_t change_info[2])
{
    union
    {
        int16_t bit16;
        uint8_t byte[2];
    } U16val;

    U16val.byte[0] = change_info[0];
    U16val.byte[1] = change_info[1];

    return U16val.bit16;
}
//------------------------------------------------------------------------------

//------------------------------------------------------------------------------

/* 下面的函数暂未使用，留着备用 ------------------------------------------------*/

/**
 * @brief  transform the bit32 to bit8
*/
static __attribute__((unused)) uint8_t bit32_to_bit8(uint8_t index_need, uint32_t bit32)
{
    union
    {
        uint32_t bit32;
        uint8_t  byte[4];
    } U32val;

    U32val.bit32 = bit32;

    return U32val.byte[index_need];
}

/**
 * @brief  transform the bit16 to bit8
*/
static __attribute__((unused)) uint8_t bit16_to_bit8(uint8_t index_need, int16_t bit16)
{
    union
    {
        int16_t bit16;
        uint8_t byte[2];
    } U16val;

    U16val.bit16 = bit16;
    return U16val.byte[index_need];
}

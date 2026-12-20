/* Includes ------------------------------------------------------------------*/
#include "remote_control.h"
#include "clamp.h"
#include <string.h>
#include "bsp_tick.h"
#include "stm32h7xx.h"

/* Exported variables ---------------------------------------------------------*/
/**
 * @brief remote control structure variable
 */
RemoteInfo remote_ctrl = {
    .online_cnt = 0xFAU,
    .rc_lost    = true,
};

/* Private variables ---------------------------------------------------------*/
/**
 * @brief structure that contains the information of keyboard
 */
KeyBoardInfo key_board_info;

/* Private function prototypes -----------------------------------------------*/
/**
  * @brief  Update the status of keyboard
  */
static uint8_t at9s_channel_to_switch(uint16_t raw_value);

bool remote_is_online(const RemoteInfo *rc)
{
    return rc != NULL && !rc->rc_lost && rc->received_frame
           && (uint32_t) (bsp_time_ms() - rc->last_update_ms) < REMOTE_TIMEOUT_MS;
}

void remote_snapshot(const RemoteInfo *source, RemoteInfo *snapshot)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    *snapshot = *source;
    __set_PRIMASK(key);
}

void remote_mark_lost(RemoteInfo *rc)
{
    if (rc == NULL)
    {
        return;
    }
    uint32_t key = __get_PRIMASK();  // 保存原来的中断状态
    __disable_irq();  // 暂时关闭中断 : disable 是“禁用”，IRQ 是“中断请求（Interrupt Request）
    if (!rc->rc_lost)
    {
        rc->loss_count++;
    }
    rc->rc_lost    = true;
    rc->online_cnt = 0;
    /* 保留最后一帧数据；丢失只更新状态和计数。 */
    __set_PRIMASK(key);  // 恢复原来的中断状态
	//以上叫临界区？
}

static void remote_commit(RemoteInfo *target, RemoteInfo *decoded)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    /* 即使检测任务未运行，也记录断连后重新收到数据这一事件。 */
    uint32_t now        = bsp_time_ms();
    decoded->loss_count = target->loss_count;
    if (target->received_frame && !target->rc_lost
        && (uint32_t) (now - target->last_update_ms) >= REMOTE_TIMEOUT_MS)
    {
        decoded->loss_count++;
    }
    decoded->last_update_ms = now;
    decoded->received_frame = true;
    decoded->rc_lost        = false;
    decoded->online_cnt     = 0xFAU;
    *target                 = *decoded;
    __set_PRIMASK(key);
}

/**
  * @brief  convert the remote control received message
  * @param  sbus_buf: pointer to a array that contains the information of the received message.
  * @param  remote_ctrl: pointer to a RemoteInfo structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void dt7_dbus_to_rc(volatile const uint8_t *sbus_buf, RemoteInfo *remote_ctrl)
{
    if (remote_ctrl == NULL)
    {
        return;
    }
    if (sbus_buf == NULL)
    {
        remote_mark_lost(remote_ctrl);
        return;
    }
    RemoteInfo *target  = remote_ctrl;
    RemoteInfo  decoded = *target;
    remote_ctrl         = &decoded;

    /* Channel 0, 1, 2, 3 */
    remote_ctrl->dt7_rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        //!< Channel 0
    remote_ctrl->dt7_rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; //!< Channel 1
    remote_ctrl->dt7_rc.ch[2] =
        ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff;   //!< Channel 2
    remote_ctrl->dt7_rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; //!< Channel 3
    remote_ctrl->dt7_rc.ch[4] = (sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07ff;      //!< Channel 4

    /* Switch left, right */
    remote_ctrl->dt7_rc.s[0] = ((sbus_buf[5] >> 4) & 0x03U); //!< Switch left
    remote_ctrl->dt7_rc.s[1] = ((sbus_buf[5] >> 6) & 0x03U); //!< Switch right

    /* mouse axis: X, Y, Z */
    remote_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);   //!< mouse X axis
    remote_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);   //!< mouse Y axis
    remote_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8); //!< mouse Z axis

    /* mouse Left, Right Is Press  */
    remote_ctrl->mouse.press_l = sbus_buf[12]; //!< mouse Left Is Press
    remote_ctrl->mouse.press_r = sbus_buf[13]; //!< mouse Right Is Press

    /* KeyBoard value */
    remote_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8); //!< KeyBoard value
    //中值处理
    remote_ctrl->dt7_rc.ch[0] -= DT7_DBUS_CH_VALUE_OFFSET;
    remote_ctrl->dt7_rc.ch[1] -= DT7_DBUS_CH_VALUE_OFFSET;
    remote_ctrl->dt7_rc.ch[2] -= DT7_DBUS_CH_VALUE_OFFSET;
    remote_ctrl->dt7_rc.ch[3] -= DT7_DBUS_CH_VALUE_OFFSET;
    remote_ctrl->dt7_rc.ch[4] -= DT7_DBUS_CH_VALUE_OFFSET;

    /* DT7 四个摇杆和拨轮中心 1024、正常幅度约 660，留 40 的边缘余量。 */
    for (uint8_t i = 0; i < 5U; i++)
    {
        if (remote_ctrl->dt7_rc.ch[i] < -700 || remote_ctrl->dt7_rc.ch[i] > 700)
        {
            remote_mark_lost(target);
            return;
        }
    }
    if (remote_ctrl->dt7_rc.s[0] == 0U || remote_ctrl->dt7_rc.s[1] == 0U
        || remote_ctrl->mouse.press_l > 1U || remote_ctrl->mouse.press_r > 1U)
    {
        remote_mark_lost(target);
        return;
    }
    remote_commit(target, &decoded);
}
//------------------------------------------------------------------------------

void at9s_sbus_to_rc(volatile const uint8_t *sbus_buf, RemoteInfo *remote_ctrl)
{
    if (remote_ctrl == NULL)
    {
        return;
    }
    RemoteInfo *target  = remote_ctrl;
    RemoteInfo  decoded = *target;
    remote_ctrl         = &decoded;

    //     有效数据                    帧头                         遥控器状态
    if (sbus_buf == NULL || sbus_buf[0] != 0x0FU || sbus_buf[24] != 0U
        || ((sbus_buf[23] & 0x0CU) != 0U))
    {
        remote_mark_lost(target);
        return;
    }

    /* Bytes 1..22 contain sixteen consecutive 11-bit channels. */
    remote_ctrl->at9s_rc.value[0] = (int16_t) ((sbus_buf[1] | (sbus_buf[2] << 8U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[1] =
        (int16_t) (((sbus_buf[2] >> 3U) | (sbus_buf[3] << 5U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[2] =
        (int16_t) (((sbus_buf[3] >> 6U) | (sbus_buf[4] << 2U) | (sbus_buf[5] << 10U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[3] =
        (int16_t) (((sbus_buf[5] >> 1U) | (sbus_buf[6] << 7U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[4] =
        (int16_t) (((sbus_buf[6] >> 4U) | (sbus_buf[7] << 4U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[5] =
        (int16_t) (((sbus_buf[7] >> 7U) | (sbus_buf[8] << 1U) | (sbus_buf[9] << 9U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[6] =
        (int16_t) (((sbus_buf[9] >> 2U) | (sbus_buf[10] << 6U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[7] =
        (int16_t) (((sbus_buf[10] >> 5U) | (sbus_buf[11] << 3U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[8] = (int16_t) ((sbus_buf[12] | (sbus_buf[13] << 8U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[9] =
        (int16_t) (((sbus_buf[13] >> 3U) | (sbus_buf[14] << 5U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[10] =
        (int16_t) (((sbus_buf[14] >> 6U) | (sbus_buf[15] << 2U) | (sbus_buf[16] << 10U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[11] =
        (int16_t) (((sbus_buf[16] >> 1U) | (sbus_buf[17] << 7U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[12] =
        (int16_t) (((sbus_buf[17] >> 4U) | (sbus_buf[18] << 4U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[13] =
        (int16_t) (((sbus_buf[18] >> 7U) | (sbus_buf[19] << 1U) | (sbus_buf[20] << 9U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[14] =
        (int16_t) (((sbus_buf[20] >> 2U) | (sbus_buf[21] << 6U)) & 0x07FFU);
    remote_ctrl->at9s_rc.value[15] =
        (int16_t) (((sbus_buf[21] >> 5U) | (sbus_buf[22] << 3U)) & 0x07FFU);

    /* 只检查实际使用的摇杆/开关通道，未使用的扩展通道允许接收机输出 0。 */
    for (uint8_t i = 0; i < 9U; i++)
    {
        if (remote_ctrl->at9s_rc.value[i] == 0 || remote_ctrl->at9s_rc.value[i] == 2047)
        {
            remote_mark_lost(target);
            return;
        }
    }
    //摇杆通道选择  中位校准
    remote_ctrl->at9s_rc.ch[0] = remote_ctrl->at9s_rc.value[0] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->at9s_rc.ch[1] = remote_ctrl->at9s_rc.value[1] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->at9s_rc.ch[2] = remote_ctrl->at9s_rc.value[2] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->at9s_rc.ch[3] = remote_ctrl->at9s_rc.value[3] - AT9S_SBUS_CH_VALUE_OFFSET;
    remote_ctrl->at9s_rc.ch[4] = remote_ctrl->at9s_rc.value[9] - AT9S_SBUS_CH_VALUE_OFFSET;
    //开关选择 中位校准
    remote_ctrl->at9s_rc.s[0] = at9s_channel_to_switch((uint16_t) remote_ctrl->at9s_rc.value[4]);
    remote_ctrl->at9s_rc.s[1] = at9s_channel_to_switch((uint16_t) remote_ctrl->at9s_rc.value[5]);
    remote_ctrl->at9s_rc.s[2] = at9s_channel_to_switch((uint16_t) remote_ctrl->at9s_rc.value[6]);
    remote_ctrl->at9s_rc.s[3] = at9s_channel_to_switch((uint16_t) remote_ctrl->at9s_rc.value[7]);
    remote_ctrl->at9s_rc.s[4] = at9s_channel_to_switch((uint16_t) remote_ctrl->at9s_rc.value[8]);
    //其余通道如果需要请在遥控器上修改辅助通道 .......
    //

    /* Standard SBUS has no DJI mouse, keyboard, or two-bit switch fields. */
    memset(&remote_ctrl->mouse, 0, sizeof(remote_ctrl->mouse));
    remote_ctrl->key.v = 0U;
    remote_commit(target, &decoded);
}

//------------------------------------------------------------------------------

bool remote_control_decode(volatile const uint8_t *rx_buf, uint16_t length, RemoteInfo *remote_ctrl)
{
    if (rx_buf == NULL || remote_ctrl == NULL || length != REMOTE_RX_FRAME_LENGTH)
    {
        remote_mark_lost(remote_ctrl);
        return false;
    }

#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
    at9s_sbus_to_rc(rx_buf, remote_ctrl);
    return !remote_ctrl->rc_lost;
#elif REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
    dt7_dbus_to_rc(rx_buf, remote_ctrl);
    return !remote_ctrl->rc_lost;
#else
#error "Remote decoder is not implemented for the selected protocol"
#endif
}

//------------------------------------------------------------------------------

/**
  * @brief  Update the remote offline flag without changing received values
  * @param  remote_ctrl: pointer to a RemoteInfo structure that
  *         contains the information  for the remote control.
  * @retval none
  */
void remote_message_monitor(RemoteInfo *remote_ctrl)
{
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    if (!remote_is_online(remote_ctrl))
    {
        remote_mark_lost(remote_ctrl);
    }
    __set_PRIMASK(key);
}

int16_t remote_get_stick(const RemoteInfo *remote_ctrl, RemoteStick stick)
{
    if (remote_ctrl == NULL || (unsigned) stick > REMOTE_STICK_LEFT_Y)
    {
        return 0;
    }
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
    /* AT9S 按美国手（模式 2）、AETR 通道顺序，遥控器里改了通道映射要跟着改这里：1 副翼（右横）2 升降（右纵）3 油门（左纵）4 方向（左横） */
    static const uint8_t channel[] = { 0U, 1U, 3U, 2U };
    return remote_ctrl->at9s_rc.ch[channel[stick]];
#elif REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
    /* DT7：ch[0] 右横、ch[1] 右纵、ch[2] 左横、ch[3] 左纵 */
    return remote_ctrl->dt7_rc.ch[stick];
#else
#error "Remote stick mapping is not implemented for the selected protocol"
#endif
}

float remote_get_stick_normalized(const RemoteInfo *remote_ctrl, RemoteStick stick)
{
    const int16_t value = remote_get_stick(remote_ctrl, stick);
    if (value >= -REMOTE_STICK_DEADBAND && value <= REMOTE_STICK_DEADBAND)
    {
        return 0.0f;
    }
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
    float normalized = (float) value / AT9S_STICK_MAX;
#elif REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
    float normalized = (float) value / DT7_STICK_MAX;
#else
#error "Remote normalization is not implemented for the selected protocol"
#endif
    normalized = clamp_float(normalized, -1.0f, 1.0f);
    return normalized;
}

float remote_get_wheel_normalized(const RemoteInfo *remote_ctrl)
{
    if (remote_ctrl == NULL)
    {
        return 0.0f;
    }
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
    const int16_t value   = remote_ctrl->at9s_rc.ch[4];
    const float   maximum = AT9S_STICK_MAX;
#elif REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
    const int16_t value   = remote_ctrl->dt7_rc.ch[4];
    const float   maximum = DT7_STICK_MAX;
#else
#error "Remote wheel mapping is not implemented for the selected protocol"
#endif
    return value >= -REMOTE_STICK_DEADBAND && value <= REMOTE_STICK_DEADBAND ? 0.0f
                                                                             : clamp_float((float) value / maximum, -1.0f, 1.0f);
}

uint8_t remote_get_switch(const RemoteInfo *remote_ctrl, uint8_t index)
{
    if (remote_ctrl == NULL || index > 1U)
    {
        return 0U;
    }
#if REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_AT9S_SBUS
    return remote_ctrl->at9s_rc.s[index];
#elif REMOTE_CONTROL_PROTOCOL == REMOTE_PROTOCOL_DT7_DBUS
    return remote_ctrl->dt7_rc.s[index];
#else
#error "Remote switch mapping is not implemented for the selected protocol"
#endif
}
//------------------------------------------------------------------------------

static uint8_t at9s_channel_to_switch(uint16_t raw_value)
{
    int16_t value = (int16_t) raw_value - AT9S_SBUS_CH_VALUE_OFFSET;
    if (value < -300)
    {
        return 1U;
    }
    else if (value > 300)
    {
        return 2U;
    }
    return 3U;
}
//----------------------------------------------------------------------------

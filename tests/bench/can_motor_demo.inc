/* 旧四电机试验示例。 */
#if 0 /* 达妙演示保留，实车 Yaw 控制后续单独接入。 */
/* 达妙使能命令成功入队后，间隔 100 ms 再补发；入队失败则下周期重试。 */
#define CAN_DM_ENABLE_RETRY_INTERVAL_MS 100U

typedef struct
{
    bool     queued;         /*!< 上次使能命令是否成功入队，不代表电机已使能 */
    uint32_t last_queued_ms; /*!< 上次使能命令成功入队的时间 */
} CanDmEnableState;

static void can_send_dm_motors(CanDmEnableState enable_state[4]);

/*
 * 恢复演示时，先把上面的类型和函数声明移到 can_task() 前。
 * 在任务循环外声明 CanDmEnableState enable_state[4] = { 0 }，
 * 循环内调用 can_send_dm_motors(enable_state) 可运行四路演示。
 */
/* CAN2：四个 DM4310，每台先按需补发使能，再发一帧控制指令。 */
static void can_send_dm_motors(CanDmEnableState enable_state[4])
{
    const uint32_t now = HAL_GetTick();

    for (uint8_t i = 0; i < 4U; i++)
    {
        CanDmEnableState *state = &enable_state[i];

        /* 首次发送、上次入队失败，或距离上次成功已满 100 ms。 */
        if (!state->queued || (uint32_t) (now - state->last_queued_ms) >= CAN_DM_ENABLE_RETRY_INTERVAL_MS)
        {
            const HAL_StatusTypeDef status = dm_motor_command(&fdcan2_tx_frame, &dm_4310_motor[i], MOTOR_ENABLE);
            state->queued                  = status == HAL_OK;
            if (state->queued)
            {
                state->last_queued_ms = now;
            }
        }

        /* 当前为零指令示例：位置、速度、Kp、Kd、力矩均为 0。
         * MIT 模式下 Kp/Kd 为 0，不构成位置保持；这组电机不受底盘拨杆控制。 */
        dm_motor_can_tx_message(&fdcan2_tx_frame, &dm_4310_motor[i], 0, 0, 0, 0, 0);
    }
}

#endif

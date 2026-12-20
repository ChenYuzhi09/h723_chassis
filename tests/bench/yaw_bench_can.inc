/* 2026-12-06 旧下板试车的任务、录波和调试请求分发，仅供主机回归。 */
#define YAW_CAPTURE_CAPACITY 2500U
#define YAW_CAPTURE_PERIOD_TICKS 2U
#define YAW_FOLLOW_CAPTURE_PERIOD_TICKS 5U

enum
{
    YAW_CAPTURE_ACTIVE     = 1U,
    YAW_CAPTURE_IMU_STALE  = 2U,
    YAW_CAPTURE_VISION     = 4U,
    YAW_CAPTURE_DEBUG      = 8U,
    YAW_CAPTURE_INERTIA_FF = 16U,
    YAW_CAPTURE_FOLLOW     = 32U,
};

typedef struct
{
    uint32_t time_ms;
    uint32_t cycle_count;
    uint32_t imu_rx_ms;
    uint32_t motor_rx_ms;
    float    target_deg;
    float    angle_deg;
    float    gyro_rad_s;
    float    torque_cmd_nm;
    float    torque_fb_nm;
    float    torque_pid_nm;
    float    torque_ff_nm;
    int16_t  stick;
    uint16_t flags;
    float    shaft_position_rad;
    float    chassis_yaw_rate_rad_s;
    float    chassis_target_rate_rad_s;
} YawCaptureSample;

_Static_assert(sizeof(YawCaptureSample) == 60U, "Unexpected Yaw capture record layout");

/* 非缓存 AXI SRAM。NOLOAD，只有 yaw_capture_count 以内的记录有效。 */
volatile YawCaptureSample yaw_capture_samples[YAW_CAPTURE_CAPACITY] __attribute__((section(".yaw_capture"), aligned(32)));
volatile uint32_t yaw_capture_count;
volatile uint32_t yaw_capture_cpu_hz;
volatile uint32_t yaw_capture_max_idle_cycles;
volatile uint32_t yaw_capture_max_recording_cycles;
volatile uint32_t yaw_capture_overrun_idle;
volatile uint32_t yaw_capture_overrun_recording;
static uint8_t yaw_capture_skip;
static uint8_t yaw_capture_period_ticks = YAW_CAPTURE_PERIOD_TICKS;

static void can_yaw_cycle(bool remote_selected, bool debug_selected, bool follow_ready, int16_t yaw_stick,
                          uint32_t *last_enable_ms, YawRelock *relock, YawCaptureSample *sample);

/* 2026-11-27 底盘静止时由首次手动打杆或调试试验触发，录满后供调试器读取。 */
static void yaw_capture_record(const YawCaptureSample *sample, bool chassis_still)
{
    const uint32_t count = yaw_capture_count;
    if (count >= YAW_CAPTURE_CAPACITY)
    {
        return;
    }

    if (count == 0U && (sample->flags & YAW_CAPTURE_DEBUG) == 0U)
    {
        const bool imu_ready = (sample->flags & (YAW_CAPTURE_ACTIVE | YAW_CAPTURE_VISION | YAW_CAPTURE_IMU_STALE)) == YAW_CAPTURE_ACTIVE;
        const bool motor_fresh = sample->motor_rx_ms != 0U && (uint32_t) (sample->time_ms - sample->motor_rx_ms) < MOTOR_TIMEOUT_MS;
        const bool stick_active = sample->stick < -REMOTE_STICK_DEADBAND || sample->stick > REMOTE_STICK_DEADBAND;
        if (!chassis_still || !imu_ready || !motor_fresh || !stick_active)
        {
            return;
        }
    }
    if (yaw_capture_skip != 0U)
    {
        --yaw_capture_skip;
        return;
    }
    yaw_capture_samples[count] = *sample;
#ifdef DWT
    __DMB();
#endif
    yaw_capture_count = count + 1U;
    yaw_capture_skip = yaw_capture_period_ticks - 1U;
}

/* 2026-11-18 每 1 ms 发送电机报文。CAN1 的遥控接收由中断处理。 */
void can_task(void *argument)
{
    uint32_t last_yaw_enable_ms = bsp_time_ms();
    YawRelock yaw_relock = { 0 };
    /* 2026-11-19 启动时先使能 Yaw，再周期发送 MIT 力矩。 */
    dm_motor_command(&fdcan2_tx_frame, &dm_yaw_motor, MOTOR_ENABLE);
    yaw_control_init();
    TickType_t last_wake = xTaskGetTickCount();

#ifdef DWT
    yaw_capture_cpu_hz = SystemCoreClock;
#endif
    for (;;)
    {
#ifdef DWT
        const uint32_t start_cycles = DWT->CYCCNT;
        const bool     timing_active = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
#endif
        RemoteInfo snapshot;
        remote_chassis_snapshot(&snapshot);
        const bool remote_online = remote_is_online(&snapshot);
        const uint8_t left = remote_get_switch(&snapshot, 0U);
        const uint8_t right = remote_get_switch(&snapshot, 1U);
        const VehicleMode remote_mode = vehicle_mode_select(left, right).vehicle_mode;
        const bool folded_follow = remote_mode == VEHICLE_FOLLOW_FOLDED;
        const bool drive_enabled = remote_online &&
                                   (folded_follow || remote_mode == VEHICLE_FOLLOW_EXTENDED ||
                                    remote_mode == VEHICLE_SPIN_EXTENDED || remote_mode == VEHICLE_SPIN_FOLDED);
        const bool       debug_selected = remote_online && left == VEHICLE_SWITCH_UP && right == VEHICLE_SWITCH_DOWN;
        const uint32_t   key = __get_PRIMASK();
        __disable_irq();
        const YawInput   input = yaw_input;
        __set_PRIMASK(key);
        const bool       pitch_debug_active = debug_selected && input.received && !input.imu_stale &&
            input.pitch_debug_active && (uint32_t)(bsp_time_ms() - input.last_update_ms) < YAW_INPUT_TIMEOUT_MS;
        const bool       pitch_debug_spin = pitch_debug_active && input.pitch_debug_spin && input.enabled;
        chassis.debug_spin_requested = pitch_debug_spin;
        const bool       follow_ready = debug_selected && chassis.measure.imu_valid &&
            (yaw_bench_debug.status == YAW_DEBUG_RUNNING || fabsf(chassis.measure.yaw_rate_rad_s) <= 0.15f) &&
            remote_get_stick_normalized(&snapshot, REMOTE_STICK_LEFT_X) == 0.0f &&
            remote_get_stick_normalized(&snapshot, REMOTE_STICK_LEFT_Y) == 0.0f &&
            remote_get_stick_normalized(&snapshot, REMOTE_STICK_RIGHT_X) == 0.0f &&
            remote_get_stick_normalized(&snapshot, REMOTE_STICK_RIGHT_Y) == 0.0f;
        YawCaptureSample sample;
        const uint32_t   capture_count   = yaw_capture_count;
        const bool       capture_pending = capture_count < YAW_CAPTURE_CAPACITY || debug_selected;
        const int16_t    yaw_stick       = remote_get_stick(&snapshot, REMOTE_STICK_RIGHT_X);
        /* 2026-12-08 原地档仅关闭四轮，Yaw 门控与正式控制任务保持一致。 */
        const bool yaw_enabled = drive_enabled || (remote_online && !debug_selected && (remote_mode == VEHICLE_STATIONARY_EXTENDED ||
                                                              remote_mode == VEHICLE_STATIONARY_FOLDED));
        can_yaw_cycle(yaw_enabled || pitch_debug_spin, debug_selected && !pitch_debug_active,
                      follow_ready, pitch_debug_spin ? 0 : yaw_stick, &last_yaw_enable_ms, &yaw_relock,
                      capture_pending ? &sample : NULL);
        can_send_chassis_output(drive_enabled ||
                                (pitch_debug_spin && chassis.output.debug_spin) ||
                                (chassis.debug_follow_requested && chassis.output.debug_follow));

        if (capture_pending)
        {
            const bool chassis_still = yaw_capture_count != 0U ||
                                       (folded_follow &&
                                        remote_get_stick_normalized(&snapshot, REMOTE_STICK_LEFT_X) == 0.0f &&
                                        remote_get_stick_normalized(&snapshot, REMOTE_STICK_LEFT_Y) == 0.0f);
            yaw_capture_record(&sample, chassis_still);
        }
#ifdef DWT
        if (timing_active)
        {
            const uint32_t     elapsed    = DWT->CYCCNT - start_cycles;
            const bool         recording  = yaw_capture_count != 0U && (capture_count < YAW_CAPTURE_CAPACITY || yaw_capture_count < YAW_CAPTURE_CAPACITY);
            volatile uint32_t *max_cycles = recording ? &yaw_capture_max_recording_cycles : &yaw_capture_max_idle_cycles;
            volatile uint32_t *overrun    = recording ? &yaw_capture_overrun_recording : &yaw_capture_overrun_idle;
            if (elapsed > *max_cycles)
            {
                *max_cycles = elapsed;
            }
            if (elapsed >= yaw_capture_cpu_hz / 1000U)
            {
                ++*overrun;
            }
        }
#endif
        vTaskDelayUntil(&last_wake, 1);
    }
}

/* 2026-12-04 调度 Yaw 周期，依次准备输入、处理重连、计算力矩和发送。 */
static void can_yaw_cycle(bool remote_selected, bool debug_selected, bool follow_ready, int16_t yaw_stick,
                          uint32_t *last_enable_ms, YawRelock *relock, YawCaptureSample *sample)
{
    const uint32_t key = __get_PRIMASK();
    __disable_irq();
    YawInput       input              = yaw_input;
    const uint8_t  motor_state        = dm_yaw_motor.data.state;
    const uint32_t feedback_ms        = dm_yaw_motor.data.last_update_ms;
    const float    feedback_torque    = sample != NULL ? dm_yaw_motor.data.torque : 0.0f;
    const float    motor_position_rad = debug_selected || sample != NULL ? dm_yaw_motor.data.position : 0.0f;
#ifdef DWT
    const uint32_t sample_cycles = sample != NULL ? DWT->CYCCNT : 0U;
#else
    const uint32_t sample_cycles = 0U;
#endif
    __set_PRIMASK(key);
    const uint32_t         now                  = bsp_time_ms();
    const float            direction            = chassis_calibration.gimbal_yaw_direction;
    const bool             valid_direction      = direction == 1.0f || direction == -1.0f;
    const bool             motor_fresh          = feedback_ms != 0U && (uint32_t) (now - feedback_ms) < MOTOR_TIMEOUT_MS;
    const bool             motor_disabled       = motor_state == 0U && motor_fresh;
    const bool motor_ready = motor_fresh && motor_state == 1U;
    const bool capture_available = yaw_capture_count == 0U || yaw_capture_count == YAW_CAPTURE_CAPACITY ||
                                   yaw_bench_mode == YAW_BENCH_DEBUG;
    const bool debug_motor_ready = debug_selected && capture_available && valid_direction && motor_ready;
    const YawBenchMode previous_source = yaw_bench_mode;
    const YawBenchMode source =
        yaw_control_prepare_input(&input, remote_selected, debug_motor_ready, follow_ready,
                                  motor_position_rad, chassis_calibration.gimbal_yaw_zero_rad,
                                  yaw_stick, now);
    const bool follow_active = source == YAW_BENCH_DEBUG && yaw_bench_debug.follow_step_deg != 0.0f;
    chassis.debug_follow_requested = follow_active;
    if (source == YAW_BENCH_DEBUG && previous_source != YAW_BENCH_DEBUG)
    {
        yaw_capture_skip = 0U;
        yaw_capture_period_ticks = follow_active ? YAW_FOLLOW_CAPTURE_PERIOD_TICKS : YAW_CAPTURE_PERIOD_TICKS;
        yaw_capture_count = 0U;
    }
    yaw_bench_mode = source;
    const bool yaw_allowed = source != YAW_BENCH_OFF && valid_direction;
    const bool remote_active = source == YAW_BENCH_REMOTE && yaw_allowed && input.enabled;
    can_send_yaw_status(yaw_relock_state_update(relock, &input, motor_ready, remote_active, now), false);
    if (input.relock_hold && source == YAW_BENCH_REMOTE)
    {
        input.target_rate_rad_s = 0.0f;
    }
    const bool recovery_wait = source == YAW_BENCH_REMOTE && relock->pending;
    const float output = yaw_control_update(&input, yaw_allowed && motor_ready && !recovery_wait, now);
    const float torque_nm = valid_direction ? output * direction : 0.0f;
    const bool retry_enable = motor_disabled && remote_active && yaw_control.status.input_online;
    can_send_yaw_output(torque_nm, retry_enable, now, last_enable_ms);
    if (sample != NULL)
    {
        *sample = (YawCaptureSample) {
            .time_ms       = now,
            .cycle_count   = sample_cycles,
            .imu_rx_ms     = input.last_update_ms,
            .motor_rx_ms   = feedback_ms,
            .target_deg    = input.target_deg,
            .angle_deg     = input.angle_deg,
            .gyro_rad_s    = input.gyro_rad_s,
            .torque_cmd_nm = torque_nm,
            .torque_fb_nm  = feedback_torque,
            .torque_pid_nm = valid_direction ? yaw_control.output.pid_nm * direction : 0.0f,
            .torque_ff_nm  = valid_direction ? yaw_bench_torque_ff_nm * direction : 0.0f,
            .stick         = yaw_stick,
            .flags         = (yaw_control.status.active ? YAW_CAPTURE_ACTIVE : 0U) | (input.imu_stale ? YAW_CAPTURE_IMU_STALE : 0U) | (input.vision ? YAW_CAPTURE_VISION : 0U) | (source == YAW_BENCH_DEBUG ? YAW_CAPTURE_DEBUG : 0U) | (source == YAW_BENCH_DEBUG && yaw_bench_debug.inertia_ff_enabled ? YAW_CAPTURE_INERTIA_FF : 0U) | (follow_active ? YAW_CAPTURE_FOLLOW : 0U),
            .shaft_position_rad       = motor_position_rad,
            .chassis_yaw_rate_rad_s   = chassis.measure.yaw_rate_rad_s,
            .chassis_target_rate_rad_s = chassis.target.wz_rad_s,
        };
    }
}

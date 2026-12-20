/* 2026-12-06 根据旧试车请求选择底盘调试动作，仅供主机回归。 */
static ChassisMode chassis_bench_mode_select(const ChassisInfo *state)
{
    if (state->debug_follow_requested)
    {
        return CHASSIS_MODE_FOLLOW;
    }
    return state->debug_spin_requested ? CHASSIS_MODE_SPIN : CHASSIS_MODE_OFF;
}

/* 2026-12-06 输出旧试车模式的底盘动作标志。 */
static void chassis_bench_output_update(ChassisInfo *state, bool debug_selected)
{
    state->output.debug_follow = debug_selected && state->mode == CHASSIS_MODE_FOLLOW;
    state->output.debug_spin = debug_selected && state->mode == CHASSIS_MODE_SPIN;
}

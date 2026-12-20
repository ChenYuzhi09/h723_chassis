#include <assert.h>
#include <float.h>
#include <math.h>
#include <string.h>
#include "pid.h"

/* 2026-11-27 验证 PID 兼容入口、可选抗饱和、完整复位和同周期异常输出。 */
int main(void)
{
    PidInfo pid = {0}, legacy = {0};
    PidParameter param = {.kp=2, .ki=1, .limit_integral=100, .limit_output=5};
    float array[7] = {2, 1, 0, 0, 0, 100, 5};
    pid_init_with_param(&pid, PID_POSITION, &param);
    pid_init(&legacy, PID_POSITION, array);
    for (unsigned i=0; i<5; ++i)
        assert(pid_calculate(&pid, 2, 0) == pid_calculate(&legacy, 2, 0));
    assert(pid.integral == 10);

    param.anti_windup = true;
    pid_init_with_param(&pid, PID_POSITION, &param);
    for (unsigned i=0; i<20; ++i)
        assert(pid_calculate(&pid, 2, 0) == 4);
    assert(pid.integral == 0);
    assert(pid_calculate(&pid, -2, 0) == -4);
    param.ki = -1;
    pid_init_with_param(&pid, PID_POSITION, &param);
    assert(pid_calculate(&pid, 2, 0) == 2);
    assert(pid.integral == 2);

    param.alpha = 0.5f;
    param.kd = 1;
    pid_init_with_param(&pid, PID_POSITION, &param);
    pid_calculate(&pid, 1, 0);
    pid_clear(&pid);
    assert(pid.integral == 0 && pid.output == 0);
    assert(!pid.dout_lpf.initialized && pid.dout_lpf.output == 0);
    assert(pid.param.anti_windup && pid.param.kp == 2);

    assert(pid_calculate(&pid, NAN, 0) == 0);
    assert(pid.error_handler.status == PID_CALC_NANINF);
    assert(pid.error_handler.error_count == 1);
    pid_init_with_param(&pid, PID_POSITION, &param);
    pid.param.kp = FLT_MAX;
    assert(pid_calculate(&pid, 2, 0) == 0);
    assert(pid.error_handler.status == PID_CALC_NANINF);
    param.limit_output = -1;
    pid_init_with_param(&pid, PID_POSITION, &param);
    assert(pid.error_handler.status == PID_FAILED_INIT);
    assert(pid_calculate(&pid, 1, 0) == 0);
    pid_init(NULL, PID_POSITION, array);
    pid_clear(NULL);
    assert(pid_calculate(NULL, 1, 0) == 0);
    return 0;
}

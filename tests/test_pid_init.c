#include <assert.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include "pid.h"

static PidParameter named_params(const float p[7])
{
    return (PidParameter){
        .kp = p[0], .ki = p[1], .kd = p[2], .alpha = p[3],
        .deadband = p[4], .limit_integral = p[5], .limit_output = p[6]
    };
}

static void check_params(const PidParameter *a, const PidParameter *b)
{
    assert(a->kp == b->kp && a->ki == b->ki && a->kd == b->kd);
    assert(a->alpha == b->alpha && a->deadband == b->deadband);
    assert(a->limit_integral == b->limit_integral && a->limit_output == b->limit_output);
}

static void check_state(const PidInfo *a, const PidInfo *b)
{
    check_params(&a->param, &b->param);
    assert(a->type == b->type);
    assert(a->error_handler.status == b->error_handler.status);
    assert(a->error_handler.error_count == b->error_handler.error_count);
    for (unsigned i = 0; i < 3; ++i) assert(a->err[i] == b->err[i]);
    assert(a->integral == b->integral && a->output == b->output);
    assert(a->pout == b->pout && a->iout == b->iout && a->dout == b->dout);
    assert(a->pid_param_init == b->pid_param_init);
    assert(a->pid_calc_clear == b->pid_calc_clear);
}

static void check_sequence(PidType type, float alpha)
{
    float p[7] = {13.0f, 0.1f, 0.5f, alpha, 0.2f, 10.0f, 100.0f};
    PidParameter config = named_params(p);
    PidInfo old = {0}, named = {0};
    pid_init(&old, type, p);
    pid_init_with_param(&named, type, &config);
    assert(named.error_handler.status == PID_ERROR_NONE);
    check_state(&old, &named);
    /* 初始化复制参数：后续修改源配置不影响控制器。 */
    config.kp = 999.0f;
    assert(named.param.kp == 13.0f);
    const float targets[] = {10, 10, -5, 0.1f, 1000, -1000, NAN, 2, INFINITY, 3};
    for (unsigned i = 0; i < sizeof(targets) / sizeof(targets[0]); ++i)
    {
        assert(pid_calculate(&old, targets[i], 0) == pid_calculate(&named, targets[i], 0));
        check_state(&old, &named);
    }
    /* 原数组回调在新入口初始化后仍可使用。 */
    p[0] = 2.0f;
    assert(named.pid_param_init(&named, p) == PID_ERROR_NONE);
    assert(named.param.kp == 2.0f);
    /* Debug 修改的运行参数直接用于计算。 */
    config = (PidParameter){.kp = 1, .limit_integral = 100, .limit_output = 100};
    pid_init_with_param(&named, PID_POSITION, &config);
    named.param.kp = 3;
    assert(pid_calculate(&named, 2, 0) == 6);
}

static void check_invalid(PidType type, float *bad)
{
    float valid[7] = {1, 1, 1, 0.5f, 0, 10, 100};
    PidInfo old = {0}, named = {0};
    pid_init(&old, PID_POSITION, valid);
    pid_init(&named, PID_POSITION, valid);
    (void)pid_calculate(&old, 5, 0);
    (void)pid_calculate(&named, 5, 0);
    old.error_handler.error_count = named.error_handler.error_count = 7;
    PidParameter previous = old.param;
    PidParameter config = bad ? named_params(bad) : (PidParameter){0};
    pid_init(&old, type, bad);
    pid_init_with_param(&named, type, bad ? &config : NULL);
    assert(old.error_handler.status == PID_FAILED_INIT);
    check_state(&old, &named);
    check_params(&named.param, &previous);
    assert(named.error_handler.error_count == 7);
    assert(named.output == 0 && named.integral == 0);
    assert(pid_calculate(&old, 5, 0) == 0);
    assert(pid_calculate(&named, 5, 0) == 0);
    pid_init_with_param(&named, PID_POSITION, &previous);
    assert(named.error_handler.status == PID_ERROR_NONE);
    assert(named.error_handler.error_count == 0);
}

int main(void)
{
    const float alphas[] = {0, 0.5f, 1};
    for (unsigned i = 0; i < 3; ++i)
    {
        check_sequence(PID_POSITION, alphas[i]);
        check_sequence(PID_VELOCITY, alphas[i]);
    }
    const float nonfinite[] = {NAN, INFINITY, -INFINITY};
    for (unsigned field = 0; field < 7; ++field)
        for (unsigned n = 0; n < 3; ++n)
        {
            float p[7] = {1, 1, 1, 0.5f, 0, 10, 100};
            p[field] = nonfinite[n];
            check_invalid(PID_POSITION, p);
        }
    for (unsigned field = 3; field < 7; ++field)
    {
        float p[7] = {1, 1, 1, 0.5f, 0, 10, 100};
        p[field] = -1;
        check_invalid(PID_POSITION, p);
    }
    float p[7] = {1, 1, 1, 1.1f, 0, 10, 100};
    check_invalid(PID_POSITION, p);
    p[3] = 0.5f;
    check_invalid(PID_TYPE_NONE, p);
    check_invalid(PID_TYPE_NUM, p);
    check_invalid(PID_POSITION, NULL);
    pid_init(NULL, PID_POSITION, p);
    pid_init_with_param(NULL, PID_POSITION, NULL);
    puts("PID named/array initialization, validation, copy and runtime tuning passed");
    return 0;
}

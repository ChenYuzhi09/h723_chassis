#ifndef ALGORITHM_CLAMP_H
#define ALGORITHM_CLAMP_H

/* 返回限制在 [minimum, maximum] 内的值；要求 minimum <= maximum。
 * 不修改调用方变量，调用方须接收返回值。NaN 输入原样返回，异常检查由调用方负责。 */
static inline float clamp_float(float value, float minimum, float maximum)
{
    if (value > maximum)
    {
        return maximum;
    }
    if (value < minimum)
    {
        return minimum;
    }
    return value;
}

#endif

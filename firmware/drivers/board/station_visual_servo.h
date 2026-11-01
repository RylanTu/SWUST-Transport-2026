#ifndef STATION_VISUAL_SERVO_H
#define STATION_VISUAL_SERVO_H
#include <math.h>

/* 通用三维雅可比求解器：列依次为前后 mm、横向 mm、实测 IMU 角度。
 * 用带主元选择的消元法求 J·step = -error；退化或非有限输入返回 0。
 * 这是数学接口，不代表正式到站流程启用视觉定角；实际控制由调用方决定。 */
static int station_visual_solve(float jac[3][3], const float error[3], float step[3])
{
    float a[3][4];
    unsigned i, j, k;
    for (i = 0; i < 3; i++)
    {
        if (!isfinite(error[i]))
            return 0;
        for (j = 0; j < 3; j++)
        {
            if (!isfinite(jac[i][j]))
                return 0;
            a[i][j] = jac[i][j];
        }
        a[i][3] = -error[i];
    }
    for (i = 0; i < 3; i++)
    {
        unsigned pivot = i;
        float scale;
        for (j = i + 1; j < 3; j++)
            if (fabsf(a[j][i]) > fabsf(a[pivot][i]))
                pivot = j;
        if (fabsf(a[pivot][i]) < .0001f)
            return 0;
        for (k = i; k < 4; k++)
        {
            float t = a[i][k];
            a[i][k] = a[pivot][k];
            a[pivot][k] = t;
        }
        scale = a[i][i];
        for (k = i; k < 4; k++)
            a[i][k] /= scale;
        for (j = 0; j < 3; j++)
            if (j != i)
            {
                scale = a[j][i];
                for (k = i; k < 4; k++)
                    a[j][k] -= scale * a[i][k];
            }
    }
    for (i = 0; i < 3; i++)
    {
        step[i] = a[i][3];
        if (!isfinite(step[i]))
            return 0;
    }
    return 1;
}

static int station_visual_decode(const volatile unsigned char packet[15], float error[3])
{
    /* 三个连续的“符号 + 四位数字”字段：U/V 为 0.1 px，倾角为 0.01°。 */
    unsigned i, j;
    for (i = 0; i < 3; i++)
    {
        unsigned value = 0;
        if (packet[5 * i] != '+' && packet[5 * i] != '-')
            return 0;
        for (j = 1; j < 5; j++)
        {
            unsigned char c = packet[5 * i + j];
            if (c < '0' || c > '9')
                return 0;
            value = value * 10 + c - '0';
        }
        error[i] =
            (packet[5 * i] == '-' ? -(float)value : (float)value) / (i == 2 ? 100.0f : 10.0f);
    }
    return 1;
}
#endif

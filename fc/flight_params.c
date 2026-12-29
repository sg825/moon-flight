// Read-only queries and validated, disarmed-only tuning for the ground station.
#include "flight_control.h"
#include <math.h>
#include <rtthread.h>
#include <stdio.h>
#include <stdlib.h>

/* 与 tools/station_link.py 的 rate_packet 对应。使用 ASCII 数字和定点数，
 * 不允许符号、空白或科学计数法。解析、除法、回执均在调度锁之外。 */
static bool parse_rates(const char *packet, float values[10])
{
    if (!packet)
        return false;
    unsigned sum = 0, cumulative = 0;
    const char *p = packet;
    for (unsigned field = 0; field < 12; ++field)
    {
        unsigned value = 0;
        const unsigned width = field < 10 ? 5 : 3;
        for (unsigned digit = 0; digit < width; ++digit)
        {
            unsigned char c = (unsigned char)*p++;
            if (c < '0' || c > '9')
                return false;
            value = value * 10U + (c - '0');
            if (field < 10)
            {
                sum = (sum + c) & 0xffU;
                cumulative = (cumulative + sum) & 0xffU;
            }
        }
        if (field < 9)
        {
            if (value > 32767U)
                return false;
            values[field] = value / 10000.0f;
        }
        else if (field == 9)
        {
            if (value < 1U || value > 2000U)
                return false;
            values[9] = (float)value;
        }
        else if (value != (field == 10 ? sum : cumulative))
            return false;
    }
    return *p == '\0';
}

/* 控制线程负责解锁和读取 PID。一次调度临界区覆盖解锁检查和所有写入。
 * 旧命令仅提供其中一个参数组，NULL 表示该组保持原值。 */
static void apply_rates(const char *name, const float *kp, const float *ki,
                        const float *kd, const float *limit)
{
    pid_controller_t *axes[] = {&g_flight_control.pid_rate_roll,
                                &g_flight_control.pid_rate_pitch,
                                &g_flight_control.pid_rate_yaw};
    rt_enter_critical();
    if (g_flight_control.armed)
    {
        rt_exit_critical();
        rt_kprintf("Rejected: disarm before tuning\n");
        return;
    }
    for (unsigned i = 0; i < 3; ++i)
    {
        if (kp) axes[i]->kp = kp[i];
        if (ki) axes[i]->ki = ki[i];
        if (kd) axes[i]->kd = kd[i];
        if (limit) axes[i]->limit = *limit;
    }
    if (limit) rate_limit_max = *limit;
    rt_exit_critical();
    rt_kprintf("Updated %s\n", name);
}

static void fc_rates(int argc, char **argv)
{
    float values[10];
    if (argc != 2 || !argv || !parse_rates(argv[1], values))
    {
        rt_kprintf("Rejected: invalid fc_rates\n");
        return;
    }
    apply_rates("fc_rates", values, values + 3, values + 6, values + 9);
}

static bool parse_param(const char *text, float *value, float low, float high)
{
    char *end;
    float v = strtof(text, &end);
    if (end == text || *end || !isfinite(v) || v < low || v > high)
        return false;
    *value = v;
    return true;
}

static void set_param(int argc, char **argv, unsigned term)
{
    float values[3];
    unsigned count = term == 3 ? 1 : 3;
    if (argc != (int)count + 1)
        goto invalid;
    for (unsigned i = 0; i < count; ++i)
        if (!parse_param(argv[i+1], &values[i], term == 3 ? 1 : 0,
                         term == 3 ? 2000.0f : 3.2767f))
            goto invalid;
    if (term == 3 && values[0] != floorf(values[0]))
        goto invalid;

    const float *groups[4] = {NULL, NULL, NULL, NULL};
    groups[term] = values;
    apply_rates(argv[0], groups[0], groups[1], groups[2], groups[3]);
    return;
invalid:
    rt_kprintf("Rejected: invalid %s\n", argv[0]);
}

static void fc_set_rate_kp(int n, char **v) { set_param(n, v, 0); }
static void fc_set_rate_ki(int n, char **v) { set_param(n, v, 1); }
static void fc_set_rate_kd(int n, char **v) { set_param(n, v, 2); }
static void fc_set_rate_limit(int n, char **v) { set_param(n, v, 3); }

static void fc_show_rate_params(void)
{
    const char *names[] = {"Roll", "Pitch", "Yaw"};
    const pid_controller_t *axes[] = {&g_flight_control.pid_rate_roll,
                                       &g_flight_control.pid_rate_pitch,
                                       &g_flight_control.pid_rate_yaw};
    char line[96];
    rt_kprintf("Rate Limit: %d deg/s\n", (int)rate_limit_max);
    for (unsigned i = 0; i < 3; ++i)
    {
        snprintf(line, sizeof(line), "%s: Kp=%.4f, Ki=%.4f, Kd=%.4f\n", names[i],
                 axes[i]->kp, axes[i]->ki, axes[i]->kd);
        rt_kprintf("%s", line);
    }
}
MSH_CMD_EXPORT(fc_show_rate_params, Show rate PID and limit);
MSH_CMD_EXPORT(fc_rates, Set all rate parameters with checksum while disarmed);
MSH_CMD_EXPORT(fc_set_rate_kp, Set disarmed rate Kp);
MSH_CMD_EXPORT(fc_set_rate_ki, Set disarmed rate Ki);
MSH_CMD_EXPORT(fc_set_rate_kd, Set disarmed rate Kd);
MSH_CMD_EXPORT(fc_set_rate_limit, Set disarmed rate limit);

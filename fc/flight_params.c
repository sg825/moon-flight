// Read-only queries and validated, disarmed-only tuning for the ground station.
#include "flight_control.h"
#include <math.h>
#include <rtthread.h>
#include <stdio.h>
#include <stdlib.h>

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

    rt_enter_critical();
    if (g_flight_control.armed)
    {
        rt_exit_critical();
        rt_kprintf("Rejected: disarm before tuning\n");
        return;
    }
    pid_controller_t *axes[] = {&g_flight_control.pid_rate_roll,
                                &g_flight_control.pid_rate_pitch,
                                &g_flight_control.pid_rate_yaw};
    for (unsigned i = 0; i < 3; ++i)
    {
        if (term == 0) axes[i]->kp = values[i];
        if (term == 1) axes[i]->ki = values[i];
        if (term == 2) axes[i]->kd = values[i];
        if (term == 3) axes[i]->limit = values[0];
    }
    if (term == 3) rate_limit_max = values[0];
    rt_exit_critical();
    rt_kprintf("Updated %s\n", argv[0]);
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
MSH_CMD_EXPORT(fc_set_rate_kp, Set disarmed rate Kp);
MSH_CMD_EXPORT(fc_set_rate_ki, Set disarmed rate Ki);
MSH_CMD_EXPORT(fc_set_rate_kd, Set disarmed rate Kd);
MSH_CMD_EXPORT(fc_set_rate_limit, Set disarmed rate limit);

/* Deterministic 4 kHz replay against the production controller. */
#include "flight_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

#define NEAR(a,b) assert(fabsf((a) - (b)) < 0.00001f)
static flight_control_t fc;

static void arm(void)
{
    flight_control_switches(&fc, true, -1000, -1000);
    flight_control_set_rc(&fc, 0, 0, 0, 0);
    flight_control_switches(&fc, true, 1000, -1000);
    assert(fc.armed);
    flight_control_update(&fc);
}

static void refuse(float roll, float pitch, float yaw, float throttle,
                   float actual_roll, float actual_pitch, float actual_yaw)
{
    flight_control_init(&fc);
    flight_control_switches(&fc, true, -1000, -1000);
    flight_control_set_rc(&fc, roll, pitch, yaw, throttle);
    flight_control_set_attitude(&fc, actual_roll, actual_pitch, actual_yaw);
    flight_control_switches(&fc, true, 1000, -1000);
    assert(!fc.armed && !fc.arm_permitted);
    flight_control_update(&fc);
    for (unsigned i = 0; i < 4; ++i)
        assert(flight_motor_command(fc.motor[i], fc.armed) == 0);
    flight_control_set_rc(&fc, 0, 0, 0, 0);
    flight_control_set_attitude(&fc, 0, 0, 0);
    flight_control_switches(&fc, true, 1000, -1000);
    assert(!fc.armed);
    arm();
}

static void arm_checks(void)
{
    for (int sign = -1; sign <= 1; sign += 2)
    {
        const float stick = sign * 51 * 0.001f;
        refuse(stick, 0, 0, 0, 0, 0, 0);
        refuse(0, stick, 0, 0, 0, 0, 0);
        refuse(0, 0, stick, 0, 0, 0, 0);
        refuse(0, 0, (float)sign, 0, 0, 0, 0);
        refuse(0, 0, 0, 0, sign * 25.01f, 0, 0);
        refuse(0, 0, 0, 0, 0, sign * 25.01f, 0);
        flight_control_switches(&fc, true, -1000, 0);
        const float edge = sign * 50 * 0.001f;
        flight_control_set_rc(&fc, edge, -edge, edge, 50 / 2000.0f);
        flight_control_set_attitude(&fc, sign * 25.0f, sign * -25.0f, 120);
        flight_control_switches(&fc, true, 1000, 0);
        assert(fc.armed);
    }
    refuse(0, 0, 0, 51 / 2000.0f, 0, 0, 0);
    refuse(0, 0, 0, 0, 0, 180, 0);
    refuse(0, 0, 0, 0, NAN, 0, 0);
    refuse(0, 0, 0, 0, 0, INFINITY, 0);
    refuse(0, 0, 0, 0, 0, 0, NAN);
    refuse(0, 0, NAN, 0, 0, 0, 0);
    flight_control_set_rc(&fc, 0, 0, 1, 0);
    flight_control_set_attitude(&fc, 30, 30, 0);
    flight_control_switches(&fc, true, 1000, -1000);
    flight_control_update(&fc);
    assert(fc.armed && fc.desired_rate_yaw == rate_limit_max);
    puts("PASS arm edge, centered sticks, attitude gate, re-arm and in-flight authority");
}

static void derivative_checks(void)
{
    flight_control_init(&fc);
    flight_control_set_pid(&fc, 1, 0, 0.0017f, 0, 0.0001f);
    arm();
    /* Raw CH1 from 992 to 1001 becomes 12/1000 at the controller. */
    flight_control_set_rc(&fc, 0.012f, 0, 0, 0.5f);
    flight_control_update(&fc);
    NEAR(fc.pid_rate_roll.output, 4.32f * 0.0017f);
    NEAR(fc.motor[0], 0.5f + 4.32f * 0.0017f);
    flight_control_set_gyro(&fc, 0.25f, 0, 0);
    flight_control_update(&fc);
    NEAR(fc.pid_rate_roll.output, 4.07f * 0.0017f - 0.1f);
    flight_control_set_mode(&fc, FLIGHT_MODE_ANGLE);
    flight_control_set_rc(&fc, 0, 0, 0, 0.5f);
    flight_control_update(&fc);
    NEAR(fc.pid_rate_roll.output, -0.25f * 0.0017f);
    flight_control_set_rc(&fc, 0.01f, 0, 0, 0.5f);
    for (int i = 0; i < 4; ++i)
        flight_control_update(&fc);
    NEAR(fc.desired_rate_roll, 0.45f * 14.0f);
    puts("PASS D on measurement, no stick or mode-change impulse");
}

static void integrator_checks(void)
{
    pid_controller_t *axes[] = {&fc.pid_rate_roll, &fc.pid_rate_pitch, &fc.pid_rate_yaw};
    for (int axis = 0; axis < 3; ++axis)
    for (int sign = -1; sign <= 1; sign += 2)
    {
        flight_control_init(&fc);
        pid_controller_t *pid = axes[axis];
        assert(pid->limit == 1.0f);
        flight_control_set_pid(&fc, 1, axis, pid->kp, 0.01f, 0);
        arm();
        float sticks[3] = {0};
        sticks[axis] = (float)sign;
        flight_control_set_rc(&fc, sticks[0], sticks[1], sticks[2], 0.5f);
        for (int i = 0; i < 4000; ++i)
            flight_control_update(&fc);
        NEAR(pid->sum, 0);
        flight_control_set_rc(&fc, 0, 0, 0, 0.5f);
        flight_control_update(&fc);
        for (int m = 0; m < 4; ++m)
            NEAR(fc.motor[m], 0.5f);
        flight_control_set_rc(&fc, -sticks[0], -sticks[1], -sticks[2], 0.5f);
        flight_control_update(&fc);
        assert(pid->output * sign < 0);
    }

    flight_control_init(&fc);
    flight_control_set_pid(&fc, 1, 0, 0, 0.01f, 0);
    arm();
    flight_control_set_rc(&fc, 1, 0, 0, 0.98f);
    for (int i = 0; i < 4000; ++i)
        flight_control_update(&fc);
    NEAR(fc.pid_rate_roll.sum, 0.02f);
    flight_control_set_rc(&fc, -1, 0, 1, 0.5f);
    for (int i = 0; i < 4000; ++i)
        flight_control_update(&fc);
    NEAR(fc.pid_rate_roll.sum, 0); /* unwind during yaw saturation */
    flight_control_set_rc(&fc, -1, 0, 0, 0);
    for (int i = 0; i < 4000; ++i)
        flight_control_update(&fc);
    NEAR(fc.pid_rate_roll.sum, -0.10f); /* 15% base - 5% motor idle */
    flight_control_inhibit(&fc);
    NEAR(fc.pid_rate_roll.sum, 0);

    /* All three axes try to raise RL with only 3% headroom. */
    for (int axis = 0; axis < 3; ++axis)
        flight_control_set_pid(&fc, 1, axis, 0, 1.0f, 0);
    arm();
    flight_control_set_rc(&fc, 1, 1, 1, 0.97f);
    for (int i = 0; i < 4000; ++i)
        flight_control_update(&fc);
    for (int axis = 0; axis < 3; ++axis)
        NEAR(axes[axis]->sum, 0.01f);
    NEAR(fc.motor[2], 1);
    puts("PASS three axes, both signs, saturation, shared headroom, idle, unwind and reset");
}

static void hold_checks(void)
{
    /* Check direction from the actual motor mix, independent of the PID signs. */
    static const int cardinal[4][2] = {{1,0},{0,1},{-1,0},{0,-1}};
    for (int heading = 0; heading < 4; ++heading)
    for (int target = 0; target < 4; ++target)
    {
        flight_control_init(&fc);
        arm();
        fc.heading_valid = fc.ekf_ready = true;
        fc.heading_deg = 90.0f * heading;
        const int *goal = cardinal[target];
        flight_control_set_position(&fc, (float)goal[0], (float)goal[1], 0);
        flight_control_set_mode(&fc, FLIGHT_MODE_HOLD);
        assert(fc.mode == FLIGHT_MODE_HOLD);
        flight_control_set_position(&fc, 0, 0, 0);
        flight_control_set_rc(&fc, 0, 0, 0, 0.5f);
        flight_control_update(&fc);
        const float *m = fc.motor; /* FL FR RL RR */
        const float forward = (m[2] + m[3]) - (m[0] + m[1]);
        const float right = (m[0] + m[2]) - (m[1] + m[3]);
        const int *nose = cardinal[heading];
        const int *side = cardinal[(heading + 1) % 4];
        const float north = forward * nose[0] + right * side[0];
        const float east = forward * nose[1] + right * side[1];
        assert(north * goal[0] + east * goal[1] > 0);
        NEAR(north * goal[1] - east * goal[0], 0);
    }
    puts("PASS HOLD motor correction towards target for 16 heading/target pairs");
}

int main(void)
{
    arm_checks();
    derivative_checks();
    integrator_checks();
    hold_checks();
    return 0;
}

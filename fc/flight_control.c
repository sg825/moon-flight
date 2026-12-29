#include "flight_control.h"
#include <math.h>
#include <string.h>

flight_control_t g_flight_control;
float rate_limit_max = 360.0f;
#define THROTTLE_MIN 0.15f
#define THROTTLE_MAX 1.0f
#define MOTOR_IDLE 0.05f
#define MAX_ANGLE 45.0f

// 限幅
static float constrain(float value, float min_val, float max_val)
{
    if (value > max_val)
        return max_val;
    if (value < min_val)
        return min_val;
    return value;
}

// 对测量值微分，避免摇杆阶跃产生脉冲。使用上拍积分，本拍在已知输出余量后积分。
static float pid_output(pid_controller_t *pid, float error, float current, float dt)
{
    const float derivative = pid->has_prev && pid->kd != 0 ? (pid->prev - current) / dt : 0.0f;
    const float raw = pid->kp * error + pid->sum + pid->kd * derivative;
    if (!isfinite(raw) || !isfinite(pid->ki))
        return NAN;
    pid->prev = current;
    pid->has_prev = true;
    pid->output = constrain(raw, -pid->limit, pid->limit);
    return pid->output;
}

static float pid_calculate(pid_controller_t *pid, float target, float current, float dt)
{
    const float error = target - current;
    const float output = pid_output(pid, error, current, dt);
    if (fabsf(output) < pid->limit || output * error < 0)
        pid->sum = constrain(pid->sum + pid->ki * dt * error, -pid->limit, pid->limit);
    return output;
}

// a、b 为该轴正向加力的电机，c、d 为减力的电机。基于混控后、裁剪前的
// 实际指令限制积分，包含其它轴、基准油门和解锁怠速。饱和时仍允许已有积分回零。
static void rate_integrate(pid_controller_t *pid, float delta, float total,
                           float a, float b, float c, float d)
{
    if (delta == 0)
        return;

    const bool positive = delta > 0;
    const float high = positive ? (a > b ? a : b) : (c > d ? c : d);
    const float low  = positive ? (c < d ? c : d) : (a < b ? a : b);
    const float up = THROTTLE_MAX - high;
    const float down = low - MOTOR_IDLE;
    float room = up < down ? up : down;
    if (room < 0)
        room = 0;
    // 多轴可能同时推高同一电机，按所需增量分配余量，防止重复占用。
    else if (room < total && fabsf(delta) < total)
        room *= fabsf(delta) / total;
    const float unwind = positive ? -pid->sum : pid->sum;
    if (room < unwind)
        room = unwind;
    const float max_i = (THROTTLE_MAX - MOTOR_IDLE) * 0.5f;
    pid->sum = constrain(pid->sum + constrain(delta, -room, room), -max_i, max_i);
}

// PID重置
static void pid_reset(pid_controller_t *pid)
{
    pid->has_prev = false;
    pid->sum    = 0.0f;
    pid->prev   = 0.0f;
    pid->output = 0.0f;
}

// PID初始化
static void pid_init(pid_controller_t *pid, float kp, float ki, float kd, float limit)
{
    pid->kp    = kp;
    pid->ki    = ki;
    pid->kd    = kd;
    pid->limit = limit;
    pid_reset(pid);
}

void flight_control_init(flight_control_t *fc)
{
    // 清零结构体
    memset(fc, 0, sizeof(flight_control_t));

    // 默认模式
    fc->mode      = FLIGHT_MODE_ACRO;
    fc->prev_mode = FLIGHT_MODE_ACRO;

    // 初始化PID参数
    // 角度环
    pid_init(&fc->pid_angle_roll, 14.0f, 0.005f, 0.01f, MAX_ANGLE);
    pid_init(&fc->pid_angle_pitch, 14.0f, 0.005f, 0.01f, MAX_ANGLE);
    pid_init(&fc->pid_angle_yaw, 0.00f, 0.0f, 0.0f, MAX_ANGLE);

    // 角速度环
    pid_init(&fc->pid_rate_roll, 0.0017f, 0.0f, 0.0f, FC_RATE_OUTPUT_MAX);
    pid_init(&fc->pid_rate_pitch, 0.0017f, 0.0f, 0.0f, FC_RATE_OUTPUT_MAX);
    pid_init(&fc->pid_rate_yaw, 0.0025f, 0.0f, 0.0f, FC_RATE_OUTPUT_MAX);

    // 水平误差转为机体角度修正，增益和角度上限需在实际机型上验证。
    pid_init(&fc->pid_pos_n, 1.0f, 0, 0, 5.0f);
    pid_init(&fc->pid_pos_e, 1.0f, 0, 0, 5.0f);
    pid_init(&fc->pid_alt, 1.0f, 0, 0, 0.3f);
}

static void reset_loops(flight_control_t *fc)
{
    pid_reset(&fc->pid_angle_roll);
    pid_reset(&fc->pid_angle_pitch);
    pid_reset(&fc->pid_angle_yaw);
    pid_reset(&fc->pid_rate_roll);
    pid_reset(&fc->pid_rate_pitch);
    pid_reset(&fc->pid_rate_yaw);
    pid_reset(&fc->pid_alt);
    pid_reset(&fc->pid_pos_n);
    pid_reset(&fc->pid_pos_e);
    fc->altitude_compensation = fc->roll_trim = fc->pitch_trim = 0;
    fc->angle_div = fc->position_div = 0;
    fc->desired_rate_roll = fc->desired_rate_pitch = fc->desired_rate_yaw = 0;
}

void flight_control_inhibit(flight_control_t *fc)
{
    if (fc->armed)
        reset_loops(fc);
    fc->armed = fc->arm_permitted = false;
    fc->mode = FLIGHT_MODE_ACRO;
    fc->rc_throttle = 0;
    memset(fc->motor, 0, sizeof(fc->motor));
}

static bool hold_ready(const flight_control_t *fc)
{
    return fc->ekf_ready && fc->heading_valid && isfinite(fc->heading_deg)
        && isfinite(fc->pos_n) && isfinite(fc->pos_e) && isfinite(fc->pos_alt);
}

void flight_control_set_mode(flight_control_t *fc, flight_mode_t mode)
{
    if ((unsigned)mode >= FLIGHT_MODE_MAX)
        return;
    if (mode == FLIGHT_MODE_HOLD)
    {
        if (!fc->armed || !hold_ready(fc) || fc->hold_inhibited)
        {
            fc->hold_inhibited = true;
            mode = FLIGHT_MODE_ANGLE;
        }
    }
    else
        fc->hold_inhibited = false;
    if (mode == fc->mode)
        return;
    fc->prev_mode = fc->mode;
    fc->mode = mode;
    reset_loops(fc);
    if (mode == FLIGHT_MODE_HOLD)
    {
        fc->desired_pos_n = fc->pos_n;
        fc->desired_pos_e = fc->pos_e;
        fc->desired_alt = fc->pos_alt;
    }
}

void flight_control_switches(flight_control_t *fc, bool valid, int16_t arm, int16_t mode)
{
    if (!valid || arm <= 500)
    {
        flight_control_inhibit(fc);
        fc->arm_permitted = valid && arm < -500;
        return;
    }
    if (!fc->armed)
    {
        // 仅解锁沿要求摇杆回中和机身近水平。拒绝后须重新拨低再拨高。
        const float center = FC_ARM_CENTER_MAX * 0.001f;
        const float throttle_max = (1000 + FC_ARM_THROTTLE_MAX) / 2000.0f;
        if (!fc->arm_permitted || mode > 500 ||
            !(fc->rc_throttle >= 0 && fc->rc_throttle <= throttle_max &&
              fabsf(fc->rc_roll) <= center && fabsf(fc->rc_pitch) <= center &&
              fabsf(fc->rc_yaw) <= center &&
              fabsf(fc->actual_roll) <= FC_ARM_ANGLE_MAX_DEG &&
              fabsf(fc->actual_pitch) <= FC_ARM_ANGLE_MAX_DEG && isfinite(fc->actual_yaw)))
        {
            flight_control_inhibit(fc);
            return;
        }
        fc->arm_permitted = false;
        fc->armed = true;
        reset_loops(fc);
    }
    flight_control_set_mode(fc, mode < -500 ? FLIGHT_MODE_ACRO :
                                mode > 500 ? FLIGHT_MODE_HOLD : FLIGHT_MODE_ANGLE);
}

void flight_control_update(flight_control_t *fc)
{
    if (!fc->armed)
    {
        memset(fc->motor, 0, sizeof(fc->motor));
        return;
    }
    if (!isfinite(fc->actual_roll) || !isfinite(fc->actual_pitch) || !isfinite(fc->actual_yaw)
        || !isfinite(fc->gyro_roll) || !isfinite(fc->gyro_pitch) || !isfinite(fc->gyro_yaw)
        || !isfinite(fc->rc_throttle) || !isfinite(fc->rc_roll)
        || !isfinite(fc->rc_pitch) || !isfinite(fc->rc_yaw)
        || (unsigned)fc->mode >= FLIGHT_MODE_MAX)
    {
        flight_control_inhibit(fc);
        return;
    }
    if (fc->mode == FLIGHT_MODE_HOLD && !hold_ready(fc))
        flight_control_set_mode(fc, FLIGHT_MODE_HOLD); // 退出并锁存，直至模式开关复位

    const float dt = 0.00025f, dt_angle = 0.001f, dt_pos = 0.004f;
    bool angle_update = fc->angle_div == 0;
    bool pos_update = fc->position_div == 0;
    fc->angle_div = (fc->angle_div + 1) % 4;
    fc->position_div = (fc->position_div + 1) % 16;
    if (fc->mode == FLIGHT_MODE_HOLD && pos_update)
    {
        const float n = pid_calculate(&fc->pid_pos_n, fc->desired_pos_n, fc->pos_n, dt_pos);
        const float e = pid_calculate(&fc->pid_pos_e, fc->desired_pos_e, fc->pos_e, dt_pos);
        const float yaw = fc->heading_deg * 0.01745329252f;
        const float c = cosf(yaw), s = sinf(yaw);
        fc->roll_trim = e*c - n*s;
        // 正俯仰修正减前、加后，机头下压，向机头方向加速。
        fc->pitch_trim = n*c + e*s;
        fc->altitude_compensation = pid_calculate(&fc->pid_alt, fc->desired_alt, fc->pos_alt, dt_pos);
    }
    // 根据模式处理
    switch (fc->mode)
    {
    case FLIGHT_MODE_ACRO:
        // Acro模式：直接使用遥控器输入作为角速度目标
        fc->desired_rate_roll  = fc->rc_roll * rate_limit_max;
        fc->desired_rate_pitch = fc->rc_pitch * rate_limit_max;
        fc->desired_rate_yaw   = fc->rc_yaw * rate_limit_max;
        break;

    case FLIGHT_MODE_ANGLE:
    case FLIGHT_MODE_HOLD:
    {
        // 只有姿态环更新时刻才计算姿态环PID
        if (angle_update)
        {
            // 角度限幅
            float cmd_roll  = constrain(fc->rc_roll * MAX_ANGLE + fc->roll_trim, -MAX_ANGLE, MAX_ANGLE);
            float cmd_pitch = constrain(fc->rc_pitch * MAX_ANGLE + fc->pitch_trim, -MAX_ANGLE, MAX_ANGLE);

            // 角度环PID（目标角度 -> 期望角速度）
            fc->desired_rate_roll  = pid_calculate(&fc->pid_angle_roll, cmd_roll, fc->actual_roll, dt_angle);
            fc->desired_rate_pitch = pid_calculate(&fc->pid_angle_pitch, cmd_pitch, fc->actual_pitch, dt_angle);

            fc->desired_rate_yaw = fc->rc_yaw * rate_limit_max; // Yaw保持Rate模式
        }
    }
    break;
    }

    // 角速度环PID（期望角速度 -> 电机混合）
    const float roll_error = fc->desired_rate_roll - fc->gyro_roll;
    const float pitch_error = fc->desired_rate_pitch - fc->gyro_pitch;
    const float yaw_error = fc->desired_rate_yaw - fc->gyro_yaw;
    const float pid_roll  = pid_output(&fc->pid_rate_roll, roll_error, fc->gyro_roll, dt);
    const float pid_pitch = pid_output(&fc->pid_rate_pitch, pitch_error, fc->gyro_pitch, dt);
    const float pid_yaw   = pid_output(&fc->pid_rate_yaw, yaw_error, fc->gyro_yaw, dt);

    // 电机混合（X型布局）
    float throttle = constrain(fc->rc_throttle, THROTTLE_MIN, THROTTLE_MAX);

    // 叠加高度补偿（Hold模式下）
    if (fc->mode == FLIGHT_MODE_HOLD)
    {
        throttle += fc->altitude_compensation;
        throttle = constrain(throttle, THROTTLE_MIN, THROTTLE_MAX);
    }

    // X型布局:
    //   FL(0)   FR(1)
    //       ^
    //       |
    //   RL(2)   RR(3)
    fc->motor[0] = throttle + pid_roll - pid_pitch - pid_yaw; // FL
    fc->motor[1] = throttle - pid_roll - pid_pitch + pid_yaw; // FR
    fc->motor[2] = throttle + pid_roll + pid_pitch + pid_yaw; // RL
    fc->motor[3] = throttle - pid_roll + pid_pitch - pid_yaw; // RR

    const float dr = fc->pid_rate_roll.ki * dt * roll_error;
    const float dp = fc->pid_rate_pitch.ki * dt * pitch_error;
    const float dy = fc->pid_rate_yaw.ki * dt * yaw_error;
    const float total = fabsf(dr) + fabsf(dp) + fabsf(dy);
    if (total > 0)
    {
        const float *m = fc->motor;
        rate_integrate(&fc->pid_rate_roll, dr, total, m[0], m[2], m[1], m[3]);
        rate_integrate(&fc->pid_rate_pitch, dp, total, m[2], m[3], m[0], m[1]);
        rate_integrate(&fc->pid_rate_yaw, dy, total, m[1], m[2], m[0], m[3]);
    }

    for (int i = 0; i < 4; ++i)
    {
        if (!isfinite(fc->motor[i]))
        {
            flight_control_inhibit(fc);
            return;
        }
        fc->motor[i] = constrain(fc->motor[i], 0, 1);
    }
}

void flight_control_set_rc(flight_control_t *fc,
                           float roll, float pitch,
                           float yaw, float throttle)
{
    fc->rc_roll     = roll;
    fc->rc_pitch    = pitch;
    fc->rc_yaw      = yaw;
    fc->rc_throttle = throttle;
}

void flight_control_set_attitude(flight_control_t *fc,
                                 float roll, float pitch, float yaw)
{
    fc->actual_roll  = roll;
    fc->actual_pitch = pitch;
    fc->actual_yaw   = yaw;
}

void flight_control_set_gyro(flight_control_t *fc,
                             float roll, float pitch, float yaw)
{
    fc->gyro_roll  = roll;
    fc->gyro_pitch = pitch;
    fc->gyro_yaw   = yaw;
}

void flight_control_set_position(flight_control_t *fc,
                                 float north, float east, float alt)
{
    fc->pos_n   = north;
    fc->pos_e   = east;
    fc->pos_alt = alt;

}

void flight_control_get_motor(flight_control_t *fc, float *motor)
{
    for (int i = 0; i < 4; i++)
    {
        motor[i] = fc->motor[i];
    }
}

void flight_control_set_pid(flight_control_t *fc, int type, int axis,
                            float kp, float ki, float kd)
{
    pid_controller_t *pid = NULL;

    // 选择PID组
    if (type == 0)
    { // angle
        if (axis == 0)
            pid = &fc->pid_angle_roll;
        else if (axis == 1)
            pid = &fc->pid_angle_pitch;
        else if (axis == 2)
            pid = &fc->pid_angle_yaw;
    }
    else if (type == 1)
    { // rate
        if (axis == 0)
            pid = &fc->pid_rate_roll;
        else if (axis == 1)
            pid = &fc->pid_rate_pitch;
        else if (axis == 2)
            pid = &fc->pid_rate_yaw;
    }
    else if (type == 2)
    { // pos
        if (axis == 0)
            pid = &fc->pid_pos_n;
        else if (axis == 1)
            pid = &fc->pid_pos_e;
    }

    if (pid && !fc->armed && isfinite(kp) && isfinite(ki) && isfinite(kd)
        && kp >= 0 && ki >= 0 && kd >= 0
        && (type != 1 || (kp <= 3.2767f && ki <= 3.2767f && kd <= 3.2767f)))
    {
        pid->kp = kp;
        pid->ki = ki;
        pid->kd = kd;
    }
}

// 电机输出转换：将0-1映射到DSHOT throttle值
// armed: 1 = 解锁, 0 = 锁定
uint16_t flight_motor_command(float motor_value, bool armed)
{
    // 锁定状态：发送0（电机停止）
    if (!armed || !isfinite(motor_value) || motor_value < 0 || motor_value > 1)
    {
        return 0; // DSHOT_CMD_MOTOR_STOP
    }

    // 解锁状态
    // 5%油门怠速 = 0.05 * (2047-48) + 48 ≈ 148
    if (motor_value < MOTOR_IDLE)
    {
        motor_value = MOTOR_IDLE;
    }

    // DSHOT范围: 48 = min throttle, 2047 = max throttle
    // 映射 0-1 -> 48-2047
    uint16_t dshot_value = (uint16_t)(motor_value * (2047 - 48) + 48);
    if (dshot_value > 2047)
        dshot_value = 2047;

    return dshot_value;
}

#include "position_ekf.h"
#include "bz121.h"
#include <math.h>
#include <string.h>

#define DEG_TO_RAD 0.0174532925f
#define METRES_PER_E7 0.011132f

/* 局部匀速模型，保留对角方差。气压高度独立于水平定位初始化。 */
void position_ekf_init(position_ekf_t *ekf, float init_lat, float init_lon)
{
    memset(ekf, 0, sizeof(*ekf));
    ekf->ref_lat = init_lat;
    ekf->ref_lon = init_lon;
    ekf->P[0] = ekf->P[1] = 100.0f;
    ekf->P[2] = ekf->P[3] = 10.0f;
    ekf->P[4] = 10.0f;
    ekf->q_pos = 0.1f;
    ekf->q_vel = 1.0f;
    ekf->r_gps_pos = 5.0f;
    ekf->r_gps_vel = 2.0f;
    ekf->r_baro = 2.0f;
}

void position_ekf_reset(position_ekf_t *ekf)
{
    position_ekf_init(ekf, 0.0f, 0.0f);
}

static bool finite_state(const position_ekf_t *ekf)
{
    if (!isfinite(ekf->pos_n) || !isfinite(ekf->pos_e) ||
        !isfinite(ekf->vel_n) || !isfinite(ekf->vel_e) || !isfinite(ekf->baro_alt))
        return false;
    for (int i = 0; i < 5; ++i)
        if (!isfinite(ekf->P[i]) || ekf->P[i] < 0.0f)
            return false;
    return true;
}

void position_ekf_predict(position_ekf_t *ekf, float dt)
{
    if (!isfinite(dt) || dt < 0.0f || dt >= GPS_MAX_AGE_MS * 0.001f || !finite_state(ekf))
    {
        position_ekf_reset(ekf);
        return;
    }
    if (ekf->baro_valid)
        ekf->P[4] += 0.01f * dt;
    if (!ekf->gps_valid)
        return;
    ekf->pos_n += ekf->vel_n * dt;
    ekf->pos_e += ekf->vel_e * dt;
    ekf->P[0] += ekf->P[2] * dt * dt + ekf->q_pos * dt;
    ekf->P[1] += ekf->P[3] * dt * dt + ekf->q_pos * dt;
    ekf->P[2] += ekf->q_vel * dt;
    ekf->P[3] += ekf->q_vel * dt;
}

static bool correct(float *state, float *variance, float measurement, float noise)
{
    float divisor = *variance + noise;
    if (!isfinite(measurement) || !isfinite(noise) || noise <= 0.0f ||
        !isfinite(divisor) || divisor <= 0.0f)
        return false;
    float gain = *variance / divisor;
    *state += gain * (measurement - *state);
    *variance = gain * noise;
    return isfinite(*state) && isfinite(*variance);
}

void position_ekf_update_gps(position_ekf_t *ekf, int32_t lat, int32_t lon,
                             float vel_n, float vel_e, uint16_t pdop)
{
    if (!pdop || pdop > GPS_PDOP_MAX || !isfinite(vel_n) || !isfinite(vel_e) ||
        lat < -900000000 || lat > 900000000 || lon < -1800000000 || lon > 1800000000)
    {
        ekf->gps_valid = 0;
        return;
    }
    if (!finite_state(ekf))
    {
        position_ekf_reset(ekf);
        return;
    }
    if (!ekf->initialized)
    {
        ekf->ref_lat_e7 = lat;
        ekf->ref_lon_e7 = lon;
        ekf->ref_lat = lat * 1.0e-7f;
        ekf->ref_lon = lon * 1.0e-7f;
        ekf->initialized = 1;
    }

    /* 先对整型经纬度求差，避免大数转换成 float 丢掉亚米级位移。 */
    int64_t dlon = (int64_t)lon - ekf->ref_lon_e7;
    if (dlon > 1800000000LL) dlon -= 3600000000LL;
    if (dlon < -1800000000LL) dlon += 3600000000LL;
    float north = (lat - ekf->ref_lat_e7) * METRES_PER_E7;
    float east = (float)dlon * METRES_PER_E7 * cosf(ekf->ref_lat * DEG_TO_RAD);
    if (!ekf->gps_valid)
    {
        ekf->pos_n = north;
        ekf->pos_e = east;
        ekf->vel_n = vel_n;
        ekf->vel_e = vel_e;
        ekf->P[0] = ekf->P[1] = 100.0f;
        ekf->P[2] = ekf->P[3] = 10.0f;
        ekf->gps_valid = 1;
        return;
    }
    float noise = ekf->r_gps_pos * (pdop * 0.01f);
    float speed_noise = ekf->r_gps_vel * (pdop * 0.01f);
    if (!correct(&ekf->pos_n, &ekf->P[0], north, noise) ||
        !correct(&ekf->pos_e, &ekf->P[1], east, noise) ||
        !correct(&ekf->vel_n, &ekf->P[2], vel_n, speed_noise) ||
        !correct(&ekf->vel_e, &ekf->P[3], vel_e, speed_noise))
        position_ekf_reset(ekf);
}

void position_ekf_update_baro(position_ekf_t *ekf, float altitude)
{
    if (!isfinite(altitude))
    {
        ekf->baro_valid = 0;
        return;
    }
    if (!ekf->baro_valid)
    {
        ekf->baro_alt = altitude;
        ekf->P[4] = 10.0f;
        ekf->baro_valid = 1;
    }
    else if (!correct(&ekf->baro_alt, &ekf->P[4], altitude, ekf->r_baro))
        position_ekf_reset(ekf);
}

void position_ekf_get_position(position_ekf_t *ekf, float *north, float *east, float *alt)
{
    if (north) *north = ekf->gps_valid ? ekf->pos_n : 0.0f;
    if (east) *east = ekf->gps_valid ? ekf->pos_e : 0.0f;
    if (alt) *alt = ekf->baro_valid ? ekf->baro_alt : 0.0f;
}

void position_ekf_get_velocity(position_ekf_t *ekf, float *vel_n, float *vel_e)
{
    if (vel_n) *vel_n = ekf->gps_valid ? ekf->vel_n : 0.0f;
    if (vel_e) *vel_e = ekf->gps_valid ? ekf->vel_e : 0.0f;
}

bool position_ekf_ready(position_ekf_t *ekf)
{
    return ekf->initialized && ekf->gps_valid && ekf->baro_valid && finite_state(ekf);
}

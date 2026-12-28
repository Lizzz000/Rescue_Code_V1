#include "dm_motor_drv.h"
#include <math.h>
#include <string.h>

static uint16_t dm_mode_to_id(uint8_t mode)
{
    switch (mode)
    {
        case mit_mode: return MIT_MODE;
        case pos_mode: return POS_MODE;
        case spd_mode: return SPD_MODE;
        case psi_mode: return PSI_MODE;
        default:       return MIT_MODE;
    }
}

static float dm_safe_limit(float val, float fallback)
{
    return (isfinite(val) && (val > 0.0f)) ? val : fallback;
}

void dm_motor_enable(hcan_t *hcan, motor_t *motor)
{
    enable_motor_mode(hcan, motor->id, dm_mode_to_id(motor->ctrl.mode));
}

void dm_motor_disable(hcan_t *hcan, motor_t *motor)
{
    disable_motor_mode(hcan, motor->id, dm_mode_to_id(motor->ctrl.mode));
    dm_motor_clear_para(motor);
}

void dm_motor_ctrl_send(hcan_t *hcan, motor_t *motor)
{
    switch (motor->ctrl.mode)
    {
        case mit_mode:
            mit_ctrl(hcan, motor, motor->id,
                     motor->ctrl.pos_set, motor->ctrl.vel_set,
                     motor->ctrl.kp_set, motor->ctrl.kd_set, motor->ctrl.tor_set);
            break;
        case pos_mode:
            pos_ctrl(hcan, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set);
            break;
        case spd_mode:
            spd_ctrl(hcan, motor->id, motor->ctrl.vel_set);
            break;
        case psi_mode:
            psi_ctrl(hcan, motor->id,
                     motor->ctrl.pos_set, motor->ctrl.vel_set, motor->ctrl.cur_set);
            break;
        default:
            break;
    }
}

void dm_motor_clear_para(motor_t *motor)
{
    motor->ctrl.kd_set  = 0.0f;
    motor->ctrl.kp_set  = 0.0f;
    motor->ctrl.pos_set = 0.0f;
    motor->ctrl.vel_set = 0.0f;
    motor->ctrl.tor_set = 0.0f;
    motor->ctrl.cur_set = 0.0f;
}

void dm_motor_clear_err(hcan_t *hcan, motor_t *motor)
{
    clear_err(hcan, motor->id, dm_mode_to_id(motor->ctrl.mode));
}

void dm_motor_save_zero(hcan_t *hcan, motor_t *motor)
{
    save_pos_zero(hcan, motor->id, dm_mode_to_id(motor->ctrl.mode));
}

void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
{
    const float pmax = dm_safe_limit(motor->tmp.PMAX, DM_H3510_PMAX);
    const float vmax = dm_safe_limit(motor->tmp.VMAX, DM_H3510_VMAX);
    const float tmax = dm_safe_limit(motor->tmp.TMAX, DM_H3510_TMAX);

    motor->para.id    = (int)(rx_data[0] & 0x0FU);
    motor->para.state = (int)(rx_data[0] >> 4U);
    motor->para.p_int = ((int)rx_data[1] << 8) | (int)rx_data[2];
    motor->para.v_int = ((int)rx_data[3] << 4) | ((int)rx_data[4] >> 4);
    motor->para.t_int = (((int)rx_data[4] & 0x0F) << 8) | (int)rx_data[5];
    motor->para.pos   = uint_to_float(motor->para.p_int, -pmax, pmax, 16);
    motor->para.vel   = uint_to_float(motor->para.v_int, -vmax, vmax, 12);
    motor->para.tor   = uint_to_float(motor->para.t_int, -tmax, tmax, 12);
    motor->para.Tmos  = (float)rx_data[6];
    motor->para.Tcoil = (float)rx_data[7];
}

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    const float span = x_max - x_min;

    if (!isfinite(x_float) || !isfinite(span) || !(span > 0.0f) || (bits <= 0) || (bits > 30))
    {
        return 0;
    }
    const int max_int = (int)((1U << bits) - 1U);
    if (x_float <= x_min) {return 0;}
    if (x_float >= x_max) {return max_int;}
    /* 浮点尾数不足以精确表示所有高位宽上界，舍入后再限幅。 */
    const int code = (int)(((x_float - x_min) / span) * (float)max_int + 0.5f);
    return code > max_int ? max_int : code;
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    const float span = x_max - x_min;
    const float offset = x_min;
    int clamped = x_int;

    if ((bits <= 0) || (bits > 30) || !isfinite(span) || !(span > 0.0f))
    {
        return offset;
    }
    const int max_int = (int)((1U << bits) - 1U);
    if (clamped < 0)
    {
        clamped = 0;
    }
    else if (clamped > max_int)
    {
        clamped = max_int;
    }

    return ((float)clamped) * span / ((float)max_int) + offset;
}

uint8_t enable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    uint16_t id = (uint16_t)(motor_id + mode_id);
    return canx_send_data(hcan, id, data, 8);
}

uint8_t disable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    uint16_t id = (uint16_t)(motor_id + mode_id);
    return canx_send_data(hcan, id, data, 8);
}

void save_pos_zero(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    uint16_t id = (uint16_t)(motor_id + mode_id);
    canx_send_data(hcan, id, data, 8);
}

void clear_err(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
    uint16_t id = (uint16_t)(motor_id + mode_id);
    canx_send_data(hcan, id, data, 8);
}

uint8_t mit_ctrl(hcan_t *hcan, motor_t *motor, uint16_t motor_id,
                 float pos, float vel, float kp, float kd, float tor)
{
    if (!hcan || !motor || !isfinite(pos) || !isfinite(vel) || !isfinite(kp) ||
        !isfinite(kd) || !isfinite(tor)) {return 1U;}
    uint8_t data[8];
    uint16_t id = (uint16_t)(motor_id + MIT_MODE);
    const float pmax = dm_safe_limit(motor->tmp.PMAX, DM_H3510_PMAX);
    const float vmax = dm_safe_limit(motor->tmp.VMAX, DM_H3510_VMAX);
    const float tmax = dm_safe_limit(motor->tmp.TMAX, DM_H3510_TMAX);

    uint16_t pos_tmp = (uint16_t)float_to_uint(pos, -pmax, pmax, 16);
    uint16_t vel_tmp = (uint16_t)float_to_uint(vel, -vmax, vmax, 12);
    uint16_t kp_tmp  = (uint16_t)float_to_uint(kp, KP_MIN, KP_MAX, 12);
    uint16_t kd_tmp  = (uint16_t)float_to_uint(kd, KD_MIN, KD_MAX, 12);
    uint16_t tor_tmp = (uint16_t)float_to_uint(tor, -tmax, tmax, 12);

    data[0] = (uint8_t)(pos_tmp >> 8);
    data[1] = (uint8_t)(pos_tmp & 0xFF);
    data[2] = (uint8_t)(vel_tmp >> 4);
    data[3] = (uint8_t)(((vel_tmp & 0x0F) << 4) | (kp_tmp >> 8));
    data[4] = (uint8_t)(kp_tmp & 0xFF);
    data[5] = (uint8_t)(kd_tmp >> 4);
    data[6] = (uint8_t)(((kd_tmp & 0x0F) << 4) | (tor_tmp >> 8));
    data[7] = (uint8_t)(tor_tmp & 0xFF);

    return canx_send_data(hcan, id, data, 8);
}

void pos_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel)
{
    if (!isfinite(pos) || !isfinite(vel)) {return;}
    uint16_t id = (uint16_t)(motor_id + POS_MODE);
    uint8_t data[8];

    memcpy(&data[0], &pos, 4U);
    memcpy(&data[4], &vel, 4U);

    canx_send_data(hcan, id, data, 8);
}

uint8_t spd_ctrl(hcan_t *hcan, uint16_t motor_id, float vel)
{
    if (!isfinite(vel)) {return 1U;}
    uint16_t id = (uint16_t)(motor_id + SPD_MODE);
    uint8_t data[4];

    memcpy(&data[0], &vel, 4U);

    return canx_send_data(hcan, id, data, 4);
}

void psi_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel, float cur)
{
    if (!isfinite(pos) || !isfinite(vel) || !isfinite(cur)) {return;}
    uint16_t id = (uint16_t)(motor_id + PSI_MODE);
    uint8_t data[8];
    float v = vel;
    float c = cur;
    uint16_t u16_vel;
    uint16_t u16_cur;

    if (v < 0.0f) v = 0.0f;
    if (v > 100.0f) v = 100.0f;
    if (c < 0.0f) c = 0.0f;
    if (c > 1.0f) c = 1.0f;

    u16_vel = (uint16_t)(v * 100.0f + 0.5f);
    u16_cur = (uint16_t)(c * 10000.0f + 0.5f);

    memcpy(&data[0], &pos, 4U);
    data[4] = (uint8_t)(u16_vel & 0xFFU);
    data[5] = (uint8_t)((u16_vel >> 8) & 0xFFU);
    data[6] = (uint8_t)(u16_cur & 0xFFU);
    data[7] = (uint8_t)((u16_cur >> 8) & 0xFFU);

    canx_send_data(hcan, id, data, 8);
}

static uint8_t send_register(uint16_t id, uint8_t *data, uint8_t length)
{
    dm_motor_mark_reg_pending(id, data[2], data[3]);
    if (canx_send_data(&hcan1, 0x7FF, data, length) != 0U)
    {
        dm_motor_mark_reg_pending(id, 0U, 0U);
        return 1U;
    }
    return 0U;
}

uint8_t read_motor_data(uint16_t id, uint8_t rid)
{
    uint8_t can_id_l = (uint8_t)(id & 0xFFU);
    uint8_t can_id_h = (uint8_t)((id >> 8) & 0x07U);
    uint8_t data[4] = {can_id_l, can_id_h, 0x33, rid};

    return send_register(id, data, sizeof(data));
}

uint8_t read_motor_ctrl_fbdata(uint16_t id)
{
    uint8_t can_id_l = (uint8_t)(id & 0xFFU);
    uint8_t can_id_h = (uint8_t)((id >> 8) & 0x07U);
    uint8_t data[4] = {can_id_l, can_id_h, 0xCC, 0x00};

    return canx_send_data(&hcan1, 0x7FF, data, 4);
}

uint8_t write_motor_data(uint16_t id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3)
{
    uint8_t can_id_l = (uint8_t)(id & 0xFFU);
    uint8_t can_id_h = (uint8_t)((id >> 8) & 0x07U);
    uint8_t data[8] = {can_id_l, can_id_h, 0x55, rid, d0, d1, d2, d3};

    return send_register(id, data, sizeof(data));
}

uint8_t save_motor_data(uint16_t id, uint8_t rid)
{
    uint8_t can_id_l = (uint8_t)(id & 0xFFU);
    uint8_t can_id_h = (uint8_t)((id >> 8) & 0x07U);
    uint8_t data[4] = {can_id_l, can_id_h, 0xAA, 0x01};
    (void)rid;

    return send_register(id, data, sizeof(data));
}

__attribute__((weak)) void dm_motor_mark_reg_pending(uint16_t id, uint8_t cmd, uint8_t rid)
{
    (void)id;
    (void)cmd;
    (void)rid;
}

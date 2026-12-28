#include "dm_motor_ctrl.h"
#include <math.h>
#include <string.h>

motor_t motor[num];

/* 单核上 CAN1_RX0 是唯一生产者，只写当前槽。主循环先一次切换槽号，
 * 再按到达顺序解析上一槽，避免中断修改正在使用的反馈和寄存器状态。 */
typedef struct
{
    uint32_t stamp_ms;
    uint16_t id;
    uint8_t dlc;
    uint8_t enable_epoch;
    uint8_t data[8];
} MotorRxFrame;

typedef struct
{
    MotorRxFrame frames[16]; /* 1 Mbps 下足以容纳一拍内的完整三轮回包和寄存器应答 */
    unsigned count;
    uint8_t overflow;
} MotorRxBatch;

static volatile MotorRxBatch rx_batches[2];
static volatile unsigned rx_active;
static volatile uint8_t enable_epoch;

void dm_motor_init(void)
{
    uint8_t i;

    memset(motor, 0, sizeof(motor));
    rx_active = 0U;
    enable_epoch = 0U;
    for (i = 0U; i < 2U; ++i)
    {
        rx_batches[i].count = 0U;
        rx_batches[i].overflow = 0U;
    }

    /*
     * User-confirmed 3x DM-H3510 layout on CAN1 (1 Mbps):
     *   Motor1 (MOTOR_REAR)        : CAN_ID 0x01, MST_ID 0x11
     *   Motor2 (MOTOR_FRONT_RIGHT) : CAN_ID 0x02, MST_ID 0x12
     *   Motor3 (MOTOR_FRONT_LEFT)  : CAN_ID 0x03, MST_ID 0x13
     */
    motor[Motor1].id     = 0x01;
    motor[Motor1].mst_id = 0x11;

    motor[Motor2].id     = 0x02;
    motor[Motor2].mst_id = 0x12;

    motor[Motor3].id     = 0x03;
    motor[Motor3].mst_id = 0x13;

    for (i = 0U; i < num; ++i)
    {
        motor[i].tmp.read_flag = 1U;
        motor[i].ctrl.mode     = mit_mode;
        motor[i].ctrl.pos_set  = 0.0f;
        motor[i].ctrl.vel_set  = 0.0f;
        motor[i].ctrl.kp_set   = 0.0f;
        motor[i].ctrl.kd_set   = 0.0f;
        motor[i].ctrl.tor_set  = 0.0f;
        motor[i].ctrl.cur_set  = 0.0f;
        motor[i].tmp.PMAX      = DM_H3510_PMAX;
        motor[i].tmp.VMAX      = DM_H3510_VMAX;
        motor[i].tmp.TMAX      = DM_H3510_TMAX;
    }
}

void dm_motor_mark_reg_pending(uint16_t id, uint8_t cmd, uint8_t rid)
{
    uint8_t i;
    for (i = 0U; i < num; ++i)
    {
        if (motor[i].id == id)
        {
            motor[i].tmp.pending_reg_cmd = cmd;
            motor[i].tmp.pending_reg_id  = rid;
            motor[i].tmp.write_flag = (cmd == 0x55U);
            motor[i].tmp.save_flag = (cmd == 0xAAU);
            return;
        }
    }
}

void read_all_motor_data(motor_t *m)
{
    switch (m->tmp.read_flag)
    {
        case  1: read_motor_data(m->id, RID_UV_VALUE); break;
        case  2: read_motor_data(m->id, RID_KT_VALUE); break;
        case  3: read_motor_data(m->id, RID_OT_VALUE); break;
        case  4: read_motor_data(m->id, RID_OC_VALUE); break;
        case  5: read_motor_data(m->id, RID_ACC);      break;
        case  6: read_motor_data(m->id, RID_DEC);      break;
        case  7: read_motor_data(m->id, RID_MAX_SPD);  break;
        case  8: read_motor_data(m->id, RID_MST_ID);   break;
        case  9: read_motor_data(m->id, RID_ESC_ID);   break;
        case 10: read_motor_data(m->id, RID_TIMEOUT);  break;
        case 11: read_motor_data(m->id, RID_CMODE);    break;
        case 12: read_motor_data(m->id, RID_DAMP);     break;
        case 13: read_motor_data(m->id, RID_INERTIA);  break;
        case 14: read_motor_data(m->id, RID_HW_VER);   break;
        case 15: read_motor_data(m->id, RID_SW_VER);   break;
        case 16: read_motor_data(m->id, RID_SN);       break;
        case 17: read_motor_data(m->id, RID_NPP);      break;
        case 18: read_motor_data(m->id, RID_RS);       break;
        case 19: read_motor_data(m->id, RID_LS);       break;
        case 20: read_motor_data(m->id, RID_FLUX);     break;
        case 21: read_motor_data(m->id, RID_GR);       break;
        case 22: read_motor_data(m->id, RID_PMAX);     break;
        case 23: read_motor_data(m->id, RID_VMAX);     break;
        case 24: read_motor_data(m->id, RID_TMAX);     break;
        case 25: read_motor_data(m->id, RID_I_BW);     break;
        case 26: read_motor_data(m->id, RID_KP_ASR);   break;
        case 27: read_motor_data(m->id, RID_KI_ASR);   break;
        case 28: read_motor_data(m->id, RID_KP_APR);   break;
        case 29: read_motor_data(m->id, RID_KI_APR);   break;
        case 30: read_motor_data(m->id, RID_OV_VALUE); break;
        case 31: read_motor_data(m->id, RID_GREF);     break;
        case 32: read_motor_data(m->id, RID_DETA);     break;
        case 33: read_motor_data(m->id, RID_V_BW);     break;
        case 34: read_motor_data(m->id, RID_IQ_CL);    break;
        case 35: read_motor_data(m->id, RID_VL_CL);    break;
        case 36: read_motor_data(m->id, RID_CAN_BR);   break;
        case 37: read_motor_data(m->id, RID_SUB_VER);  break;
        case 38: read_motor_data(m->id, RID_U_OFF);    break;
        case 39: read_motor_data(m->id, RID_V_OFF);    break;
        case 40: read_motor_data(m->id, RID_K1);       break;
        case 41: read_motor_data(m->id, RID_K2);       break;
        case 42: read_motor_data(m->id, RID_M_OFF);    break;
        case 43: read_motor_data(m->id, RID_DIR);      break;
        case 44: read_motor_data(m->id, RID_P_M);      break;
        case 45: read_motor_data(m->id, RID_X_OUT);    break;
        default: break;
    }
}

void receive_motor_data(motor_t *m, uint8_t *data)
{
    float_type_u y;
    uint8_t cmd;
    uint8_t rid;

    if ((m == NULL) || (data == NULL))
    {
        return;
    }

    cmd = data[2];
    rid = data[3];

    if (cmd == 0xAAU)
    {
        m->tmp.save_flag = 0U;
        return;
    }

    if ((cmd != 0x33U) && (cmd != 0x55U))
    {
        return;
    }

    y.b_val[0] = data[4];
    y.b_val[1] = data[5];
    y.b_val[2] = data[6];
    y.b_val[3] = data[7];

    if (cmd == 0x55U)
    {
        m->tmp.write_flag = 0U;
    }

    switch (rid)
    {
        case RID_UV_VALUE: m->tmp.UV_Value = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  2; break;
        case RID_KT_VALUE: m->tmp.KT_Value = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  3; break;
        case RID_OT_VALUE: m->tmp.OT_Value = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  4; break;
        case RID_OC_VALUE: m->tmp.OC_Value = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  5; break;
        case RID_ACC:      m->tmp.ACC      = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  6; break;
        case RID_DEC:      m->tmp.DEC      = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  7; break;
        case RID_MAX_SPD:  m->tmp.MAX_SPD  = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  8; break;
        case RID_MST_ID:   m->tmp.MST_ID   = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  9; break;
        case RID_ESC_ID:   m->tmp.ESC_ID   = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 10; break;
        case RID_TIMEOUT:  m->tmp.TIMEOUT  = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 11; break;
        case RID_CMODE:    m->tmp.cmode    = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 12; break;
        case RID_DAMP:     m->tmp.Damp     = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 13; break;
        case RID_INERTIA:  m->tmp.Inertia  = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 14; break;
        case RID_HW_VER:   m->tmp.hw_ver   = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 15; break;
        case RID_SW_VER:   m->tmp.sw_ver   = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 16; break;
        case RID_SN:       m->tmp.SN       = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 17; break;
        case RID_NPP:      m->tmp.NPP      = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 18; break;
        case RID_RS:       m->tmp.Rs       = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 19; break;
        case RID_LS:       m->tmp.Ls       = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 20; break;
        case RID_FLUX:     m->tmp.Flux     = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 21; break;
        case RID_GR:       m->tmp.Gr       = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 22; break;
        case RID_PMAX:
            if (isfinite(y.f_val) && (y.f_val > 0.0f)) m->tmp.PMAX = y.f_val;
            if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 23;
            break;
        case RID_VMAX:
            if (isfinite(y.f_val) && (y.f_val > 0.0f)) m->tmp.VMAX = y.f_val;
            if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 24;
            break;
        case RID_TMAX:
            if (isfinite(y.f_val) && (y.f_val > 0.0f)) m->tmp.TMAX = y.f_val;
            if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 25;
            break;
        case RID_I_BW:     m->tmp.I_BW     = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 26; break;
        case RID_KP_ASR:   m->tmp.KP_ASR   = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 27; break;
        case RID_KI_ASR:   m->tmp.KI_ASR   = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 28; break;
        case RID_KP_APR:   m->tmp.KP_APR   = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 29; break;
        case RID_KI_APR:   m->tmp.KI_APR   = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 30; break;
        case RID_OV_VALUE: m->tmp.OV_Value = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 31; break;
        case RID_GREF:     m->tmp.GREF     = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 32; break;
        case RID_DETA:     m->tmp.Deta     = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 33; break;
        case RID_V_BW:     m->tmp.V_BW     = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 34; break;
        case RID_IQ_CL:    m->tmp.IQ_cl    = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 35; break;
        case RID_VL_CL:    m->tmp.VL_cl    = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 36; break;
        case RID_CAN_BR:   m->tmp.can_br   = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 37; break;
        case RID_SUB_VER:  m->tmp.sub_ver  = y.u_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 38; break;
        case RID_U_OFF:    m->tmp.u_off    = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 39; break;
        case RID_V_OFF:    m->tmp.v_off    = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 40; break;
        case RID_K1:       m->tmp.k1       = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 41; break;
        case RID_K2:       m->tmp.k2       = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 42; break;
        case RID_M_OFF:    m->tmp.m_off    = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 43; break;
        case RID_DIR:      m->tmp.dir      = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 44; break;
        case RID_P_M:      m->tmp.p_m      = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag = 45; break;
        case RID_X_OUT:    m->tmp.x_out    = y.f_val; if (cmd == 0x33U && m->tmp.read_flag) m->tmp.read_flag =  0; break;
        default: break;
    }
}

const motor_t *get_dm_motor_point(uint8_t i)
{
    if (i >= num)
    {
        return NULL;
    }
    return &motor[i];
}

motor_t *dm_motor_get(motor_num idx)
{
    if (idx >= num)
    {
        return NULL;
    }
    return &motor[idx];
}

void dm_motor_enable_all(hcan_t *hcan)
{
    uint8_t i;
    for (i = 0U; i < num; ++i)
    {
        dm_motor_enable(hcan, &motor[i]);
    }
}

void dm_motor_disable_all(hcan_t *hcan)
{
    uint8_t i;
    for (i = 0U; i < num; ++i)
    {
        dm_motor_disable(hcan, &motor[i]);
    }
}

void dm_motor_clear_err_all(hcan_t *hcan)
{
    uint8_t i;
    for (i = 0U; i < num; ++i)
    {
        dm_motor_clear_err(hcan, &motor[i]);
    }
}

void dm_motor_ctrl_send_all(hcan_t *hcan)
{
    uint8_t i;
    for (i = 0U; i < num; ++i)
    {
        dm_motor_ctrl_send(hcan, &motor[i]);
    }
}

void dm_motor_set_mit(motor_num idx, float pos, float vel, float kp, float kd, float tor)
{
    if (idx >= num)
    {
        return;
    }
    motor[idx].ctrl.mode    = mit_mode;
    motor[idx].ctrl.pos_set = pos;
    motor[idx].ctrl.vel_set = vel;
    motor[idx].ctrl.kp_set  = kp;
    motor[idx].ctrl.kd_set  = kd;
    motor[idx].ctrl.tor_set = tor;
}

void dm_motor_set_vel(motor_num idx, float vel)
{
    if (idx >= num)
    {
        return;
    }
    motor[idx].ctrl.mode    = spd_mode;
    motor[idx].ctrl.vel_set = vel;
}

void dm_motor_set_pos_vel(motor_num idx, float pos, float vel)
{
    if (idx >= num)
    {
        return;
    }
    motor[idx].ctrl.mode    = pos_mode;
    motor[idx].ctrl.pos_set = pos;
    motor[idx].ctrl.vel_set = vel;
}

void dm_motor_set_psi(motor_num idx, float pos, float vel, float cur)
{
    if (idx >= num)
    {
        return;
    }
    motor[idx].ctrl.mode    = psi_mode;
    motor[idx].ctrl.pos_set = pos;
    motor[idx].ctrl.vel_set = vel;
    motor[idx].ctrl.cur_set = cur;
}

void dm_motor_begin_enable(void)
{
    /* 三帧使能都发出后划界。换槽后、发出前收到的旧帧仍可用于诊断，
     * 但不能作为此次使能的确认。每个原始帧至多保留到下一拍。 */
    ++enable_epoch;
    for (unsigned i = 0U; i < num; ++i) {motor[i].para.after_enable = 0U;}
}

static void decode_frame(motor_t *m, uint8_t *rx_data, uint8_t dlc, uint32_t now_tick,
                         uint8_t received_epoch)
{
    if ((m == NULL) || (rx_data == NULL) || (dlc < 4U))
    {
        return;
    }

    if (m->tmp.pending_reg_cmd != 0U)
    {
        const uint8_t id_l = (uint8_t)(m->id & 0xFFU);
        const uint8_t id_h = (uint8_t)((m->id >> 8) & 0x07U);

        if (rx_data[0] == id_l && rx_data[1] == id_h &&
            (rx_data[2] == 0x33U || rx_data[2] == 0x55U || rx_data[2] == 0xAAU))
        {
            /* 读写应答 8 字节，Flash 保存应答 4 字节。过期或错 RID 的应答
             * 不得被误当成新的在线、速度或使能反馈。 */
            const uint8_t expected_len = rx_data[2] == 0xAAU ? 4U : 8U;
            if (dlc == expected_len && rx_data[2] == m->tmp.pending_reg_cmd &&
                rx_data[3] == m->tmp.pending_reg_id)
            {
                if (dlc == sizeof(m->tmp.last_reg_ack))
                {
                    memcpy(m->tmp.last_reg_ack, rx_data, sizeof(m->tmp.last_reg_ack));
                    m->tmp.last_reg_ack_ms = now_tick;
                }
                receive_motor_data(m, rx_data);
                m->tmp.pending_reg_cmd = 0U;
            }
            return;
        }
    }

    if (dlc != 8U || (rx_data[0] & 0x0FU) != m->id)
    {
        return;
    }

    /* 完整的重复应答可能与失能轮速帧同长同 ID。短时逐字节比对，
     * 不能只按位置低字节 0x33/0x55 排除真实反馈。 */
    if (m->tmp.last_reg_ack[2] && now_tick - m->tmp.last_reg_ack_ms <= DM_MOTOR_OFFLINE_MS &&
        memcmp(rx_data, m->tmp.last_reg_ack, sizeof(m->tmp.last_reg_ack)) == 0)
    {
        return;
    }
    dm_motor_fbdata(m, rx_data);
    m->para.rx_cnt++;
    m->para.last_rx_tick = now_tick;
    m->para.online = 1U;
    m->para.after_enable = (received_epoch == enable_epoch);
}

void dm_motor_rx_frame(motor_t *m, uint8_t *rx_data, uint8_t dlc, uint32_t now_tick)
{
    decode_frame(m, rx_data, dlc, now_tick, enable_epoch);
}

void dm_motor_poll_online(uint32_t now_tick)
{
    uint8_t i;
    for (i = 0U; i < num; ++i)
    {
        if ((motor[i].para.online != 0U) &&
            ((uint32_t)(now_tick - motor[i].para.last_rx_tick) > DM_MOTOR_OFFLINE_MS))
        {
            motor[i].para.online = 0U;
        }
    }
}

void can1_rx_callback(uint32_t now_ms)
{
    MotorRxFrame frame = {.stamp_ms = now_ms, .enable_epoch = enable_epoch};
    frame.dlc = canx_receive(&hcan1, &frame.id, frame.data);
    if (frame.dlc != 4U && frame.dlc != 8U) {return;}

    volatile MotorRxBatch *batch = &rx_batches[rx_active];
    const unsigned n = batch->count;
    if (n >= sizeof(batch->frames) / sizeof(batch->frames[0]))
    {
        batch->overflow = 1U;
        return;
    }
    batch->frames[n] = frame;
    batch->count = n + 1U;
}

void dm_motor_process_rx(void)
{
    const unsigned take = rx_active;
    rx_active = take ^ 1U;
    volatile MotorRxBatch *batch = &rx_batches[take];
    if (batch->overflow)
    {
        /* 不使用截断批次刷新在线状态，寄存器请求沿用原超时重试。 */
        for (unsigned i = 0U; i < num; ++i) {motor[i].para.online = 0U;}
        batch->overflow = 0U;
    }
    else
    {
        for (unsigned k = 0U; k < batch->count; ++k)
        {
            MotorRxFrame frame = batch->frames[k];
            for (unsigned i = 0U; i < num; ++i)
            {
                if (frame.id == motor[i].mst_id)
                {
                    decode_frame(&motor[i], frame.data, frame.dlc, frame.stamp_ms, frame.enable_epoch);
                    break;
                }
            }
        }
    }
    batch->count = 0U;
}

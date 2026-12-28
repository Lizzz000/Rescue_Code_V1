#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bsp_can.h"
#include "dm_motor_drv.h"
#include "dm_motor_ctrl.h"

/* Minimal mock CAN bus for host unit testing */
hcan_t hcan1;

static uint16_t g_tx_id[8];
static uint8_t  g_tx_data[8][8];
static uint32_t g_tx_len[8];
static uint32_t g_tx_count = 0U;
static uint8_t g_tx_fail;

static uint16_t g_rx_id = 0U;
static uint8_t  g_rx_data[8];
static uint8_t  g_rx_dlc = 0U;

static void mock_tx_reset(void)
{
    g_tx_count = 0U;
    memset(g_tx_id, 0, sizeof(g_tx_id));
    memset(g_tx_data, 0, sizeof(g_tx_data));
    memset(g_tx_len, 0, sizeof(g_tx_len));
}

static void mock_rx_irq(uint16_t std_id, const uint8_t *data, uint8_t dlc, uint32_t now)
{
    g_rx_id = std_id;
    g_rx_dlc = dlc;
    assert(dlc <= sizeof(g_rx_data));
    memset(g_rx_data, 0, sizeof(g_rx_data));
    memcpy(g_rx_data, data, dlc);
    can1_rx_callback(now);
}

static void mock_inject_rx(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    mock_rx_irq(std_id, data, dlc, 0U);
    dm_motor_process_rx();
}

uint8_t canx_send_data(hcan_t *hcan, uint16_t id, uint8_t *data, uint32_t len)
{
    (void)hcan;
    assert(len <= 8U);
    if (g_tx_count < 8U)
    {
        g_tx_id[g_tx_count] = id;
        g_tx_len[g_tx_count] = len;
        memcpy(g_tx_data[g_tx_count], data, len);
    }
    g_tx_count++;
    return g_tx_fail;
}

uint8_t canx_receive(hcan_t *hcan, uint16_t *rec_id, uint8_t *buf)
{
    (void)hcan;
    *rec_id = g_rx_id;
    memcpy(buf, g_rx_data, g_rx_dlc);
    return g_rx_dlc;
}

static int near_f(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void test_init_and_limits(void)
{
    dm_motor_init();

    assert(motor[Motor1].id == 0x01U && motor[Motor1].mst_id == 0x11U);
    assert(motor[Motor2].id == 0x02U && motor[Motor2].mst_id == 0x12U);
    assert(motor[Motor3].id == 0x03U && motor[Motor3].mst_id == 0x13U);

    assert(MOTOR_REAR == Motor1);
    assert(MOTOR_FRONT_RIGHT == Motor3);
    assert(MOTOR_FRONT_LEFT == Motor2);

    for (uint8_t i = 0U; i < num; ++i)
    {
        const motor_t *p = get_dm_motor_point(i);
        assert(p != NULL);
        assert(p->ctrl.mode == mit_mode);
        assert(near_f(p->tmp.PMAX, 12.5f, 1e-6f));
        assert(near_f(p->tmp.VMAX, 40.0f, 1e-6f));
        assert(near_f(p->tmp.TMAX, 1.0f, 1e-6f));
    }
    assert(get_dm_motor_point(num) == NULL);
}

static void test_float_uint_clamping(void)
{
    int u_low = float_to_uint(-999.0f, -12.5f, 12.5f, 16);
    int u_high = float_to_uint(999.0f, -12.5f, 12.5f, 16);
    int u_nan = float_to_uint((float)NAN, -12.5f, 12.5f, 16);

    assert(u_low == 0);
    assert(u_high == 65535);
    assert(u_nan == 0);
    assert(float_to_uint(1.0f, -1.0f, 1.0f, -1) == 0);
    assert(float_to_uint(1.0f, -1.0f, 1.0f, 32) == 0);
    assert(float_to_uint(1.0f, -1.0f, 1.0f, 24) == 16777215);
    assert(float_to_uint(1.0f, -1.0f, 1.0f, 30) == 1073741823);
    assert(float_to_uint(nextafterf(1.0f, 0.0f), -1.0f, 1.0f, 30) <= 1073741823);
    assert(uint_to_float(0, -1.0f, 1.0f, -1) == -1.0f);
    assert(uint_to_float(0, -1.0f, 1.0f, 32) == -1.0f);
    assert(near_f(uint_to_float(u_low, -12.5f, 12.5f, 16), -12.5f, 0.001f));
    assert(near_f(uint_to_float(u_high, -12.5f, 12.5f, 16), 12.5f, 0.001f));
    assert(near_f(uint_to_float(999999, -1.0f, 1.0f, 12), 1.0f, 0.001f));
}

static void test_commands_and_modes(void)
{
    float f0 = 0.0f, f1 = 0.0f;

    dm_motor_init();
    mock_tx_reset();

    dm_motor_enable(&hcan1, &motor[MOTOR_REAR]);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x01U && g_tx_len[0] == 8U);
    assert(g_tx_data[0][0] == 0xFFU && g_tx_data[0][6] == 0xFFU && g_tx_data[0][7] == 0xFCU);

    mock_tx_reset();
    dm_motor_disable(&hcan1, &motor[MOTOR_FRONT_LEFT]);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x02U && g_tx_data[0][7] == 0xFDU);

    mock_tx_reset();
    dm_motor_clear_err(&hcan1, &motor[MOTOR_FRONT_RIGHT]);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x03U && g_tx_data[0][7] == 0xFBU);

    mock_tx_reset();
    dm_motor_save_zero(&hcan1, &motor[Motor1]);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x01U && g_tx_data[0][7] == 0xFEU);

    /* MIT send all 3 motors */
    mock_tx_reset();
    dm_motor_set_mit(Motor1, 0.0f, 10.0f, 0.0f, 1.2f, 0.0f);
    dm_motor_set_mit(Motor2, 0.0f, -10.0f, 0.0f, 1.2f, 0.0f);
    dm_motor_set_mit(Motor3, 0.0f, 0.0f, 0.0f, 4.0f, 0.25f);
    dm_motor_ctrl_send_all(&hcan1);
    assert(g_tx_count == 3U);
    assert(g_tx_id[0] == 0x01U && g_tx_id[1] == 0x02U && g_tx_id[2] == 0x03U);
    assert(g_tx_len[0] == 8U && g_tx_len[1] == 8U && g_tx_len[2] == 8U);

    /* POS_VEL (0x100 + ID) */
    mock_tx_reset();
    pos_ctrl(&hcan1, 0x01U, 1.5f, 10.0f);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x101U && g_tx_len[0] == 8U);
    memcpy(&f0, &g_tx_data[0][0], 4U);
    memcpy(&f1, &g_tx_data[0][4], 4U);
    assert(near_f(f0, 1.5f, 1e-6f) && near_f(f1, 10.0f, 1e-6f));

    /* VEL (0x200 + ID) */
    mock_tx_reset();
    spd_ctrl(&hcan1, 0x02U, -25.0f);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x202U && g_tx_len[0] == 4U);
    memcpy(&f0, &g_tx_data[0][0], 4U);
    assert(near_f(f0, -25.0f, 1e-6f));

    /* POS_FORCE (0x300 + ID) */
    mock_tx_reset();
    psi_ctrl(&hcan1, 0x03U, 2.0f, 12.34f, 0.5678f);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x303U && g_tx_len[0] == 8U);
    memcpy(&f0, &g_tx_data[0][0], 4U);
    assert(near_f(f0, 2.0f, 1e-6f));
    assert((uint16_t)(g_tx_data[0][4] | (g_tx_data[0][5] << 8)) == 1234U);
    assert((uint16_t)(g_tx_data[0][6] | (g_tx_data[0][7] << 8)) == 5678U);
}

static void test_mit_packet_and_errors(void)
{
    /* 固定字节与编码函数独立。位置/速度/KP/KD/力矩依次占 16/12/12/12/12 位。 */
    const uint8_t neutral[8] = {0x80, 0x00, 0x80, 0x00, 0x00, 0x00, 0x08, 0x00};
    const uint8_t mixed[8] = {0xa3, 0xd6, 0x6c, 0xc3, 0xf3, 0x2b, 0x89, 0xff};
    dm_motor_init();
    mock_tx_reset();
    motor_t *m = &motor[Motor2];
    assert(mit_ctrl(&hcan1, m, m->id, 0, 0, 0, 0, 0) == 0U);
    assert(g_tx_count == 1U && g_tx_id[0] == 2U && g_tx_len[0] == 8U);
    assert(memcmp(g_tx_data[0], neutral, 8U) == 0);
    for (unsigned i = 0; i < num; ++i)
    {
        assert(mit_ctrl(&hcan1, &motor[i], motor[i].id, 3.5f, -6.0f, 123.5f, 0.85f, 0.25f) == 0U);
        assert(g_tx_id[i + 1U] == i + 1U && g_tx_len[i + 1U] == 8U);
        assert(memcmp(g_tx_data[i + 1U], mixed, 8U) == 0);
    }

    mock_tx_reset();
    const float invalid[] = {NAN, INFINITY, -INFINITY};
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i)
    {
        const float bad = invalid[i];
        assert(mit_ctrl(&hcan1, m, m->id, bad, 0, 0, 0, 0) != 0U);
        assert(mit_ctrl(&hcan1, m, m->id, 0, bad, 0, 0, 0) != 0U);
        assert(mit_ctrl(&hcan1, m, m->id, 0, 0, bad, 0, 0) != 0U);
        assert(mit_ctrl(&hcan1, m, m->id, 0, 0, 0, bad, 0) != 0U);
        assert(mit_ctrl(&hcan1, m, m->id, 0, 0, 0, 0, bad) != 0U);
    }
    assert(mit_ctrl(&hcan1, NULL, 2U, 0, 0, 0, 0, 0) != 0U);
    assert(mit_ctrl(NULL, m, m->id, 0, 0, 0, 0, 0) != 0U);
    assert(g_tx_count == 0U);
    g_tx_fail = 0x5aU;
    assert(mit_ctrl(&hcan1, m, m->id, 0, 0, 0, 0, 0) == 0x5aU);
    assert(g_tx_count == 1U && memcmp(g_tx_data[0], neutral, 8U) == 0);
    g_tx_fail = 0U;
}

static void test_reg_ack_disambiguation_and_feedback(void)
{
    uint8_t fb[8];
    uint8_t reg_ack[8];
    float pmax_reply = 25.0f;
    int p_int, v_int, t_int;

    dm_motor_init();

    /* Normal feedback on Motor2 (MST_ID 0x12) */
    p_int = float_to_uint(3.5f, -12.5f, 12.5f, 16);
    v_int = 819; /* ±40 rad/s 映射下恰为 -24 rad/s。 */
    t_int = float_to_uint(0.3f, -1.0f, 1.0f, 12);
    fb[0] = (uint8_t)((DM_STATE_ENABLE << 4) | 0x02U);
    fb[1] = (uint8_t)(p_int >> 8);
    fb[2] = (uint8_t)(p_int & 0xFF);
    fb[3] = (uint8_t)(v_int >> 4);
    fb[4] = (uint8_t)(((v_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F));
    fb[5] = (uint8_t)(t_int & 0xFF);
    fb[6] = 35U;
    fb[7] = 48U;

    mock_inject_rx(0x12U, fb, 8U);
    assert(motor[MOTOR_FRONT_LEFT].para.state == DM_STATE_ENABLE);
    assert(motor[MOTOR_FRONT_LEFT].para.online == 1U);
    assert(motor[Motor2].para.rx_cnt == 1U);
    assert(near_f(motor[Motor2].para.pos, 3.5f, 0.002f));
    assert(near_f(motor[Motor2].para.vel, -24.0f, 0.001f));
    assert(near_f(motor[Motor2].para.tor, 0.3f, 0.002f));

    /* Request RID_PMAX read on Motor2 */
    mock_tx_reset();
    read_motor_data(motor[Motor2].id, RID_PMAX);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x7FFU && g_tx_len[0] == 4U);
    assert(g_tx_data[0][0] == 0x02U && g_tx_data[0][1] == 0x00U);
    assert(g_tx_data[0][2] == 0x33U && g_tx_data[0][3] == RID_PMAX);
    assert(motor[Motor2].tmp.pending_reg_cmd == 0x33U);
    assert(motor[Motor2].tmp.pending_reg_id == RID_PMAX);

    /* Inject register ack on MST_ID 0x12 -> must update tmp.PMAX and NOT corrupt para.pos */
    reg_ack[0] = 0x02U;
    reg_ack[1] = 0x00U;
    reg_ack[2] = 0x33U;
    reg_ack[3] = RID_PMAX;
    memcpy(&reg_ack[4], &pmax_reply, 4U);

    reg_ack[3] = RID_VMAX;
    mock_inject_rx(0x12U, reg_ack, 8U);
    reg_ack[3] = RID_PMAX;
    mock_inject_rx(0x12U, reg_ack, 4U);
    assert(motor[Motor2].tmp.pending_reg_cmd == 0x33U);
    assert(motor[Motor2].para.rx_cnt == 1U);
    mock_inject_rx(0x12U, reg_ack, 8U);
    assert(near_f(motor[Motor2].tmp.PMAX, 25.0f, 1e-6f));
    assert(motor[Motor2].tmp.pending_reg_cmd == 0U);
    assert(motor[Motor2].para.rx_cnt == 1U); /* Feedback counter unchanged */
    assert(near_f(motor[Motor2].para.pos, 3.5f, 0.002f));
    dm_motor_rx_frame(&motor[Motor2], reg_ack, 8U, 1U);
    assert(motor[Motor2].para.rx_cnt == 1U && motor[Motor2].para.last_rx_tick == 0U);

    /* Offline timeout polling */
    dm_motor_poll_online(DM_MOTOR_OFFLINE_MS + 10U);
    assert(motor[Motor2].para.online == 0U);

    /* A default master ID or mismatched embedded ID cannot refresh another wheel. */
    fb[0] = (uint8_t)((DM_STATE_ENABLE << 4) | 0x03U);
    mock_inject_rx(0x00U, fb, 8U);
    mock_inject_rx(0x11U, fb, 8U);
    assert(motor[Motor1].para.rx_cnt == 0U && motor[Motor3].para.rx_cnt == 0U);
    mock_inject_rx(0x13U, fb, 8U);
    assert(motor[Motor3].para.rx_cnt == 1U);
    assert(motor[MOTOR_FRONT_RIGHT].para.online == 1U);
    assert(near_f(motor[Motor3].para.tor, 0.3f, 0.002f)); /* 三轮使用同一扭矩量程。 */

    /* Verify write_motor_data & save_motor_data frames */
    mock_tx_reset();
    write_motor_data(0x123U, RID_CMODE, mit_mode, 0U, 0U, 0U);
    assert(g_tx_id[0] == 0x7FFU && g_tx_len[0] == 8U);
    assert(g_tx_data[0][0] == 0x23U && g_tx_data[0][1] == 0x01U && g_tx_data[0][2] == 0x55U);

    mock_tx_reset();
    save_motor_data(0x123U, RID_CMODE);
    assert(g_tx_id[0] == 0x7FFU && g_tx_len[0] == 4U);
    assert(g_tx_data[0][0] == 0x23U && g_tx_data[0][1] == 0x01U && g_tx_data[0][2] == 0xAAU && g_tx_data[0][3] == 0x01U);

    mock_tx_reset();
    assert(spd_ctrl(&hcan1, 2U, NAN) != 0U && g_tx_count == 0U);
    pos_ctrl(&hcan1, 2U, NAN, 0.0f);
    psi_ctrl(&hcan1, 2U, 1.0f, 2.0f, INFINITY);
    assert(g_tx_count == 0U);
    g_tx_fail = 1U;
    assert(write_motor_data(2U, RID_CMODE, 3U, 0U, 0U, 0U) != 0U);
    assert(!motor[Motor2].tmp.write_flag && !motor[Motor2].tmp.pending_reg_cmd);
    g_tx_fail = 0U;
    assert(save_motor_data(2U, RID_CMODE) == 0U);
    reg_ack[2] = 0xAAU;
    reg_ack[3] = 1U;
    mock_inject_rx(0x12U, reg_ack, 8U);
    assert(motor[Motor2].tmp.save_flag);
    mock_inject_rx(0x12U, reg_ack, 4U);
    assert(!motor[Motor2].tmp.save_flag && !motor[Motor2].tmp.pending_reg_cmd);
    assert(motor[Motor2].para.rx_cnt == 1U);

    /* 失能位置码和速度高位可能与寄存器头相同，不能按前四字节去重。 */
    reg_ack[2] = 0x33U;
    reg_ack[3] = RID_PMAX;
    reg_ack[6] = 38U;
    reg_ack[7] = 31U;
    dm_motor_rx_frame(&motor[Motor2], reg_ack, 8U, 2U);
    assert(motor[Motor2].para.rx_cnt == 2U && motor[Motor2].para.Tmos == 38.0f);
    memcpy(&reg_ack[4], &pmax_reply, 4U);
    dm_motor_rx_frame(&motor[Motor2], reg_ack, 8U, DM_MOTOR_OFFLINE_MS + 1U);
    assert(motor[Motor2].para.rx_cnt == 3U);
}

static void test_ack_and_feedback_tick_wrap(void)
{
    const uint32_t start = UINT32_MAX - 8U;
    const float vmax = 40.0f;
    uint8_t ack[8] = {0x01, 0x00, 0x33, RID_VMAX};
    uint8_t fb[8] = {0x11, 0x80, 0x00, 0x7F, 0xF8, 0x00, 40, 31};
    motor_t *m = &motor[Motor1];
    dm_motor_init();
    mock_tx_reset();
    assert(read_motor_data(m->id, RID_VMAX) == 0U);
    memcpy(&ack[4], &vmax, sizeof(vmax));
    dm_motor_rx_frame(m, ack, 8U, start);
    assert(m->tmp.VMAX == vmax && !m->tmp.pending_reg_cmd && !m->para.online);
    dm_motor_rx_frame(m, fb, 8U, start + 2U);
    // 毫秒计数回绕后，窗口末端的重复应答不能覆盖真实状态或延长在线时间。
    dm_motor_rx_frame(m, ack, 8U, start + DM_MOTOR_OFFLINE_MS);
    assert(m->para.rx_cnt == 1U && m->para.last_rx_tick == start + 2U);
    assert(m->para.state == DM_STATE_ENABLE && m->para.v_int == 2047);
    dm_motor_poll_online(start + 2U + DM_MOTOR_OFFLINE_MS);
    assert(m->para.online);
    dm_motor_poll_online(start + 3U + DM_MOTOR_OFFLINE_MS);
    assert(!m->para.online);
}

static void test_rx_snapshot(void)
{
    const float vmax = 80.0f; /* 让显式读回应答与上电默认值不同。 */
    uint8_t ack[8] = {0x01, 0x00, 0x33, RID_VMAX};
    uint8_t fb[8] = {0x11, 0x80, 0x00, 0x7F, 0xF8, 0x00, 40, 31};
    motor_t *m = &motor[Motor1];
    dm_motor_init();
    mock_tx_reset();
    assert(read_motor_data(m->id, RID_VMAX) == 0U);
    memcpy(&ack[4], &vmax, sizeof(vmax));
    mock_rx_irq(0x11U, ack, 8U, UINT32_MAX - 1U);
    mock_rx_irq(0x11U, fb, 8U, UINT32_MAX);
    mock_rx_irq(0x11U, ack, 8U, 0U);
    assert(m->tmp.pending_reg_cmd && m->tmp.VMAX == DM_H3510_VMAX);
    assert(!m->para.online && m->para.rx_cnt == 0U);
    dm_motor_process_rx();
    assert(!m->tmp.pending_reg_cmd && m->tmp.VMAX == vmax);
    assert(m->tmp.last_reg_ack_ms == UINT32_MAX - 1U);
    assert(m->para.online && m->para.rx_cnt == 1U && m->para.last_rx_tick == UINT32_MAX);
    dm_motor_process_rx();
    assert(m->para.rx_cnt == 1U);

    for (uint32_t tick = 1U; tick <= 1000U; ++tick)
    {
        for (unsigned i = 0U; i < num; ++i)
        {
            fb[0] = (uint8_t)(0x11U + i);
            mock_rx_irq(motor[i].mst_id, fb, 8U, tick);
            assert(motor[i].para.last_rx_tick != tick);
        }
        dm_motor_process_rx();
        for (unsigned i = 0U; i < num; ++i)
        {
            assert(motor[i].para.online && motor[i].para.last_rx_tick == tick);
            assert(motor[i].para.rx_cnt == tick + (i == Motor1));
        }
    }

    /* 超量回包导致的残缺快照必须整批丢弃，随后仍能从新样本恢复。 */
    fb[0] = 0x11U;
    for (unsigned i = 0U; i < 32U; ++i) {mock_rx_irq(0x11U, fb, 8U, 1001U);}
    assert(m->para.online && m->para.rx_cnt == 1001U);
    dm_motor_process_rx();
    for (unsigned i = 0U; i < num; ++i) {assert(!motor[i].para.online);}
    mock_rx_irq(0x11U, fb, 8U, 1002U);
    dm_motor_process_rx();
    assert(m->para.online && m->para.rx_cnt == 1002U && m->para.last_rx_tick == 1002U);
    dm_motor_process_rx();
    assert(m->para.online && m->para.rx_cnt == 1002U);

    /* 同毫秒、同载荷的两帧跨越使能边界。代次回绕后仍需新确认。 */
    for (uint32_t tick = 1003U; tick < 1303U; ++tick)
    {
        mock_rx_irq(0x11U, fb, 8U, tick);
        dm_motor_begin_enable();
        dm_motor_process_rx();
        assert(m->para.last_rx_tick == tick && !m->para.after_enable);
        mock_rx_irq(0x11U, fb, 8U, tick);
        dm_motor_process_rx();
        assert(m->para.last_rx_tick == tick && m->para.after_enable);
    }
    fb[0] = (uint8_t)((DM_ERR_OVERLOAD << 4) | 1U);
    mock_rx_irq(0x11U, fb, 8U, 1303U);
    dm_motor_begin_enable();
    dm_motor_process_rx();
    assert(m->para.state == DM_ERR_OVERLOAD && !m->para.after_enable);
}

int main(void)
{
    test_init_and_limits();
    test_float_uint_clamping();
    test_commands_and_modes();
    test_mit_packet_and_errors();
    test_reg_ack_disambiguation_and_feedback();
    test_ack_and_feedback_tick_wrap();
    test_rx_snapshot();
    printf("test_dm_h3510_protocol PASSED\n");
    return 0;
}

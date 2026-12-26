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

static void mock_inject_rx(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    g_rx_id = std_id;
    g_rx_dlc = dlc;
    memset(g_rx_data, 0, sizeof(g_rx_data));
    memcpy(g_rx_data, data, dlc);
    can1_rx_callback();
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
    return 0U;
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
    assert(MOTOR_FRONT_RIGHT == Motor2);
    assert(MOTOR_FRONT_LEFT == Motor3);

    for (uint8_t i = 0U; i < num; ++i)
    {
        const motor_t *p = get_dm_motor_point(i);
        assert(p != NULL);
        assert(p->ctrl.mode == mit_mode);
        assert(near_f(p->tmp.PMAX, 12.5f, 1e-6f));
        assert(near_f(p->tmp.VMAX, 280.0f, 1e-6f));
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
    assert(near_f(uint_to_float(u_low, -12.5f, 12.5f, 16), -12.5f, 0.001f));
    assert(near_f(uint_to_float(u_high, -12.5f, 12.5f, 16), 12.5f, 0.001f));
    assert(near_f(uint_to_float(999999, -1.0f, 1.0f, 12), 1.0f, 0.001f));
}

static void test_commands_and_modes(void)
{
    float f0 = 0.0f, f1 = 0.0f;

    dm_motor_init();
    mock_tx_reset();

    dm_motor_enable(&hcan1, &motor[Motor1]);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x01U && g_tx_len[0] == 8U);
    assert(g_tx_data[0][0] == 0xFFU && g_tx_data[0][6] == 0xFFU && g_tx_data[0][7] == 0xFCU);

    mock_tx_reset();
    dm_motor_disable(&hcan1, &motor[Motor2]);
    assert(g_tx_count == 1U && g_tx_id[0] == 0x02U && g_tx_data[0][7] == 0xFDU);

    mock_tx_reset();
    dm_motor_clear_err(&hcan1, &motor[Motor3]);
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

static void test_reg_ack_disambiguation_and_feedback(void)
{
    uint8_t fb[8];
    uint8_t reg_ack[8];
    float pmax_reply = 25.0f;
    int p_int, v_int, t_int;

    dm_motor_init();

    /* Normal feedback on Motor2 (MST_ID 0x12) */
    p_int = float_to_uint(3.5f, -12.5f, 12.5f, 16);
    v_int = float_to_uint(-42.0f, -280.0f, 280.0f, 12);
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
    assert(motor[Motor2].para.state == DM_STATE_ENABLE);
    assert(motor[Motor2].para.online == 1U);
    assert(motor[Motor2].para.rx_cnt == 1U);
    assert(near_f(motor[Motor2].para.pos, 3.5f, 0.002f));
    assert(near_f(motor[Motor2].para.vel, -42.0f, 0.2f));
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

    mock_inject_rx(0x12U, reg_ack, 8U);
    assert(near_f(motor[Motor2].tmp.PMAX, 25.0f, 1e-6f));
    assert(motor[Motor2].tmp.pending_reg_cmd == 0U);
    assert(motor[Motor2].para.rx_cnt == 1U); /* Feedback counter unchanged */
    assert(near_f(motor[Motor2].para.pos, 3.5f, 0.002f));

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
    assert(motor[Motor3].para.online == 1U);

    /* Verify write_motor_data & save_motor_data frames */
    mock_tx_reset();
    write_motor_data(0x123U, RID_CMODE, mit_mode, 0U, 0U, 0U);
    assert(g_tx_id[0] == 0x7FFU && g_tx_len[0] == 8U);
    assert(g_tx_data[0][0] == 0x23U && g_tx_data[0][1] == 0x01U && g_tx_data[0][2] == 0x55U);

    mock_tx_reset();
    save_motor_data(0x123U, RID_CMODE);
    assert(g_tx_id[0] == 0x7FFU && g_tx_len[0] == 4U);
    assert(g_tx_data[0][0] == 0x23U && g_tx_data[0][1] == 0x01U && g_tx_data[0][2] == 0xAAU && g_tx_data[0][3] == 0x01U);
}

int main(void)
{
    test_init_and_limits();
    test_float_uint_clamping();
    test_commands_and_modes();
    test_reg_ack_disambiguation_and_feedback();
    printf("test_dm_h3510_protocol PASSED\n");
    return 0;
}

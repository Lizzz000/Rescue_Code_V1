/* 链接真实的 bsp_usart.c。模拟 TIM3 发送节拍与逐字节中断，不模拟 USB 时延。 */
#include "main.h"
#include "bsp_usart.h"
#include "chassis_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USART_TypeDef mock1, mock6;
typedef struct
{
    uint8_t bytes[512];
    size_t count;
} Stream;
static Stream primary, mirror;

static void push(Stream *s, USART_TypeDef *u, void (*isr)(void))
{
    assert(s->count < sizeof(s->bytes));
    u->DR = 0xDEADU;
    isr();
    assert(u->DR <= UINT8_MAX);
    s->bytes[s->count++] = (uint8_t)u->DR;
}

static void drain_irqs(bool hold6)
{
    /* Interleave IRQs at byte granularity. USART1 can service RX and TX together. */
    while ((mock1.CR1 & USART_CR1_TXEIE) ||
           (!hold6 && (mock6.CR1 & USART_CR1_TXEIE))) {
        if (mock1.CR1 & USART_CR1_TXEIE) {push(&primary, &mock1, USART1_IRQHandler);}
        if (!hold6 && (mock6.CR1 & USART_CR1_TXEIE)) {push(&mirror, &mock6, USART6_IRQHandler);}
    }
}

static void make_group(uint8_t *dst, uint32_t k)
{
    int32_t a[3] = {(int32_t)k, -(int32_t)k, 23506};
    int32_t v[3] = {0, 1485, -1485};
    ChassisTelemetryFrame t = {.stamp_ms = k * 10U, .vx_mmps = 60, .battery_mv = 4490,
                               .flags = CHASSIS_FLAG_IMU_READY};
    size_t n = ChassisProtocol_EncodeWheels(t.stamp_ms, (uint16_t)k, a, v, dst);
    assert(n == 36U);
    assert(ChassisProtocol_EncodeTelemetry(&t, dst + n) == 34U);
    assert(dst[64] == 0 && dst[65] == 0);
}

static void make_ack(uint8_t *dst, uint32_t id)
{
    ChassisGripperAckFrame ack = {.req_id = id, .status = CHASSIS_GRIPPER_REJECTED};
    assert(ChassisProtocol_EncodeGripperAck(&ack, dst) == 13U);
}

static void tick(const uint8_t *input, size_t n, bool hold6)
{
    const size_t before = primary.count;
    const size_t prev = mirror.count;
    if (n) {
        uint8_t reusable[256];
        assert(n <= sizeof(reusable));
        memcpy(reusable, input, n);
        assert(bsp_usart_write(reusable, n));
        assert(!bsp_usart_write(reusable, n)); /* busy on USART1 must not queue a duplicate */
        memset(reusable, 0x5a, sizeof(reusable)); /* caller can immediately reuse its memory */
    }
    bsp_usart_debug_tick();
    drain_irqs(hold6);
    assert(primary.count == before + n);
    if (n) {assert(memcmp(primary.bytes + before, input, n) == 0);}
    assert(mirror.count - prev <= 36U);
    if (hold6) {assert(mirror.count == prev);}
}

static void test_periodic_frames(void)
{
    uint8_t pair[70];
    const size_t lengths[10] = {36, 36, 70, 70, 70, 70, 70, 70, 70, 70};
    for (uint32_t group = 0; group < 100000; ++group) {
        primary.count = mirror.count = 0;
        make_group(pair, group);
        for (unsigned ms = 0; ms < 10; ++ms) {
            tick(pair, ms == 0 ? 70U : 0U, false);
            assert(primary.count == 70U && mirror.count == lengths[ms]);
            assert(memcmp(mirror.bytes, pair, mirror.count) == 0);
        }
    }
}

static void test_interleaved_ack(void)
{
    uint8_t data[96];
    primary.count = mirror.count = 0;
    make_ack(data, 11);
    make_group(data + 13, 242);
    make_ack(data + 83, 12);
    tick(data, 83, false);
    assert(mirror.count == 36);
    tick(data + 83, 13, false);
    assert(mirror.count == 36);
    tick(NULL, 0, false);
    assert(mirror.count == 72);
    tick(NULL, 0, false);
    assert(mirror.count == 72);
    tick(NULL, 0, false);
    assert(mirror.count == 96 && memcmp(mirror.bytes, data, sizeof(data)) == 0);
    assert(primary.count == 96 && memcmp(primary.bytes, data, sizeof(data)) == 0);
    tick(NULL, 0, false);
}

static void test_mirror_congestion(void)
{
    uint8_t data[350];
    primary.count = mirror.count = 0;
    for (unsigned i = 0; i < 5; ++i) {
        make_group(data + i * 70U, 100 + i);
        tick(data + i * 70U, 70U, true);
        assert(mock6.CR1 & USART_CR1_TXEIE);
    }
    /* USART6 has 36 in flight, queue holds 34+3*70=244. Group 5 exceeds the remaining 12 bytes. */
    assert(primary.count == 350 && memcmp(primary.bytes, data, 350) == 0);
    for (unsigned i = 0; i < 20; ++i) {tick(NULL, 0, true);}
    assert(mirror.count == 0);
    drain_irqs(false);
    assert(mirror.count == 36);
    for (unsigned i = 0; i < 20; ++i) {tick(NULL, 0, false);}
    assert(mirror.count == 280 && memcmp(mirror.bytes, data, 280) == 0);
    tick(data + 280, 70, false);
    tick(NULL, 0, false);
    tick(NULL, 0, false);
    assert(mirror.count == 350 && memcmp(mirror.bytes, data, 350) == 0);
    assert(primary.count == 420 && memcmp(primary.bytes + 350, data + 280, 70) == 0);
}

static void test_full_duplex(void)
{
    uint8_t pair[70], command[15], readback[15];
    const uint8_t payload[9] = {0x34, 0x12, CHASSIS_MODE_ENABLE, 60, 0, 0, 0, 0, 0};
    primary.count = mirror.count = 0;
    tick(NULL, 0, false);
    make_group(pair, 42);
    assert(SerialFrame_Encode(CHASSIS_MSG_VELOCITY_CMD, payload, sizeof(payload), command) == 15);
    assert(!bsp_usart_write(pair, 0) && !bsp_usart_write(pair, 257));
    assert(bsp_usart_write(pair, sizeof(pair)));
    bsp_usart_debug_tick();
    /* Explicitly service simultaneous TXE and RXNE on the primary port. */
    for (size_t i = 0; i < sizeof(command); ++i) {
        mock1.DR = command[i];
        mock1.SR |= USART_SR_RXNE;
        USART1_IRQHandler();
        mock1.SR &= ~USART_SR_RXNE;
        primary.bytes[primary.count++] = (uint8_t)mock1.DR;
        push(&mirror, &mock6, USART6_IRQHandler);
    }
    drain_irqs(false);
    assert(bsp_usart_read(readback, sizeof(readback)) == sizeof(command));
    assert(memcmp(command, readback, sizeof(command)) == 0);
    assert(bsp_usart_read(readback, sizeof(readback)) == 0);
    tick(NULL, 0, false);
    tick(NULL, 0, false);
    assert(primary.count == 70 && mirror.count == 70);
    assert(memcmp(primary.bytes, pair, 70) == 0 && memcmp(mirror.bytes, pair, 70) == 0);
}

static void receive_byte(uint8_t byte, uint32_t error)
{
    mock1.DR = byte;
    mock1.SR |= USART_SR_RXNE | error;
    USART1_IRQHandler();
    mock1.SR &= ~(USART_SR_RXNE | error);
}

static void test_rx_loss_recovery(void)
{
    uint8_t data[256];
    /* 奇偶、噪声、帧错误及过载均须丢弃整批，不能在损坏的前缀上拼接指令。 */
    const uint32_t errors[] = {USART_SR_PE, USART_SR_NE, USART_SR_FE, USART_SR_ORE};
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        receive_byte(0xA5, 0);
        receive_byte(0x02, errors[i]);
        receive_byte(0x01, 0);
        assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
        assert(bsp_usart_read(data, sizeof(data)) == 0);
    }
    for (unsigned i = 0; i < 256; ++i) {receive_byte((uint8_t)i, 0);}
    assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
    for (unsigned i = 0; i < 255; ++i) {receive_byte((uint8_t)i, 0);}
    assert(bsp_usart_read(data, 16) == 16);
    assert(bsp_usart_read(data + 16, sizeof(data) - 16) == 239);
    for (unsigned i = 0; i < 255; ++i) {assert(data[i] == i);}
}

int main(void)
{
    mock1.SR = mock6.SR = USART_SR_TXE | USART_SR_TC;
    bsp_usart_init();
    assert(mock1.BRR == 91 && mock6.BRR == 91 && !(mock6.CR1 & USART_CR1_RE));
    test_periodic_frames();
    test_interleaved_ack();
    test_mirror_congestion();
    test_full_duplex();
    test_rx_loss_recovery();
    puts("test_bsp_usart PASSED (100000 telemetry pairs, ACK, congestion, duplex, RX recovery)");
    return 0;
}

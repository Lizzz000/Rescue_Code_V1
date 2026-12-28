/* 链接真实的 bsp_usart.c。模拟 DMA、串口中断与主循环节拍，不模拟 USB 时延。 */
#include "main.h"
#include "bsp_usart.h"
#include "chassis_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

USART_TypeDef mock1, mock6;
DMA_TypeDef dma;
DMA_Stream_TypeDef rx, tx;
uint32_t priorities[IRQ_COUNT], enabled[IRQ_COUNT], basepri;
static void (*interrupt_on_unlock)(void);
static bool wrap_before_ndtr;
static size_t ring_size;

/* F4 的 IFCR 为写 1 清除。寄存器桩在中断返回或恢复优先级时执行。 */
static void clear_flags(void)
{
    dma.LISR &= ~dma.LIFCR;
    dma.HISR &= ~dma.HIFCR;
    dma.LIFCR = dma.HIFCR = 0U;
}

void mock_restore_priority(uint32_t saved)
{
    assert(basepri == (4U << 4) || (saved && basepri == saved));
    basepri = saved;
    clear_flags();
    if (basepri) {return;}
    if ((mock1.SR & USART_SR_IDLE) && (mock1.CR1 & USART_CR1_IDLEIE)) {
        USART1_IRQHandler();
        clear_flags();
        assert(!(mock1.CR1 & USART_CR1_IDLEIE));
    }
    if (interrupt_on_unlock) {
        void (*isr)(void) = interrupt_on_unlock;
        interrupt_on_unlock = NULL;
        isr();
    }
}

static void rx_dma_byte(uint8_t value, bool irq)
{
    assert((mock1.CR3 & USART_CR3_DMAR) && (rx.CR & DMA_SxCR_EN));
    assert(rx.NDTR && rx.NDTR <= ring_size);
    mock1.DR = value;
    ((volatile uint8_t *)rx.M0AR)[ring_size - rx.NDTR] = (uint8_t)mock1.DR;
    mock1.SR &= ~(USART_SR_RXNE | USART_SR_IDLE);
    if (--rx.NDTR == ring_size / 2U) {dma.LISR |= DMA_LISR_HTIF2;}
    if (!rx.NDTR) {
        rx.NDTR = (uint32_t)ring_size;
        dma.LISR |= DMA_LISR_TCIF2;
    }
    if (irq && (dma.LISR & (DMA_LISR_HTIF2 | DMA_LISR_TCIF2))) {
        DMA2_Stream2_IRQHandler();
        clear_flags();
        assert(!(dma.LISR & (DMA_LISR_HTIF2 | DMA_LISR_TCIF2)));
    }
}

DMA_Stream_TypeDef *mock_rx_stream(void)
{
    if (wrap_before_ndtr && (dma.LIFCR & DMA_LISR_HTIF2)) {
        wrap_before_ndtr = false;
        clear_flags();
        assert(rx.NDTR == 1 && !(dma.LISR & DMA_LISR_HTIF2));
        rx_dma_byte(0xff, false);
        assert(rx.NDTR == ring_size && (dma.LISR & DMA_LISR_TCIF2));
    }
    return &rx;
}

static void idle(void)
{
    mock1.SR |= USART_SR_IDLE;
    if (mock1.CR1 & USART_CR1_IDLEIE) {
        USART1_IRQHandler();
        clear_flags();
        assert(!(mock1.CR1 & USART_CR1_IDLEIE));
    }
}

typedef struct
{
    uint8_t bytes[512];
    size_t count;
} Stream;
static Stream primary, mirror;
static size_t tx_index;

static void tx_dma_byte(bool irq)
{
    assert(mock1.CR3 & USART_CR3_DMAT);
    assert(tx.NDTR && tx.NDTR <= 256U);
    assert(tx.PAR == (uintptr_t)&mock1.DR && tx.M0AR);
    assert(primary.count < sizeof(primary.bytes));
    primary.bytes[primary.count++] = ((uint8_t *)tx.M0AR)[tx_index++];
    if (--tx.NDTR == 0U) {
        tx_index = 0U;
        tx.CR &= ~DMA_SxCR_EN;
        dma.HISR |= DMA_HISR_TCIF7;
        if (irq) {
            DMA2_Stream7_IRQHandler();
            clear_flags();
            assert(!(mock1.CR3 & USART_CR3_DMAT));
        }
    }
}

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
    /* 逐字节交错模拟 DMA 发送和 USART6 TXE。 */
    while ((tx.CR & DMA_SxCR_EN) ||
           (!hold6 && (mock6.CR1 & USART_CR1_TXEIE))) {
        if (tx.CR & DMA_SxCR_EN) {tx_dma_byte(true);}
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

static void test_debug_batches(void)
{
    uint8_t data[13 + 70 + 74], extra[74];
    for (uint32_t group = 0; group < 100000U; ++group) {
        primary.count = mirror.count = 0;
        const size_t ack = group % 64U == 63U ? 13U : 0U;
        if (ack) {make_ack(data, group);}
        make_group(data + ack, group);
        const size_t normal = ack + 70U;
        for (size_t j = 0; j < sizeof(extra); ++j) {extra[j] = (uint8_t)(group + j);}
        memcpy(data + normal, extra, sizeof(extra));
        assert(bsp_usart_write(data, normal));
        assert(bsp_usart_debug_write(extra, sizeof(extra)));
        assert(!bsp_usart_debug_write(extra, 1)); /* 同拍不能重复追加。 */
        memset(extra, 0x5a, sizeof(extra));
        assert(tx.NDTR == normal && !(mock6.CR1 & USART_CR1_TXEIE));
        for (unsigned ms = 0; ms < 10U; ++ms) {
            bsp_usart_debug_tick();
            drain_irqs(false);
            /* 普通批次 0/2/4/6 ms 各 36 B，带 ACK 时 8 ms 再发剩余 13 B。 */
            const size_t expected = ms < 8U ? (ms / 2U + 1U) * 36U : normal + sizeof(extra);
            assert(primary.count == normal && memcmp(primary.bytes, data, normal) == 0);
            assert(mirror.count == expected && memcmp(mirror.bytes, data, expected) == 0);
        }
    }
}

static void test_debug_congestion(void)
{
    uint8_t data[350], extra[74];
    memset(extra, 0xee, sizeof(extra));
    primary.count = mirror.count = 0;
    assert(!bsp_usart_debug_write(NULL, 1) && !bsp_usart_debug_write(extra, 0));
    assert(!bsp_usart_debug_write(extra, SIZE_MAX));
    /* 阻塞 USART6 中断 50 ms。第一批已经接受，后续诊断整批跳过。 */
    for (unsigned i = 0; i < 5; ++i) {
        make_group(data + i * 70U, 200U + i);
        assert(bsp_usart_write(data + i * 70U, 70U));
        assert(bsp_usart_debug_write(extra, sizeof(extra)) == (i == 0));
        bsp_usart_debug_tick();
        drain_irqs(true);
        for (unsigned ms = 1; ms < 10; ++ms) {tick(NULL, 0, true);}
        assert(primary.count == (i + 1U) * 70U && mirror.count == 0);
    }
    assert(memcmp(primary.bytes, data, sizeof(data)) == 0);
    drain_irqs(false);
    assert(mirror.count == 36);
    for (unsigned ms = 0; ms < 20; ++ms) {tick(NULL, 0, false);}
    /* 与无诊断的积压用例一样保留前四组镜像，不得截断已接受的追加批次。 */
    assert(mirror.count == 280U + sizeof(extra));
    assert(memcmp(mirror.bytes, data, 70U) == 0);
    assert(memcmp(mirror.bytes + 70U, extra, sizeof(extra)) == 0);
    assert(memcmp(mirror.bytes + 144U, data + 70U, 210U) == 0);

    primary.count = mirror.count = 0;
    assert(bsp_usart_write(data, 256));
    assert(!bsp_usart_debug_write(extra, sizeof(extra))); /* 单个主批次已超过周期预算。 */
    drain_irqs(false);
    for (unsigned ms = 0; ms < 16; ++ms) {tick(NULL, 0, false);}
    assert(mirror.count == 256U && memcmp(mirror.bytes, data, 256U) == 0);
    assert(bsp_usart_debug_write(extra, sizeof(extra)));
    for (unsigned ms = 0; ms < 6; ++ms) {tick(NULL, 0, false);}
    assert(mirror.count == 256U + sizeof(extra) && memcmp(mirror.bytes + 256U, extra, sizeof(extra)) == 0);
    assert(primary.count == 256U && memcmp(primary.bytes, data, 256U) == 0);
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
        /* 首段仍在发送，即使队列够用也不再插入诊断。 */
        assert(!bsp_usart_debug_write(data, 70U));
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
    /* IDLE 与新字节同时到达，DR 留给 DMA。发送 DMA 和调试口不应受影响。 */
    for (size_t i = 0; i < sizeof(command); ++i) {
        mock1.DR = command[i];
        mock1.SR |= USART_SR_RXNE;
        if (!i) {idle();}
        rx_dma_byte((uint8_t)mock1.DR, true);
        tx_dma_byte(true);
        push(&mirror, &mock6, USART6_IRQHandler);
    }
    idle();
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
    if (rx.CR & DMA_SxCR_EN) {rx_dma_byte(byte, true);}
    if (error) {
        mock1.SR |= error;
        USART1_IRQHandler();
        clear_flags();
        mock1.SR &= ~error;
    }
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

static void test_continuous_rx(void)
{
    uint8_t data[128];
    /* 921600 8N1 每毫秒约 92 B。无 IDLE、跨半环/整环，分两次取走。 */
    uint32_t cursor = 0;
    for (unsigned ms = 0; ms < 10000; ++ms) {
        const size_t n = 92U + (ms % 25U < 4U);
        for (size_t i = 0; i < n; ++i) {rx_dma_byte((uint8_t)(cursor + i), true);}
        const size_t first = ms % 47U;
        assert(bsp_usart_read(data, first) == first);
        assert(bsp_usart_read(data + first, sizeof(data) - first) == n - first);
        for (size_t i = 0; i < n; ++i) {assert(data[i] == (uint8_t)cursor++);}
    }
    assert(cursor == 921600U);
    /* 先后到达的 HT/TC、IDLE 观察到同一位置，不能重复消费。 */
    for (unsigned i = 0; i < 512; ++i) {
        rx_dma_byte((uint8_t)i, false);
        idle();
        DMA2_Stream2_IRQHandler();
        clear_flags();
        assert(bsp_usart_read(data, sizeof(data)) == 1 && data[0] == (uint8_t)i);
        assert(bsp_usart_read(data, sizeof(data)) == 0);
    }
    /* 中断长期未处理，不能将 DMA 再次回到同一位置误判为零字节。 */
    for (size_t i = 0; i < ring_size; ++i) {rx_dma_byte((uint8_t)i, false);}
    DMA2_Stream2_IRQHandler();
    clear_flags();
    assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
    assert(bsp_usart_read(data, sizeof(data)) == 0);
    /* 最后一字节落在清 HT 与读 NDTR 之间。低 8 位位置回到零，仍须报丢。 */
    for (size_t i = 0; i < ring_size - 1; ++i) {rx_dma_byte((uint8_t)i, false);}
    wrap_before_ndtr = true;
    assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
    assert(!wrap_before_ndtr && bsp_usart_read(data, sizeof(data)) == 0);
}

static void inject_overrun(void)
{
    for (unsigned i = 0; i < 255; ++i) {rx_dma_byte((uint8_t)i, true);}
}

static void inject_more(void)
{
    rx_dma_byte(0x7e, true);
    idle();
}

static void inject_error(void) {receive_byte(0x02, USART_SR_FE);}

static void test_concurrent_read(void)
{
    uint8_t data[32];
    rx_dma_byte(0xa5, true);
    interrupt_on_unlock = inject_more;
    assert(bsp_usart_read(data, sizeof(data)) == 1 && data[0] == 0xa5);
    assert(bsp_usart_read(data, sizeof(data)) == 1 && data[0] == 0x7e);
    rx_dma_byte(0x33, true);
    interrupt_on_unlock = inject_overrun;
    assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
    rx_dma_byte(0x34, true);
    interrupt_on_unlock = inject_error;
    assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
    assert(bsp_usart_read(data, sizeof(data)) == 0);
    basepri = 2U << 4;
    assert(bsp_usart_read(data, sizeof(data)) == 0);
    assert(basepri == (2U << 4));
    basepri = 0U;
}

static void test_rx_dma_errors(void)
{
    uint8_t data[32], cmd[15];
    const uint8_t payload[9] = {7, 0, CHASSIS_MODE_ENABLE, 60};
    assert(SerialFrame_Encode(CHASSIS_MSG_VELOCITY_CMD, payload, 9, cmd) == sizeof(cmd));
    const uint32_t errors[] = {DMA_LISR_TEIF2, DMA_LISR_DMEIF2, DMA_LISR_FEIF2};
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        SerialFrameParserC parser;
        SerialFrame frame;
        SerialFrame_ParserInit(&parser);
        for (size_t j = 0; j < 5; ++j) {rx_dma_byte(cmd[j], true);}
        idle();
        assert(bsp_usart_read(data, sizeof(data)) == 5);
        for (size_t j = 0; j < 5; ++j) {assert(!SerialFrame_ParserFeedByte(&parser, data[j], &frame));}
        rx_dma_byte(0xff, true);
        dma.LISR |= errors[i] | DMA_LISR_HTIF2;
        if (!i) {rx.CR &= ~DMA_SxCR_EN;}
        DMA2_Stream2_IRQHandler();
        clear_flags();
        assert(!(rx.CR & DMA_SxCR_EN) && !(mock1.CR3 & USART_CR3_DMAR));
        assert(bsp_usart_read(data, sizeof(data)) == BSP_USART_RX_LOST);
        SerialFrame_ParserInit(&parser); /* chassis_read_command 在丢失时丢弃残帧。 */
        assert(rx.NDTR == ring_size && (rx.CR & DMA_SxCR_EN));
        for (size_t j = 5; j < sizeof(cmd); ++j) {rx_dma_byte(cmd[j], true);}
        for (size_t j = 0; j < sizeof(cmd); ++j) {rx_dma_byte(cmd[j], true);}
        idle();
        const size_t n = bsp_usart_read(data, sizeof(data));
        assert(n == 25U);
        for (size_t j = 0; j < n; ++j) {
            assert(SerialFrame_ParserFeedByte(&parser, data[j], &frame) == (j + 1U == n));
        }
        assert(frame.msg_id == CHASSIS_MSG_VELOCITY_CMD && memcmp(frame.payload, payload, 9) == 0);
    }
}

static void test_corrupt_frame_at_wrap(void)
{
    uint8_t data[256], cmd[15];
    const uint8_t payload[9] = {8, 0, CHASSIS_MODE_ENABLE, 60};
    assert(SerialFrame_Encode(CHASSIS_MSG_VELOCITY_CMD, payload, 9, cmd) == sizeof(cmd));
    const size_t padding = (rx.NDTR + ring_size - 8U) % ring_size;
    for (size_t i = 0; i < padding; ++i) {rx_dma_byte(0, true);}
    assert(bsp_usart_read(data, sizeof(data)) == padding);
    assert(rx.NDTR == 8U);
    for (size_t i = 0; i < sizeof(cmd); ++i) {rx_dma_byte(cmd[i] ^ (i == 7), true);}
    idle();
    for (size_t i = 0; i < sizeof(cmd); ++i) {rx_dma_byte(cmd[i], true);}
    assert(bsp_usart_read(data, sizeof(data)) == 30);
    SerialFrameParserC parser;
    SerialFrame frame;
    SerialFrame_ParserInit(&parser);
    for (size_t i = 0; i < 30; ++i) {
        assert(SerialFrame_ParserFeedByte(&parser, data[i], &frame) == (i == 29));
    }
    assert(parser.crc_errors == 1 && memcmp(frame.payload, payload, 9) == 0);
}

static void test_tx_dma_errors(void)
{
    uint8_t pair[70], reply;
    const uint32_t errors[] = {DMA_HISR_TEIF7, DMA_HISR_DMEIF7, DMA_HISR_FEIF7};
    assert(!bsp_usart_write(NULL, 1));
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); ++i) {
        primary.count = 0;
        make_group(pair, (uint32_t)i);
        assert(bsp_usart_write(pair, sizeof(pair)));
        const uint32_t setup = DMA_SxCR_CHSEL_2 | DMA_SxCR_MINC | DMA_SxCR_DIR_0 |
            DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;
        assert((tx.CR & setup) == setup && !(tx.CR & DMA_SxCR_CIRC));
        assert(tx.FCR & DMA_SxFCR_FEIE);
        receive_byte(0xff, USART_SR_ORE);
        assert(bsp_usart_read(&reply, 1) == BSP_USART_RX_LOST);
        assert((mock1.CR3 & USART_CR3_DMAT) && (tx.CR & DMA_SxCR_EN));
        tx_dma_byte(true);
        DMA2_Stream7_IRQHandler(); /* 无中断标记，不能释放仍在使用的缓冲区。 */
        assert(!bsp_usart_write(pair, 1));
        dma.HISR |= errors[i] | (i == 0 ? DMA_HISR_TCIF7 : 0);
        DMA2_Stream7_IRQHandler();
        clear_flags();
        tx_index = 0;
        assert(!(tx.CR & DMA_SxCR_EN) && !(mock1.CR3 & USART_CR3_DMAT));
        assert(primary.count == 1);
        rx_dma_byte(0x33, true);
        assert(bsp_usart_read(&reply, 1) == 1 && reply == 0x33);
        assert(bsp_usart_write(pair, sizeof(pair)));
        while (tx.CR & DMA_SxCR_EN) {tx_dma_byte(false);}
        /* EN 已由硬件清零，但中断还未消费 TC，不能覆盖正在交接的缓冲。 */
        assert(!bsp_usart_write(pair, 1));
        DMA2_Stream7_IRQHandler();
        clear_flags();
        assert(primary.count == 71 && memcmp(primary.bytes + 1, pair, 70) == 0);
    }
}

int main(void)
{
    mock1.SR = mock6.SR = USART_SR_TXE | USART_SR_TC;
    bsp_usart_init();
    clear_flags();
    ring_size = rx.NDTR;
    assert(mock1.BRR == 91 && mock6.BRR == 91 && !(mock6.CR1 & USART_CR1_RE));
    assert(enabled[USART1_IRQn] && enabled[USART6_IRQn] && enabled[DMA2_Stream2_IRQn] && enabled[DMA2_Stream7_IRQn]);
    assert(priorities[USART1_IRQn] == 4 && priorities[USART6_IRQn] == 5);
    assert(priorities[DMA2_Stream2_IRQn] == 4 && priorities[DMA2_Stream7_IRQn] == 4);
    assert((mock1.CR1 & USART_CR1_IDLEIE) && !(mock1.CR1 & (USART_CR1_RXNEIE | USART_CR1_TXEIE)));
    assert((mock1.CR3 & USART_CR3_DMAR) && (mock1.CR3 & USART_CR3_EIE));
    assert(rx.PAR == (uintptr_t)&mock1.DR && rx.M0AR && ring_size == 256);
    const uint32_t setup = DMA_SxCR_EN | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE |
        DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE | DMA_SxCR_CHSEL_2;
    assert((rx.CR & setup) == setup && !(rx.CR & DMA_SxCR_DIR_0));
    assert(rx.FCR & DMA_SxFCR_FEIE);
    test_periodic_frames();
    test_debug_batches();
    test_debug_congestion();
    test_interleaved_ack();
    test_mirror_congestion();
    test_full_duplex();
    test_rx_loss_recovery();
    test_continuous_rx();
    test_concurrent_read();
    test_rx_dma_errors();
    test_corrupt_frame_at_wrap();
    test_tx_dma_errors();
    puts("test_bsp_usart PASSED (100000 telemetry pairs, 100000 debug batches, ACK, congestion, duplex, IDLE, DMA wrap and recovery)");
    return 0;
}

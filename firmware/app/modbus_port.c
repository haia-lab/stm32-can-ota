/**
 * @file    modbus_port.c
 * @brief   Modbus RTU 的硬件适配层（USART1 + PB0 方向控制，寄存器级实现）
 */
#include "modbus_port.h"
#include "main.h"

/* ---------------- 硬件参数 ---------------- */
#define MB_UART_BAUDRATE      9600u

#define MB_DE_GPIO_PORT       GPIOB
#define MB_DE_GPIO_PIN        GPIO_PIN_0

#define MB_DE_TX()            HAL_GPIO_WritePin(MB_DE_GPIO_PORT, MB_DE_GPIO_PIN, GPIO_PIN_SET)
#define MB_DE_RX()            HAL_GPIO_WritePin(MB_DE_GPIO_PORT, MB_DE_GPIO_PIN, GPIO_PIN_RESET)

static mb_byte_handler_t s_handler = 0;

volatile uint32_t g_mb_ore = 0u;   /* 接收溢出计数（诊断用） */

#if MB_DEBUG_LOOPBACK
/* 回环自测时的捕获缓冲：非空时中断把字节存进这里，而不是喂给协议栈 */
static uint8_t  *s_cap_buf = 0;
static uint16_t  s_cap_len = 0;
static uint16_t  s_cap_max = 0;
#endif
static uint32_t          s_us_per_tick = 72u;   /* SystemCoreClock / 1e6 */

/* ---------------- DWT 微秒计时 ---------------- */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    {
        uint32_t mhz = SystemCoreClock / 1000000u;
        s_us_per_tick = (mhz == 0u) ? 72u : mhz;
    }
}

uint32_t ModbusPort_NowUs(void)
{
    return (uint32_t)(DWT->CYCCNT / s_us_per_tick);
}

/* ---------------- 初始化 ---------------- */
void ModbusPort_Init(mb_byte_handler_t handler)
{
    uint32_t tmp;

    s_handler = handler;

    /* 1. 时钟：GPIOA / GPIOB / USART1 */
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_USART1EN;
    tmp = RCC->APB2ENR;   /* 读一次，保证时钟稳定（防编译优化掉） */
    (void)tmp;

    /* 2. PA9 = 复用推挽输出 50MHz；PA10 = 浮空输入
     *    注意：PA8~PA15 在 GPIOA->CRH，不是 CRL！
     *    CRL 管 PA0~PA7，误写会改掉 PA2(USART2_TX) 导致调试串口失声。 */
    tmp = GPIOA->CRH;
    tmp &= ~(0xFu << 4);          /* PA9  [7:4]  */
    tmp |=  (0xBu << 4);          /* 1011: AF 推挽, 50MHz */
    tmp &= ~(0xFu << 8);          /* PA10 [11:8] */
    tmp |=  (0x4u << 8);          /* 0100: 浮空输入 */
    GPIOA->CRH = tmp;

    /* 3. PB0 = 推挽输出，默认低（接收态） */
    MB_DE_RX();
    tmp = GPIOB->CRL;
    tmp &= ~0xFu;                 /* PB0 [3:0] */
    tmp |=  0x3u;                 /* 0011: 推挽输出, 50MHz */
    GPIOB->CRL = tmp;
    MB_DE_RX();

    /* 4. USART1：9600 8N1，使能收发与接收中断
     *    BRR = fCK / baud（16 倍过采样时即 USARTDIV 的定点形式）
     *    72MHz / 9600 = 7500 = 0x1D4C */
    USART1->CR1 = 0u;
    USART1->CR2 = 0u;
    USART1->CR3 = 0u;
    USART1->BRR = (uint16_t)((SystemCoreClock + (MB_UART_BAUDRATE / 2u)) / MB_UART_BAUDRATE);
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    /* 5. NVIC：优先级 6（低于 FreeRTOS 的 syscall 阈值 5 之外，本 ISR 不调 RTOS API） */
    NVIC_SetPriority(USART1_IRQn, 6u);
    NVIC_EnableIRQ(USART1_IRQn);

    /* 6. 微秒计时 */
    dwt_init();
}

/* ---------------- 发送 ---------------- */
void ModbusPort_Send(const uint8_t *data, uint16_t len)
{
    uint16_t i;

    if ((data == 0) || (len == 0u))
    {
        return;
    }

    /* 半双工：发送期间不要接收中断（部分模块 DE/RE 未并联，会收到自己的回波） */
    USART1->CR1 &= ~USART_CR1_RXNEIE;

    MB_DE_TX();

    /* 收发器使能需要很短的时间（SP3485 典型 <100ns），这里留一点余量 */
    {
        volatile uint32_t d = 40u;
        while (d-- != 0u) { }
    }

    for (i = 0u; i < len; i++)
    {
        while ((USART1->SR & USART_SR_TXE) == 0u)
        {
            /* 等待发送数据寄存器空 */
        }
        USART1->DR = data[i];
    }

    /* 关键：必须等 TC（发送完成），不能只等 TXE。
     * TXE 只表示数据已从 DR 搬进移位寄存器，此时切方向会截断最后一字节。 */
    while ((USART1->SR & USART_SR_TC) == 0u)
    {
        /* 等待最后一个停止位移出 */
    }

    MB_DE_RX();

    /* 清掉可能残留的回波字节，再恢复接收中断 */
    (void)USART1->SR;
    (void)USART1->DR;

    USART1->CR1 |= USART_CR1_RXNEIE;
}

#if MB_DEBUG_LOOPBACK
uint16_t ModbusPort_DebugLoopback(const uint8_t *data, uint16_t len,
                                  uint8_t *out, uint16_t out_max)
{
    uint16_t i;
    uint32_t t0;

    if ((data == 0) || (out == 0) || (len == 0u) || (len > out_max))
    {
        return 0u;
    }

    /* 进入捕获模式：中断把收到的字节存进 out */
    s_cap_buf = out;
    s_cap_len = 0u;
    s_cap_max = out_max;

    USART1->CR1 |= USART_CR1_RXNEIE;

    MB_DE_TX();
    for (i = 0u; i < len; i++)
    {
        while ((USART1->SR & USART_SR_TXE) == 0u) { }
        USART1->DR = data[i];
    }
    while ((USART1->SR & USART_SR_TC) == 0u) { }
    MB_DE_RX();

    /* 等待回环数据收齐：每字节约 1042 us（9600），留 2 ms 余量 */
    t0 = ModbusPort_NowUs();
    while (s_cap_len < len)
    {
        if ((uint32_t)(ModbusPort_NowUs() - t0) > (uint32_t)(len * 1100u + 2000u))
        {
            break;
        }
    }

    s_cap_buf = 0;
    return s_cap_len;
}
#endif

/* ---------------- 接收中断 ---------------- */
void USART1_IRQHandler(void)
{
    uint32_t sr = USART1->SR;

    /* 溢出错误：先读 SR 再读 DR 即可清除 */
    if ((sr & (USART_SR_RXNE | USART_SR_ORE)) != 0u)
    {
        uint8_t byte = (uint8_t)(USART1->DR & 0xFFu);

        if ((sr & USART_SR_ORE) != 0u)
        {
            g_mb_ore++;
        }

        if ((sr & USART_SR_RXNE) != 0u)
        {
#if MB_DEBUG_LOOPBACK
            if (s_cap_buf != 0)
            {
                if (s_cap_len < s_cap_max)
                {
                    s_cap_buf[s_cap_len++] = byte;
                }
            }
            else
#endif
            if (s_handler != 0)
            {
                s_handler(byte, ModbusPort_NowUs());
            }
        }
    }
}

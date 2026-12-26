/* USART1 PB6/PB7 115200 8N1
 * RX: DMA2 Stream2 Ch4 循环写入环形缓冲; IDLE/HT/TC 与错误中断 (EIE) 唤醒读取
 * TX: DMA2 Stream7 Ch4 非阻塞单缓冲发送 */
#include <string.h>
#include "stm32f4xx.h"
#include "bsp.h"

#define RX_SIZE 256u                  /* 115200 下约 22ms 数据 */
#define TX_SIZE 128u                  /* 容纳 ODOM+DEBUG+METRICS 多帧合并 */

/* 保持在普通 SRAM (0x20000000), 严禁放入无法被 DMA 访问的 CCMRAM */
static uint8_t rx_ring[RX_SIZE];
static uint8_t tx_buf[TX_SIZE];
static uint32_t rx_tail;
static volatile uint16_t uart_err_cnt;
static void (*rx_notify_cb)(void);

void Uart_SetRxNotify(void (*cb)(void)) {
    rx_notify_cb = cb;
}

void Uart_Init(uint32_t irq_prio) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA2EN;
    (void)RCC->AHB1ENR;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;

    /* PB6=TX, PB7=RX (AF7), RX 开启上拉防悬空误触发 */
    GPIOB->MODER = (GPIOB->MODER & ~(0xFu << 12)) | (0xAu << 12);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << 14)) | (1u << 14);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0xFFu << 24)) | (0x77u << 24);

    /* 先停 DMA 并清空全部标志位再配置 */
    DMA2_Stream2->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream2->CR & DMA_SxCR_EN) {}
    DMA2->LIFCR = DMA_LIFCR_CTCIF2 | DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTEIF2 |
                  DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;

    rx_tail = 0u;
    uart_err_cnt = 0u;

    DMA2_Stream2->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uint32_t)rx_ring;
    DMA2_Stream2->NDTR = RX_SIZE;
    DMA2_Stream2->CR = (4u << 25) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE | DMA_SxCR_TCIE;
    DMA2_Stream2->CR |= DMA_SxCR_EN;

    DMA2_Stream7->CR &= ~DMA_SxCR_EN;
    while (DMA2_Stream7->CR & DMA_SxCR_EN) {}
    DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 |
                  DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
    DMA2_Stream7->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream7->CR = (4u << 25) | DMA_SxCR_MINC | DMA_SxCR_DIR_0;

    USART1->BRR = (84000000u + 115200u / 2u) / 115200u;
    USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE;

    /* RX IDLE 与 DMA HT/TC 设为同一抢占优先级, 避免同源唤醒互相抢占 */
    NVIC_SetPriority(USART1_IRQn, irq_prio);
    NVIC_SetPriority(DMA2_Stream2_IRQn, irq_prio);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(DMA2_Stream2_IRQn);
}

void USART1_IRQHandler(void) {
    uint32_t sr = USART1->SR;
    if (sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        (void)USART1->DR;                                /* 读 SR 再读 DR 清除硬件错误 */
        if (uart_err_cnt < 0xFFFFu) uart_err_cnt++;
    } else if (sr & USART_SR_IDLE) {
        (void)USART1->DR;                                /* 读 SR 再读 DR 清除 IDLE */
    }
    if (rx_notify_cb) rx_notify_cb();
}

void DMA2_Stream2_IRQHandler(void) {
    uint32_t lisr = DMA2->LISR;
    if (lisr & (DMA_LISR_TEIF2 | DMA_LISR_DMEIF2)) {
        if (uart_err_cnt < 0xFFFFu) uart_err_cnt++;
    }
    DMA2->LIFCR = DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTCIF2 | DMA_LIFCR_CTEIF2 |
                  DMA_LIFCR_CDMEIF2 | DMA_LIFCR_CFEIF2;
    if (rx_notify_cb) rx_notify_cb();
}

size_t Uart_Read(uint8_t *out, size_t max) {
    uint32_t head = (RX_SIZE - DMA2_Stream2->NDTR) % RX_SIZE;
    __DMB();
    size_t n = 0;
    while (rx_tail != head && n < max) {
        out[n++] = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1u) % RX_SIZE;
    }
    return n;
}

int Uart_Send(const uint8_t *data, size_t n) {
    if (n == 0u || n > sizeof tx_buf || (DMA2_Stream7->CR & DMA_SxCR_EN)) return 0;
    memcpy(tx_buf, data, n);
    DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 |
                  DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
    DMA2_Stream7->M0AR = (uint32_t)tx_buf;
    DMA2_Stream7->NDTR = (uint32_t)n;
    DMA2_Stream7->CR |= DMA_SxCR_EN;
    return 1;
}

uint16_t Uart_ErrorCount(void) {
    return uart_err_cnt;
}

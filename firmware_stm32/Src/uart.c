/* USART1 PB6/PB7 115200 8N1
 * RX: DMA2 Stream2 Ch4 循环写入环形缓冲; IDLE/半满/全满中断只用于唤醒主循环
 * TX: DMA2 Stream7 Ch4 */
#include <string.h>
#include "stm32f4xx.h"
#include "bsp.h"

#define RX_SIZE 256u                  /* 115200 下约 22ms 数据, 主循环远快于此 */
static uint8_t rx_ring[RX_SIZE];
static uint8_t tx_buf[96];
static uint32_t rx_tail;

void Uart_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_DMA2EN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    GPIOB->MODER = (GPIOB->MODER & ~(0xFu << 12)) | (0xAu << 12);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << 14)) | (1u << 14);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0xFFu << 24)) | (0x77u << 24);

    DMA2_Stream2->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream2->M0AR = (uint32_t)rx_ring;
    DMA2_Stream2->NDTR = RX_SIZE;
    DMA2_Stream2->CR = (4u << 25) | DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_HTIE | DMA_SxCR_TCIE;
    DMA2_Stream2->CR |= DMA_SxCR_EN;
    DMA2_Stream7->PAR = (uint32_t)&USART1->DR;
    DMA2_Stream7->CR = (4u << 25) | DMA_SxCR_MINC | DMA_SxCR_DIR_0;

    USART1->BRR = (84000000u + 115200u / 2) / 115200u;
    USART1->CR3 = USART_CR3_DMAR | USART_CR3_DMAT;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_IDLEIE;
    NVIC_SetPriority(USART1_IRQn, 3);
    NVIC_SetPriority(DMA2_Stream2_IRQn, 3);
    NVIC_EnableIRQ(USART1_IRQn);
    NVIC_EnableIRQ(DMA2_Stream2_IRQn);
}

void USART1_IRQHandler(void) {
    if (USART1->SR & (USART_SR_IDLE | USART_SR_ORE)) (void)USART1->DR;   /* 读 SR 再读 DR 清标志 */
}

void DMA2_Stream2_IRQHandler(void) {
    DMA2->LIFCR = DMA_LIFCR_CHTIF2 | DMA_LIFCR_CTCIF2;
}

size_t Uart_Read(uint8_t *out, size_t max) {
    uint32_t head = (RX_SIZE - DMA2_Stream2->NDTR) % RX_SIZE;
    size_t n = 0;
    while (rx_tail != head && n < max) {
        out[n++] = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1) % RX_SIZE;
    }
    return n;
}

int Uart_Send(const uint8_t *data, size_t n) {
    if ((DMA2_Stream7->CR & DMA_SxCR_EN) || n > sizeof tx_buf) return 0;
    memcpy(tx_buf, data, n);
    DMA2->HIFCR = DMA_HIFCR_CTCIF7 | DMA_HIFCR_CHTIF7 | DMA_HIFCR_CTEIF7 |
                  DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CFEIF7;
    DMA2_Stream7->M0AR = (uint32_t)tx_buf;
    DMA2_Stream7->NDTR = n;
    DMA2_Stream7->CR |= DMA_SxCR_EN;
    return 1;
}

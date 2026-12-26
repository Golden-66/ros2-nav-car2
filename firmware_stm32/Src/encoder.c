/* 左: TIM2 PA0/PA1 (AF1)  右: TIM3 PA6/PA7 (AF2)
 * 编码器电平待实板确认:
 *   3.3V 推挽: 直接接 (ENCODER_INTERNAL_PULLUP=0)
 *   开漏 OC:   外部或内部上拉至 3.3V (ENCODER_INTERNAL_PULLUP=1)
 *   5V 推挽:   优先加电平转换; 若直连耐 5V 引脚必须设 ENCODER_INTERNAL_PULLUP=0 */
#include "stm32f4xx.h"
#include "bsp.h"
#include "config.h"

static uint16_t prev_left, prev_right;

static void encoder_timer(TIM_TypeDef *t) {
    t->CR1 = 0u;
    t->ARR = 0xFFFFu;
    t->CNT = 0u;
    /* APB1 定时器 84MHz: ICxF=8 (f_DTS/8, N=6 -> 滤波窗 ~0.57us 抗电机 EMI) */
    t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (8u << 4) | (8u << 12);
    t->SMCR = 3u;                            /* 编码器模式 3: 4 倍频 */
    t->CR1 = TIM_CR1_CEN;
}

static void pin_af(uint32_t pin, uint32_t af) {
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
#if ENCODER_INTERNAL_PULLUP
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
#else
    GPIOA->PUPDR &= ~(3u << (pin * 2u));
#endif
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFu << (pin * 4u))) | (af << (pin * 4u));
}

void Encoder_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    (void)RCC->AHB1ENR;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    (void)RCC->APB1ENR;

    pin_af(0, 1); pin_af(1, 1);
    pin_af(6, 2); pin_af(7, 2);
    encoder_timer(TIM2);
    encoder_timer(TIM3);

    prev_left = (uint16_t)TIM2->CNT;
    prev_right = (uint16_t)TIM3->CNT;
}

void Encoder_Read(int16_t *left, int16_t *right) {
    /* 16 位无符号差值转有符号, 自动处理 0xFFFF 回绕 */
    uint16_t now_left = (uint16_t)TIM2->CNT;
    uint16_t now_right = (uint16_t)TIM3->CNT;
    *left = (int16_t)((int16_t)(now_left - prev_left) * LEFT_ENCODER_SIGN);
    *right = (int16_t)((int16_t)(now_right - prev_right) * RIGHT_ENCODER_SIGN);
    prev_left = now_left;
    prev_right = now_right;
}

#include "stm32f4xx.h"
#include "bsp.h"
#include "config.h"

/* 左: TIM2 PA0/PA1 (AF1)  右: TIM3 PA6/PA7 (AF2) */
static uint16_t prev_left, prev_right;

static void encoder_timer(TIM_TypeDef *t) {
    t->ARR = 0xFFFF;
    t->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_0 | (3u << 4) | (3u << 12); /* 输入滤波 */
    t->SMCR = 3;                  /* 编码器模式3: 4倍频 */
    t->CR1 = TIM_CR1_CEN;
}

static void pin_af(uint32_t pin, uint32_t af) {
    GPIOA->MODER = (GPIOA->MODER & ~(3u << (pin * 2))) | (2u << (pin * 2));
    GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << (pin * 2))) | (1u << (pin * 2));
    GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(0xFu << (pin * 4))) | (af << (pin * 4));
}

void Encoder_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;
    pin_af(0, 1); pin_af(1, 1);
    pin_af(6, 2); pin_af(7, 2);
    encoder_timer(TIM2);
    encoder_timer(TIM3);
}

void Encoder_Read(int16_t *left, int16_t *right) {
    /* 16位差值, 自动处理计数器回绕 */
    uint16_t now_left = (uint16_t)TIM2->CNT, now_right = (uint16_t)TIM3->CNT;
    *left = (int16_t)(now_left - prev_left) * LEFT_ENCODER_SIGN;
    *right = (int16_t)(now_right - prev_right) * RIGHT_ENCODER_SIGN;
    prev_left = now_left;
    prev_right = now_right;
}

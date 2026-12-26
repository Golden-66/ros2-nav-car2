/* TB6612: PWMA=PA8 PWMB=PA9 AIN1=PC4 AIN2=PC5 BIN1=PB0 BIN2=PB1 STBY=PC0 */
#include "stm32f4xx.h"
#include "bsp.h"
#include "config.h"

static void pin_output(GPIO_TypeDef *g, uint32_t pin) {
    g->MODER = (g->MODER & ~(3u << (pin * 2))) | (1u << (pin * 2));
}

static void pin_write(GPIO_TypeDef *g, uint32_t pin, int v) {
    g->BSRR = v ? (1u << pin) : (1u << (pin + 16));
}

static void drive(int16_t pwm, GPIO_TypeDef *g, uint32_t in1, uint32_t in2,
                  volatile uint32_t *ccr) {
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < -PWM_MAX) pwm = -PWM_MAX;
    pin_write(g, in1, pwm > 0);
    pin_write(g, in2, pwm < 0);
    *ccr = (uint32_t)(pwm < 0 ? -pwm : pwm);
}

void Motor_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;

    pin_output(GPIOC, 4); pin_output(GPIOC, 5);
    pin_output(GPIOB, 0); pin_output(GPIOB, 1);
    pin_output(GPIOC, 0);

    /* PA8/PA9 复用为 TIM1_CH1/CH2 (AF1) */
    GPIOA->MODER = (GPIOA->MODER & ~(0xFu << 16)) | (0xAu << 16);
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~0xFFu) | 0x11u;

    TIM1->PSC = 10 - 1;                     /* 定时器时钟 168MHz */
    TIM1->ARR = PWM_MAX - 1;                 /* 16.8kHz */
    TIM1->CCMR1 = (6u << 4) | TIM_CCMR1_OC1PE | (6u << 12) | TIM_CCMR1_OC2PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_CEN;

    Motor_Apply(0, 0, 1);
    pin_write(GPIOC, 0, 1);                  /* STBY */
}

void Motor_Apply(int16_t left, int16_t right, int brake) {
    if (brake) {                             /* IN1=IN2=1: TB6612 短路刹车 */
        pin_write(GPIOC, 4, 1); pin_write(GPIOC, 5, 1);
        pin_write(GPIOB, 0, 1); pin_write(GPIOB, 1, 1);
        TIM1->CCR1 = TIM1->CCR2 = 0;
        return;
    }
    drive(left * LEFT_MOTOR_SIGN, GPIOC, 4, 5, &TIM1->CCR1);
    drive(right * RIGHT_MOTOR_SIGN, GPIOB, 0, 1, &TIM1->CCR2);
}

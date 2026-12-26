/* TB6612:
 *   PWMA=PA8 (TIM1_CH1 AF1)
 *   PWMB=PE11 (TIM1_CH2 AF1, 默认避开 PA9, 待实板确认 PE11 是否空闲)
 *   AIN1=PC4 AIN2=PC5 BIN1=PB0 BIN2=PB1 STBY=PC0
 * 调试安全: 打断点前务必断开电机电源! 冻结 TIM1 计数器后 PWM 引脚可能停在高电平。 */
#include "stm32f4xx.h"
#include "bsp.h"
#include "config.h"

static int8_t prev_dir_l, prev_dir_r;

static void pin_output(GPIO_TypeDef *g, uint32_t pin) {
    g->MODER = (g->MODER & ~(3u << (pin * 2u))) | (1u << (pin * 2u));
}

static void pin_af(GPIO_TypeDef *g, uint32_t pin, uint32_t af) {
    g->MODER = (g->MODER & ~(3u << (pin * 2u))) | (2u << (pin * 2u));
    if (pin < 8u) {
        g->AFR[0] = (g->AFR[0] & ~(0xFu << (pin * 4u))) | (af << (pin * 4u));
    } else {
        uint32_t sh = (pin - 8u) * 4u;
        g->AFR[1] = (g->AFR[1] & ~(0xFu << sh)) | (af << sh);
    }
}

static void pin_write(GPIO_TypeDef *g, uint32_t pin, int v) {
    g->BSRR = v ? (1u << pin) : (1u << (pin + 16u));
}

static void drive_channel(int16_t pwm, GPIO_TypeDef *g, uint32_t in1, uint32_t in2,
                          volatile uint32_t *ccr, int8_t *prev_dir) {
    if (pwm > PWM_MAX) pwm = PWM_MAX;
    if (pwm < -PWM_MAX) pwm = -PWM_MAX;
    int8_t dir = (pwm > 0) ? 1 : (pwm < 0 ? -1 : 0);

    /* 正反转过零保护: 换向当拍先置 CCR=0, 避免方向脚先变而 OCxPE 旧占空比延后一拍产生反向毛刺 */
    if (*prev_dir != 0 && dir != 0 && *prev_dir != dir) {
        *ccr = 0u;
        pin_write(g, in1, 0);
        pin_write(g, in2, 0);
        *prev_dir = 0;
        return;
    }

    pin_write(g, in1, dir > 0);
    pin_write(g, in2, dir < 0);
    *ccr = (uint32_t)(pwm < 0 ? -pwm : pwm);
    *prev_dir = dir;
}

void Motor_Init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN;
#if MOTOR_USE_PE11_FOR_PWMB
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
#endif
    (void)RCC->AHB1ENR;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->APB2ENR;

    /* 先拉低 STBY 与方向脚, 确保上电初始化瞬间无误输出 */
    pin_write(GPIOC, 0, 0);
    pin_write(GPIOC, 4, 0); pin_write(GPIOC, 5, 0);
    pin_write(GPIOB, 0, 0); pin_write(GPIOB, 1, 0);
    pin_output(GPIOC, 0);
    pin_output(GPIOC, 4); pin_output(GPIOC, 5);
    pin_output(GPIOB, 0); pin_output(GPIOB, 1);

    /* PWMA: PA8 (TIM1_CH1 AF1); PWMB: 默认 PE11 (TIM1_CH2 AF1) 避开 PA9 */
    pin_af(GPIOA, 8, 1);
#if MOTOR_USE_PE11_FOR_PWMB
    pin_af(GPIOE, 11, 1);
#else
    pin_af(GPIOA, 9, 1);
#endif

    TIM1->PSC = 10u - 1u;                    /* APB2 定时器 168MHz -> 16.8MHz */
    TIM1->ARR = PWM_MAX - 1u;                /* 16.8kHz (< TB6612 100kHz 上限) */
    TIM1->CCR1 = 0u;
    TIM1->CCR2 = 0u;
    TIM1->CCMR1 = (6u << 4) | TIM_CCMR1_OC1PE | (6u << 12) | TIM_CCMR1_OC2PE;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM1->BDTR = TIM_BDTR_MOE;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->CR1 = TIM_CR1_CEN;

    prev_dir_l = prev_dir_r = 0;
    Motor_Apply(0, 0, 1, 0);
}

void Motor_Apply(int16_t left, int16_t right, int brake, int disable) {
    if (disable) {
        /* 堵转/严重故障锁存: 拉低 STBY(PC0) 硬件切断 TB6612 输出 */
        TIM1->CCR1 = 0u;
        TIM1->CCR2 = 0u;
        pin_write(GPIOC, 4, 0); pin_write(GPIOC, 5, 0);
        pin_write(GPIOB, 0, 0); pin_write(GPIOB, 1, 0);
        pin_write(GPIOC, 0, 0);
        prev_dir_l = prev_dir_r = 0;
        return;
    }

    pin_write(GPIOC, 0, 1);                  /* 使能 STBY */
    if (brake) {
        /* IN1=IN2=1: TB6612 短路刹车 */
        TIM1->CCR1 = 0u;
        TIM1->CCR2 = 0u;
        pin_write(GPIOC, 4, 1); pin_write(GPIOC, 5, 1);
        pin_write(GPIOB, 0, 1); pin_write(GPIOB, 1, 1);
        prev_dir_l = prev_dir_r = 0;
        return;
    }

    drive_channel((int16_t)(left * LEFT_MOTOR_SIGN), GPIOC, 4, 5, &TIM1->CCR1, &prev_dir_l);
    drive_channel((int16_t)(right * RIGHT_MOTOR_SIGN), GPIOB, 0, 1, &TIM1->CCR2, &prev_dir_r);
}

/* 时钟: 复位默认 HSI 16MHz, 不依赖外部晶振 */
#include <math.h>
#include "stm32f4xx.h"
#include "motor.h"
#include "encoder.h"
#include "pid.h"
#include "protocol.h"
#include "board.h"

#define DT 0.010f
#define PI_F 3.14159265f

static PID_Controller pid_left, pid_right;
static Encoder_Data_t enc;
static Proto_Parser_t parser;

static volatile float target_v, target_w;
static volatile uint32_t cmd_age_ms = CMD_TIMEOUT_MS;
static volatile float odom[5];             /* vx, wz, x, y, yaw */
static volatile uint8_t odom_ready;

/* USART1: PB6=TX PB7=RX, 115200 8N1 */
static void uart_init(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    GPIOB->MODER = (GPIOB->MODER & ~(0xFu << 12)) | (0xAu << 12);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << 14)) | (1u << 14);
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0xFFu << 24)) | (0x77u << 24);
    USART1->BRR = (16000000u + 115200u / 2) / 115200u;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(USART1_IRQn, 1);
    NVIC_EnableIRQ(USART1_IRQn);
}

static void control_timer_init(void) {
    RCC->APB1ENR |= RCC_APB1ENR_TIM6EN;
    TIM6->PSC = 1600 - 1;                  /* 10kHz */
    TIM6->ARR = 100 - 1;                   /* 10ms */
    TIM6->EGR = TIM_EGR_UG;
    TIM6->SR = 0;
    TIM6->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM6_DAC_IRQn, 2);
    NVIC_EnableIRQ(TIM6_DAC_IRQn);
    TIM6->CR1 = TIM_CR1_CEN;
}

void USART1_IRQHandler(void) {
    if (USART1->SR & (USART_SR_RXNE | USART_SR_ORE)) {
        uint8_t ch = (uint8_t)USART1->DR;  /* 读 DR 同时清除 ORE */
        float v[5];
        if (Proto_Parse(&parser, ch, v) == PROTO_TYPE_CMD &&
            isfinite(v[0]) && isfinite(v[1])) {
            target_v = v[0];
            target_w = v[1];
            cmd_age_ms = 0;
        }
    }
}

void TIM6_DAC_IRQHandler(void) {
    TIM6->SR = 0;
    Encoder_Update(&enc, DT);

    float dyaw = enc.angular_speed * DT;
    float mid = odom[4] + dyaw / 2.0f;
    odom[0] = enc.linear_speed;
    odom[1] = enc.angular_speed;
    odom[2] += enc.linear_speed * DT * cosf(mid);
    odom[3] += enc.linear_speed * DT * sinf(mid);
    float yaw = odom[4] + dyaw;
    if (yaw > PI_F) yaw -= 2.0f * PI_F;
    if (yaw < -PI_F) yaw += 2.0f * PI_F;
    odom[4] = yaw;

    if (cmd_age_ms < CMD_TIMEOUT_MS) cmd_age_ms += 10;
    float v = target_v, w = target_w;
    if (cmd_age_ms >= CMD_TIMEOUT_MS) v = w = 0.0f;

    if (v == 0.0f && w == 0.0f) {
        PID_Reset(&pid_left);
        PID_Reset(&pid_right);
        Motor_Stop_All();
    } else {
        float vl = v - w * WHEEL_TRACK_METERS / 2.0f;
        float vr = v + w * WHEEL_TRACK_METERS / 2.0f;
        Motor_Set_Left((int16_t)PID_Incremental_Calc(&pid_left, vl, enc.left_speed_m_s));
        Motor_Set_Right((int16_t)PID_Incremental_Calc(&pid_right, vr, enc.right_speed_m_s));
    }

    static uint8_t div;
    if (++div >= 2) { div = 0; odom_ready = 1; }   /* 50Hz */
}

int main(void) {
    Motor_Init();
    Encoder_Init();
    PID_Init(&pid_left, PID_KP, PID_KI, PID_KD, 300.0f, 1000.0f);
    PID_Init(&pid_right, PID_KP, PID_KI, PID_KD, 300.0f, 1000.0f);
    uart_init();
    control_timer_init();

    while (1) {
        if (!odom_ready) continue;
        float v[5];
        __disable_irq();
        for (int i = 0; i < 5; i++) v[i] = odom[i];
        odom_ready = 0;
        __enable_irq();

        uint8_t frame[PROTO_MAX_FRAME];
        size_t n = Proto_Pack(frame, PROTO_TYPE_ODOM, v);
        for (size_t i = 0; i < n; i++) {
            while (!(USART1->SR & USART_SR_TXE)) {}
            USART1->DR = frame[i];
        }
    }
}

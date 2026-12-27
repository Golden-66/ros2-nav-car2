/* 故障安全停机与 HardFault 现场寄存器锁存 (供裸机与 FreeRTOS 共用) */
#include "stm32f4xx.h"
#include "bsp.h"

typedef struct {
    uint32_t cfsr;
    uint32_t hfsr;
    uint32_t bfar;
    uint32_t mmfar;
} Fault_Snapshot_t;

volatile Fault_Snapshot_t g_fault_snapshot;

void Fault_SafeStop(void) {
    __disable_irq();
    Can_EmergencyStop();     /* 立即向伺服下发 0x200 零电流急停帧 */
    for (;;) {}              /* 等待 IWDG 复位或调试器接管 */
}

void HardFault_Handler(void) {
    g_fault_snapshot.cfsr  = SCB->CFSR;
    g_fault_snapshot.hfsr  = SCB->HFSR;
    g_fault_snapshot.bfar  = SCB->BFAR;
    g_fault_snapshot.mmfar = SCB->MMFAR;
    Fault_SafeStop();
}

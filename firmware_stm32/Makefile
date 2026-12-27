# 首次使用先运行: make deps
# 裸机基线构建 (默认):        make                    -> firmware.bin
# 全静态 FreeRTOS 构建:       make RTOS=1             -> firmware_rtos.bin
# 裸板 bxCAN 回环自测构建:    make CAN_LOOPBACK=1     -> firmware.bin (无需收发器/电机)
CC      = arm-none-eabi-gcc
OBJCOPY = arm-none-eabi-objcopy
SIZE    = arm-none-eabi-size

RTOS         ?= 0
CAN_LOOPBACK ?= 0

CPU     = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS  = $(CPU) -DSTM32F407xx -DHSE_VALUE=8000000U -DCAN_LOOPBACK_TEST=$(CAN_LOOPBACK) \
          -O2 -g3 -Wall -Wextra -Wdouble-promotion -ffunction-sections -fdata-sections \
          -IInc -IApp -I../common -Ideps/device/Include -Ideps/cmsis/CMSIS/Core/Include

COMMON_SRC = Src/clock.c Src/dwt.c Src/can.c Src/fault.c Src/uart.c \
             App/app.c App/pid.c ../common/protocol.c ../common/can_servo.c \
             startup/system_stm32f4xx.c startup/startup_stm32f407xx.s

ifeq ($(RTOS),1)
TARGET   = firmware_rtos
RTOS_DIR = deps/freertos
CFLAGS  += -I$(RTOS_DIR)/include -I$(RTOS_DIR)/portable/GCC/ARM_CM4F
SRC      = $(COMMON_SRC) Src/main_rtos.c \
           $(RTOS_DIR)/tasks.c $(RTOS_DIR)/list.c $(RTOS_DIR)/queue.c \
           $(RTOS_DIR)/portable/GCC/ARM_CM4F/port.c
else
TARGET   = firmware
SRC      = $(COMMON_SRC) Src/main.c
endif

LDFLAGS = -Tstartup/stm32f407ve.ld -Wl,--gc-sections -Wl,-Map=$(TARGET).map \
          --specs=nano.specs --specs=nosys.specs -lm

all: $(TARGET).bin

$(TARGET).bin: $(SRC) Inc/*.h App/*.h ../common/protocol.h ../common/can_servo.h startup/stm32f407ve.ld
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -o $(TARGET).elf
	$(OBJCOPY) -O binary $(TARGET).elf $@
	$(SIZE) $(TARGET).elf

deps:
	if [ ! -d deps/device ]; then git clone --depth 1 https://github.com/STMicroelectronics/cmsis_device_f4 deps/device; fi
	if [ ! -d deps/cmsis ]; then git clone --depth 1 -b 5.9.0 https://github.com/ARM-software/CMSIS_5 deps/cmsis; fi
	if [ ! -d deps/freertos ]; then git clone --depth 1 -b V11.1.0 https://github.com/FreeRTOS/FreeRTOS-Kernel deps/freertos; fi

flash: $(TARGET).bin
	st-flash --reset write $(TARGET).bin 0x08000000

clean:
	rm -f firmware.elf firmware.bin firmware.map firmware_rtos.elf firmware_rtos.bin firmware_rtos.map

.PHONY: all deps flash clean

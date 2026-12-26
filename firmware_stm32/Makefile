# 首次使用先运行: make deps
CC = arm-none-eabi-gcc
CPU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS = $(CPU) -DSTM32F407xx -O2 -Wall -ffunction-sections -fdata-sections \
         -DHSE_VALUE=8000000U -IInc -IApp -I../common -Ideps/device/Include -Ideps/cmsis/CMSIS/Core/Include
SRC = $(wildcard Src/*.c App/*.c) ../common/protocol.c startup/system_stm32f4xx.c startup/startup_stm32f407xx.s

firmware.bin: $(SRC) Inc/*.h App/*.h ../common/protocol.h
	$(CC) $(CFLAGS) $(SRC) -Tstartup/stm32f407ve.ld -Wl,--gc-sections --specs=nano.specs --specs=nosys.specs -lm -o firmware.elf
	arm-none-eabi-objcopy -O binary firmware.elf $@

deps:
	git clone --depth 1 https://github.com/STMicroelectronics/cmsis_device_f4 deps/device
	git clone --depth 1 -b 5.9.0 https://github.com/ARM-software/CMSIS_5 deps/cmsis

flash: firmware.bin
	st-flash --reset write firmware.bin 0x08000000

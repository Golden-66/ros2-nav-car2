CC     ?= gcc
CFLAGS  = -std=c11 -O2 -g -Wall -Wextra -Werror -Wdouble-promotion \
          -fsanitize=address,undefined -I../common -I../firmware_stm32/App

all: test

test_protocol: test_protocol.c ../common/protocol.c ../common/protocol.h
	$(CC) $(CFLAGS) test_protocol.c ../common/protocol.c -o $@

test_can_servo: test_can_servo.c ../common/can_servo.c ../common/can_servo.h
	$(CC) $(CFLAGS) test_can_servo.c ../common/can_servo.c -o $@

test_app: test_app.c ../common/protocol.c ../common/can_servo.c \
          ../firmware_stm32/App/app.c ../firmware_stm32/App/pid.c \
          ../common/protocol.h ../common/can_servo.h \
          ../firmware_stm32/App/app.h ../firmware_stm32/App/config.h ../firmware_stm32/App/pid.h
	$(CC) $(CFLAGS) test_app.c ../common/protocol.c ../common/can_servo.c \
          ../firmware_stm32/App/app.c ../firmware_stm32/App/pid.c -lm -o $@

test: test_protocol test_can_servo test_app
	./test_protocol
	./test_can_servo
	./test_app

clean:
	rm -f test_protocol test_can_servo test_app

.PHONY: all test clean

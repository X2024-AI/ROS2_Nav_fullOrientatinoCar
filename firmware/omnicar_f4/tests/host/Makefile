# Host build of the firmware protocol unit test (plain gcc, no HAL, no board).
#
#   make run        compile protocol.c for the PC and run the golden-vector test
#
CC      ?= gcc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -Werror
SRC_DIR := ../../Core/Src
INC_DIR := ../../Core/Inc

test_protocol: test_protocol.c $(SRC_DIR)/protocol.c $(INC_DIR)/protocol.h
	$(CC) $(CFLAGS) -I$(INC_DIR) -o $@ test_protocol.c $(SRC_DIR)/protocol.c

run: test_protocol
	./test_protocol

clean:
	rm -f test_protocol

.PHONY: run clean

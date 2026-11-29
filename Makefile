# pid-lib —— GCC / Linux / 交叉编译
# Windows 用户直接双击 build.bat

CC      ?= gcc
CFLAGS  ?= -std=c99 -O2 -Wall -Wextra -pedantic -Iinc
LDFLAGS ?= -lm

BUILD  := build
TARGET := $(BUILD)/motor_sim
SRCS   := src/pid.c examples/motor_sim.c
OBJS   := $(patsubst %.c,$(BUILD)/%.o,$(SRCS))

all: $(TARGET)

$(BUILD)/%.o: %.c inc/pid.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(TARGET): $(OBJS)
	$(CC) $^ -o $@ $(LDFLAGS)

run: $(TARGET)
	@cd $(BUILD) && ./motor_sim

clean:
	rm -rf $(BUILD)

.PHONY: all run clean

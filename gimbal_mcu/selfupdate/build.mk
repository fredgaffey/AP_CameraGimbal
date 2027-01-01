# First stage, and the application linked for slots A and B. Off by default: nothing else
# builds this. Run through tools/dev.mk. SRC lets the tests build mutated copies.
SRC ?= gimbal_mcu
OUT ?= build/siyi_a8_selfupdate
ARM_PREFIX ?= /opt/gcc-arm-none-eabi-10-2020-q4-major/bin/arm-none-eabi-
DEFINES ?= -DGIMBAL_ALGORITHM_PID_MIN
STAGE_SOURCES = $(addprefix $(SRC)/selfupdate/,stage.cpp store.cpp sha256.cpp)

all: $(OUT)/stage.bin slot_a slot_b

$(OUT)/stage.bin: $(STAGE_SOURCES) $(wildcard $(SRC)/selfupdate/*.h) $(SRC)/selfupdate/stage.ld
	@mkdir -p $(OUT)
	$(ARM_PREFIX)g++ -mcpu=cortex-m4 -mthumb -mgeneral-regs-only -Os -g -std=gnu++17 -ffreestanding \
		-ffunction-sections -fno-exceptions -fno-rtti -fno-threadsafe-statics -Wall -Wextra -Werror \
		-nostartfiles -Wl,--gc-sections -Wl,--fatal-warnings -Wl,-Map,$(OUT)/stage.map \
		-T $(SRC)/selfupdate/stage.ld $(STAGE_SOURCES) -o $(OUT)/stage.elf
	$(ARM_PREFIX)objcopy -O binary $(OUT)/stage.elf $@
	$(ARM_PREFIX)size $(OUT)/stage.elf

slot_a: ORIGIN = 0x08007000
slot_b: ORIGIN = 0x08042800
slot_a slot_b:
	$(MAKE) -s -f $(SRC)/boards/siyi_a8/build.mk SRC=$(SRC) OUT=$(OUT)/$@ ARM_PREFIX=$(ARM_PREFIX) SELF_UPDATE=1 \
		DEFINES="$(DEFINES) -DSIYI_A8_SELF_UPDATE=1 -Wl,--defsym=_slot_origin=$(ORIGIN),--defsym=_slot_length=0x3B000"

.PHONY: all slot_a slot_b

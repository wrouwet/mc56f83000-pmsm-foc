# mc56f83000-pmsm-foc: sensorless field-oriented control of a PMSM on the
# MC56F83000-EVK with the FRDM-MC-LVPMSM power stage (see README.md).
# Needs a built dsp56800ex-open-toolchain next to this directory (or set
# TOOLCHAIN=...): its clang, assembler, runtime and probe tool.
#   make         build/pmsm-foc.bin
#   make flash   program it and run it (before connecting the 24 V supply!)
#   make test-host  host check of the run-time gain computation
#   make uart    serial console: d demo, r run, s stop, +/- speed, m mode,
#                c clear fault, ? status

TOOLCHAIN ?= ../dsp56800ex-open-toolchain
LLVM    ?= $(firstword $(wildcard $(abspath $(TOOLCHAIN)/bin)) $(abspath $(TOOLCHAIN)/../llvm-build/bin))
PYTHON  ?= python3
OPT     ?= -O2
CORE    := $(TOOLCHAIN)/libs/core
CC      := $(LLVM)/clang --target=dsc $(OPT) -g -ffreestanding -fno-builtin -I$(TOOLCHAIN)/include -I$(CORE)/include -Isrc $(CFLAGS)
AS      := $(PYTHON) $(TOOLCHAIN)/tools/dsc-as
PROBE   := $(PYTHON) $(TOOLCHAIN)/tools/dsc-probe

OUT     := build/pmsm-foc
ASMS    := build/main.s build/foc.s build/board.s build/motor_params.s build/ident.s build/params_cmd.s build/inertia.s build/autotune.s build/startup.s build/saliency.s build/store.s src/pmem.asm
# Run from program RAM (dsc-as --ram; crt0 copies it there): the flash runs
# at 25 MHz and code that runs once per ISR misses its cache. The fast loop
# (main.c's ISR, foc.c) and the core kernels: latency 8.6 instead of 12.6 us.
RAM     ?= build/main.s build/foc.s build/store.s $(TOOLCHAIN)/libs/core/src/asm/dsp_dsc.asm
HDRS    := src/foc.h src/motor_hw.h src/board.h src/motor_params.h src/ident.h src/params_cmd.h src/inertia.h src/autotune.h src/startup.h src/saliency.h src/store.h

all: $(OUT).bin

build/board.s: src/board.c $(HDRS) | build
	$(CC) -DBOARD_QSCI0 -S $< -o $@

build/%.s: src/%.c $(HDRS) | build
	$(CC) -S $< -o $@

RUNTIME := $(addprefix $(TOOLCHAIN)/runtime/,$(shell $(MAKE) -s -C $(TOOLCHAIN)/runtime list))

$(RUNTIME):
	$(MAKE) -C $(TOOLCHAIN)/runtime

# The DSP library's core (libs/core of the toolchain): its assembly
# kernels and their C companions, linked only where referenced.
CORE_C  := $(wildcard $(CORE)/src/c/*.c)
CORE_S  := $(patsubst $(CORE)/src/c/%.c,build/core_%.s,$(CORE_C))

build/core_%.s: $(CORE)/src/c/%.c | build
	$(CC) -I$(CORE)/src/c -S $< -o $@

$(OUT).bin: $(ASMS) $(CORE_S) $(RUNTIME) | build
	$(AS) -o $@ -l $(OUT).lst $(addprefix --ram ,$(RAM)) $(TOOLCHAIN)/runtime/crt0.asm $(ASMS) \
	    $(addprefix -L ,$(CORE)/src/asm/dsp_dsc.asm $(CORE_S) $(RUNTIME))

build:
	mkdir -p $@

flash: $(OUT).bin
	$(PROBE) flash 0 $<

# Flash with the 24 V connected: stop, check STOP, flash an image that
# boots with the outputs off, restart the demo (tools/safe-flash.sh).
safe-flash:
	$(MAKE) clean
	$(MAKE) CFLAGS=-DDEMO_AUTOSTART=0 $(OUT).bin
	PROBE="$(PROBE)" tools/safe-flash.sh $(OUT).bin

# Host check: the run-time gains equal the old compile-time ones.
test-host: | build
	cc -Wall -Wextra -I$(TOOLCHAIN)/include -I$(CORE)/include -Isrc tests/gains_host.c src/motor_params.c -o build/gains_host
	build/gains_host

uart:
	$(TOOLCHAIN)/tools/uart-console

gdb: $(OUT).bin
	$(PYTHON) $(TOOLCHAIN)/tools/dsc-gdb $<

clean:
	rm -rf build

.PHONY: safe-flash all flash test-host uart gdb clean

VERILATOR ?= verilator
CLANG     ?= clang
PPC_LD    ?= ld.lld
OBJCOPY   ?= llvm-objcopy
PYTHON    ?= python3

OBJ_DIR     ?= obj_dir
OBJ_DIR_DSP ?= obj_dir_dsp
BIN         := $(OBJ_DIR)/Vppc604_core
BIN_DSP     := $(OBJ_DIR_DSP)/VDSPPC604

ROOT    := ../..
RTL_DSP := $(ROOT)/rtl/DSPPC604
RTL_PPC := $(ROOT)/rtl/ppc604

PPC_CFLAGS  := --target=powerpc-unknown-eabi -mcpu=604 -O2 -ffreestanding -fno-builtin -ffp-contract=off -Wall -Wextra -c
PPC_ASFLAGS := --target=powerpc-unknown-eabi -mcpu=604 -c

ROM_OBJS := start.o bench_main.o dhry2reg.o whetstone.o
ROM_ELF  := ppc_bench.elf
ROM_BIN  := ppc_bench.bin
ROM_IMG  := ppc_bench.rom

SV_PPC_SRCS := \
	$(RTL_DSP)/DSPPC604_pkg.sv \
	$(RTL_DSP)/DSPPC604_decode.sv \
	$(RTL_DSP)/DSPPC604_seq.sv \
	$(RTL_DSP)/DSPPC604_mul.sv \
	$(RTL_DSP)/DSPPC604_lzc.sv \
	$(RTL_DSP)/DSPPC604_fpscr.sv \
	$(RTL_DSP)/DSPPC604_perf.sv \
	$(RTL_PPC)/ppc604_pkg.sv \
	$(RTL_PPC)/ppc604_if_vipt.sv \
	$(RTL_PPC)/ppc604_id_rf.sv \
	$(RTL_PPC)/ppc604_alu_rot.sv \
	$(RTL_PPC)/ppc604_div_r4.sv \
	$(RTL_PPC)/ppc604_fpu_wrap.sv \
	$(RTL_PPC)/ppc604_mmu.sv \
	$(RTL_PPC)/ppc604_dcache_vipt.sv \
	$(RTL_PPC)/ppc604_spr_pmu_wb.sv \
	$(RTL_PPC)/ppc604_core.sv

SV_DSP_SRCS := \
	$(RTL_DSP)/DSPPC604_pkg.sv \
	$(RTL_DSP)/DSPPC604_alu.sv \
	$(RTL_DSP)/DSPPC604_cache_ram.sv \
	$(RTL_DSP)/DSPPC604_cache.sv \
	$(RTL_DSP)/DSPPC604_decode.sv \
	$(RTL_DSP)/DSPPC604_div.sv \
	$(RTL_DSP)/DSPPC604_fpscr.sv \
	$(RTL_DSP)/DSPPC604_fpu.sv \
	$(RTL_DSP)/DSPPC604_int_unit.sv \
	$(RTL_DSP)/DSPPC604_lzc.sv \
	$(RTL_DSP)/DSPPC604_mem_unit.sv \
	$(RTL_DSP)/DSPPC604_mmu.sv \
	$(RTL_DSP)/DSPPC604_mul.sv \
	$(RTL_DSP)/DSPPC604_perf.sv \
	$(RTL_DSP)/DSPPC604_seq.sv \
	$(RTL_DSP)/DSPPC604.sv

WARN := -Wall -Wno-DECLFILENAME -Wno-UNUSEDSIGNAL -Wno-UNUSEDPARAM

all: $(ROM_IMG) $(BIN)

rom: $(ROM_IMG)

start.o: start.S
	$(CLANG) $(PPC_ASFLAGS) -o $@ $<

%.o: %.c bench_common.h
	$(CLANG) $(PPC_CFLAGS) -o $@ $<

$(ROM_ELF): $(ROM_OBJS) bench.ld
	$(PPC_LD) -T bench.ld --gc-sections -o $@ $(ROM_OBJS)

$(ROM_IMG): $(ROM_ELF)
	$(OBJCOPY) -O binary --gap-fill=0xff --only-section=.boot --only-section=.text --only-section=.data $< $(ROM_BIN)
	$(PYTHON) -I -c "b=open('$(ROM_BIN)','rb').read(); pad=0x100; img=b'\xff'*pad + b; assert len(img) <= 0x80000, len(img); open('$@','wb').write(img + b'\xff'*(0x80000-len(img)))"

$(BIN): $(SV_PPC_SRCS) tb_ppc_bench.cpp Makefile
	$(VERILATOR) --cc --exe --build -j 0 $(WARN) \
		--top-module ppc604_core \
		-GPERF=1 -GLE_MODE=1 \
		--Mdir $(OBJ_DIR) \
		-CFLAGS "-O2 -std=c++17" \
		$(SV_PPC_SRCS) tb_ppc_bench.cpp

$(BIN_DSP): $(SV_DSP_SRCS) tb_ppc_bench.cpp Makefile
	$(VERILATOR) --cc --exe --build -j 0 $(WARN) \
		--top-module DSPPC604 \
		-GPERF=1 -GLE_MODE=1 -GIC_IDXW=7 -GDC_IDXW=7 \
		--Mdir $(OBJ_DIR_DSP) \
		-CFLAGS "-O2 -std=c++17 -DBENCH_DSPPC604" \
		$(SV_DSP_SRCS) tb_ppc_bench.cpp

run: $(ROM_IMG) $(BIN)
	./$(BIN) --rom $(ROM_IMG)

run-dsp: $(ROM_IMG) $(BIN_DSP)
	./$(BIN_DSP) --rom $(ROM_IMG)

compare: $(ROM_IMG) $(BIN) $(BIN_DSP)
	./$(BIN) --rom $(ROM_IMG)
	./$(BIN_DSP) --rom $(ROM_IMG)

clean:
	rm -rf $(OBJ_DIR) $(OBJ_DIR_DSP) $(ROM_OBJS) $(ROM_ELF) $(ROM_BIN) $(ROM_IMG) *.log *.vcd *.fst

.PHONY: all rom run run-dsp compare clean

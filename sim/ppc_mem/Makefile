VERILATOR ?= verilator
BUILD     ?= build
RTL_DIR   := ../../rtl/ppc604

SRCS := \
	$(RTL_DIR)/ppc604_mmu.sv \
	$(RTL_DIR)/ppc604_dcache_vipt.sv \
	ppc_mem_tb.sv

VFLAGS := --cc --exe --build -Wall -Wno-UNUSEDSIGNAL -O2 \
	-CFLAGS "-std=c++17 -O2" \
	--top-module ppc_mem_tb \
	-Mdir $(BUILD) \
	-o ppc_mem_tb

all: test

$(BUILD)/ppc_mem_tb: $(SRCS) tb_ppc_mem.cpp Makefile
	@mkdir -p $(BUILD)
	$(VERILATOR) $(VFLAGS) $(SRCS) tb_ppc_mem.cpp

lint:
	$(VERILATOR) --lint-only -Wall -Wno-UNUSEDSIGNAL --top-module ppc_mem_tb $(SRCS)

test: $(BUILD)/ppc_mem_tb
	./$(BUILD)/ppc_mem_tb

clean:
	rm -rf $(BUILD)

.PHONY: all lint test clean

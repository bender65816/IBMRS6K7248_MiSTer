# Bare-metal PowerPC 604 startup for Verilator CPI micro-benchmarks.
# Configures BATs (cacheable RAM/ROM, cache-inhibited MMIO), enables
# HID0[ICE,DCE] and MSR[FP,ME,IP,IR,DR], initializes .data/.bss, and
# enters bench_main().

	.section .boot, "ax", @progbits
	.globl _start
	.align 2
_start:
	# Disable interrupts; keep ME|IP during bring-up
	li	3, 0x1040
	mtmsr	3
	isync

	# Clear unused BATs
	li	3, 0
	mtspr	532, 3		# IBAT2U
	mtspr	533, 3		# IBAT2L
	mtspr	534, 3		# IBAT3U
	mtspr	535, 3		# IBAT3L
	mtspr	542, 3		# DBAT3U
	mtspr	543, 3		# DBAT3L

	# IBAT0: 0xF0000000..0xFFFFFFFF (256 MB ROM, cacheable WIMG=0010, PP=10)
	lis	3, 0xF000
	ori	3, 3, 0x1FFE
	mtspr	528, 3		# IBAT0U
	lis	3, 0xF000
	ori	3, 3, 0x0012
	mtspr	529, 3		# IBAT0L

	# IBAT1: 0x00000000..0x0FFFFFFF (256 MB RAM, cacheable WIMG=0010, PP=10)
	li	3, 0x1FFE
	mtspr	530, 3		# IBAT1U
	li	3, 0x0012
	mtspr	531, 3		# IBAT1L

	# DBAT0: 0x00000000..0x0FFFFFFF (256 MB RAM, cacheable WIMG=0010, PP=10)
	li	3, 0x1FFE
	mtspr	536, 3		# DBAT0U
	li	3, 0x0012
	mtspr	537, 3		# DBAT0L

	# DBAT1: 0xF0000000..0xFFFFFFFF (256 MB ROM .rodata, cacheable WIMG=0010, PP=10)
	lis	3, 0xF000
	ori	3, 3, 0x1FFE
	mtspr	538, 3		# DBAT1U
	lis	3, 0xF000
	ori	3, 3, 0x0012
	mtspr	539, 3		# DBAT1L

	# DBAT2: 0x80000000..0x8FFFFFFF (256 MB MMIO, cache-inhibited+guarded WIMG=0101, PP=10)
	lis	3, 0x8000
	ori	3, 3, 0x1FFE
	mtspr	540, 3		# DBAT2U
	lis	3, 0x8000
	ori	3, 3, 0x002A
	mtspr	541, 3		# DBAT2L

	sync
	isync

	# Flash-invalidate and enable L1I + L1D via HID0 (SPR 1008)
	ori	3, 0, 0xCC00
	mtspr	1008, 3
	isync
	ori	3, 0, 0xC000
	mtspr	1008, 3
	sync
	isync

	# Enable FPU (FP), Machine Check (ME), IP, IR, DR -> 0x3070
	ori	3, 0, 0x3070
	mtmsr	3
	isync

	# Initialize FPSCR to 0 (round-to-nearest, all FP traps masked)
	mtfsfi	0, 0
	mtfsfi	1, 0
	mtfsfi	2, 0
	mtfsfi	3, 0
	mtfsfi	4, 0
	mtfsfi	5, 0
	mtfsfi	6, 0
	mtfsfi	7, 0

	# Copy .data from ROM (_sidata) to RAM (_sdata.._edata)
	lis	3, _sidata@ha
	addi	3, 3, _sidata@l
	lis	4, _sdata@ha
	addi	4, 4, _sdata@l
	lis	5, _edata@ha
	addi	5, 5, _edata@l
	b	2f
1:
	lwz	6, 0(3)
	stw	6, 0(4)
	addi	3, 3, 4
	addi	4, 4, 4
2:
	cmplw	4, 5
	blt	1b

	# Zero .bss (_sbss.._ebss)
	lis	4, _sbss@ha
	addi	4, 4, _sbss@l
	lis	5, _ebss@ha
	addi	5, 5, _ebss@l
	li	6, 0
	b	4f
3:
	stw	6, 0(4)
	addi	4, 4, 4
4:
	cmplw	4, 5
	blt	3b

	# Set up stack pointer (16-byte aligned) and jump to C entry
	lis	1, _stack_top@ha
	addi	1, 1, _stack_top@l
	li	0, 0
	stwu	0, -16(1)

	bl	bench_main

_halt:
	b	_halt

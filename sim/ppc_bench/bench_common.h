#ifndef BENCH_COMMON_H
#define BENCH_COMMON_H

#include <stdint.h>

/* Uncached MMIO telemetry registers (mapped via DBAT2, WIMG=0101) */
#define BENCH_CTRL_ADDR 0x80000700u
#define BENCH_ARG0_ADDR 0x80000704u
#define BENCH_ARG1_ADDR 0x80000708u

/* Telemetry command codes */
#define CMD_DHRY_BEGIN  0x10u
#define CMD_DHRY_END    0x11u
#define CMD_WHET_BEGIN  0x20u
#define CMD_WHET_END    0x21u
#define CMD_ALL_DONE    0xFFu
#define CMD_FAIL        0xEEu

static inline void bench_mmio_write(uint32_t addr, uint32_t val) {
	__asm__ volatile("sync" ::: "memory");
	*(volatile uint32_t *)addr = val;
	__asm__ volatile("sync" ::: "memory");
}

static inline void bench_mark(uint32_t cmd, uint32_t arg0, uint32_t arg1) {
	*(volatile uint32_t *)BENCH_ARG0_ADDR = arg0;
	*(volatile uint32_t *)BENCH_ARG1_ADDR = arg1;
	bench_mmio_write(BENCH_CTRL_ADDR, cmd);
}

int run_dhrystone_bench(uint32_t warmup_loops, uint32_t meas_loops);
int run_whetstone_bench(uint32_t warmup_passes, uint32_t meas_passes, uint32_t x100);

#endif

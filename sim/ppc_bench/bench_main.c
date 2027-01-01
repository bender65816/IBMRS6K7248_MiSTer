#include "bench_common.h"

void bench_main(void) {
	int rc;

	/* Dhrystone 2.1: 4 warmup loops, 200 measured loops */
	rc = run_dhrystone_bench(4u, 200u);
	if (rc != 0) {
		bench_mark(CMD_FAIL, 1u, (uint32_t)rc);
		for (;;) {}
	}

	/* Double-Precision Whetstone: 2 warmup passes, 2 measured passes @ x100=1 (0.200 MWI) */
	rc = run_whetstone_bench(2u, 2u, 1u);
	if (rc != 0) {
		bench_mark(CMD_FAIL, 2u, (uint32_t)rc);
		for (;;) {}
	}

	bench_mark(CMD_ALL_DONE, 0u, 0u);
	for (;;) {}
}

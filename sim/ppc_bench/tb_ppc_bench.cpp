// Standalone Verilator CPI benchmark harness for ppc604_core and DSPPC604.
// Executes compiled bare-metal Dhrystone 2.1 (dhry2reg) and Double-Precision
// Whetstone (whetstone-double) with L1I/L1D enabled and reports exact cycles,
// retired instructions, IPC, perf_cnt stall deltas, and projected 90 / 109.09 /
// 133.33 MHz UnixBench scores.

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#ifdef BENCH_DSPPC604
#include "VDSPPC604.h"
using DutType = VDSPPC604;
static constexpr const char *DUT_NAME = "DSPPC604";
#else
#include "Vppc604_core.h"
using DutType = Vppc604_core;
static constexpr const char *DUT_NAME = "ppc604_core";
#endif
#include "verilated.h"

namespace {

static constexpr uint32_t RAM_SIZE = 2u * 1024u * 1024u;
static constexpr uint32_t ROM_BASE = 0xFFF00000u;
static constexpr uint32_t ROM_SIZE = 512u * 1024u;

static constexpr uint32_t BENCH_CTRL_ADDR = 0x80000700u;
static constexpr uint32_t BENCH_ARG0_ADDR = 0x80000704u;
static constexpr uint32_t BENCH_ARG1_ADDR = 0x80000708u;

static constexpr uint32_t CMD_DHRY_BEGIN = 0x10u;
static constexpr uint32_t CMD_DHRY_END   = 0x11u;
static constexpr uint32_t CMD_WHET_BEGIN = 0x20u;
static constexpr uint32_t CMD_WHET_END   = 0x21u;
static constexpr uint32_t CMD_ALL_DONE   = 0xFFu;
static constexpr uint32_t CMD_FAIL       = 0xEEu;

static constexpr double FREQ_90_MHZ    = 90.0e6;
static constexpr double FREQ_109_1_MHZ = 1200.0e6 / 11.0; // 109.090909 MHz
static constexpr double FREQ_133_3_MHZ = 400.0e6 / 3.0;   // 133.333333 MHz

struct Snapshot {
	uint64_t cycles  = 0;
	uint64_t retired = 0;
	std::array<uint32_t, 28> perf{};
};

class BenchHarness {
public:
	std::unique_ptr<DutType> dut;
	std::vector<uint8_t> ram;
	std::vector<uint8_t> rom;

	bool     mem_pend  = false;
	int      mem_timer = 0;
	int      mem_lat   = 4; // L2/DDR3 fill latency (hot loops run in L1)
	uint64_t cycles    = 0;
	uint64_t retired   = 0;

	uint32_t mmio_arg0 = 0;
	uint32_t mmio_arg1 = 0;

	Snapshot dhry_start, dhry_end;
	Snapshot whet_start, whet_end;
	uint32_t dhry_loops  = 0;
	uint32_t whet_passes = 0;
	uint32_t whet_x100   = 0;
	uint32_t whet_chk    = 0;
	bool     got_dhry    = false;
	bool     got_whet    = false;
	bool     done        = false;
	bool     failed      = false;
	uint32_t fail_bench  = 0;
	uint32_t fail_code   = 0;

	BenchHarness() : dut(std::make_unique<DutType>()), ram(RAM_SIZE, 0), rom(ROM_SIZE, 0xFF) {}

	bool load_rom(const std::string &path) {
		std::ifstream f(path, std::ios::binary);
		if (!f) {
			std::fprintf(stderr, "ERROR: cannot open ROM '%s'\n", path.c_str());
			return false;
		}
		std::fill(rom.begin(), rom.end(), 0xFF);
		f.read(reinterpret_cast<char *>(rom.data()), ROM_SIZE);
		return f.gcount() > 0;
	}

	uint32_t rd_ram32(uint32_t addr) const {
		addr &= ~3u;
		if (addr + 3 >= RAM_SIZE) return 0xFFFFFFFFu;
		return (uint32_t(ram[addr + 0]) << 24) |
		       (uint32_t(ram[addr + 1]) << 16) |
		       (uint32_t(ram[addr + 2]) << 8)  |
		       uint32_t(ram[addr + 3]);
	}

	void wr_ram32(uint32_t addr, uint32_t val, uint8_t be) {
		addr &= ~3u;
		if (addr + 3 >= RAM_SIZE) return;
		if (be & 8u) ram[addr + 0] = uint8_t(val >> 24);
		if (be & 4u) ram[addr + 1] = uint8_t(val >> 16);
		if (be & 2u) ram[addr + 2] = uint8_t(val >> 8);
		if (be & 1u) ram[addr + 3] = uint8_t(val);
	}

	uint32_t rd_rom32(uint32_t addr) const {
		uint32_t off = (addr - ROM_BASE) & ~3u;
		if (off + 3 >= ROM_SIZE) return 0xFFFFFFFFu;
		return (uint32_t(rom[off + 0]) << 24) |
		       (uint32_t(rom[off + 1]) << 16) |
		       (uint32_t(rom[off + 2]) << 8)  |
		       uint32_t(rom[off + 3]);
	}

	Snapshot capture_snap() const {
		Snapshot s;
		s.cycles  = cycles;
		s.retired = retired;
		for (int i = 0; i < 28; i++) {
			s.perf[i] = dut->perf_cnt[i];
		}
		return s;
	}

	void reset_cpu(bool mode_604e) {
		mem_pend = false;
		mem_timer = 0;
		cycles = 0;
		retired = 0;

		dut->clk        = 0;
		dut->reset      = 1;
		dut->reset_pc   = 0xFFF00100u;
		dut->ext_irq    = 0;
		dut->tb_tick    = 0;
		dut->mem_ack    = 0;
		for (int i = 0; i < 8; i++) dut->mem_rdata[i] = 0;
		dut->snoop_req  = 0;
		dut->snoop_we   = 0;
		dut->snoop_addr = 0;
#ifndef BENCH_DSPPC604
		dut->mode_604e    = mode_604e ? 1 : 0;
		dut->hid1_pll_cfg = 0x6;
		dut->bus_mchk_err = 0;
		dut->fetch_pause  = 0;
		dut->pmu_l2_hit   = 0;
		dut->pmu_l2_miss  = 0;
#else
		(void)mode_604e;
#endif

		for (int i = 0; i < 6; i++) {
			dut->clk = 0; dut->eval();
			dut->clk = 1; dut->eval();
		}
		dut->reset = 0;
		dut->eval();
	}

	void handle_mmio_write(uint32_t addr, uint32_t val) {
		if (addr == BENCH_ARG0_ADDR) {
			mmio_arg0 = val;
		} else if (addr == BENCH_ARG1_ADDR) {
			mmio_arg1 = val;
		} else if (addr == BENCH_CTRL_ADDR) {
			switch (val) {
			case CMD_DHRY_BEGIN:
				dhry_loops = mmio_arg0;
				dhry_start = capture_snap();
				break;
			case CMD_DHRY_END:
				dhry_end = capture_snap();
				got_dhry = true;
				break;
			case CMD_WHET_BEGIN:
				whet_passes = mmio_arg0;
				whet_x100   = mmio_arg1;
				whet_start  = capture_snap();
				break;
			case CMD_WHET_END:
				whet_end = capture_snap();
				whet_chk = mmio_arg1;
				got_whet = true;
				break;
			case CMD_ALL_DONE:
				done = true;
				break;
			case CMD_FAIL:
				failed = true;
				fail_bench = mmio_arg0;
				fail_code  = mmio_arg1;
				done = true;
				break;
			default:
				break;
			}
		}
	}

	void service_memory() {
		dut->mem_ack = 0;
		for (int i = 0; i < 8; i++) dut->mem_rdata[i] = 0;

		if (dut->mem_req) {
			if (!mem_pend) {
				mem_pend  = true;
				mem_timer = mem_lat;
			}
			if (mem_timer <= 1) {
				uint32_t byte_addr = uint32_t(dut->mem_addr) << 2;
				bool is_rom = (byte_addr >= ROM_BASE) && (byte_addr < ROM_BASE + ROM_SIZE);
				bool is_ram = (byte_addr < RAM_SIZE);
				if (dut->mem_line) {
					uint32_t line_base = byte_addr & ~31u;
					if (dut->mem_we) {
						if (is_ram) {
#ifndef BENCH_DSPPC604
							bool is_dcbz = (dut->mem_dcbz != 0);
#else
							bool is_dcbz = false;
#endif
							for (int w = 0; w < 8; w++) {
								uint32_t wv = is_dcbz ? 0u : dut->mem_wdata[7 - w];
								wr_ram32(line_base + uint32_t(w * 4), wv, 0xF);
							}
						}
					} else {
						for (int w = 0; w < 8; w++) {
							uint32_t wa = line_base + uint32_t(w * 4);
							uint32_t rv = is_rom ? rd_rom32(wa) : (is_ram ? rd_ram32(wa) : 0xFFFFFFFFu);
							dut->mem_rdata[7 - w] = rv;
						}
					}
				} else {
					if (dut->mem_we) {
						if (is_ram) {
							wr_ram32(byte_addr, dut->mem_wdata[0], dut->mem_be & 0xFu);
						} else if (byte_addr >= 0x80000000u && byte_addr < 0xFF000000u) {
							handle_mmio_write(byte_addr, dut->mem_wdata[0]);
						}
					} else {
						uint32_t rv = 0xFFFFFFFFu;
						if (is_rom) rv = rd_rom32(byte_addr);
						else if (is_ram) rv = rd_ram32(byte_addr);
						dut->mem_rdata[0] = rv;
					}
				}
				dut->mem_ack = 1;
				mem_pend     = false;
			} else {
				mem_timer--;
			}
		} else {
			mem_pend = false;
		}
	}

	void tick() {
		service_memory();
		dut->clk = 0;
		dut->eval();

		if (dut->trace_valid && dut->trace_last) {
			retired += dut->trace_fold ? 2u : 1u;
		}

		dut->clk = 1;
		dut->eval();
		cycles++;
	}

	void print_perf_deltas(const char *tag, const Snapshot &a, const Snapshot &b) const {
		uint64_t dc = b.cycles - a.cycles;
		uint64_t dr = b.retired - a.retired;
		double ipc  = dc ? double(dr) / double(dc) : 0.0;
		double cpi  = dr ? double(dc) / double(dr) : 0.0;
#ifndef BENCH_DSPPC604
		auto d = [&](int idx) -> uint32_t { return b.perf[idx] - a.perf[idx]; };
		std::printf("  [%s PERF] cyc=%llu ret=%llu IPC=%.3f CPI=%.3f | fold=%u l1i_miss=%u l1d_hit=%u l1d_miss=%u | haz_stall=%u dc_stall=%u br_misp=%u fpu_ops=%u\n",
		            tag,
		            static_cast<unsigned long long>(dc),
		            static_cast<unsigned long long>(dr),
		            ipc, cpi,
		            d(2), d(4), d(5), d(6), d(11), d(12), d(13), d(15));
#else
		auto d = [&](int idx) -> uint32_t { return b.perf[idx] - a.perf[idx]; };
		std::printf("  [%s PERF] cyc=%llu ret=%llu IPC=%.3f CPI=%.3f | c0=%u c1=%u c2=%u c3=%u c4=%u c5=%u c6=%u c7=%u\n",
		            tag,
		            static_cast<unsigned long long>(dc),
		            static_cast<unsigned long long>(dr),
		            ipc, cpi,
		            d(0), d(1), d(2), d(3), d(4), d(5), d(6), d(7));
#endif
	}
};

} // namespace

int main(int argc, char **argv) {
	Verilated::commandArgs(argc, argv);

	std::string rom_path = "ppc_bench.rom";
	bool mode_604e = false;
	uint64_t max_cycles = 20000000;

	for (int i = 1; i < argc; i++) {
		if (std::strcmp(argv[i], "--rom") == 0 && i + 1 < argc) {
			rom_path = argv[++i];
		} else if (std::strcmp(argv[i], "--604e") == 0) {
			mode_604e = true;
		} else if (std::strcmp(argv[i], "--max-cycles") == 0 && i + 1 < argc) {
			max_cycles = std::strtoull(argv[++i], nullptr, 0);
		}
	}

	BenchHarness h;
	if (!h.load_rom(rom_path)) return 1;
	h.reset_cpu(mode_604e);

	uint64_t last_ret   = 0;
	uint64_t stall_cycs = 0;
	uint32_t last_pc    = 0;

	for (uint64_t c = 0; c < max_cycles && !h.done; c++) {
		h.tick();
		if (h.retired != last_ret) {
			last_ret   = h.retired;
			last_pc    = h.dut->trace_pc;
			stall_cycs = 0;
		} else {
			stall_cycs++;
			if (stall_cycs > 200000) {
				std::fprintf(stderr, "ERROR [%s]: stalled >200k cycles at pc=0x%08x\n", DUT_NAME, last_pc);
				return 2;
			}
		}
	}

	if (!h.done) {
		std::fprintf(stderr, "ERROR [%s]: timed out after %llu cycles at pc=0x%08x\n",
		             DUT_NAME, static_cast<unsigned long long>(h.cycles), last_pc);
		return 2;
	}
	if (h.failed) {
		std::fprintf(stderr, "FAIL [%s]: self-check failed in bench=%u code=%u\n",
		             DUT_NAME, h.fail_bench, h.fail_code);
		return 1;
	}

	std::printf("\n================================================================================\n");
	std::printf("  %s CPI BENCHMARK (%s, total_cycles=%llu)\n",
	            DUT_NAME, mode_604e ? "MPC604e 32+32KB" : "MPC604 16+16KB",
	            static_cast<unsigned long long>(h.cycles));
	std::printf("================================================================================\n");

	if (h.got_dhry && h.dhry_loops > 0) {
		uint64_t dc = h.dhry_end.cycles - h.dhry_start.cycles;
		uint64_t dr = h.dhry_end.retired - h.dhry_start.retired;
		double cyc_per_loop  = double(dc) / double(h.dhry_loops);
		double insn_per_loop = double(dr) / double(h.dhry_loops);
		double ipc           = double(dr) / double(dc);
		double lps_90        = FREQ_90_MHZ / cyc_per_loop;
		double lps_109_1     = FREQ_109_1_MHZ / cyc_per_loop;
		double lps_133_3     = FREQ_133_3_MHZ / cyc_per_loop;

		std::printf("DHRYSTONE 2.1 (%u loops): %.2f cyc/loop | %.2f insns/loop | IPC=%.3f (CPI=%.3f)\n",
		            h.dhry_loops, cyc_per_loop, insn_per_loop, ipc, 1.0 / ipc);
		std::printf("  Projected lps:  90.0 MHz = %10.1f lps | 109.09 MHz = %10.1f lps | 133.33 MHz = %10.1f lps\n",
		            lps_90, lps_109_1, lps_133_3);
		h.print_perf_deltas("DHRY", h.dhry_start, h.dhry_end);
	}

	if (h.got_whet && h.whet_passes > 0 && h.whet_x100 > 0) {
		uint64_t dc = h.whet_end.cycles - h.whet_start.cycles;
		uint64_t dr = h.whet_end.retired - h.whet_start.retired;
		double mwi_total     = 0.1 * double(h.whet_x100) * double(h.whet_passes);
		double cyc_per_pass  = double(dc) / double(h.whet_passes);
		double insn_per_pass = double(dr) / double(h.whet_passes);
		double ipc           = double(dr) / double(dc);
		double mwips_90      = mwi_total * FREQ_90_MHZ / double(dc);
		double mwips_109_1   = mwi_total * FREQ_109_1_MHZ / double(dc);
		double mwips_133_3   = mwi_total * FREQ_133_3_MHZ / double(dc);

		std::printf("WHETSTONE-DBL (%u x x100=%u = %.3f MWI, chk=0x%08x): %.1f cyc/pass | %.1f insns/pass | IPC=%.3f (CPI=%.3f)\n",
		            h.whet_passes, h.whet_x100, mwi_total, h.whet_chk, cyc_per_pass, insn_per_pass, ipc, 1.0 / ipc);
		std::printf("  Projected MWIPS: 90.0 MHz = %7.2f MWIPS | 109.09 MHz = %7.2f MWIPS | 133.33 MHz = %7.2f MWIPS\n",
		            mwips_90, mwips_109_1, mwips_133_3);
		h.print_perf_deltas("WHET", h.whet_start, h.whet_end);
	}

	std::printf("================================================================================\n");
	return 0;
}

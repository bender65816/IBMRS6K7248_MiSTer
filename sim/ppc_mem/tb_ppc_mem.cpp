// Unit & randomized torture testbench for ppc604_mmu + ppc604_dcache_vipt
// Verifies MPC604UM / MPC604EUM MMU, 128-entry 2-way ITLB/DTLB, IBAT/DBAT priority,
// T=1 BUID 0x07F direct-store, HW PTE walk R/C updates, tlbie, 16KB/32KB VIPT WB L1D,
// 32KB 604e virtual page synonyms + 2-set snoops, 4-entry x 64-bit Coalescing Store Buffer
// partial-byte CAM forwarding + speculative rollback, MSR[LE] munging & DAR/DSISR rules,
// DABR, lwarx/stwcx. under snoops, and dcbz/dcbf/dcbst/dcbi/icbi/dcbt/dcbtst.

#include <verilated.h>
#include "Vppc_mem_tb.h"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

static constexpr uint32_t RAM_SIZE = 4 * 1024 * 1024; // 4 MB physical RAM backing

enum Cop : uint8_t {
    COP_WORD   = 0,
    COP_ZERO   = 1,
    COP_FLUSH  = 2,
    COP_STORE  = 3,
    COP_INVAL  = 4,
    COP_ICBI   = 5,
    COP_DCBT   = 6,
    COP_DCBTST = 7
};

enum Resv : uint8_t {
    RESV_NONE  = 0,
    RESV_SET   = 1,
    RESV_STORE = 2
};

struct MemReq {
    uint32_t ea       = 0;
    uint32_t insn     = 0;
    bool     we       = false;
    bool     rd       = false;
    uint8_t  cop      = COP_WORD;
    uint8_t  size     = 4;
    bool     sext     = false;
    bool     brev     = false;
    bool     ljust    = false;
    uint8_t  str_bytes= 0;
    bool     is_fp    = false;
    bool     is_fsgl  = false;
    bool     wconv_pre= false;
    bool     is_multi = false;
    bool     is_ext   = false;
    uint8_t  resv     = RESV_NONE;
    uint64_t wdata    = 0;
};

struct MemResp {
    uint64_t rdata        = 0;
    bool     rdata_denorm = false;
    bool     stwcx_ok     = false;
    bool     store_alloc  = false;
    bool     exc_valid    = false;
    bool     exc_is_align = false;
    uint32_t dsisr        = 0;
    uint32_t dar          = 0;
};

class PpcMemHarness {
public:
    Vppc_mem_tb* dut;
    std::vector<uint8_t> ram;
    uint64_t cycle = 0;
    int mem_delay_cfg = 1;
    int mem_timer = 0;
    uint32_t last_icbi_pa_line = 0;
    uint32_t icbi_count = 0;
    uint32_t pmu_itlb_misses = 0;
    uint32_t pmu_dtlb_misses = 0;
    uint32_t pmu_l1d_hits    = 0;
    uint32_t pmu_l1d_misses  = 0;

    struct BusTxn {
        uint32_t byte_pa;
        bool     we;
        bool     line;
        uint8_t  be;
    };
    bool record_bus     = false;
    bool strict_mmio_be = false;
    std::vector<BusTxn> bus_log;

    PpcMemHarness() : ram(RAM_SIZE, 0) {
        dut = new Vppc_mem_tb;
        clear_inputs();
    }

    ~PpcMemHarness() {
        delete dut;
    }

    void clear_inputs() {
        dut->clk             = 0;
        dut->reset           = 0;
        dut->mode_604e       = 0;
        dut->msr_ir          = 0;
        dut->msr_dr          = 0;
        dut->msr_pr          = 0;
        dut->msr_le          = 0;
        dut->hid0_dce        = 1;
        dut->hid0_dlock      = 0;
        dut->hid0_dcfi       = 0;
        dut->dabr            = 0;
        dut->ear_enable      = 0;
        for (int i = 0; i < 16; i++) {
            dut->bat[i] = 0;
            dut->sr[i]  = 0;
        }
        dut->sdr1            = 0;
        dut->tlbie_req       = 0;
        dut->tlbie_ea        = 0;
        dut->tlbsync_req     = 0;
        dut->if1_req         = 0;
        dut->if1_ea          = 0;
        dut->if_flush        = 0;
        dut->ex_valid        = 0;
        dut->ex_ea           = 0;
        dut->ex_insn         = 0;
        dut->ex_we           = 0;
        dut->ex_rd           = 0;
        dut->ex_cop          = 0;
        dut->ex_size         = 4;
        dut->ex_sext         = 0;
        dut->ex_brev         = 0;
        dut->ex_ljust        = 0;
        dut->ex_str_bytes    = 0;
        dut->ex_is_fp        = 0;
        dut->ex_is_fsgl      = 0;
        dut->ex_wconv_pre   = 0;
        dut->ex_is_multi     = 0;
        dut->ex_is_ext       = 0;
        dut->ex_resv         = 0;
        dut->ex_wdata        = 0;
        dut->wb_ready        = 1;
        dut->wb_older_busy   = 0;
        dut->wb_store_commit = 0;
        dut->wb_flush        = 0;
        dut->icbi_ack        = 0;
        dut->snoop_req       = 0;
        dut->snoop_we        = 0;
        dut->snoop_addr      = 0;
        dut->mem_ack         = 0;
        for (int i = 0; i < 8; i++) dut->mem_rdata[i] = 0;
    }

    uint32_t ram_rd32(uint32_t pa) const {
        pa &= (RAM_SIZE - 1) & ~3u;
        return (uint32_t(ram[pa]) << 24) |
               (uint32_t(ram[pa + 1]) << 16) |
               (uint32_t(ram[pa + 2]) << 8) |
               uint32_t(ram[pa + 3]);
    }

    void ram_wr32(uint32_t pa, uint32_t val, uint8_t be = 0xF) {
        pa &= (RAM_SIZE - 1) & ~3u;
        if (be & 8) ram[pa + 0] = (val >> 24) & 0xFF;
        if (be & 4) ram[pa + 1] = (val >> 16) & 0xFF;
        if (be & 2) ram[pa + 2] = (val >> 8)  & 0xFF;
        if (be & 1) ram[pa + 3] = (val >> 0)  & 0xFF;
    }

    void step_downstream_bus() {
        dut->mem_ack = 0;
        for (int i = 0; i < 8; i++) dut->mem_rdata[i] = 0;
        dut->icbi_ack = 0;

        if (dut->icbi_req) {
            dut->icbi_ack = 1;
            last_icbi_pa_line = dut->icbi_addr;
            icbi_count++;
        }

        if (dut->mem_req && !dut->reset) {
            if (mem_timer < mem_delay_cfg) {
                mem_timer++;
            } else {
                mem_timer = 0;
                dut->mem_ack = 1;
                uint32_t byte_pa = (dut->mem_addr << 2) & (RAM_SIZE - 1);
                if (record_bus) {
                    bus_log.push_back(BusTxn{byte_pa, dut->mem_we != 0, dut->mem_line != 0,
                                             uint8_t(dut->mem_be & 0xFu)});
                }
                if (dut->mem_line) {
                    uint32_t base = byte_pa & ~31u;
                    if (dut->mem_we) {
                        for (int w = 0; w < 8; w++) {
                            // Word 0 (lowest address) is in mem_wdata[255:224] -> Verilator VlWide index 7
                            uint32_t word = dut->mem_wdata[7 - w];
                            ram_wr32(base + w * 4, word, 0xF);
                        }
                    } else {
                        for (int w = 0; w < 8; w++) {
                            dut->mem_rdata[7 - w] = ram_rd32(base + w * 4);
                        }
                    }
                } else {
                    if (dut->mem_we) {
                        ram_wr32(byte_pa, dut->mem_wdata[0], dut->mem_be & 0xF);
                    } else {
                        uint32_t raw_w = ram_rd32(byte_pa);
                        if (strict_mmio_be) {
                            uint32_t masked_w = 0;
                            for (int lane = 0; lane < 4; lane++) {
                                uint32_t sh = uint32_t(24 - 8 * lane);
                                if (dut->mem_be & (8u >> lane))
                                    masked_w |= (raw_w & (0xFFu << sh));
                                else
                                    masked_w |= (0xEEu << sh);
                            }
                            dut->mem_rdata[0] = masked_w;
                        } else {
                            dut->mem_rdata[0] = raw_w;
                        }
                    }
                }
            }
        } else {
            mem_timer = 0;
        }
    }

    void tick() {
        dut->eval();
        step_downstream_bus();
        dut->eval();

        if (!dut->reset) {
            if (dut->pmu_itlb_miss) pmu_itlb_misses++;
            if (dut->pmu_dtlb_miss) pmu_dtlb_misses++;
            if (dut->pmu_l1d_hit)   pmu_l1d_hits++;
            if (dut->pmu_l1d_miss)  pmu_l1d_misses++;
        }

        dut->clk = 1;
        dut->eval();
        dut->clk = 0;
        dut->eval();
        cycle++;
    }

    void reset_dut() {
        dut->reset = 1;
        for (int i = 0; i < 4; i++) tick();
        dut->reset = 0;
        int guard = 0;
        while (!(dut->mmu_ready && dut->dcache_ready)) {
            tick();
            if (++guard > 1000) {
                std::fprintf(stderr, "FATAL: cold-reset sweep timed out!\n");
                std::exit(1);
            }
        }
    }

    void do_tlbie(uint32_t ea) {
        wait_sb_empty();
        dut->tlbie_req = 1;
        dut->tlbie_ea  = ea;
        tick();
        dut->tlbie_req = 0;
        dut->tlbie_ea  = 0;
        tick();
    }

    void wait_sb_empty() {
        int guard = 0;
        while (!dut->sb_drain_empty) {
            tick();
            if (++guard > 2000) {
                std::fprintf(stderr, "FATAL: wait_sb_empty timed out at cycle %llu!\n",
                             (unsigned long long)cycle);
                std::exit(1);
            }
        }
    }

    void do_snoop(uint32_t pa, bool is_write) {
        dut->snoop_req  = 1;
        dut->snoop_we   = is_write ? 1 : 0;
        dut->snoop_addr = (pa >> 5) & 0x07FFFFFFu;
        int guard = 0;
        while (true) {
            dut->eval();
            step_downstream_bus();
            dut->eval();
            bool acked = dut->snoop_ack != 0;
            if (!dut->reset) {
                if (dut->pmu_itlb_miss) pmu_itlb_misses++;
                if (dut->pmu_dtlb_miss) pmu_dtlb_misses++;
                if (dut->pmu_l1d_hit)   pmu_l1d_hits++;
                if (dut->pmu_l1d_miss)  pmu_l1d_misses++;
            }
            dut->clk = 1;
            dut->eval();
            dut->clk = 0;
            dut->eval();
            cycle++;
            if (acked) break;
            if (++guard > 2000) {
                std::fprintf(stderr, "FATAL: do_snoop timed out at PA=0x%08x!\n", pa);
                std::exit(1);
            }
        }
        dut->snoop_req  = 0;
        dut->snoop_we   = 0;
        dut->snoop_addr = 0;
    }

    // Install a hashed PTE into RAM (returns physical byte address of PTE)
    uint32_t install_pte(uint32_t sdr1_val, uint32_t vsid, uint32_t ea, uint32_t rpn,
                         uint8_t wimg, uint8_t pp, bool secondary_hash = false,
                         int slot = 0, bool r_bit = false, bool c_bit = false) {
        uint32_t hash1 = ((ea >> 12) & 0xFFFFu) ^ (vsid & 0x7FFFFu);
        uint32_t hash  = secondary_hash ? (~hash1 & 0x7FFFFu) : hash1;
        uint32_t htaborg  = sdr1_val & 0xFFFF0000u;
        uint32_t htabmask = sdr1_val & 0x1FFu;
        uint32_t pteg_pa = (htaborg & 0xFE000000u) |
                           ((htaborg & 0x01FF0000u) | (((hash >> 10) & htabmask) << 16)) |
                           ((hash & 0x3FFu) << 6);
        uint32_t pte_pa = pteg_pa + uint32_t(slot & 7) * 8u;
        uint32_t api    = (ea >> 22) & 0x3Fu;
        uint32_t w0     = (1u << 31) | ((vsid & 0xFFFFFFu) << 7) |
                          ((secondary_hash ? 1u : 0u) << 6) | api;
        uint32_t w1     = ((rpn & 0xFFFFFu) << 12) |
                          ((r_bit ? 1u : 0u) << 8) |
                          ((c_bit ? 1u : 0u) << 7) |
                          ((wimg & 0xFu) << 3) |
                          (pp & 0x3u);
        ram_wr32(pte_pa + 0, w0);
        ram_wr32(pte_pa + 4, w1);
        return pte_pa;
    }

    // Perform IF1->IF2 instruction fetch translation (handling ITLB walk retries automatically)
    void translate_ifetch(uint32_t ea, uint32_t& out_rpn, uint8_t& out_wimg,
                          bool& out_fault, uint32_t& out_srr1) {
        int guard = 0;
        while (true) {
            dut->if1_req = 1;
            dut->if1_ea  = ea;
            tick();
            dut->if1_req = 0;
            dut->eval();
            if (dut->if2_valid && (dut->if2_hit || dut->if2_fault)) {
                out_rpn   = dut->if2_rpn;
                out_wimg  = dut->if2_wimg;
                out_fault = dut->if2_fault != 0;
                out_srr1  = dut->if2_srr1;
                return;
            }
            // Wait for PTW if miss
            while (dut->ptw_busy) {
                tick();
                if (++guard > 2000) {
                    std::fprintf(stderr, "FATAL: ITLB walk timed out for EA=0x%08x!\n", ea);
                    std::exit(1);
                }
            }
            if (++guard > 2000) {
                std::fprintf(stderr, "FATAL: translate_ifetch timed out for EA=0x%08x!\n", ea);
                std::exit(1);
            }
        }
    }

    // Execute a single D-side operation and optionally auto-commit its Store Buffer entry
    MemResp exec_mem(const MemReq& req, bool auto_commit_store = true) {
        dut->ex_valid     = 1;
        dut->ex_ea        = req.ea;
        dut->ex_insn      = req.insn;
        dut->ex_we        = req.we ? 1 : 0;
        dut->ex_rd        = req.rd ? 1 : 0;
        dut->ex_cop       = req.cop;
        dut->ex_size      = req.size;
        dut->ex_sext      = req.sext ? 1 : 0;
        dut->ex_brev      = req.brev ? 1 : 0;
        dut->ex_ljust     = req.ljust ? 1 : 0;
        dut->ex_str_bytes = req.str_bytes;
        dut->ex_is_fp     = req.is_fp ? 1 : 0;
        dut->ex_is_fsgl   = req.is_fsgl ? 1 : 0;
        dut->ex_wconv_pre = req.wconv_pre ? 1 : 0;
        dut->ex_is_multi  = req.is_multi ? 1 : 0;
        dut->ex_is_ext    = req.is_ext ? 1 : 0;
        dut->ex_resv      = req.resv;
        dut->ex_wdata     = req.wdata;

        int guard = 0;
        while (true) {
            dut->eval();
            if (dut->ex_ready) break;
            tick();
            if (++guard > 4000) {
                std::fprintf(stderr, "FATAL: ex_ready timed out for EA=0x%08x!\n", req.ea);
                std::exit(1);
            }
        }

        // Launch edge EX -> D1
        MemResp resp;
        bool got_resp = false;
        tick();
        dut->ex_valid = 0;

        // Wait for D2 response
        guard = 0;
        while (!got_resp) {
            dut->eval();
            if (dut->d2_resp_valid) {
                resp.rdata        = dut->d2_rdata;
                resp.rdata_denorm = dut->d2_rdata_denorm != 0;
                resp.stwcx_ok     = dut->d2_stwcx_ok != 0;
                resp.store_alloc  = dut->d2_store_alloc != 0;
                resp.exc_valid    = dut->d2_exc_valid != 0;
                resp.exc_is_align = dut->d2_exc_is_align != 0;
                resp.dsisr        = dut->d2_dsisr;
                resp.dar          = dut->d2_dar;
                got_resp          = true;
            }
            tick();
            if (++guard > 4000) {
                std::fprintf(stderr, "FATAL: d2_resp_valid timed out for EA=0x%08x!\n", req.ea);
                std::exit(1);
            }
        }

        if (resp.store_alloc && auto_commit_store) {
            dut->wb_store_commit = 1;
            tick();
            dut->wb_store_commit = 0;
        }
        return resp;
    }

    MemResp store32(uint32_t ea, uint32_t val, uint8_t size = 4, bool auto_commit = true,
                    bool brev = false, bool ljust = false) {
        MemReq r;
        r.ea    = ea;
        r.we    = true;
        r.size  = size;
        r.brev  = brev;
        r.ljust = ljust;
        r.wdata = val;
        return exec_mem(r, auto_commit);
    }

    MemResp load32(uint32_t ea, uint8_t size = 4, bool sext = false,
                   bool brev = false, bool ljust = false) {
        MemReq r;
        r.ea    = ea;
        r.rd    = true;
        r.size  = size;
        r.sext  = sext;
        r.brev  = brev;
        r.ljust = ljust;
        return exec_mem(r);
    }
};

#define CHECK(cond, ...) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL [%s:%d]: ", __FILE__, __LINE__); \
        std::fprintf(stderr, __VA_ARGS__); \
        std::fprintf(stderr, "\n"); \
        std::exit(1); \
    } \
} while (0)

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    PpcMemHarness h;
    h.reset_dut();
    std::printf("[ppc_mem] Cold-reset M10K sweeps completed cleanly at cycle %llu\n",
                (unsigned long long)h.cycle);

    // =========================================================================
    // Test 1 & 2: 128-Entry 2-Way ITLB/DTLB Set-Associative Thrashing, LRU,
    // Primary + Secondary Hash PTEGs, R/C Byte Updates, Protection & tlbie
    // =========================================================================
    const uint32_t HTAB_BASE = 0x00380000u; // 64 KB page table in 4 MB RAM
    h.dut->sdr1   = HTAB_BASE | 0x0000u;
    h.dut->sr[1]  = 0x00001111u; // T=0, Ks=0, Kp=1 (bit 29 = 0x20000000 -> set Kp=1 below)
    h.dut->sr[1]  = (1u << 29) | 0x001111u; // Kp = 1, Ks = 0, VSID = 0x1111
    h.dut->msr_ir = 1;
    h.dut->msr_dr = 1;
    h.dut->msr_pr = 0; // Supervisor (key = Ks = 0)

    // Install two virtual pages mapping to the EXACT SAME TLB congruence class (set 0x15):
    // Page A: 0x1001_5000 -> RPN 0x00010 (PA 0x0001_0000), primary hash slot 3
    // Page B: 0x1005_5000 -> RPN 0x00020 (PA 0x0002_0000), secondary hash slot 6!
    // Page C: 0x1009_5000 -> RPN 0x00030 (PA 0x0003_0000), primary hash slot 1 (3rd page for LRU eviction!)
    uint32_t pte_a = h.install_pte(h.dut->sdr1, 0x1111, 0x10015000u, 0x00010u, 0x2, 0x2, false, 3, false, false);
    uint32_t pte_b = h.install_pte(h.dut->sdr1, 0x1111, 0x10055000u, 0x00020u, 0x2, 0x2, true,  6, false, false);
    uint32_t pte_c = h.install_pte(h.dut->sdr1, 0x1111, 0x10095000u, 0x00030u, 0x2, 0x2, false, 1, false, false);

    h.ram_wr32(0x00010000u, 0xCAFE0001u);
    h.ram_wr32(0x00020000u, 0xCAFE0002u);
    h.ram_wr32(0x00030000u, 0xCAFE0003u);

    // Load Page A -> triggers DTLB walk (sets R=1, C stays 0)
    uint32_t m0 = h.pmu_dtlb_misses;
    auto ra = h.load32(0x10015000u);
    CHECK(!ra.exc_valid && ra.rdata == 0xCAFE0001u, "Page A load got 0x%llx", (unsigned long long)ra.rdata);
    CHECK(h.pmu_dtlb_misses == m0 + 1, "Expected 1 DTLB miss for Page A");
    CHECK((h.ram_rd32(pte_a + 4) & 0x180u) == 0x100u, "Expected R=1, C=0 in PTE A, got 0x%08x", h.ram_rd32(pte_a + 4));

    // Load Page B (secondary hash PTEG!) -> fills Way 1 of set 0x15 without evicting Way 0!
    auto rb = h.load32(0x10055000u);
    CHECK(!rb.exc_valid && rb.rdata == 0xCAFE0002u, "Page B secondary-hash load got 0x%llx", (unsigned long long)rb.rdata);
    CHECK(h.pmu_dtlb_misses == m0 + 2, "Expected 2nd DTLB miss for Page B");
    CHECK((h.ram_rd32(pte_b + 4) & 0x180u) == 0x100u, "Expected R=1, C=0 in PTE B");

    // Re-read BOTH Page A and Page B -> BOTH must hit 2-way DTLB with ZERO walks!
    uint32_t walks_before = h.pmu_dtlb_misses;
    CHECK(h.load32(0x10015000u).rdata == 0xCAFE0001u, "Page A 2-way hit failed");
    CHECK(h.load32(0x10055000u).rdata == 0xCAFE0002u, "Page B 2-way hit failed");
    // Touch Page A last so Page B (Way 1) becomes the LRU victim!
    CHECK(h.load32(0x10015000u).rdata == 0xCAFE0001u, "Page A LRU touch failed");
    CHECK(h.pmu_dtlb_misses == walks_before, "2-way DTLB hits unexpectedly walked!");

    // Load Page C (3rd page in set 0x15) -> must evict LRU (Page B) while keeping MRU (Page A)!
    CHECK(h.load32(0x10095000u).rdata == 0xCAFE0003u, "Page C load failed");
    CHECK(h.pmu_dtlb_misses == walks_before + 1, "Page C walk count mismatch");
    CHECK(h.load32(0x10015000u).rdata == 0xCAFE0001u, "MRU Page A should remain in DTLB!");
    CHECK(h.pmu_dtlb_misses == walks_before + 1, "MRU Page A was wrongly evicted instead of LRU Page B!");

    // Store to Page A (currently in DTLB with C=0) -> triggers C-bit walk in-place (sets C=1, preserves Page C in other way!)
    auto sa = h.store32(0x10015000u, 0xABCD1234u);
    CHECK(!sa.exc_valid, "Page A store unexpected fault");
    h.wait_sb_empty();
    // Flush PTE A from L1D (since PTW updated C=1 coherently inside L1D!) or check via load/RAM after dcbf
    MemReq fl_pte; fl_pte.ea = pte_a; fl_pte.rd = true; fl_pte.cop = COP_FLUSH;
    h.dut->msr_dr = 0;
    h.exec_mem(fl_pte);
    h.dut->msr_dr = 1;
    CHECK((h.ram_rd32(pte_a + 4) & 0x180u) == 0x180u, "Expected R=1, C=1 in PTE A after store, got 0x%08x", h.ram_rd32(pte_a + 4));
    // Verify Page C was NOT evicted by Page A's in-place C-bit walk!
    uint32_t walks_after_c = h.pmu_dtlb_misses;
    CHECK(h.load32(0x10095000u).rdata == 0xCAFE0003u, "Page C data mismatch");
    CHECK(h.pmu_dtlb_misses == walks_after_c, "C-bit walk overwrote other way instead of updating matching way in-place!");

    // Coherent Dirty-L1D PTE test: write a brand-new PTE into cacheable L1D via CPU stores (dirty in L1D, NOT in RAM!),
    // execute tlbie, and verify MMU PTW reads the dirty PTE directly from L1D!
    uint32_t dirty_ea  = 0x10022000u;
    uint32_t dirty_hash = ((dirty_ea >> 12) & 0xFFFFu) ^ 0x1111u;
    uint32_t dirty_pte_pa = HTAB_BASE | ((dirty_hash & 0x3FFu) << 6);
    uint32_t dirty_w0 = (1u << 31) | (0x1111u << 7) | ((dirty_ea >> 22) & 0x3Fu);
    uint32_t dirty_w1 = (0x00040u << 12) | (0x2u << 3) | 0x2u;
    h.ram_wr32(0x00040000u, 0x778899AAu);
    h.dut->msr_dr = 0; // Write PTE via cacheable real-mode stores so it sits dirty in L1D!
    h.store32(dirty_pte_pa + 0, dirty_w0);
    h.store32(dirty_pte_pa + 4, dirty_w1);
    h.dut->msr_dr = 1;
    h.do_tlbie(dirty_ea);
    auto r_dirty_pte = h.load32(dirty_ea);
    CHECK(!r_dirty_pte.exc_valid && r_dirty_pte.rdata == 0x778899AAu,
          "Dirty-L1D coherent PTW failed! exc=%d rdata=0x%llx",
          r_dirty_pte.exc_valid, (unsigned long long)r_dirty_pte.rdata);

    // ITLB 2-way test + ISI faults (no-PTE, N=1, G=1, protection)
    uint32_t irpn = 0; uint8_t iwimg = 0; bool ifault = false; uint32_t isrr1 = 0;
    h.translate_ifetch(0x10015000u, irpn, iwimg, ifault, isrr1);
    CHECK(!ifault && irpn == 0x00010u, "ITLB Page A failed");
    h.translate_ifetch(0x10055000u, irpn, iwimg, ifault, isrr1);
    CHECK(!ifault && irpn == 0x00020u, "ITLB Page B failed");
    uint32_t im_before = h.pmu_itlb_misses;
    h.translate_ifetch(0x10015000u, irpn, iwimg, ifault, isrr1);
    h.translate_ifetch(0x10055000u, irpn, iwimg, ifault, isrr1);
    CHECK(h.pmu_itlb_misses == im_before, "2-way ITLB failed to hold both ways!");

    // Guarded page G=1 ISI test (SRR1 = 0x1000_0000)
    h.install_pte(h.dut->sdr1, 0x1111, 0x10033000u, 0x00045u, 0x3 /*M|G*/, 0x2, false, 0);
    h.translate_ifetch(0x10033000u, irpn, iwimg, ifault, isrr1);
    CHECK(ifault && isrr1 == 0x10000000u, "Expected G=1 ISI 0x10000000, got fault=%d srr1=0x%08x", ifault, isrr1);

    // Unmapped page ISI & DSI test (0x4000_0000) + User-mode PP=01 store protection DSI (0x0A00_0000)
    h.translate_ifetch(0x100FE000u, irpn, iwimg, ifault, isrr1);
    CHECK(ifault && isrr1 == 0x40000000u, "Expected unmapped ISI 0x40000000, got 0x%08x", isrr1);
    auto d_unmap = h.store32(0x100FE004u, 0x12345678u);
    CHECK(d_unmap.exc_valid && !d_unmap.exc_is_align && d_unmap.dsisr == 0x42000000u && d_unmap.dar == 0x100FE004u,
          "Expected unmapped store DSI 0x42000000 DAR=0x100FE004, got dsisr=0x%08x dar=0x%08x",
          d_unmap.dsisr, d_unmap.dar);

    uint32_t pte_ro = h.install_pte(h.dut->sdr1, 0x1111, 0x10044000u, 0x00050u, 0x2, 0x1 /*PP=01: Kp=1 read-only*/, false, 0);
    h.dut->msr_pr = 1; // User mode -> key = Kp = 1
    auto d_prot = h.store32(0x10044008u, 0x99u);
    CHECK(d_prot.exc_valid && !d_prot.exc_is_align && d_prot.dsisr == 0x0A000000u && d_prot.dar == 0x10044008u,
          "Expected prot fault DSI 0x0A000000, got 0x%08x", d_prot.dsisr);
    // Verify R and C bits were NOT set on failed protection walk!
    CHECK((h.ram_rd32(pte_ro + 4) & 0x180u) == 0u, "Protection fault walk must NOT set R or C!");
    h.dut->msr_pr = 0;

    std::printf("[ppc_mem] Test 1 & 2 PASSED (128-entry 2-way ITLB/DTLB, LRU, primary/secondary PTEGs, coherent R/C walks, tlbie)\n");

    // =========================================================================
    // Test 3 & 4: IBAT/DBAT Priority Over T=1/N=1 SR, and T=1 BUID 0x07F Rules
    // =========================================================================
    // Configure SR[2] (0x2000_0000..0x2FFF_FFFF) as T=1 Direct-Store with BUID = 0x07F and low nibble 0x0
    h.dut->sr[2] = (1u << 31) | (0x07Fu << 20) | 0x0u; // PA = {0x0, EA[27:0]}
    // Configure SR[3] (0x3000_0000..0x3FFF_FFFF) as T=1 Direct-Store with BUID = 0x055 (invalid XATC unit)
    h.dut->sr[3] = (1u << 31) | (0x055u << 20) | 0x0u;

    // BUID 0x07F load & store bypasses page tables directly to PA 0x0006_0000 (uncached)!
    h.ram_wr32(0x00060000u, 0x55AA1234u);
    auto t1_ld = h.load32(0x20060000u);
    CHECK(!t1_ld.exc_valid && t1_ld.rdata == 0x55AA1234u, "T=1 BUID 0x07F load failed!");
    auto t1_st = h.store32(0x20060004u, 0xDEADC0DEu);
    CHECK(!t1_st.exc_valid, "T=1 BUID 0x07F store failed!");
    h.wait_sb_empty();
    CHECK(h.ram_rd32(0x00060004u) == 0xDEADC0DEu, "T=1 BUID 0x07F uncached store did not reach RAM!");

    // Instruction fetch to T=1 BUID 0x07F still faults with ISI SRR1[3]=1 (0x1000_0000)!
    h.translate_ifetch(0x20060000u, irpn, iwimg, ifault, isrr1);
    CHECK(ifault && isrr1 == 0x10000000u, "T=1 BUID 0x07F ifetch must raise ISI 0x10000000!");

    // lwarx to T=1 BUID 0x07F faults with DSI DSISR[5]=1 (0x0400_0000)!
    MemReq t1_lwarx; t1_lwarx.ea = 0x20060000u; t1_lwarx.rd = true; t1_lwarx.resv = RESV_SET;
    auto r_t1_lw = h.exec_mem(t1_lwarx);
    CHECK(r_t1_lw.exc_valid && !r_t1_lw.exc_is_align && r_t1_lw.dsisr == 0x04000000u,
          "lwarx on T=1 BUID 0x07F expected DSISR 0x04000000, got 0x%08x", r_t1_lw.dsisr);

    // Non-0x07F T=1 load/store faults with DSISR[0]=1 (0x8000_0000 / 0x8200_0000)!
    auto r_t1_err = h.store32(0x30001000u, 0x11u);
    CHECK(r_t1_err.exc_valid && !r_t1_err.exc_is_align && r_t1_err.dsisr == 0x82000000u,
          "T=1 non-07F store expected DSISR 0x82000000, got 0x%08x", r_t1_err.dsisr);

    // Now map DBAT1 & IBAT1 over 0x3000_0000..0x3001_FFFF (128 KB, BL=0) -> PA 0x0008_0000, PP=10, WIMG=0010!
    // DBAT1 MUST win over SR[3] (which has T=1 non-0x07F!), and DBAT0 (if also mapped) wins over DBAT1!
    h.dut->bat[2]  = 0x30000002u; // IBAT1U: BEPI=0x3000, BL=0, Vs=1, Vp=0
    h.dut->bat[3]  = 0x00080012u; // IBAT1L: BRPN=0x0008, WIMG=0010, PP=10
    h.dut->bat[10] = 0x30000002u; // DBAT1U
    h.dut->bat[11] = 0x00080012u; // DBAT1L
    h.ram_wr32(0x00081000u, 0xBA71BA71u);
    h.tick();
    auto r_bat1 = h.load32(0x30001000u);
    CHECK(!r_bat1.exc_valid && r_bat1.rdata == 0xBA71BA71u, "DBAT1 failed to override T=1 SR[3]!");
    h.translate_ifetch(0x30001000u, irpn, iwimg, ifault, isrr1);
    CHECK(!ifault && irpn == 0x00081u, "IBAT1 failed to override T=1 SR[3]!");

    // Map DBAT0 over the same 0x3000_0000 -> PA 0x000A_0000 to verify BAT0 > BAT1 priority!
    h.dut->bat[8] = 0x30000002u;
    h.dut->bat[9] = 0x000A0012u;
    h.ram_wr32(0x000A1000u, 0xBA700000u);
    h.tick();
    CHECK(h.load32(0x30001000u).rdata == 0xBA700000u, "DBAT0 failed to override DBAT1!");
    h.dut->bat[2] = h.dut->bat[3] = h.dut->bat[8] = h.dut->bat[9] = h.dut->bat[10] = h.dut->bat[11] = 0;
    h.tick();

    std::printf("[ppc_mem] Test 3 & 4 PASSED (IBAT/DBAT priority over SR/TLB & T=1 BUID 0x07F direct-store)\n");

    // =========================================================================
    // Test 5: 32 KB 604e Mode 4-KB Virtual Page Synonyms & 2-Set DMA Snoops
    // =========================================================================
    h.dut->mode_604e = 1; // Enable 32 KB 604e L1D mode!
    h.dut->sr[4]     = 0x00004444u;
    // Map BOTH VA0 = 0x4000_0000 (EA[12]=0) and VA1 = 0x4001_1000 (EA[12]=1) to RPN 0x00101 (PA 0x0010_1000, PA[12]=1)!
    h.install_pte(h.dut->sdr1, 0x4444, 0x40000000u, 0x00101u, 0x2, 0x2, false, 0, true, true);
    h.install_pte(h.dut->sdr1, 0x4444, 0x40011000u, 0x00101u, 0x2, 0x2, false, 1, true, true);
    h.ram_wr32(0x00101020u, 0x11111111u);

    // Store via VA0 (EA[12]=0 != PA[12]=1) -> allocates in set {0, 1}, dirties line
    CHECK(!h.store32(0x40000020u, 0x22223333u).exc_valid, "VA0 store failed");
    // Read via VA1 (EA[12]=1 == PA[12]=1) -> synonym detector must find dirty line in {0, 1}, migrate it, and return 0x22223333!
    auto r_syn1 = h.load32(0x40011020u);
    CHECK(!r_syn1.exc_valid && r_syn1.rdata == 0x22223333u,
          "604e synonym VA0->VA1 failed: got 0x%llx", (unsigned long long)r_syn1.rdata);
    // Now store via VA1 (in set {1, 1}) and read back via VA0 (set {0, 1})!
    CHECK(!h.store32(0x40011020u, 0x44445555u).exc_valid, "VA1 store failed");
    auto r_syn0 = h.load32(0x40000020u);
    CHECK(!r_syn0.exc_valid && r_syn0.rdata == 0x44445555u,
          "604e synonym VA1->VA0 failed: got 0x%llx", (unsigned long long)r_syn0.rdata);

    // Now dirty the line via VA0 (so it sits dirty in half-set {0, 1} even though PA[12]=1!)
    // and trigger an external DMA READ snoop + DMA WRITE snoop on PA 0x0010_1020!
    CHECK(!h.store32(0x40000020u, 0x89ABCDEFu).exc_valid, "VA0 store before snoop failed");
    h.do_snoop(0x00101020u, false); // Read snoop must find dirty line across 2 sets and write back to RAM!
    CHECK(h.ram_rd32(0x00101020u) == 0x89ABCDEFu,
          "604e 2-set read snoop missed dirty synonym! RAM=0x%08x", h.ram_rd32(0x00101020u));
    // Simulate DMA writing new bytes to RAM and sending write snoop (snoop_we = 1)
    h.do_snoop(0x00101020u, true);
    h.ram_wr32(0x00101020u, 0xFEDCBA98u);
    CHECK(h.load32(0x40000020u).rdata == 0xFEDCBA98u, "604e 2-set write snoop failed to invalidate synonym!");

    std::printf("[ppc_mem] Test 5 PASSED (32 KB 604e virtual page synonyms & 2-set DMA snoops)\n");

    // =========================================================================
    // Test 6: 4-Entry x 64-Bit Coalescing Store Buffer Partial-Byte CAM Forwarding
    // & Speculative Flush Rollback Before WB
    // =========================================================================
    h.dut->msr_dr = 0; // Real mode cacheable
    h.ram_wr32(0x00120000u, 0x11223344u);
    h.ram_wr32(0x00120004u, 0x55667788u);
    // Warm L1D line
    CHECK(h.load32(0x00120000u).rdata == 0x11223344u, "Warm load failed");

    // Committed byte store to offset 0 (0xAA), committed halfword store to offset 2 (0xBBCC),
    // PLUS uncommitted speculative byte store to offset 1 (0xDD) and offset 2 (0xEE, overriding 0xBB)!
    h.store32(0x00120000u, 0xAAu, 1, /*auto_commit=*/true);
    h.store32(0x00120002u, 0xBBCCu, 2, /*auto_commit=*/true);
    // Speculative stores (auto_commit = false -> remain uncommitted in SB!)
    h.store32(0x00120001u, 0xDDu, 1, /*auto_commit=*/false);
    h.store32(0x00120002u, 0xEEu, 1, /*auto_commit=*/false);

    // D2 load before WB flush MUST see age-ordered merged bytes: 0xAA_DD_EE_CC!
    auto r_cam = h.load32(0x00120000u, 4);
    CHECK(r_cam.rdata == 0xAADDEECCu,
          "Store Buffer age-ordered partial-byte CAM forward expected 0xAADDEECC, got 0x%llx",
          (unsigned long long)r_cam.rdata);

    // Also verify 64-bit lfd CAM merge across committed + speculative SB + L1D bytes (0xAADDEECC_55667788)!
    MemReq lfd_req; lfd_req.ea = 0x00120000u; lfd_req.rd = true; lfd_req.size = 8; lfd_req.is_fp = true;
    auto r_lfd = h.exec_mem(lfd_req);
    CHECK(r_lfd.rdata == 0xAADDEECC55667788ULL,
          "64-bit lfd SB CAM forward expected 0xAADDEECC55667788, got 0x%016llx",
          (unsigned long long)r_lfd.rdata);

    // Now fire WB precise exception flush (`wb_flush = 1`)!
    // Uncommitted stores (0xDD at +1, 0xEE at +2) MUST roll back, leaving committed 0xAA_22_BB_CC!
    h.dut->wb_flush = 1;
    h.tick();
    h.dut->wb_flush = 0;
    h.wait_sb_empty();

    auto r_after_flush = h.load32(0x00120000u, 4);
    CHECK(r_after_flush.rdata == 0xAA22BBCCu,
          "Speculative flush rollback failed! Expected 0xAA22BBCC, got 0x%llx",
          (unsigned long long)r_after_flush.rdata);

    std::printf("[ppc_mem] Test 6 PASSED (4-entry x 64-bit Coalescing Store Buffer CAM forwarding & speculative rollback)\n");

    // =========================================================================
    // Test 7 & 8: MSR[LE] XOR 7/6/4/0 Munging, Unmunged/Munged DAR on 0x0600 vs 0x0300,
    // and Big-Endian Unaligned Doubleword / Page-Crossing Loads & Stores
    // =========================================================================
    h.dut->msr_le = 1;
    h.store32(0x00130000u, 0x78563412u, 4); // LE word store at 0x00130000 (munged to 0x00130004)
    CHECK(h.load32(0x00130000u, 1).rdata == 0x12u, "LE byte 0 mismatch");
    CHECK(h.load32(0x00130001u, 1).rdata == 0x34u, "LE byte 1 mismatch");
    CHECK(h.load32(0x00130002u, 1).rdata == 0x56u, "LE byte 2 mismatch");
    CHECK(h.load32(0x00130003u, 1).rdata == 0x78u, "LE byte 3 mismatch");
    CHECK(h.load32(0x00130000u, 2).rdata == 0x3412u, "LE halfword 0 mismatch");
    CHECK(h.load32(0x00130002u, 2, /*sext=*/true).rdata == 0x7856u, "LE halfword 1 mismatch");
    // lwbrx in LE mode reverses bytes -> 0x12345678
    CHECK(h.load32(0x00130000u, 4, false, /*brev=*/true).rdata == 0x12345678u, "LE lwbrx mismatch");

    // Misaligned LE access -> Alignment exception 0x0600 with UNMUNGED DAR!
    auto le_al = h.load32(0x00130002u, 4);
    CHECK(le_al.exc_valid && le_al.exc_is_align && le_al.dar == 0x00130002u,
          "LE misaligned lwz expected 0x0600 with unmunged DAR=0x00130002, got align=%d dar=0x%08x",
          le_al.exc_is_align, le_al.dar);

    // Aligned LE access to unmapped page -> DSI 0x0300 with MUNGED DAR!
    h.dut->msr_dr = 1;
    auto le_dsi_b = h.load32(0x100FD001u, 1); // XOR 7 -> 0x100FD006!
    CHECK(le_dsi_b.exc_valid && !le_dsi_b.exc_is_align && le_dsi_b.dar == 0x100FD006u,
          "LE DSI byte load expected munged DAR=0x100FD006, got 0x%08x", le_dsi_b.dar);
    auto le_dsi_h = h.load32(0x100FD002u, 2); // XOR 6 -> 0x100FD004!
    CHECK(le_dsi_h.exc_valid && !le_dsi_h.exc_is_align && le_dsi_h.dar == 0x100FD004u,
          "LE DSI halfword load expected munged DAR=0x100FD004, got 0x%08x", le_dsi_h.dar);
    h.dut->msr_le = 0;

    // Big-Endian unaligned doubleword-crossing & 4-KB page-crossing test!
    // Page 0: 0x1001_5000 (mapped to 0x0001_0000), Page 1: 0x1001_6000 (currently UNMAPPED!)
    // Store 4 bytes at 0x1001_5FFE (2 bytes in mapped Page 0, 2 bytes in unmapped Page 1):
    // Pass 1 faults at 0x1001_6000 -> DAR MUST be 0x1001_6000 and Page 0 MUST NOT be modified!
    h.dut->msr_dr = 0;
    h.store32(0x00010FFCu, 0x12345678u, 4);
    h.dut->msr_dr = 1;
    auto pg_cross_fault = h.store32(0x10015FFEu, 0xAABBCCDDu, 4);
    CHECK(pg_cross_fault.exc_valid && !pg_cross_fault.exc_is_align && pg_cross_fault.dar == 0x10016000u,
          "Page-crossing BE fault expected DAR=0x10016000, got exc=%d dar=0x%08x",
          pg_cross_fault.exc_valid, pg_cross_fault.dar);
    CHECK(h.load32(0x10015FFCu, 4).rdata == 0x12345678u,
          "Page-crossing store modified Page 0 despite faulting on Page 1!");

    // Now map Page 1 (0x1001_6000 -> PA 0x0007_0000) and verify unaligned page-crossing store & load succeed!
    h.install_pte(h.dut->sdr1, 0x1111, 0x10016000u, 0x00070u, 0x2, 0x2, false, 0, true, true);
    CHECK(!h.store32(0x10015FFEu, 0xAABBCCDDu, 4).exc_valid, "Mapped page-crossing BE store failed!");
    CHECK(h.load32(0x10015FFEu, 4).rdata == 0xAABBCCDDu, "Mapped page-crossing BE load mismatch!");

    std::printf("[ppc_mem] Test 7 & 8 PASSED (MSR[LE] munging, unmunged/munged DAR, and BE unaligned page-crossing)\n");

    // =========================================================================
    // Test 9, 10 & 11: DABR, lwarx/stwcx. Under Snoops, and Cache Management Ops
    // =========================================================================
    // DABR match test: watch 0x1001_5010..17 with BT=1, DW=1, DR=0
    h.dut->dabr = 0x10015010u | 0x6u; // BT=1, DW=1, DR=0
    CHECK(!h.load32(0x10015014u, 4).exc_valid, "DABR with DR=0 must not trap loads!");
    auto dabr_st = h.store32(0x10015014u, 0x99u, 4);
    CHECK(dabr_st.exc_valid && !dabr_st.exc_is_align && dabr_st.dsisr == 0x02400000u && dabr_st.dar == 0x10015014u,
          "DABR store trap expected DSISR=0x02400000 DAR=0x10015014, got dsisr=0x%08x dar=0x%08x",
          dabr_st.dsisr, dabr_st.dar);
    // dcbt to DABR address must NOT trap!
    MemReq dcbt_dabr; dcbt_dabr.ea = 0x10015010u; dcbt_dabr.cop = COP_DCBT;
    CHECK(!h.exec_mem(dcbt_dabr).exc_valid, "dcbt must never trigger DABR!");
    h.dut->dabr = 0;

    // lwarx / stwcx. + external snoop test
    h.dut->msr_dr = 0;
    h.store32(0x00140000u, 0x1000u, 4);
    MemReq lw_req; lw_req.ea = 0x00140000u; lw_req.rd = true; lw_req.resv = RESV_SET;
    MemReq sw_req; sw_req.ea = 0x00140000u; sw_req.we = true; sw_req.resv = RESV_STORE; sw_req.wdata = 0x2000u;

    CHECK(h.exec_mem(lw_req).rdata == 0x1000u, "lwarx load failed");
    // Read snoop (snoop_we = 0) preserves reservation!
    h.do_snoop(0x00140000u, false);
    auto sw_ok = h.exec_mem(sw_req);
    CHECK(sw_ok.stwcx_ok, "stwcx. should succeed after read-only snoop!");
    CHECK(h.load32(0x00140000u).rdata == 0x2000u, "stwcx. value not stored!");
    // Second back-to-back stwcx. without new lwarx must fail!
    sw_req.wdata = 0x3000u;
    CHECK(!h.exec_mem(sw_req).stwcx_ok, "Back-to-back stwcx. must fail!");
    CHECK(h.load32(0x00140000u).rdata == 0x2000u, "Failed stwcx. overwrote memory!");

    // Write snoop (snoop_we = 1) to reservation granule MUST clear reservation!
    CHECK(h.exec_mem(lw_req).rdata == 0x2000u, "2nd lwarx failed");
    h.do_snoop(0x00140000u, true);
    CHECK(!h.exec_mem(sw_req).stwcx_ok, "stwcx. must fail after write snoop to reservation granule!");

    // dcbz, dcbst, dcbf, dcbi, icbi, dcbt
    for (int w = 0; w < 8; w++) h.ram_wr32(0x00150000u + w * 4, 0xFFFFFFFFu);
    MemReq dcbz_req; dcbz_req.ea = 0x0015000Cu; dcbz_req.we = true; dcbz_req.cop = COP_ZERO;
    CHECK(!h.exec_mem(dcbz_req).exc_valid, "dcbz failed");
    for (int w = 0; w < 8; w++)
        CHECK(h.load32(0x00150000u + w * 4).rdata == 0u, "dcbz word %d not zeroed!", w);

    // Store 0x55556666, dcbst -> written back to RAM, still cached
    h.store32(0x00150004u, 0x55556666u);
    MemReq dcbst_req; dcbst_req.ea = 0x00150004u; dcbst_req.rd = true; dcbst_req.cop = COP_STORE;
    h.exec_mem(dcbst_req);
    CHECK(h.ram_rd32(0x00150004u) == 0x55556666u, "dcbst did not write dirty line to RAM!");

    // Store 0xDEADDEAD, dcbi -> invalidated WITHOUT writing back to RAM!
    h.store32(0x00150004u, 0xDEADDEADu);
    h.wait_sb_empty();
    MemReq dcbi_req; dcbi_req.ea = 0x00150004u; dcbi_req.we = true; dcbi_req.cop = COP_INVAL;
    h.exec_mem(dcbi_req);
    CHECK(h.ram_rd32(0x00150004u) == 0x55556666u, "dcbi wrongly wrote back dirty data!");
    CHECK(h.load32(0x00150004u).rdata == 0x55556666u, "dcbi failed to discard dirty L1D line!");

    // icbi forward check
    uint32_t icbi_before = h.icbi_count;
    MemReq icbi_r; icbi_r.ea = 0x00150060u; icbi_r.rd = true; icbi_r.cop = COP_ICBI;
    h.exec_mem(icbi_r);
    CHECK(h.icbi_count == icbi_before + 1 && h.last_icbi_pa_line == (0x00150060u >> 5), "icbi forward failed!");

    // dcbt background prefetch + non-faulting on unmapped page
    h.dut->msr_dr = 1;
    MemReq dcbt_bad; dcbt_bad.ea = 0x100FC000u; dcbt_bad.cop = COP_DCBT;
    CHECK(!h.exec_mem(dcbt_bad).exc_valid, "dcbt on unmapped page must not fault!");
    h.dut->msr_dr = 0;
    h.ram_wr32(0x00160000u, 0x900DF00Du);
    MemReq dcbt_good; dcbt_good.ea = 0x00160000u; dcbt_good.cop = COP_DCBT;
    h.exec_mem(dcbt_good);
    h.wait_sb_empty(); // Wait for background prefetch fill to finish
    uint32_t hits_before = h.pmu_l1d_hits;
    CHECK(h.load32(0x00160000u).rdata == 0x900DF00Du, "dcbt prefetched data mismatch!");
    CHECK(h.pmu_l1d_hits == hits_before + 1, "dcbt background prefetch did not warm L1D!");

    // stfs subnormal truncation & lfs denormal detection + HID0[DCFI] flash invalidate
    MemReq stfs_sub;
    stfs_sub.ea      = 0x00160008u;
    stfs_sub.we      = true;
    stfs_sub.size    = 4;
    stfs_sub.is_fp   = true;
    stfs_sub.is_fsgl = true;
    // Double with biased exponent 896 (2^-127): 1.5 * 2^-127 -> single subnormal 0x00600000
    stfs_sub.wdata   = (uint64_t(896) << 52) | (1ULL << 51);
    CHECK(!h.exec_mem(stfs_sub).exc_valid, "stfs subnormal faulted");
    MemReq lfs_den;
    lfs_den.ea      = 0x00160008u;
    lfs_den.rd      = true;
    lfs_den.size    = 4;
    lfs_den.is_fp   = true;
    lfs_den.is_fsgl = true;
    auto r_lfs_den  = h.exec_mem(lfs_den);
    CHECK(r_lfs_den.rdata == 0x00600000u && r_lfs_den.rdata_denorm,
          "stfs/lfs denormal mismatch: rdata=0x%llx denorm=%d",
          (unsigned long long)r_lfs_den.rdata, r_lfs_den.rdata_denorm);

    // String lswi unaligned crossing 4-KB boundary -> 0x0600 Alignment with unmunged DAR
    MemReq str_4k;
    str_4k.ea        = 0x00160FFEu;
    str_4k.rd        = true;
    str_4k.size      = 4;
    str_4k.ljust     = true;
    str_4k.str_bytes = 8;
    auto r_str_4k    = h.exec_mem(str_4k);
    CHECK(r_str_4k.exc_valid && r_str_4k.exc_is_align && r_str_4k.dar == 0x00160FFEu,
          "Unaligned 4KB-crossing string op must raise 0x0600 Alignment!");

    // Test HID0[DCFI] flash invalidate + Full 128-entry (64 sets x 2 ways) ITLB & DTLB capacity residency check
    h.wait_sb_empty();
    h.dut->hid0_dcfi = 1;
    h.tick();
    h.dut->hid0_dcfi = 0;
    while (!h.dut->dcache_ready) h.tick();

    h.dut->sr[7]  = 0x00007777u;
    h.dut->sdr1   = 0x00300000u | 0x0003u; // 256 KB HTAB so 128 PTEs have plenty of room
    std::memset(&h.ram[0x00300000u], 0, 256 * 1024);
    for (int set = 0; set < 64; set++) {
        for (int way = 0; way < 2; way++) {
            uint32_t ea  = 0x70000000u | (uint32_t(way) << 18) | (uint32_t(set) << 12);
            uint32_t rpn = 0x00180u + uint32_t(way * 64 + set);
            h.install_pte(h.dut->sdr1, 0x7777, ea, rpn, 0x2, 0x2, way == 1, set & 7, true, true);
            h.ram_wr32(rpn << 12, 0xA5000000u | uint32_t(way * 64 + set));
        }
    }
    h.dut->msr_ir = 1;
    h.dut->msr_dr = 1;
    for (int set = 0; set < 64; set++) {
        for (int way = 0; way < 2; way++) {
            uint32_t ea = 0x70000000u | (uint32_t(way) << 18) | (uint32_t(set) << 12);
            CHECK(h.load32(ea).rdata == (0xA5000000u | uint32_t(way * 64 + set)), "128-entry DTLB fill failed");
            h.translate_ifetch(ea, irpn, iwimg, ifault, isrr1);
            CHECK(!ifault && irpn == (0x00180u + uint32_t(way * 64 + set)), "128-entry ITLB fill failed");
        }
    }
    uint32_t dm_128 = h.pmu_dtlb_misses;
    uint32_t im_128 = h.pmu_itlb_misses;
    for (int set = 0; set < 64; set++) {
        for (int way = 0; way < 2; way++) {
            uint32_t ea = 0x70000000u | (uint32_t(way) << 18) | (uint32_t(set) << 12);
            CHECK(h.load32(ea).rdata == (0xA5000000u | uint32_t(way * 64 + set)), "128-entry DTLB re-read failed");
            h.translate_ifetch(ea, irpn, iwimg, ifault, isrr1);
            CHECK(!ifault && irpn == (0x00180u + uint32_t(way * 64 + set)), "128-entry ITLB re-read failed");
        }
    }
    CHECK(h.pmu_dtlb_misses == dm_128 && h.pmu_itlb_misses == im_128,
          "128-entry 2-way TLB capacity failed: D_walks=%u I_walks=%u",
          h.pmu_dtlb_misses - dm_128, h.pmu_itlb_misses - im_128);
    h.dut->sdr1 = HTAB_BASE | 0x0000u;

    std::printf("[ppc_mem] Test 9, 10 & 11 PASSED (DABR, lwarx/stwcx., cache ops, stfs/lfs, 128-entry full residency)\n");

    // =========================================================================
    // Test 12: 30,000-Op Randomized Coherency, Virtual-Synonym, Speculative-Flush
    // & Concurrent DMA Snoop Torture Test (Both 16 KB 604 & 32 KB 604e Modes!)
    // =========================================================================
    std::mt19937 rng(0x604E0120u);
    const uint32_t TORTURE_PA_BASE = 0x00200000u;
    const uint32_t TORTURE_BYTES   = 64 * 1024; // 64 KB physical arena (forces heavy 4-way 16K/32K eviction thrashing!)
    std::vector<uint8_t> gold(TORTURE_BYTES, 0);

    for (uint32_t i = 0; i < TORTURE_BYTES; i++) {
        uint8_t v = uint8_t((i * 73u + 19u) & 0xFFu);
        gold[i] = v;
        h.ram[TORTURE_PA_BASE + i] = v;
    }

    // Map 16 physical 4-KB pages (64 KB) into TWO virtual segments:
    // Seg 5 (0x5000_0000 + p*4096): direct EA[12] == PA[12]
    // Seg 6 (0x6000_0000 + (p^1)*4096): XOR'd page bit 0 so EA[12] != PA[12] (100% 604e virtual synonyms!)
    h.dut->sr[5] = 0x00005555u;
    h.dut->sr[6] = 0x00006666u;
    for (int p = 0; p < 16; p++) {
        uint32_t rpn = (TORTURE_PA_BASE >> 12) + p;
        h.install_pte(h.dut->sdr1, 0x5555, 0x50000000u + p * 4096u,       rpn, 0x2, 0x2, (p & 1) != 0, p & 7);
        h.install_pte(h.dut->sdr1, 0x6666, 0x60000000u + (p ^ 1) * 4096u, rpn, 0x2, 0x2, (p & 2) != 0, (p + 3) & 7);
    }

    for (int mode = 0; mode <= 1; mode++) {
        // Flush dirty L1D before mode switch by draining & snooping all lines in arena
        h.wait_sb_empty();
        for (uint32_t off = 0; off < TORTURE_BYTES; off += 32)
            h.do_snoop(TORTURE_PA_BASE + off, true);

        h.dut->mode_604e = mode;
        h.dut->msr_dr    = 1;
        h.dut->msr_le    = 0;
        h.mem_delay_cfg  = mode ? 2 : 0; // Test both 0-wait and multi-cycle L2 latency

        const int N_OPS = 15000;
        for (int step = 0; step < N_OPS; step++) {
            uint32_t r = rng();
            uint32_t page = (r >> 4) & 0xFu;
            uint32_t in_page = (r >> 8) & 0xFFCu; // Word-aligned base; vary sub-word offset below
            bool use_syn_seg = ((r & 1u) != 0);
            uint32_t ea_base = use_syn_seg
                               ? (0x60000000u + ((page ^ 1u) << 12))
                               : (0x50000000u + (page << 12));
            uint32_t pa_base = TORTURE_PA_BASE + (page << 12);

            uint32_t action = (r >> 20) % 20;
            if (action < 8) {
                // Random load (1, 2, 4, or 8 bytes; aligned or unaligned within page; BE or LE!)
                bool le = ((r >> 25) & 1u) != 0;
                h.dut->msr_le = le ? 1 : 0;
                uint8_t sz = (1u << ((r >> 26) & 3u)); // 1, 2, 4, 8
                uint32_t sub = le ? (in_page & ~(uint32_t(sz) - 1u))
                                  : std::min<uint32_t>(4096u - sz, in_page + ((r >> 28) & 3u));
                if (sz == 8) sub &= ~3u; // lfd requires word alignment in BE, dw in LE
                uint32_t ea = ea_base + sub;
                uint32_t pa_off = (page << 12) + sub;

                MemReq req;
                req.ea    = ea;
                req.rd    = true;
                req.size  = sz;
                req.sext  = (sz == 2) && (((r >> 30) & 1u) != 0);
                req.is_fp = (sz == 8);
                auto resp = h.exec_mem(req);
                CHECK(!resp.exc_valid, "Torture load faulted at step=%d mode=%d le=%d sz=%d ea=0x%08x",
                      step, mode, le, sz, ea);

                uint32_t xmask = le ? ((sz == 1) ? 7u : (sz == 2) ? 6u : (sz == 4) ? 4u : 0u) : 0u;
                uint64_t exp = 0;
                for (uint8_t b = 0; b < sz; b++) {
                    uint32_t m_off = ((pa_off + b) & ~7u) | (((pa_off + b) & 7u) ^ (le ? 0u : 0u));
                    // PowerPC LE munging XORs starting EA by xmask, then reads consecutive big-endian bytes
                    uint32_t byte_idx = (pa_off ^ xmask) + b;
                    exp = (exp << 8) | gold[byte_idx];
                }
                if (req.sext && (exp & 0x8000u)) exp |= 0xFFFF0000ULL;
                CHECK(resp.rdata == exp,
                      "Torture load mismatch step=%d mode=%d le=%d sz=%d ea=0x%08x got=0x%llx exp=0x%llx",
                      step, mode, le, sz, ea, (unsigned long long)resp.rdata, (unsigned long long)exp);
            } else if (action < 15) {
                // Random store (with occasional speculative uncommitted store + flush!)
                bool le = ((r >> 25) & 1u) != 0;
                h.dut->msr_le = le ? 1 : 0;
                uint8_t sz = (1u << ((r >> 26) & 3u));
                uint32_t sub = le ? (in_page & ~(uint32_t(sz) - 1u))
                                  : std::min<uint32_t>(4096u - sz, in_page + ((r >> 28) & 3u));
                if (sz == 8) sub &= ~3u;
                uint32_t ea = ea_base + sub;
                uint32_t pa_off = (page << 12) + sub;
                uint64_t val = (uint64_t(rng()) << 32) | rng();
                bool spec_abort = (((r >> 29) & 7u) == 7u);

                MemReq req;
                req.ea    = ea;
                req.we    = true;
                req.size  = sz;
                req.is_fp = (sz == 8);
                req.wdata = val;
                auto resp = h.exec_mem(req, /*auto_commit=*/!spec_abort);
                CHECK(!resp.exc_valid, "Torture store faulted at step=%d ea=0x%08x", step, ea);

                if (spec_abort) {
                    // Roll back speculative store via wb_flush — gold must stay UNCHANGED!
                    h.dut->wb_flush = 1;
                    h.tick();
                    h.dut->wb_flush = 0;
                } else {
                    uint32_t xmask = le ? ((sz == 1) ? 7u : (sz == 2) ? 6u : (sz == 4) ? 4u : 0u) : 0u;
                    for (uint8_t b = 0; b < sz; b++) {
                        uint32_t byte_idx = (pa_off ^ xmask) + b;
                        uint8_t byte_val = (val >> (8 * (sz - 1 - b))) & 0xFFu;
                        gold[byte_idx] = byte_val;
                    }
                }
            } else if (action == 15) {
                // Random DMA Read Snoop: verify RAM matches gold for entire 32-byte line!
                h.dut->msr_le = 0;
                uint32_t line_off = ((page << 12) + in_page) & ~31u;
                h.do_snoop(TORTURE_PA_BASE + line_off, false);
                for (uint32_t b = 0; b < 32; b++) {
                    CHECK(h.ram[TORTURE_PA_BASE + line_off + b] == gold[line_off + b],
                          "DMA read snoop mismatch at step=%d mode=%d off=0x%x ram=0x%02x gold=0x%02x",
                          step, mode, line_off + b, h.ram[TORTURE_PA_BASE + line_off + b], gold[line_off + b]);
                }
            } else if (action == 16) {
                // Random DMA Write Snoop: external DMA overwrites 32-byte line in RAM!
                h.dut->msr_le = 0;
                uint32_t line_off = ((page << 12) + in_page) & ~31u;
                h.do_snoop(TORTURE_PA_BASE + line_off, true);
                for (uint32_t b = 0; b < 32; b++) {
                    uint8_t nv = uint8_t(rng() & 0xFFu);
                    h.ram[TORTURE_PA_BASE + line_off + b] = nv;
                    gold[line_off + b] = nv;
                }
            } else if (action == 17) {
                // Random dcbz!
                h.dut->msr_le = 0;
                uint32_t line_sub = in_page & ~31u;
                MemReq req; req.ea = ea_base + line_sub; req.we = true; req.cop = COP_ZERO;
                CHECK(!h.exec_mem(req).exc_valid, "Torture dcbz faulted");
                uint32_t line_off = (page << 12) + line_sub;
                for (uint32_t b = 0; b < 32; b++) gold[line_off + b] = 0;
            } else if (action == 18) {
                // Random dcbf or dcbst!
                h.dut->msr_le = 0;
                MemReq req;
                req.ea  = ea_base + in_page;
                req.rd  = true;
                req.cop = ((r >> 30) & 1u) ? COP_FLUSH : COP_STORE;
                CHECK(!h.exec_mem(req).exc_valid, "Torture dcbf/dcbst faulted");
            } else {
                // Random tlbie or dcbt!
                h.dut->msr_le = 0;
                if ((r >> 30) & 1u) {
                    h.do_tlbie(ea_base + in_page);
                } else {
                    MemReq req; req.ea = ea_base + in_page; req.cop = COP_DCBT;
                    h.exec_mem(req);
                }
            }
        }

        // Final full-arena DMA read snoop sweep verifying 100% of 64 KB matches gold!
        h.wait_sb_empty();
        for (uint32_t off = 0; off < TORTURE_BYTES; off += 32) {
            h.do_snoop(TORTURE_PA_BASE + off, false);
            for (uint32_t b = 0; b < 32; b++) {
                CHECK(h.ram[TORTURE_PA_BASE + off + b] == gold[off + b],
                      "Final arena sweep mismatch mode=%d off=0x%x ram=0x%02x gold=0x%02x",
                      mode, off + b, h.ram[TORTURE_PA_BASE + off + b], gold[off + b]);
            }
        }
        std::printf("[ppc_mem] Test 12 (%s mode): %d randomized ops + full 64 KB snoop audit PASSED!\n",
                    mode ? "32 KB 604e" : "16 KB 604", N_OPS);
    }

    // =========================================================================
    // Test 13: Back-to-Back Pipelined EX->D1->D2 Streaming + Async Mid-Flight Snoops
    // =========================================================================
    {
        h.dut->mode_604e = 1;
        h.dut->msr_dr    = 1;
        h.dut->msr_le    = 0;
        h.mem_delay_cfg  = 1;

        struct InFlightOp {
            bool     is_load;
            uint32_t byte_off;
            uint8_t  sz;
            uint32_t wval;
            uint32_t exp_rval;
        };

        std::vector<InFlightOp> inflight;
        size_t head_idx = 0;
        int issued = 0;
        const int STREAM_OPS = 10000;
        int pending_commits = 0;
        bool snoop_active = false;
        bool snoop_is_wr  = false;
        uint32_t snoop_line_off = 0;

        int guard = 0;
        while (head_idx < size_t(STREAM_OPS) || pending_commits > 0 || snoop_active) {
            CHECK(++guard < 500000, "Test 13 streaming deadlock at issued=%d retired=%zu!", issued, head_idx);

            // Commit any store retired on prior cycle
            h.dut->wb_store_commit = (pending_commits > 0) ? 1 : 0;
            if (pending_commits > 0) pending_commits--;

            // Launch asynchronous DMA snoop mid-pipeline when idle on snoop port
            if (!snoop_active && issued < STREAM_OPS && (rng() % 37 == 0)) {
                snoop_active   = true;
                snoop_is_wr    = (rng() & 1u) != 0;
                snoop_line_off = (rng() % TORTURE_BYTES) & ~31u;
                h.dut->snoop_req  = 1;
                h.dut->snoop_we   = snoop_is_wr ? 1 : 0;
                h.dut->snoop_addr = (TORTURE_PA_BASE + snoop_line_off) >> 5;
            }

            // Issue new request back-to-back on EVERY clock cycle without waiting for D2 (up to 3 in flight: D2 + D1B + D1A)!
            bool drive_req = false;
            InFlightOp next_op{};
            uint32_t next_ea = 0;
            if (issued < STREAM_OPS && (inflight.size() - head_idx) < 3) {
                uint32_t r    = rng();
                uint32_t page = (r >> 4) & 0xFu;
                uint8_t  sz   = (1u << ((r >> 10) & 1u)) * (((r >> 11) & 1u) ? 2u : 1u); // 1, 2, or 4
                uint32_t sub  = ((r >> 12) & 0xFFCu) | ((sz == 1) ? (r & 3u) : (sz == 2) ? (r & 2u) : 0u);
                // Avoid overlapping an active in-flight write snoop line so golden order is unambiguous
                if (snoop_active && (((page << 12) + sub) & ~31u) == snoop_line_off)
                    page = (page + 1) & 0xFu;
                bool syn = ((r & 1u) != 0);
                next_ea = (syn ? (0x60000000u + ((page ^ 1u) << 12)) : (0x50000000u + (page << 12))) + sub;
                next_op.is_load  = ((r >> 24) & 1u) != 0;
                next_op.byte_off = (page << 12) + sub;
                next_op.sz       = sz;
                next_op.wval     = rng();
                next_op.exp_rval = 0;
                for (uint8_t b = 0; b < sz; b++)
                    next_op.exp_rval = (next_op.exp_rval << 8) | gold[next_op.byte_off + b];

                drive_req         = true;
                h.dut->ex_valid   = 1;
                h.dut->ex_ea      = next_ea;
                h.dut->ex_rd      = next_op.is_load ? 1 : 0;
                h.dut->ex_we      = next_op.is_load ? 0 : 1;
                h.dut->ex_cop     = COP_WORD;
                h.dut->ex_size    = sz;
                h.dut->ex_sext    = 0;
                h.dut->ex_brev    = 0;
                h.dut->ex_ljust   = 0;
                h.dut->ex_str_bytes = 0;
                h.dut->ex_is_fp   = 0;
                h.dut->ex_is_fsgl = 0;
                h.dut->ex_is_multi= 0;
                h.dut->ex_is_ext  = 0;
                h.dut->ex_resv    = RESV_NONE;
                h.dut->ex_wdata   = next_op.wval;
            } else {
                h.dut->ex_valid = 0;
            }

            h.dut->eval();
            h.step_downstream_bus();
            h.dut->eval();

            bool accepted  = drive_req && (h.dut->ex_ready != 0);
            bool resp_now  = (h.dut->d2_resp_valid != 0);
            bool snoop_end = snoop_active && (h.dut->snoop_ack != 0);

            if (resp_now) {
                CHECK(head_idx < inflight.size(), "Unexpected D2 response!");
                const auto& op = inflight[head_idx];
                CHECK(!h.dut->d2_exc_valid, "Streaming op faulted!");
                if (op.is_load) {
                    CHECK(h.dut->d2_rdata == op.exp_rval,
                          "Streaming load mismatch at idx=%zu off=0x%x sz=%u got=0x%llx exp=0x%x",
                          head_idx, op.byte_off, op.sz, (unsigned long long)h.dut->d2_rdata, op.exp_rval);
                } else {
                    if (h.dut->d2_store_alloc) pending_commits++;
                }
                head_idx++;
            }

            if (accepted) {
                if (!next_op.is_load) {
                    for (uint8_t b = 0; b < next_op.sz; b++) {
                        gold[next_op.byte_off + b] = (next_op.wval >> (8 * (next_op.sz - 1 - b))) & 0xFFu;
                    }
                }
                inflight.push_back(next_op);
                issued++;
            }

            h.dut->clk = 1;
            h.dut->eval();
            h.dut->clk = 0;
            h.dut->eval();
            h.cycle++;

            if (snoop_end) {
                h.dut->snoop_req  = 0;
                h.dut->snoop_we   = 0;
                h.dut->snoop_addr = 0;
                snoop_active      = false;
                if (snoop_is_wr) {
                    // Only overwrite RAM if no in-flight unretired op targeted this line
                    bool line_busy = false;
                    for (size_t k = head_idx; k < inflight.size(); k++)
                        if ((inflight[k].byte_off & ~31u) == snoop_line_off) line_busy = true;
                    if (!line_busy && pending_commits == 0 && h.dut->sb_drain_empty) {
                        for (uint32_t b = 0; b < 32; b++) {
                            uint8_t nv = uint8_t(rng() & 0xFFu);
                            h.ram[TORTURE_PA_BASE + snoop_line_off + b] = nv;
                            gold[snoop_line_off + b] = nv;
                        }
                    }
                }
            }
        }
        h.dut->wb_store_commit = 0;
        h.dut->ex_valid = 0;
        h.wait_sb_empty();
        for (uint32_t off = 0; off < TORTURE_BYTES; off += 32) {
            h.do_snoop(TORTURE_PA_BASE + off, false);
            for (uint32_t b = 0; b < 32; b++) {
                CHECK(h.ram[TORTURE_PA_BASE + off + b] == gold[off + b],
                      "Post-streaming arena mismatch off=0x%x ram=0x%02x gold=0x%02x",
                      off + b, h.ram[TORTURE_PA_BASE + off + b], gold[off + b]);
            }
        }
        std::printf("[ppc_mem] Test 13 (10000 back-to-back pipelined streaming ops + async mid-flight snoops) PASSED!\n");
    }

    // =========================================================================
    // Test 14: Directed Corner-Case Regressions
    //   14a: S_IDLE snoop-vs-unpinned-SB deadlock & WT/CI ordering before snoop/PTW
    //   14b: CI / uncached load with d2_data_stale_q == 1 never issues 32B line fill
    //   14c: Uncached/CI S_UNC_REQ word selection & exact per-lane mem_be (BE & LE)
    //   14d: 32KB 604e uncommitted SB synonym eviction, victim pinning & coal_prev
    // =========================================================================
    {
        h.clear_inputs();
        h.reset_dut();
        h.mem_delay_cfg = 2;

        // --- 14a-1 & 14a-2: S_IDLE deadlock when cacheable SB entry has way_valid=0 during snoop_req=1 ---
        const uint32_t PA_DL1 = 0x00120000u;
        const uint32_t PA_DL2 = 0x00120040u;
        h.ram_wr32(PA_DL1 + 0, 0x11110001u);
        h.ram_wr32(PA_DL1 + 4, 0x11110002u);
        h.ram_wr32(PA_DL2 + 0, 0x22220001u);
        h.ram_wr32(PA_DL2 + 4, 0x22220002u);

        // Scenario A: uncommitted store unpinned by snoop #1, then commits while snoop #2 holds snoop_req=1
        CHECK(h.load32(PA_DL1).rdata == 0x11110001u, "14a-1 warm load failed");
        h.store32(PA_DL1, 0xDEAD14A1u, 4, /*auto_commit=*/false);
        h.do_snoop(PA_DL1, true); // clears sb[0].way_valid = 0 while uncommitted!
        h.dut->snoop_req       = 1;
        h.dut->snoop_we        = 1;
        h.dut->snoop_addr      = (PA_DL1 >> 5) & 0x07FFFFFFu;
        h.dut->wb_store_commit = 1;
        h.tick();
        h.dut->wb_store_commit = 0;
        {
            int guard = 0;
            while (true) {
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();
                bool acked = h.dut->snoop_ack != 0;
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
                if (acked) break;
                CHECK(++guard < 500, "14a-1 S_IDLE deadlocked on unpinned committed SB entry + snoop_req!");
            }
            h.dut->snoop_req  = 0;
            h.dut->snoop_we   = 0;
            h.dut->snoop_addr = 0;
        }
        CHECK(h.ram_rd32(PA_DL1) == 0xDEAD14A1u && h.ram_rd32(PA_DL1 + 4) == 0x11110002u,
              "14a-1 committed bytes missing before snoop_ack: got 0x%08x", h.ram_rd32(PA_DL1));

        // Scenario B: wb_store_commit=1 and snoop_req=1 & snoop_we=1 arrive on exact same cycle on resident line
        CHECK(h.load32(PA_DL2).rdata == 0x22220001u, "14a-2 warm load failed");
        h.store32(PA_DL2, 0xBEEF14A2u, 4, /*auto_commit=*/false);
        h.dut->wb_store_commit = 1;
        h.dut->snoop_req       = 1;
        h.dut->snoop_we        = 1;
        h.dut->snoop_addr      = (PA_DL2 >> 5) & 0x07FFFFFFu;
        {
            int guard = 0;
            while (true) {
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();
                bool acked = h.dut->snoop_ack != 0;
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
                h.dut->wb_store_commit = 0;
                if (acked) break;
                CHECK(++guard < 500, "14a-2 S_IDLE deadlocked on simultaneous commit + snoop_we!");
            }
            h.dut->snoop_req  = 0;
            h.dut->snoop_we   = 0;
            h.dut->snoop_addr = 0;
        }
        CHECK(h.ram_rd32(PA_DL2) == 0xBEEF14A2u && h.ram_rd32(PA_DL2 + 4) == 0x22220002u,
              "14a-2 committed bytes missing before snoop_ack: got 0x%08x", h.ram_rd32(PA_DL2));

        // --- 14a-3 & 14a-4: Committed CI and WT store ordering before DMA snoop & before PTW walk ---
        // DBAT0 (bat[8..9]):  0x30000000 -> PA 0x00200000 (256 KB, WIMG=0100 CI, PP=10 RW)
        // DBAT1 (bat[10..11]):0x30040000 -> PA 0x00240000 (256 KB, WIMG=1000 WT, PP=10 RW)
        // DBAT2 (bat[12..13]):0x40000000 -> PA 0x00380000 (256 KB, WIMG=0100 CI alias to HTAB!)
        // DBAT3 (bat[14..15]):0x20000000 -> PA 0x00280000 (256 KB, WIMG=0010 WB cacheable, PP=10 RW)
        h.dut->bat[8]  = 0x30000007u; h.dut->bat[9]  = 0x00200022u; // WIMG=0100 (CI)
        h.dut->bat[10] = 0x30040007u; h.dut->bat[11] = 0x00240042u; // WIMG=1000 (WT)
        h.dut->bat[12] = 0x40000007u; h.dut->bat[13] = 0x00380022u; // WIMG=0100 (CI HTAB)
        h.dut->bat[14] = 0x20000007u; h.dut->bat[15] = 0x00280012u; // WIMG=0010 (WB)
        h.dut->sdr1    = HTAB_BASE;
        h.dut->sr[1]   = (1u << 29) | 0x001111u;
        h.dut->msr_dr  = 1;
        h.mem_delay_cfg = 3;

        // Committed CI store followed immediately by snoop_req: must reach RAM BEFORE snoop_ack!
        h.ram_wr32(0x00200000u, 0x00000000u);
        h.store32(0x30000000u, 0xC1C114A3u, 4, /*auto_commit=*/true);
        h.do_snoop(0x00200000u, false);
        CHECK(h.ram_rd32(0x00200000u) == 0xC1C114A3u,
              "14a-3 snoop bypassed committed CI store! got=0x%08x", h.ram_rd32(0x00200000u));

        // Committed WT store (with commit on exact cycle snoop_req asserts) must reach RAM BEFORE snoop_ack!
        h.ram_wr32(0x00240000u, 0x00000000u);
        h.store32(0x30040000u, 0x777714A3u, 4, /*auto_commit=*/false);
        h.dut->wb_store_commit = 1;
        h.dut->snoop_req       = 1;
        h.dut->snoop_we        = 0;
        h.dut->snoop_addr      = (0x00240000u >> 5) & 0x07FFFFFFu;
        {
            int guard = 0;
            while (true) {
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();
                bool acked = h.dut->snoop_ack != 0;
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
                h.dut->wb_store_commit = 0;
                if (acked) break;
                CHECK(++guard < 500, "14a-3 WT snoop timed out");
            }
            h.dut->snoop_req  = 0;
            h.dut->snoop_addr = 0;
        }
        CHECK(h.ram_rd32(0x00240000u) == 0x777714A3u,
              "14a-3 snoop bypassed committed WT store! got=0x%08x", h.ram_rd32(0x00240000u));

        // 14a-4: Committed CI store to PTE in RAM must drain BEFORE younger DTLB walk reads PTE (including S_MMU_WAIT commit!)
        const uint32_t EA_PTW_ORD = 0x100D5000u;
        uint32_t pte_pa = h.install_pte(h.dut->sdr1, 0x1111u, EA_PTW_ORD, 0x00150u, 0x2, 0x2, false, 2, false, false);
        uint32_t valid_pte_w0 = h.ram_rd32(pte_pa + 0);
        h.ram_wr32(pte_pa + 0, 0x00000000u); // Initially invalid in RAM!
        h.ram_wr32(0x00150000u, 0x99887766u);
        h.do_tlbie(EA_PTW_ORD);

        // Push uncommitted CI store writing valid PTE w0 via CI DBAT2 alias, then launch load to EA_PTW_ORD
        // and commit the CI store on the cycle EA_PTW_ORD enters D2 / S_MMU_WAIT!
        uint32_t ci_pte_ea = 0x40000000u + (pte_pa - HTAB_BASE);
        h.store32(ci_pte_ea, valid_pte_w0, 4, /*auto_commit=*/false);

        h.dut->ex_valid = 1;
        h.dut->ex_rd    = 1;
        h.dut->ex_we    = 0;
        h.dut->ex_cop   = COP_WORD;
        h.dut->ex_size  = 4;
        h.dut->ex_ea    = EA_PTW_ORD;
        while (true) {
            h.dut->eval();
            if (h.dut->ex_ready) break;
            h.tick();
        }
        h.tick(); // EX -> D1 (DTLB misses, PTW starts!)
        h.dut->ex_valid = 0;
        // Commit the older CI PTE store while younger load is entering D2 / S_MMU_WAIT!
        h.dut->wb_store_commit = 1;
        h.tick();
        h.dut->wb_store_commit = 0;
        {
            int guard = 0;
            bool got = false;
            MemResp r;
            while (!got) {
                h.dut->eval();
                if (h.dut->d2_resp_valid) {
                    r.exc_valid = h.dut->d2_exc_valid != 0;
                    r.rdata     = h.dut->d2_rdata;
                    got         = true;
                }
                h.tick();
                CHECK(++guard < 1000, "14a-4 PTW ordering test timed out");
            }
            CHECK(!r.exc_valid && r.rdata == 0x99887766u,
                  "14a-4 PTW bypassed committed CI PTE store! exc=%d rdata=0x%llx",
                  int(r.exc_valid), (unsigned long long)r.rdata);
        }
        h.wait_sb_empty();

        // --- 14b: CI / uncached load with d2_data_stale_q == 1 must NEVER issue a 32B line fill ---
        h.mem_delay_cfg = 1;
        const uint32_t EA_WB_SAME = 0x20000080u; // PA 0x00280080, set 0x04, dw 0
        const uint32_t EA_CI_SAME = 0x30000080u; // PA 0x00200080, set 0x04, dw 0 (CI!)
        h.ram_wr32(0x00280080u, 0xAAAA0001u);
        h.ram_wr32(0x00200080u, 0xA55A14B0u);
        CHECK(h.load32(EA_WB_SAME).rdata == 0xAAAA0001u, "14b warm WB load failed");

        // Allocate uncommitted cacheable store to {set 0x04, dw 0}, stall younger CI load in D2 with wb_older_busy=1,
        // and commit the cacheable store so S_FSM_WR drains to {set 0x04, dw 0} while CI load sits in D2!
        h.store32(EA_WB_SAME, 0x12345678u, 4, /*auto_commit=*/false);
        h.dut->wb_older_busy = 1;
        h.dut->ex_valid      = 1;
        h.dut->ex_rd         = 1;
        h.dut->ex_we         = 0;
        h.dut->ex_cop        = COP_WORD;
        h.dut->ex_size       = 4;
        h.dut->ex_ea         = EA_CI_SAME;
        while (true) { h.dut->eval(); if (h.dut->ex_ready) break; h.tick(); }
        h.tick(); // EX -> D1A
        h.dut->ex_valid = 0;
        h.tick(); // D1A -> D1B
        h.tick(); // D1B -> D2 (stalled by wb_older_busy=1)
        h.dut->wb_store_commit = 1;
        h.tick();
        h.dut->wb_store_commit = 0;
        for (int c = 0; c < 4; c++) h.tick(); // let S_FSM_WR drain EA_WB_SAME!

        h.bus_log.clear();
        h.record_bus         = true;
        h.dut->wb_older_busy = 0;
        {
            int guard = 0;
            uint64_t val = 0;
            while (true) {
                h.dut->eval();
                if (h.dut->d2_resp_valid) {
                    val = h.dut->d2_rdata;
                    h.tick();
                    break;
                }
                h.tick();
                CHECK(++guard < 500, "14b CI load timed out");
            }
            CHECK(val == 0xA55A14B0u, "14b CI load wrong value: 0x%llx", (unsigned long long)val);
            CHECK(h.bus_log.size() == 1 && !h.bus_log[0].line && !h.bus_log[0].we &&
                  h.bus_log[0].byte_pa == 0x00200080u && h.bus_log[0].be == 0xFu,
                  "14b CI load issued illegal bus txn! cnt=%zu line=%d pa=0x%08x be=0x%x",
                  h.bus_log.size(), h.bus_log.empty() ? -1 : int(h.bus_log[0].line),
                  h.bus_log.empty() ? 0u : h.bus_log[0].byte_pa,
                  h.bus_log.empty() ? 0u : unsigned(h.bus_log[0].be));
        }
        // Prove EA_CI_SAME was NOT installed into L1D by mutating backing RAM directly
        h.ram_wr32(0x00200080u, 0xF00DF00Du);
        h.bus_log.clear();
        CHECK(h.load32(EA_CI_SAME).rdata == 0xF00DF00Du, "14b CI address was illegally cached in L1D!");
        CHECK(h.bus_log.size() == 1 && !h.bus_log[0].line, "14b second CI load missed single-word MMIO path!");
        h.record_bus = false;

        // --- 14c: Uncached/CI S_UNC_REQ word selection & exact per-lane mem_be (BE & LE) ---
        const uint32_t EA_MMIO = 0x30001000u;
        const uint32_t PA_MMIO = 0x00201000u;
        for (uint32_t b = 0; b < 32; b++) {
            h.ram[PA_MMIO + b] = uint8_t(0x20u + b);
        }
        h.strict_mmio_be = true;
        h.record_bus     = true;
        h.dut->msr_le    = 0;

        // BE byte loads +0..+7: single beat, exact 1-hot mem_be
        for (uint32_t off = 0; off < 8; off++) {
            h.bus_log.clear();
            MemResp r = h.load32(EA_MMIO + off, 1);
            uint8_t exp_be = uint8_t(8u >> (off & 3u));
            uint32_t exp_pa = PA_MMIO + (off & ~3u);
            CHECK(r.rdata == (0x20u + off), "14c BE lbz off=%u got=0x%llx", off, (unsigned long long)r.rdata);
            CHECK(h.bus_log.size() == 1 && !h.bus_log[0].line && h.bus_log[0].byte_pa == exp_pa &&
                  h.bus_log[0].be == exp_be,
                  "14c BE lbz off=%u bus mismatch cnt=%zu pa=0x%x be=0x%x",
                  off, h.bus_log.size(), h.bus_log[0].byte_pa, h.bus_log[0].be);
        }

        // BE doubleword-crossing unaligned loads starting in word 1 (ea[2]=1): lhz +7, lwz +5/+6/+7, lfd +4!
        h.bus_log.clear();
        {
            MemResp r = h.load32(EA_MMIO + 7, 2); // bytes +7 (0x27) and +8 (0x28)
            CHECK(r.rdata == 0x2728u, "14c BE unaligned CI lhz +7 got=0x%llx exp=0x2728", (unsigned long long)r.rdata);
            CHECK(h.bus_log.size() == 2 &&
                  h.bus_log[0].byte_pa == (PA_MMIO + 4) && h.bus_log[0].be == 0x1u &&
                  h.bus_log[1].byte_pa == (PA_MMIO + 8) && h.bus_log[1].be == 0x8u,
                  "14c BE lhz +7 wrong MMIO beats!");
        }
        h.bus_log.clear();
        {
            MemResp r = h.load32(EA_MMIO + 6, 4); // bytes +6..+9: 0x26272829
            CHECK(r.rdata == 0x26272829u, "14c BE unaligned CI lwz +6 got=0x%llx exp=0x26272829",
                  (unsigned long long)r.rdata);
            CHECK(h.bus_log.size() == 2 &&
                  h.bus_log[0].byte_pa == (PA_MMIO + 4) && h.bus_log[0].be == 0x3u &&
                  h.bus_log[1].byte_pa == (PA_MMIO + 8) && h.bus_log[1].be == 0xCu,
                  "14c BE lwz +6 wrong MMIO beats!");
        }
        h.bus_log.clear();
        {
            MemResp r = h.load32(EA_MMIO + 5, 4); // bytes +5..+8: 0x25262728
            CHECK(r.rdata == 0x25262728u, "14c BE unaligned CI lwz +5 got=0x%llx exp=0x25262728",
                  (unsigned long long)r.rdata);
            CHECK(h.bus_log.size() == 2 &&
                  h.bus_log[0].byte_pa == (PA_MMIO + 4) && h.bus_log[0].be == 0x7u &&
                  h.bus_log[1].byte_pa == (PA_MMIO + 8) && h.bus_log[1].be == 0x8u,
                  "14c BE lwz +5 wrong MMIO beats!");
        }
        h.bus_log.clear();
        {
            MemReq rq;
            rq.ea    = EA_MMIO + 4; // BE word-aligned lfd at +4 crossing doubleword!
            rq.rd    = true;
            rq.size  = 8;
            rq.is_fp = true;
            MemResp r = h.exec_mem(rq);
            CHECK(r.rdata == 0x2425262728292A2BULL,
                  "14c BE CI lfd +4 got=0x%llx", (unsigned long long)r.rdata);
            CHECK(h.bus_log.size() == 2 &&
                  h.bus_log[0].byte_pa == (PA_MMIO + 4) && h.bus_log[0].be == 0xFu &&
                  h.bus_log[1].byte_pa == (PA_MMIO + 8) && h.bus_log[1].be == 0xFu,
                  "14c BE CI lfd +4 issued spurious word-0 read! cnt=%zu", h.bus_log.size());
        }

        // LE (msr_le=1) byte, halfword, and word CI loads: exact munged word & mem_be!
        h.dut->msr_le = 1;
        for (uint32_t off = 0; off < 8; off++) {
            h.bus_log.clear();
            MemResp r = h.load32(EA_MMIO + off, 1);
            uint32_t m_off  = off ^ 7u;
            uint32_t exp_pa = PA_MMIO + (m_off & ~3u);
            uint8_t  exp_be = uint8_t(8u >> (m_off & 3u));
            CHECK(r.rdata == (0x20u + m_off), "14c LE lbz off=%u got=0x%llx", off, (unsigned long long)r.rdata);
            CHECK(h.bus_log.size() == 1 && h.bus_log[0].byte_pa == exp_pa && h.bus_log[0].be == exp_be,
                  "14c LE lbz off=%u bus mismatch!", off);
        }
        for (uint32_t off = 0; off < 8; off += 2) {
            h.bus_log.clear();
            MemResp r = h.load32(EA_MMIO + off, 2);
            uint32_t m_off  = off ^ 6u;
            uint32_t exp_pa = PA_MMIO + (m_off & ~3u);
            uint8_t  exp_be = uint8_t(0xCu >> (m_off & 2u));
            uint32_t exp_v  = (uint32_t(0x20u + m_off) << 8) | uint32_t(0x21u + m_off);
            CHECK(r.rdata == exp_v, "14c LE lhz off=%u got=0x%llx exp=0x%x", off, (unsigned long long)r.rdata, exp_v);
            CHECK(h.bus_log.size() == 1 && h.bus_log[0].byte_pa == exp_pa && h.bus_log[0].be == exp_be,
                  "14c LE lhz off=%u bus mismatch!", off);
        }
        h.dut->msr_le    = 0;
        h.strict_mmio_be = false;
        h.record_bus     = false;

        // --- 14d: 32KB 604e uncommitted SB synonym eviction, coal_prev set_idx guard & victim pinning ---
        h.dut->mode_604e = 1;
        const uint32_t VA_SYN0 = 0x10016000u; // EA[12] = 0 -> set {0, 0x00}
        const uint32_t VA_SYN1 = 0x10017000u; // EA[12] = 1 -> set {1, 0x00}
        const uint32_t PA_SYN  = 0x00160000u;
        h.install_pte(h.dut->sdr1, 0x1111u, VA_SYN0, PA_SYN >> 12, 0x2, 0x2, false, 0, true, true);
        h.install_pte(h.dut->sdr1, 0x1111u, VA_SYN1, PA_SYN >> 12, 0x2, 0x2, false, 1, true, true);
        h.do_tlbie(VA_SYN0);
        h.do_tlbie(VA_SYN1);
        for (uint32_t w = 0; w < 8; w++)
            h.ram_wr32(PA_SYN + 4 * w, 0xA0000000u + w);

        // Warm VA_SYN0 into {0, idx}, push uncommitted store sb[0] via VA_SYN0, then read via VA_SYN1
        // before sb[0] commits (forcing S_SYN_RES to invalidate {0, idx} and install {1, idx})!
        CHECK(h.load32(VA_SYN0 + 0).rdata == 0xA0000000u, "14d-1 warm VA_SYN0 failed");
        h.store32(VA_SYN0 + 0, 0x55667788u, 4, /*auto_commit=*/false);
        CHECK(h.load32(VA_SYN1 + 0).rdata == 0x55667788u, "14d-1 synonym SB forward failed");
        CHECK(h.load32(VA_SYN1 + 4).rdata == 0xA0000001u, "14d-1 synonym word 1 failed");
        // Now commit sb[0] & drain, then mutate word 2 via VA_SYN1 so {1, idx} holds latest dirty line!
        h.dut->wb_store_commit = 1;
        h.tick();
        h.dut->wb_store_commit = 0;
        h.wait_sb_empty();
        h.store32(VA_SYN1 + 8, 0x99AABBCCu, 4, /*auto_commit=*/true);
        h.wait_sb_empty();

        // Reading via VA_SYN0 MUST NOT hit a resurrected stale {0, idx} line!
        for (uint32_t w = 0; w < 8; w++) {
            uint32_t exp_w = (w == 0) ? 0x55667788u : (w == 2) ? 0x99AABBCCu : (0xA0000000u + w);
            CHECK(h.load32(VA_SYN0 + 4 * w).rdata == exp_w,
                  "14d-1 stale synonym resurrected on VA_SYN0 word %u: got=0x%llx exp=0x%08x",
                  w, (unsigned long long)h.load32(VA_SYN0 + 4 * w).rdata, exp_w);
        }
        for (uint32_t w = 0; w < 8; w++) {
            uint32_t exp_w = (w == 0) ? 0x55667788u : (w == 2) ? 0x99AABBCCu : (0xA0000000u + w);
            CHECK(h.load32(VA_SYN1 + 4 * w).rdata == exp_w,
                  "14d-1 VA_SYN1 word %u mismatch!", w);
        }

        // 14d-2: Opposite-set same-pa_dw stores must NOT coalesce under a stale set_idx
        h.store32(VA_SYN0 + 0, 0x11u, 1, /*auto_commit=*/false); // in {0, idx}
        CHECK(h.load32(VA_SYN1 + 4).rdata == 0xA0000001u, "14d-2 move to VA_SYN1 failed");
        h.store32(VA_SYN1 + 1, 0x22u, 1, /*auto_commit=*/false); // in {1, idx}, same pa_dw!
        h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
        h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
        h.wait_sb_empty();
        CHECK(h.load32(VA_SYN0 + 0).rdata == 0x11227788u && h.load32(VA_SYN1 + 0).rdata == 0x11227788u,
              "14d-2 opposite-set same-dw coalescing corrupted line: got=0x%llx",
              (unsigned long long)h.load32(VA_SYN0 + 0).rdata);

        // 14d-3: 5-way same-set eviction under 3 & 4 uncommitted SB entries + dcbt S_PF_RES prefetch
        h.dut->msr_dr = 0; // Real mode: 5 lines 32 KB apart all map to set 0x20 in 32 KB mode!
        const uint32_t SET_OFF = 0x00000400u;
        uint32_t p5[5];
        for (int k = 0; k < 5; k++) {
            p5[k] = 0x00170000u + uint32_t(k) * 0x8000u + SET_OFF;
            for (uint32_t w = 0; w < 8; w++)
                h.ram_wr32(p5[k] + 4 * w, (0xD0000000u | (uint32_t(k) << 16) | w));
        }
        for (int k = 0; k < 4; k++)
            CHECK(h.load32(p5[k]).rdata == (0xD0000000u | (uint32_t(k) << 16)), "14d-3 warm %d failed", k);

        // Pin 2 ways with uncommitted stores, trigger dcbt prefetch to p5[4], let prefetch finish, then commit!
        for (int k = 0; k < 2; k++)
            h.store32(p5[k] + 4, 0xE1000000u + uint32_t(k), 4, /*auto_commit=*/false);
        {
            MemReq pf;
            pf.ea  = p5[4];
            pf.cop = COP_DCBT;
            h.exec_mem(pf, false);
            for (int c = 0; c < 20; c++) h.tick(); // allow S_PF_LOOK -> S_PF_RES -> S_FILL_WR while sb[0..1] uncommitted!
        }
        for (int k = 0; k < 2; k++) {
            h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
        }
        h.wait_sb_empty();
        for (int k = 0; k < 5; k++) {
            uint32_t exp0 = 0xD0000000u | (uint32_t(k) << 16) | 0u;
            uint32_t exp1 = (k < 2) ? (0xE1000000u + uint32_t(k)) : (0xD0000000u | (uint32_t(k) << 16) | 1u);
            CHECK(h.load32(p5[k] + 0).rdata == exp0 && h.load32(p5[k] + 4).rdata == exp1,
                  "14d-3 dcbt prefetch victim corrupted pinned SB way %d!", k);
        }

        // Now fill the 2-entry SB with 2 uncommitted stores by pipelining load(p5[4]) into EX->D1 on the exact cycle
        // the 2nd store retires from D2 into sb[1] (so req_way_pinned pins both SB ways when p5[4] misses in D2!),
        // then commit both stores and verify all 5 lines are 100% intact!
        for (int k = 0; k < 4; k++)
            CHECK(h.load32(p5[k]).rdata == (0xD0000000u | (uint32_t(k) << 16)), "14d-3 rewarm %d failed", k);
        h.store32(p5[0] + 8, 0xF2000000u, 4, /*auto_commit=*/false);

        // Launch 2nd store (p5[1]) into EX -> D1 (sb_count == 1 -> ex_ready == 1)
        h.dut->ex_valid = 1; h.dut->ex_we = 1; h.dut->ex_rd = 0; h.dut->ex_cop = COP_WORD;
        h.dut->ex_size  = 4; h.dut->ex_ea = p5[1] + 8; h.dut->ex_wdata = 0xF2000001u;
        while (true) { h.dut->eval(); if (h.dut->ex_ready) break; h.tick(); }
        h.tick(); // p5[1] enters D1

        // Immediately pipeline load(p5[4]) at EX while p5[1] steps D1 -> D2 -> sb[1]
        h.dut->ex_valid = 1; h.dut->ex_we = 0; h.dut->ex_rd = 1; h.dut->ex_cop = COP_WORD;
        h.dut->ex_size  = 4; h.dut->ex_ea = p5[4];
        while (true) { h.dut->eval(); if (h.dut->ex_ready) break; h.tick(); }
        h.tick(); // p5[4] enters D1 while p5[1] retires into sb[1] (both SB slots full & ways pinned!)
        h.dut->ex_valid = 0;
        {
            int guard = 0;
            uint64_t r4 = 0;
            while (true) {
                h.dut->eval();
                if (h.dut->d2_resp_valid && !h.dut->d2_store_alloc) {
                    r4 = h.dut->d2_rdata;
                    h.tick();
                    break;
                }
                h.tick();
                CHECK(++guard < 500, "14d-3 5th line load timed out");
            }
            CHECK(r4 == (0xD0000000u | (4u << 16)), "14d-3 5th line load wrong rdata: 0x%llx",
                  (unsigned long long)r4);
        }
        for (int k = 0; k < 2; k++) {
            h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
        }
        h.wait_sb_empty();
        for (int k = 0; k < 5; k++) {
            uint32_t exp2 = (k < 2) ? (0xF2000000u + uint32_t(k)) : (0xD0000000u | (uint32_t(k) << 16) | 2u);
            CHECK(h.load32(p5[k] + 8).rdata == exp2,
                  "14d-3 2-pinned eviction corrupted line %d: got=0x%llx exp=0x%08x",
                  k, (unsigned long long)h.load32(p5[k] + 8).rdata, exp2);
        }

        // 14d-4: Unaligned BE line-crossing store where snoop_we invalidates Pass-0 line while Pass-2 is in flight!
        const uint32_t PA_P0 = 0x001A0000u;
        h.do_snoop(PA_P0 + 0, true);
        h.do_snoop(PA_P0 + 32, true);
        h.ram_wr32(PA_P0 + 28, 0xAAAA0000u);
        h.ram_wr32(PA_P0 + 32, 0x0000BBBBu);
        CHECK(h.load32(PA_P0 + 28).rdata == 0xAAAA0000u, "14d-4 warm Pass-0 line failed"); // PA_P0+0 warm, PA_P0+32 cold!

        h.dut->ex_valid = 1; h.dut->ex_we = 1; h.dut->ex_rd = 0; h.dut->ex_cop = COP_WORD;
        h.dut->ex_size  = 4; h.dut->ex_ea = PA_P0 + 30; h.dut->ex_wdata = 0xCAFE14D4u;
        while (true) { h.dut->eval(); if (h.dut->ex_ready) break; h.tick(); }
        h.tick(); // EX -> D1A (Pass 0)
        h.dut->ex_valid = 0;
        h.tick(); // D1A -> D1B (Pass 0)
        h.tick(); // D1B -> D2 (Pass 0 hits, steps to Pass 2!)
        h.tick(); // S_D1_RELAUNCH (Pass 2)

        // Assert snoop_we on Pass-0 line (PA_P0+0) while Pass-2 (PA_P0+32) is missing/refilling!
        h.dut->snoop_req  = 1;
        h.dut->snoop_we   = 1;
        h.dut->snoop_addr = (PA_P0 >> 5) & 0x07FFFFFFu;
        {
            int guard = 0;
            bool st_done = false, sn_done = false;
            while (!(st_done && sn_done)) {
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();
                if (!st_done && h.dut->d2_resp_valid) st_done = true;
                if (!sn_done && h.dut->snoop_ack)     sn_done = true;
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
                if (sn_done) {
                    h.dut->snoop_req  = 0;
                    h.dut->snoop_we   = 0;
                    h.dut->snoop_addr = 0;
                }
                CHECK(++guard < 1000, "14d-4 mid-pass2 snoop timed out");
            }
        }
        h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
        h.wait_sb_empty();
        CHECK(h.load32(PA_P0 + 28).rdata == 0xAAAACAFEu && h.load32(PA_P0 + 32).rdata == 0x14D4BBBBu,
              "14d-4 mid-pass2 snoop unpinning failed: w28=0x%llx w32=0x%llx",
              (unsigned long long)h.load32(PA_P0 + 28).rdata, (unsigned long long)h.load32(PA_P0 + 32).rdata);

        // --- 14e: 3-Stage (D1A -> D1B -> D2) 3-Op Simultaneous In-Flight Lockstep Stress ---
        // Exercises M0 (D2), M1 (D1B), M2 (D1A) all valid simultaneously under:
        //   (1) wb_ready=0 multi-cycle stalls in S_IDLE (0-bubble D1B->D2 + stale D1A relaunch)
        //   (2) L1D miss on M0 (stale D1B + stale D1A saved queue ordering)
        //   (3) Unaligned BE 4-KB page-crossing store M0 missing DTLB on BOTH Pass 0 and Pass 2
        //       while saved_op_q[0..1] holds M1 and M2!
        {
            const uint32_t VA_E0 = 0x100E0000u;
            const uint32_t VA_E1 = 0x100E1000u;
            const uint32_t PA_E0 = 0x001B0000u;
            const uint32_t PA_E1 = 0x001B1000u;
            h.dut->msr_dr = 1;
            h.dut->msr_le = 0;
            h.install_pte(h.dut->sdr1, 0x1111u, VA_E0, PA_E0 >> 12, 0x2, 0x2, false, 4, true, true);
            h.install_pte(h.dut->sdr1, 0x1111u, VA_E1, PA_E1 >> 12, 0x2, 0x2, true,  5, true, true);
            h.ram_wr32(PA_E0 + 0x000, 0x14E00001u);
            h.ram_wr32(PA_E0 + 0x004, 0x14E00002u);
            h.ram_wr32(PA_E0 + 0x020, 0x14E00003u);
            h.ram_wr32(PA_E0 + 0xFFCu, 0x11223344u);
            h.ram_wr32(PA_E1 + 0x000, 0x55667788u);
            h.ram_wr32(PA_E1 + 0x040, 0x14E10040u);

            auto run_three_pipelined = [&](const MemReq& m0, const MemReq& m1, const MemReq& m2,
                                           int wb_stall_cycles, MemResp out[3]) {
                const MemReq reqs[3] = {m0, m1, m2};
                int iss = 0, ret = 0, stall_left = wb_stall_cycles, commits_due = 0;
                int guard = 0;
                while (ret < 3 || commits_due > 0) {
                    CHECK(++guard < 2000, "14e 3-op pipeline timed out at iss=%d ret=%d", iss, ret);
                    h.dut->wb_store_commit = (commits_due > 0) ? 1 : 0;
                    if (commits_due > 0) commits_due--;

                    if (iss < 3) {
                        const auto& rq = reqs[iss];
                        h.dut->ex_valid     = 1;
                        h.dut->ex_ea        = rq.ea;
                        h.dut->ex_insn      = rq.insn;
                        h.dut->ex_we        = rq.we ? 1 : 0;
                        h.dut->ex_rd        = rq.rd ? 1 : 0;
                        h.dut->ex_cop       = rq.cop;
                        h.dut->ex_size      = rq.size;
                        h.dut->ex_sext      = rq.sext ? 1 : 0;
                        h.dut->ex_brev      = rq.brev ? 1 : 0;
                        h.dut->ex_ljust     = rq.ljust ? 1 : 0;
                        h.dut->ex_str_bytes = rq.str_bytes;
                        h.dut->ex_is_fp     = rq.is_fp ? 1 : 0;
                        h.dut->ex_is_fsgl   = rq.is_fsgl ? 1 : 0;
                        h.dut->ex_wconv_pre = rq.wconv_pre ? 1 : 0;
                        h.dut->ex_is_multi  = rq.is_multi ? 1 : 0;
                        h.dut->ex_is_ext    = rq.is_ext ? 1 : 0;
                        h.dut->ex_resv      = rq.resv;
                        h.dut->ex_wdata     = rq.wdata;
                    } else {
                        h.dut->ex_valid = 0;
                    }

                    // Hold wb_ready=0 when all 3 ops are in flight and M0 first asserts d2_resp_valid
                    h.dut->wb_ready = 1;
                    h.dut->eval();
                    if (h.dut->d2_resp_valid && ret == 0 && stall_left > 0) {
                        h.dut->wb_ready = 0;
                        stall_left--;
                    }
                    h.dut->eval();
                    h.step_downstream_bus();
                    h.dut->eval();

                    bool acc = (iss < 3) && (h.dut->ex_ready != 0);
                    bool fin = (h.dut->d2_resp_valid != 0) && (h.dut->wb_ready != 0);
                    if (fin) {
                        CHECK(ret < 3, "14e extra retirement!");
                        out[ret].rdata       = h.dut->d2_rdata;
                        out[ret].store_alloc = h.dut->d2_store_alloc != 0;
                        out[ret].exc_valid   = h.dut->d2_exc_valid != 0;
                        if (out[ret].store_alloc) commits_due++;
                        ret++;
                    }
                    if (acc) iss++;

                    h.dut->clk = 1; h.dut->eval();
                    h.dut->clk = 0; h.dut->eval();
                    h.cycle++;
                }
                h.dut->wb_ready        = 1;
                h.dut->ex_valid        = 0;
                h.dut->wb_store_commit = 0;
                h.wait_sb_empty();
            };

            // Warm TLB & L1D for 14e-1 (wb_ready=0 stall with 3 ops in D2, D1B, D1A + Store->Load SB forward!)
            CHECK(h.load32(VA_E0 + 0x000).rdata == 0x14E00001u, "14e warm 0 failed");
            CHECK(h.load32(VA_E0 + 0x020).rdata == 0x14E00003u, "14e warm 1 failed");
            {
                MemReq m0, m1, m2;
                m0.ea = VA_E0 + 0x000; m0.we = true; m0.size = 4; m0.wdata = 0xCAFE14E1u;
                m1.ea = VA_E0 + 0x000; m1.rd = true; m1.size = 4; // 1 cycle behind store M0!
                m2.ea = VA_E0 + 0x020; m2.rd = true; m2.size = 4; // 2 cycles behind store M0!
                MemResp out[3];
                run_three_pipelined(m0, m1, m2, /*wb_stall_cycles=*/2, out);
                CHECK(!out[0].exc_valid && !out[1].exc_valid && !out[2].exc_valid, "14e-1 faulted");
                CHECK(out[1].rdata == 0xCAFE14E1u && out[2].rdata == 0x14E00003u,
                      "14e-1 3-op wb_ready stall mismatch: r1=0x%llx r2=0x%llx",
                      (unsigned long long)out[1].rdata, (unsigned long long)out[2].rdata);
            }

            // 14e-2: 3 ops in D2, D1B, D1A where M0 misses L1D (VA_E1 + 0x040 cold in L1D, warm in DTLB)
            CHECK(h.load32(VA_E1 + 0x000).rdata == 0x55667788u, "14e-2 warm DTLB VA_E1 failed");
            h.do_snoop(PA_E1 + 0x040, true);
            {
                MemReq m0, m1, m2;
                m0.ea = VA_E1 + 0x040; m0.rd = true; m0.size = 4; // L1D miss!
                m1.ea = VA_E0 + 0x000; m1.we = true; m1.size = 4; m1.wdata = 0xBEEF14E2u;
                m2.ea = VA_E0 + 0x000; m2.rd = true; m2.size = 4;
                MemResp out[3];
                run_three_pipelined(m0, m1, m2, /*wb_stall_cycles=*/0, out);
                CHECK(!out[0].exc_valid && !out[1].exc_valid && !out[2].exc_valid, "14e-2 faulted");
                CHECK(out[0].rdata == 0x14E10040u && out[2].rdata == 0xBEEF14E2u,
                      "14e-2 L1D miss 3-op FIFO mismatch: r0=0x%llx r2=0x%llx",
                      (unsigned long long)out[0].rdata, (unsigned long long)out[2].rdata);
            }

            // 14e-3: Flush BOTH DTLB entries (VA_E0 & VA_E1) and stream:
            //   M0 = unaligned BE 4-KB page-crossing store at VA_E0 + 0xFFE (misses DTLB on Pass 0 AND Pass 2!)
            //   M1 = unaligned BE 4-KB page-crossing load  at VA_E0 + 0xFFE (reads M0's bytes!)
            //   M2 = load at VA_E1 + 0x000 (reads low half of M0 + remaining word!)
            h.do_tlbie(VA_E0);
            h.do_tlbie(VA_E1);
            {
                MemReq m0, m1, m2;
                m0.ea = VA_E0 + 0xFFEu; m0.we = true; m0.size = 4; m0.wdata = 0xA1B2C3D4u;
                m1.ea = VA_E0 + 0xFFEu; m1.rd = true; m1.size = 4;
                m2.ea = VA_E1 + 0x000u; m2.rd = true; m2.size = 4;
                MemResp out[3];
                run_three_pipelined(m0, m1, m2, /*wb_stall_cycles=*/1, out);
                CHECK(!out[0].exc_valid && !out[1].exc_valid && !out[2].exc_valid, "14e-3 faulted");
                CHECK(out[1].rdata == 0xA1B2C3D4u && out[2].rdata == 0xC3D47788u,
                      "14e-3 dual-DTLB-miss + page-crossing Pass-2 saved_q[0..1] mismatch: r1=0x%llx r2=0x%llx",
                      (unsigned long long)out[1].rdata, (unsigned long long)out[2].rdata);
            }
        }

        std::printf("[ppc_mem] Test 14 (Directed regressions: S_IDLE snoop/SB deadlock & WT/CI/PTW ordering, CI stale-flag guard, BE/LE MMIO mem_be, 604e SB synonym/victim/pass-0 unpinning, 3-op D1A->D1B->D2 lockstep) PASSED!\n");
    }

    // =========================================================================
    // Test 15: 4-Entry Coalescing Store Buffer & 0-Stall S_IDLE Dual-Port Drain
    //   15a: 4-slot age-ordered CAM wrap & 32-into-4 doubleword write coalescing
    //   15b: 256+ back-to-back cache-hit stores at 1.000 IPC (0 ex_ready drops)
    //   15c: Concurrent load-hit + S_IDLE SB drain on same/adjacent sets (RDW-hostile)
    //   15d: Speculative wb_flush rollback with mixed committed/uncommitted 4-slot splits
    //   15e: DMA read/write snoop coherency during active background SB drain
    // =========================================================================
    {
        h.clear_inputs();
        h.reset_dut();
        h.dut->mode_604e = 0;
        h.dut->msr_dr    = 0;
        h.dut->msr_le    = 0;
        h.dut->hid0_dce  = 1;
        h.mem_delay_cfg  = 1;

        // --- 15a-1: 4-slot age-ordered partial-byte CAM across all 4 circular sb_head alignments ---
        const uint32_t PA_15A = 0x00180000u;
        for (int wrap = 0; wrap < 4; wrap++) {
            h.do_snoop(PA_15A, true);
            h.ram_wr32(PA_15A + 0, 0x01020304u);
            h.ram_wr32(PA_15A + 4, 0x05060708u);
            CHECK(h.load32(PA_15A + 0).rdata == 0x01020304u, "15a-1 warm load failed");

            // Advance sb_head by 1 slot on each outer iteration via a single committed store + drain
            if (wrap > 0) {
                h.store32(PA_15A + 8, 0xABCD0000u + uint32_t(wrap), 4, /*auto_commit=*/true);
                h.wait_sb_empty();
            }

            // Push 4 uncommitted stores (auto_commit=false) to overlapping bytes of doubleword PA_15A:
            //   age 0 (oldest): 8B stfd @ +0 = 0x10111213_14151617
            //   age 1:          4B stw  @ +2 = 0x22232425          -> 0x10112223_24251617
            //   age 2:          2B sth  @ +4 = 0x3435              -> 0x10112223_34351617
            //   age 3 (newest): 1B stb  @ +4 = 0x44                -> 0x10112223_44351617
            MemReq st64;
            st64.ea = PA_15A; st64.we = true; st64.size = 8; st64.is_fp = true;
            st64.wdata = 0x1011121314151617ULL;
            CHECK(!h.exec_mem(st64, /*auto_commit=*/false).exc_valid, "15a-1 st64 failed");
            h.store32(PA_15A + 2, 0x22232425u, 4, /*auto_commit=*/false);
            h.store32(PA_15A + 4, 0x3435u,     2, /*auto_commit=*/false);
            h.store32(PA_15A + 4, 0x44u,       1, /*auto_commit=*/false);

            MemReq ld64;
            ld64.ea = PA_15A; ld64.rd = true; ld64.size = 8; ld64.is_fp = true;
            auto r64 = h.exec_mem(ld64);
            CHECK(!r64.exc_valid && r64.rdata == 0x1011222344351617ULL,
                  "15a-1 4-slot CAM mismatch at wrap=%d: got=0x%016llx",
                  wrap, (unsigned long long)r64.rdata);
            CHECK(h.load32(PA_15A + 0, 4).rdata == 0x10112223u &&
                  h.load32(PA_15A + 4, 4).rdata == 0x44351617u &&
                  h.load32(PA_15A + 3, 2).rdata == 0x2344u,
                  "15a-1 sub-word 4-slot CAM mismatch at wrap=%d", wrap);

            // Commit all 4 and verify drained M10K contents match
            for (int c = 0; c < 4; c++) {
                h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
            }
            h.wait_sb_empty();
            CHECK(h.exec_mem(ld64).rdata == 0x1011222344351617ULL,
                  "15a-1 post-drain mismatch at wrap=%d", wrap);
        }

        // --- 15a-2: 8-into-1 & 4-into-1 Doubleword Write Coalescing Under Continuous Same-Set Traffic ---
        const uint32_t PA_COAL = 0x00180200u; // set 0x10
        h.do_snoop(PA_COAL, true);
        for (int w = 0; w < 8; w++) h.ram_wr32(PA_COAL + 4 * w, 0u);
        CHECK(h.load32(PA_COAL).rdata == 0u, "15a-2 warm line failed");

        // Phase A: Stream 20 consecutive 1-byte stb stores (+0..+19: two full 8-into-1 doublewords DW0..DW1 + DW2/pipe)
        // at 1.000 IPC on PA_COAL! Because ex_valid=1 targets PA_COAL's set on EVERY cycle, sb_bg_drain is 0 on all
        // 20 cycles — without 8-into-1 byte-to-doubleword coalescing, a 4-entry SB would stall at byte #7!
        {
            int iss = 0, ret = 0, pend_comm = 0, guard = 0;
            while (ret < 20 || pend_comm > 0) {
                CHECK(++guard < 200, "15a-2 continuous 20x stb coalescing timed out");
                h.dut->wb_store_commit = (pend_comm > 0) ? 1 : 0;
                if (pend_comm > 0) pend_comm--;

                if (iss < 20) {
                    h.dut->ex_valid = 1;
                    h.dut->ex_ea    = PA_COAL + uint32_t(iss);
                    h.dut->ex_we    = 1;
                    h.dut->ex_rd    = 0;
                    h.dut->ex_cop   = COP_WORD;
                    h.dut->ex_size  = 1;
                    h.dut->ex_wdata = 0xA0u + uint32_t(iss);
                } else {
                    h.dut->ex_valid = 0;
                }
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();

                if (iss < 20) {
                    CHECK(h.dut->ex_ready != 0,
                          "15a-2 continuous same-set stb #%d dropped ex_ready (8-into-1 coalescing failed)!", iss);
                    iss++;
                }
                if (h.dut->d2_resp_valid) {
                    if (h.dut->d2_store_alloc) pend_comm++;
                    ret++;
                }
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
            }
            h.dut->wb_store_commit = 0;
            int drain_cycs = 0;
            while (!h.dut->sb_drain_empty) {
                h.tick();
                drain_cycs++;
                CHECK(drain_cycs <= 5, "15a-2 stb background drain took too many cycles: %d", drain_cycs);
            }
            for (uint32_t w = 0; w < 5; w++) {
                uint32_t b0 = 0xA0u + 4 * w;
                uint32_t exp = (b0 << 24) | ((b0 + 1) << 16) | ((b0 + 2) << 8) | (b0 + 3);
                CHECK(h.load32(PA_COAL + 4 * w).rdata == exp,
                      "15a-2 coalesced byte->word %u mismatch: got=0x%llx exp=0x%08x",
                      w, (unsigned long long)h.load32(PA_COAL + 4 * w).rdata, exp);
            }
        }

        // Phase B: Keep ex_valid=1 continuously across 10 back-to-back halfword stores (+0..+18) on PA_COAL!
        {
            int iss = 0, ret = 0, pend_comm = 0;
            int guard = 0;
            while (ret < 10 || pend_comm > 0) {
                CHECK(++guard < 200, "15a-2 continuous 10x sth coalescing timed out");
                h.dut->wb_store_commit = (pend_comm > 0) ? 1 : 0;
                if (pend_comm > 0) pend_comm--;

                if (iss < 10) {
                    h.dut->ex_valid = 1;
                    h.dut->ex_ea    = PA_COAL + uint32_t(2 * iss);
                    h.dut->ex_we    = 1;
                    h.dut->ex_rd    = 0;
                    h.dut->ex_cop   = COP_WORD;
                    h.dut->ex_size  = 2;
                    h.dut->ex_wdata = 0x5000u + uint32_t(iss);
                } else {
                    h.dut->ex_valid = 0;
                }
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();

                if (iss < 10) {
                    CHECK(h.dut->ex_ready != 0,
                          "15a-2 continuous same-set sth #%d dropped ex_ready (coalescing failed)!", iss);
                    iss++;
                }
                if (h.dut->d2_resp_valid) {
                    if (h.dut->d2_store_alloc) pend_comm++;
                    ret++;
                }
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
            }
            h.dut->wb_store_commit = 0;
            int drain_cycs = 0;
            while (!h.dut->sb_drain_empty) {
                h.tick();
                drain_cycs++;
                CHECK(drain_cycs <= 5, "15a-2 background drain took too many cycles: %d", drain_cycs);
            }
            for (int k = 0; k < 10; k++) {
                CHECK(h.load32(PA_COAL + uint32_t(2 * k), 2).rdata == (0x5000u + uint32_t(k)),
                      "15a-2 continuous 10x sth mismatch at k=%d", k);
            }
        }

        // --- 15b: 256 Back-to-Back Cache-Hit Stores Streaming at 1.000 IPC (0 ex_ready drops!) ---
        const uint32_t PA_STRM = 0x00190000u; // 4 KB region (128 cache lines = 1024 words)
        for (uint32_t off = 0; off < 4096; off += 4) {
            h.ram_wr32(PA_STRM + off, 0x11000000u + off);
        }
        // Warm all 128 lines into L1D
        for (uint32_t off = 0; off < 4096; off += 32) {
            CHECK(h.load32(PA_STRM + off).rdata == (0x11000000u + off), "15b warm failed");
        }
        h.wait_sb_empty();

        auto run_zero_stall_store_stream = [&](int n_stores, uint8_t sz, uint32_t stride, int commit_lat) {
            int iss = 0, ret = 0;
            int comm_pipe[2] = {0, 0}; // supports 1-cycle or 2-cycle commit pipeline
            uint64_t start_cyc = h.cycle;
            uint64_t last_launch_cyc = 0;
            int guard = 0;

            while (ret < n_stores || comm_pipe[0] > 0 || comm_pipe[1] > 0) {
                CHECK(++guard < 10000, "15b stream timed out at iss=%d ret=%d", iss, ret);
                int commit_now = (commit_lat == 2) ? comm_pipe[1] : comm_pipe[0];
                if (commit_lat == 2) {
                    comm_pipe[1] = comm_pipe[0];
                    comm_pipe[0] = 0;
                } else {
                    comm_pipe[0] = 0;
                }
                h.dut->wb_store_commit = commit_now ? 1 : 0;

                if (iss < n_stores) {
                    uint32_t off = (uint32_t(iss) * stride) & ((sz == 8) ? 0xFF8u : 0xFFCu);
                    h.dut->ex_valid = 1;
                    h.dut->ex_ea    = PA_STRM + off;
                    h.dut->ex_we    = 1;
                    h.dut->ex_rd    = 0;
                    h.dut->ex_cop   = COP_WORD;
                    h.dut->ex_size  = sz;
                    h.dut->ex_is_fp = (sz == 8) ? 1 : 0;
                    h.dut->ex_wdata = (sz == 8)
                        ? (0x6400000000000000ULL | (uint64_t(iss) << 32) | uint64_t(0x9000u + iss))
                        : uint64_t(0x32000000u + uint32_t(iss));
                } else {
                    h.dut->ex_valid = 0;
                    h.dut->ex_is_fp = 0;
                }

                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();

                if (iss < n_stores) {
                    CHECK(h.dut->ex_ready != 0,
                          "15b 1.0-IPC violation: ex_ready dropped on store %d/%d (sz=%u stride=%u clat=%d)!",
                          iss, n_stores, sz, stride, commit_lat);
                    last_launch_cyc = h.cycle;
                    iss++;
                }
                if (h.dut->d2_resp_valid) {
                    CHECK(!h.dut->d2_exc_valid, "15b store faulted!");
                    if (h.dut->d2_store_alloc) comm_pipe[0] = 1;
                    ret++;
                }

                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
            }
            h.dut->wb_store_commit = 0;
            h.dut->ex_is_fp        = 0;
            uint64_t launch_span = (last_launch_cyc - start_cyc) + 1;
            CHECK(launch_span == uint64_t(n_stores),
                  "15b expected %d launch cycles (1.000 IPC), got %llu!",
                  n_stores, (unsigned long long)launch_span);
            h.wait_sb_empty();
        };

        // (1) 256 sequential 32-bit stw stores (stride 4B) @ 1.000 IPC, 0 ex_ready drops
        run_zero_stall_store_stream(256, /*sz=*/4, /*stride=*/4, /*commit_lat=*/1);
        for (int i = 0; i < 256; i++) {
            CHECK(h.load32(PA_STRM + uint32_t(4 * i)).rdata == (0x32000000u + uint32_t(i)),
                  "15b sequential stw verify failed at i=%d", i);
        }
        // (2) 256 sequential 64-bit stfd stores (stride 8B) @ 1.000 IPC with 2-cycle ppc604_core commit latency
        run_zero_stall_store_stream(256, /*sz=*/8, /*stride=*/8, /*commit_lat=*/2);
        for (int i = 0; i < 256; i++) {
            uint32_t off = (uint32_t(i) * 8u) & 0xFF8u;
            // Last writer to `off` when 256*8 = 2048 bytes (no wrap for i=0..255!)
            MemReq rq; rq.ea = PA_STRM + off; rq.rd = true; rq.size = 8; rq.is_fp = true;
            uint64_t exp = 0x6400000000000000ULL | (uint64_t(i) << 32) | uint64_t(0x9000u + i);
            CHECK(h.exec_mem(rq).rdata == exp, "15b sequential stfd verify failed at i=%d", i);
        }
        // (3) 256 line-strided 32-bit stw stores (stride 32B) @ 1.000 IPC with 2-cycle commit latency
        run_zero_stall_store_stream(256, /*sz=*/4, /*stride=*/32, /*commit_lat=*/2);
        for (int i = 128; i < 256; i++) {
            uint32_t off = (uint32_t(i) * 32u) & 0xFF8u;
            CHECK(h.load32(PA_STRM + off).rdata == (0x32000000u + uint32_t(i)),
                  "15b strided stw verify failed at i=%d", i);
        }

        // --- 15c: Concurrent Load-Hit + Background S_IDLE SB Drain on Same & Adjacent Sets (SIM_RDW_HOSTILE) ---
        {
            // Stream 1024 interleaved cache-hit stores & loads across 4 adjacent sets (sets 0..3 across 4 ways = 16 lines),
            // forcing heavy same-set (RDW deferral + SB CAM forwarding + 4/4-full backpressure) AND adjacent-set
            // (concurrent 1R+1W M10K read + background drain on exact same clock edge) collisions!
            const uint32_t PA_RDW = 0x001A0000u;
            uint32_t rdw_gold[16][8]; // [way*4 + set][word]
            for (int way = 0; way < 4; way++) {
                for (int s = 0; s < 4; s++) {
                    uint32_t line_pa = PA_RDW + uint32_t(way) * 0x1000u + uint32_t(s) * 32u;
                    for (int w = 0; w < 8; w++) {
                        uint32_t v = 0x70000000u | (uint32_t(way) << 16) | (uint32_t(s) << 8) | uint32_t(w);
                        rdw_gold[way * 4 + s][w] = v;
                        h.ram_wr32(line_pa + 4 * w, v);
                    }
                    CHECK(h.load32(line_pa).rdata == rdw_gold[way * 4 + s][0], "15c warm failed");
                }
            }
            h.wait_sb_empty();

            // Directed Phase 1: Fill 3 committed stores into set 0 (ways 0..2), then stream 8 back-to-back loads
            // alternating set 1 (adjacent set: drains 1 SB entry concurrently with D1A M10K read!) and set 0 (same set:
            // defers drain and verifies neither tag_ram nor data_ram is poisoned by QNEXT_RDW_READ!).
            for (int way = 0; way < 3; way++) {
                uint32_t pa = PA_RDW + uint32_t(way) * 0x1000u + 0u;
                uint32_t nv = 0xCC000000u + uint32_t(way);
                rdw_gold[way * 4 + 0][1] = nv;
                h.store32(pa + 4, nv, 4, /*auto_commit=*/false);
            }
            // Commit all 3 at consecutive edges while launching interleaved set-0 / set-1 loads at 1.0 IPC!
            struct RdwLd { uint32_t pa; uint32_t exp; };
            std::vector<RdwLd> ld_q;
            size_t ld_head = 0;
            int ld_iss = 0, comm_left = 3, guard = 0;
            while (ld_head < 12 || comm_left > 0) {
                CHECK(++guard < 500, "15c directed RDW stream timed out");
                h.dut->wb_store_commit = (comm_left > 0) ? 1 : 0;
                if (comm_left > 0) comm_left--;

                uint32_t next_pa = 0, next_exp = 0;
                if (ld_iss < 12) {
                    int s   = (ld_iss & 1);          // alternates set 0 (same) and set 1 (adjacent)!
                    int way = (ld_iss / 2) & 3;
                    int wd  = (ld_iss % 3);
                    next_pa  = PA_RDW + uint32_t(way) * 0x1000u + uint32_t(s) * 32u + uint32_t(4 * wd);
                    next_exp = rdw_gold[way * 4 + s][wd];
                    h.dut->ex_valid = 1;
                    h.dut->ex_ea    = next_pa;
                    h.dut->ex_rd    = 1;
                    h.dut->ex_we    = 0;
                    h.dut->ex_cop   = COP_WORD;
                    h.dut->ex_size  = 4;
                } else {
                    h.dut->ex_valid = 0;
                }
                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();

                if (ld_iss < 12 && h.dut->ex_ready) {
                    ld_q.push_back(RdwLd{next_pa, next_exp});
                    ld_iss++;
                }
                if (h.dut->d2_resp_valid) {
                    CHECK(ld_head < ld_q.size(), "15c unexpected D2 resp");
                    CHECK(!h.dut->d2_exc_valid && h.dut->d2_rdata == ld_q[ld_head].exp,
                          "15c RDW load #%zu (PA=0x%08x) got=0x%llx exp=0x%08x",
                          ld_head, ld_q[ld_head].pa, (unsigned long long)h.dut->d2_rdata, ld_q[ld_head].exp);
                    ld_head++;
                }
                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
            }
            h.dut->wb_store_commit = 0;
            h.wait_sb_empty();

            // Directed Phase 2: 2000-op tight pipelined store/load mix across ONLY sets 0 & 1 (50% same-set collision!)
            struct TightOp { bool is_ld; int idx; int wd; uint32_t wv; uint32_t exp; };
            std::vector<TightOp> tq;
            size_t th = 0;
            int tiss = 0, tcomm = 0;
            guard = 0;
            while (th < 2000 || tcomm > 0) {
                CHECK(++guard < 40000, "15c 2000-op tight RDW torture timed out");
                h.dut->wb_store_commit = (tcomm > 0) ? 1 : 0;
                if (tcomm > 0) tcomm--;

                bool drv = false;
                TightOp nop{};
                if (tiss < 2000 && (tq.size() - th) < 3) {
                    uint32_t r = rng();
                    int way = r & 3;
                    int s   = (r >> 2) & 1; // ONLY set 0 and set 1!
                    int wd  = (r >> 3) & 7;
                    nop.is_ld = ((r >> 6) & 1u) != 0;
                    nop.idx   = way * 4 + s;
                    nop.wd    = wd;
                    nop.wv    = rng();
                    nop.exp   = rdw_gold[nop.idx][wd];

                    drv = true;
                    h.dut->ex_valid = 1;
                    h.dut->ex_ea    = PA_RDW + uint32_t(way) * 0x1000u + uint32_t(s) * 32u + uint32_t(4 * wd);
                    h.dut->ex_rd    = nop.is_ld ? 1 : 0;
                    h.dut->ex_we    = nop.is_ld ? 0 : 1;
                    h.dut->ex_cop   = COP_WORD;
                    h.dut->ex_size  = 4;
                    h.dut->ex_wdata = nop.wv;
                } else {
                    h.dut->ex_valid = 0;
                }

                h.dut->eval();
                h.step_downstream_bus();
                h.dut->eval();

                bool acc = drv && (h.dut->ex_ready != 0);
                if (h.dut->d2_resp_valid) {
                    const auto& rop = tq[th];
                    CHECK(!h.dut->d2_exc_valid, "15c tight op faulted");
                    if (rop.is_ld) {
                        CHECK(h.dut->d2_rdata == rop.exp,
                              "15c tight RDW mismatch op=%zu got=0x%llx exp=0x%08x",
                              th, (unsigned long long)h.dut->d2_rdata, rop.exp);
                    } else if (h.dut->d2_store_alloc) {
                        tcomm++;
                    }
                    th++;
                }
                if (acc) {
                    if (!nop.is_ld) rdw_gold[nop.idx][nop.wd] = nop.wv;
                    tq.push_back(nop);
                    tiss++;
                }

                h.dut->clk = 1; h.dut->eval();
                h.dut->clk = 0; h.dut->eval();
                h.cycle++;
            }
            h.dut->wb_store_commit = 0;
            h.wait_sb_empty();
        }

        // --- 15d: Speculative wb_flush Rollback With Mixed Committed/Uncommitted 4-Slot Splits ---
        {
            const uint32_t PA_FL = 0x001B4000u;
            // Test all splits C in 0..3 committed + U = (4 - C) uncommitted on the EXACT SAME doubleword,
            // both with normal wb_flush and simultaneous (wb_store_commit & wb_flush)!
            for (int sim_commit_on_flush = 0; sim_commit_on_flush <= 1; sim_commit_on_flush++) {
                for (int c_pre = 0; c_pre <= 3; c_pre++) {
                    if (sim_commit_on_flush && c_pre == 3) continue; // keep >=1 rolled-back entry too
                    h.do_snoop(PA_FL, true);
                    h.ram_wr32(PA_FL + 0, 0x11223344u);
                    h.ram_wr32(PA_FL + 4, 0x55667788u);
                    CHECK(h.load32(PA_FL).rdata == 0x11223344u, "15d warm failed");

                    // Push 4 uncommitted byte stores to bytes +0, +1, +2, +3 with ex_valid suppressing bg drain
                    const uint8_t bvals[4] = {0xA0, 0xB1, 0xC2, 0xD3};
                    for (int k = 0; k < 4; k++) {
                        h.store32(PA_FL + uint32_t(k), bvals[k], 1, /*auto_commit=*/false);
                    }
                    // Before flush, CAM MUST forward all 4 bytes: 0xA0B1C2D3!
                    CHECK(h.load32(PA_FL, 4).rdata == 0xA0B1C2D3u, "15d pre-flush 4-slot CAM mismatch");

                    // Pulse wb_store_commit c_pre times before flush
                    for (int c = 0; c < c_pre; c++) {
                        h.dut->wb_store_commit = 1; h.tick(); h.dut->wb_store_commit = 0;
                    }
                    // Fire wb_flush (optionally with simultaneous wb_store_commit for post-store trace trap!)
                    h.dut->wb_flush        = 1;
                    h.dut->wb_store_commit = sim_commit_on_flush ? 1 : 0;
                    h.tick();
                    h.dut->wb_flush        = 0;
                    h.dut->wb_store_commit = 0;
                    h.wait_sb_empty();

                    int c_total = c_pre + sim_commit_on_flush;
                    const uint8_t orig[4] = {0x11, 0x22, 0x33, 0x44};
                    uint32_t exp_w = 0;
                    for (int k = 0; k < 4; k++) {
                        exp_w = (exp_w << 8) | uint32_t((k < c_total) ? bvals[k] : orig[k]);
                    }
                    uint32_t got_w = uint32_t(h.load32(PA_FL, 4).rdata);
                    CHECK(got_w == exp_w,
                          "15d rollback mismatch (c_pre=%d sim_c=%d): got=0x%08x exp=0x%08x",
                          c_pre, sim_commit_on_flush, got_w, exp_w);
                }
            }

            // Also verify 2-slot unaligned BE sb_pair_q rollback behind 2 committed entries (slots 0..1 committed, slots 2..3 pair)!
            h.do_snoop(PA_FL, true);
            h.ram_wr32(PA_FL + 0,  0x01020304u);
            h.ram_wr32(PA_FL + 4,  0x05060708u);
            h.ram_wr32(PA_FL + 8,  0x090A0B0Cu);
            h.ram_wr32(PA_FL + 12, 0x0D0E0F10u);
            CHECK(h.load32(PA_FL + 0).rdata == 0x01020304u && h.load32(PA_FL + 8).rdata == 0x090A0B0Cu, "15d pair warm failed");

            h.store32(PA_FL + 0,  0xAAAA1111u, 4, /*auto_commit=*/false);
            h.store32(PA_FL + 12, 0xBBBB2222u, 4, /*auto_commit=*/false);
            // Unaligned DW-crossing store at +6 (occupies 2 slots: +6..+7 and +8..+9)
            h.store32(PA_FL + 6,  0xDEADCAFEu, 4, /*auto_commit=*/false);
            CHECK(h.load32(PA_FL + 6, 4).rdata == 0xDEADCAFEu, "15d unaligned pair CAM failed");
            // Commit first 2 stores, then wb_flush to roll back both slots of the unaligned pair!
            h.dut->wb_store_commit = 1; h.tick();
            h.dut->wb_store_commit = 1; h.tick();
            h.dut->wb_store_commit = 0;
            h.dut->wb_flush        = 1; h.tick(); h.dut->wb_flush = 0;
            h.wait_sb_empty();
            CHECK(h.load32(PA_FL + 0).rdata  == 0xAAAA1111u &&
                  h.load32(PA_FL + 4).rdata  == 0x05060708u &&
                  h.load32(PA_FL + 8).rdata  == 0x090A0B0Cu &&
                  h.load32(PA_FL + 12).rdata == 0xBBBB2222u,
                  "15d unaligned 2-slot pair rollback corrupted state!");
        }

        // --- 15e: DMA Snoop Coherency During Active Background S_IDLE Store-Buffer Drain ---
        {
            const uint32_t PA_SNP = 0x001C0000u;
            for (int l = 0; l < 8; l++) {
                for (int w = 0; w < 8; w++)
                    h.ram_wr32(PA_SNP + uint32_t(l * 32 + w * 4), 0x80000000u | (uint32_t(l) << 8) | uint32_t(w));
                CHECK(h.load32(PA_SNP + uint32_t(l * 32)).rdata == (0x80000000u | (uint32_t(l) << 8)), "15e warm failed");
            }
            h.wait_sb_empty();

            for (int trial = 0; trial < 32; trial++) {
                bool is_wr_snoop = (trial & 1) != 0;
                int target_line  = trial & 7;
                // Push 4 stores across lines (including target_line), commit all 4 so S_IDLE background drain starts,
                // and immediately assert snoop_req on target_line mid-drain!
                for (int k = 0; k < 4; k++) {
                    int ln = (target_line + k) & 7;
                    uint32_t val = 0xE5000000u | (uint32_t(trial) << 8) | uint32_t(k);
                    h.store32(PA_SNP + uint32_t(ln * 32 + 4 * (k & 3)), val, 4, /*auto_commit=*/false);
                }
                // Commit 2 on consecutive cycles, then assert snoop_req while committing remaining 2!
                h.dut->wb_store_commit = 1; h.tick();
                h.dut->wb_store_commit = 1; h.tick();
                h.dut->snoop_req       = 1;
                h.dut->snoop_we        = is_wr_snoop ? 1 : 0;
                h.dut->snoop_addr      = (PA_SNP + uint32_t(target_line * 32)) >> 5;
                int comm_rem = 2, guard = 0;
                while (true) {
                    h.dut->wb_store_commit = (comm_rem > 0) ? 1 : 0;
                    if (comm_rem > 0) comm_rem--;
                    h.dut->eval();
                    h.step_downstream_bus();
                    h.dut->eval();
                    bool acked = h.dut->snoop_ack != 0;
                    h.dut->clk = 1; h.dut->eval();
                    h.dut->clk = 0; h.dut->eval();
                    h.cycle++;
                    if (acked) break;
                    CHECK(++guard < 500, "15e mid-drain snoop timed out at trial=%d", trial);
                }
                h.dut->wb_store_commit = 0;
                h.dut->snoop_req       = 0;
                h.dut->snoop_we        = 0;
                h.dut->snoop_addr      = 0;

                // At snoop_ack, ALL 4 committed stores (especially target_line word 0!) MUST be visible in RAM!
                uint32_t exp_t0 = 0xE5000000u | (uint32_t(trial) << 8) | 0u;
                CHECK(h.ram_rd32(PA_SNP + uint32_t(target_line * 32)) == exp_t0,
                      "15e mid-drain snoop missed committed store at trial=%d: ram=0x%08x exp=0x%08x",
                      trial, h.ram_rd32(PA_SNP + uint32_t(target_line * 32)), exp_t0);
                if (is_wr_snoop) {
                    // External DMA overwrites target_line in RAM; subsequent L1D load MUST miss & fetch new DMA word!
                    uint32_t dma_val = 0xD0A00000u | uint32_t(trial);
                    h.ram_wr32(PA_SNP + uint32_t(target_line * 32), dma_val);
                    CHECK(h.load32(PA_SNP + uint32_t(target_line * 32)).rdata == dma_val,
                          "15e write snoop failed to invalidate L1D during drain at trial=%d", trial);
                }
                h.wait_sb_empty();
            }
        }

        std::printf("[ppc_mem] Test 15 (4-entry SB coalescing, 256+ 1.000-IPC 0-stall store streams, RDW-hostile concurrent load+drain, mixed 4-slot wb_flush rollback, mid-drain DMA snoops) PASSED!\n");
    }

    std::printf("[ppc_mem] ALL 15 DIRECTED & RANDOMIZED TORTURE SUITES PASSED! (cycles=%llu, DTLB_walks=%u, L1D_hits=%u, L1D_misses=%u)\n",
                (unsigned long long)h.cycle, h.pmu_dtlb_misses, h.pmu_l1d_hits, h.pmu_l1d_misses);
    return 0;
}

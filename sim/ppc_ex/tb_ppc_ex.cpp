#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <verilated.h>
#include "Vppc_ex_tb.h"

namespace {

// Deterministic SplitMix64 PRNG for reproducible differential verification
struct Rng {
    uint64_t s;
    explicit Rng(uint64_t seed) : s(seed) {}
    uint64_t next64() {
        uint64_t z = (s += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }
    uint32_t next32() { return static_cast<uint32_t>(next64()); }
};

// DSPPC604_pkg enum values
enum AluOp  { ALU_ADD=0, ALU_CMP=1, ALU_LOGIC=2, ALU_ROT=3, ALU_CNTLZ=4, ALU_EXTS=5 };
enum CinOp  { CIN_ZERO=0, CIN_ONE=1, CIN_CA=2 };
enum LogOp  { LOG_AND=0, LOG_OR=1, LOG_XOR=2 };
enum RotOp  { ROT_RLWINM=0, ROT_RLWIMI=1, ROT_SLW=2, ROT_SRW=3, ROT_SRAW=4 };
enum BrKind { BR_NONE=0, BR_IMM=1, BR_LR=2, BR_CTR=3 };
enum FpuOp  {
    FPU_ADD=0, FPU_SUB=1, FPU_MUL=2, FPU_DIV=3,
    FPU_MADD=4, FPU_MSUB=5, FPU_NMADD=6, FPU_NMSUB=7,
    FPU_RSP=8, FPU_CTIW=9, FPU_CTIWZ=10,
    FPU_MR=11, FPU_NEG=12, FPU_ABS=13, FPU_NABS=14,
    FPU_SEL=15, FPU_RES=16, FPU_RSQRTE=17, FPU_CMPU=18, FPU_CMPO=19
};
enum SysOp {
    SYS_NOP=0, SYS_CRLOG=1, SYS_MCRF=2, SYS_MFCR=3, SYS_MTCRF=4, SYS_MCRXR=5,
    SYS_MFSPR=6, SYS_MTSPR=7, SYS_MFFS=8, SYS_MTFSF=9, SYS_MTFSFI=10,
    SYS_MTFSB0=11, SYS_MTFSB1=12, SYS_MCRFS=13, SYS_SC=14, SYS_RFI=15,
    SYS_MFMSR=16, SYS_MTMSR=17, SYS_MFSR=18, SYS_MTSR=19, SYS_TLBIE=20,
    SYS_STWCX_CR=21, SYS_ISYNC=22
};

uint64_t g_total_vectors = 0;

void tick(Vppc_ex_tb* tb) {
    tb->clk = 0;
    tb->eval();
    tb->clk = 1;
    tb->eval();
}

void clear_wb_inputs(Vppc_ex_tb* tb) {
    tb->wb_ext_irq = 0;
    tb->wb_tb_tick = 0;
    tb->wb_sreset_req = 0;
    tb->wb_mchk_req = 0;
    tb->wb_mchk_cause = 0;
    tb->wb_valid = 0;
    tb->wb_first = 1;
    tb->wb_last = 1;
    tb->wb_pc = 0;
    tb->wb_next_pc = 4;
    tb->wb_ea_sample = 0;
    tb->wb_is_branch = 0;
    tb->wb_sys_op = SYS_NOP;
    tb->wb_is_sys = 0;
    tb->wb_spr = 0;
    tb->wb_crm = 0;
    tb->wb_crbt = 0;
    tb->wb_crba = 0;
    tb->wb_crbb = 0;
    tb->wb_crtt = 0;
    tb->wb_sr_idx = 0;
    tb->wb_ram_raddr = 0;
    tb->wb_op_a = 0;
    tb->wb_op_b = 0;
    tb->wb_stwcx_ok = 0;
    tb->wb_cr_we = 0;
    tb->wb_cr_fld = 0;
    tb->wb_cr_val = 0;
    tb->wb_ca_we = 0;
    tb->wb_ca_val = 0;
    tb->wb_ov_we = 0;
    tb->wb_ov_val = 0;
    tb->wb_lr_we = 0;
    tb->wb_lr_val = 0;
    tb->wb_ctr_we = 0;
    tb->wb_ctr_val = 0;
    tb->wb_fpscr_we = 0;
    tb->wb_fpscr_val = 0;
    tb->wb_rd_we = 0;
    tb->wb_rd_idx = 0;
    tb->wb_rd_val = 0;
    tb->wb_upd_we = 0;
    tb->wb_upd_ra = 0;
    tb->wb_upd_val = 0;
    tb->wb_store_req = 0;
    tb->wb_iabr_hit = 0;
    tb->wb_isi = 0;
    tb->wb_isi_info = 0;
    tb->wb_priv = 0;
    tb->wb_ill = 0;
    tb->wb_fp_unavail = 0;
    tb->wb_trap = 0;
    tb->wb_align = 0;
    tb->wb_align_dar = 0;
    tb->wb_align_dsisr = 0;
    tb->wb_dsi = 0;
    tb->wb_dsi_dar = 0;
    tb->wb_dsi_dsisr = 0;
    tb->wb_fpen = 0;
    tb->pmu_ev_retired = 0;
    tb->pmu_ev_dispatched = 0;
    tb->pmu_ev_l1i_miss = 0;
    tb->pmu_ev_l1d_miss = 0;
    tb->pmu_ev_l2_miss = 0;
    tb->pmu_ev_br_mispred = 0;
    tb->pmu_ev_br_taken = 0;
    tb->pmu_ev_itlb_miss = 0;
    tb->pmu_ev_dtlb_miss = 0;
    tb->pmu_ev_stall = 0;
    tb->pmu_ev_fpu_comp = 0;
    tb->pmu_ev_lwarx = 0;
}

[[noreturn]] void fail(const char* msg) {
    std::fprintf(stderr, "FAIL: %s\n", msg);
    std::exit(1);
}

// Generate rich IEEE-754 double corners + random doubles
uint64_t gen_fp64(Rng& rng) {
    static const uint64_t kCorners[] = {
        0x0000000000000000ULL, // +0
        0x8000000000000000ULL, // -0
        0x0000000000000001ULL, // smallest +denorm
        0x8000000000000001ULL, // smallest -denorm
        0x000FFFFFFFFFFFFFULL, // largest +denorm
        0x800FFFFFFFFFFFFFULL, // largest -denorm
        0x0010000000000000ULL, // smallest +norm
        0x36A0000000000000ULL, // 2^-149 (single min denorm)
        0x380FFFFFFFFFFFFFULL, // single denorm boundary
        0x3810000000000000ULL, // 2^-126 (single min norm)
        0x3FEFFFFFFFFFFFFFULL, // 1 - eps
        0x3FF0000000000000ULL, // +1.0
        0xBFF0000000000000ULL, // -1.0
        0x3FF0000000000001ULL, // 1 + eps
        0x4000000000000000ULL, // +2.0
        0x41DFFFFFFFC00000ULL, // 2^31 - 1
        0x41E0000000000000ULL, // 2^31
        0xC1E0000000000000ULL, // -2^31
        0xC1E0000000200000ULL, // -2^31 - 1
        0x47EFFFFFE0000000ULL, // single max norm
        0x47F0000000000000ULL, // single overflow threshold
        0x7FEFFFFFFFFFFFFFULL, // double max norm
        0xFFEFFFFFFFFFFFFFULL, // -double max norm
        0x7FF0000000000000ULL, // +Inf
        0xFFF0000000000000ULL, // -Inf
        0x7FF8000000000000ULL, // +QNaN canonical
        0xFFF8000012345678ULL, // -QNaN payload
        0x7FF0000000000001ULL, // +SNaN
        0xFFF7FFFFFFFFFFFFULL, // -SNaN
        0x3FD5555555555555ULL, // 1/3
        0x400921FB54442D18ULL, // pi
    };
    uint32_t sel = rng.next32() & 15;
    if (sel < 5) {
        return kCorners[rng.next32() % (sizeof(kCorners) / sizeof(kCorners[0]))];
    }
    if (sel == 5) {
        // Near-cancellation / normal pair
        uint64_t sign = (rng.next32() & 1) ? (1ULL << 63) : 0ULL;
        uint64_t exp = (1020 + (rng.next32() % 12)) & 0x7FF;
        uint64_t frac = rng.next64() & ((1ULL << 52) - 1);
        return sign | (exp << 52) | frac;
    }
    if (sel == 6) {
        // Single-precision denormal/overflow boundary exponents (860..910 or 1140..1160)
        uint64_t sign = (rng.next32() & 1) ? (1ULL << 63) : 0ULL;
        uint64_t exp = (rng.next32() & 1) ? (865 + (rng.next32() % 45)) : (1145 + (rng.next32() % 16));
        uint64_t frac = rng.next64() & ((1ULL << 52) - 1);
        return sign | (exp << 52) | frac;
    }
    if (sel == 7) {
        // Integer conversion range (-2^32 .. +2^32)
        uint64_t sign = (rng.next32() & 1) ? (1ULL << 63) : 0ULL;
        uint64_t exp = 1020 + (rng.next32() % 38);
        uint64_t frac = rng.next64() & ((1ULL << 52) - 1);
        return sign | (exp << 52) | frac;
    }
    if (sel == 8) {
        // Double denormal with random leading zeros
        uint64_t sign = (rng.next32() & 1) ? (1ULL << 63) : 0ULL;
        uint32_t sh = rng.next32() % 52;
        uint64_t frac = (rng.next64() & ((1ULL << 52) - 1)) >> sh;
        return sign | frac;
    }
    return rng.next64();
}

uint32_t gen_int32(Rng& rng) {
    static const uint32_t kIntCorners[] = {
        0x00000000u, 0x00000001u, 0x00000002u, 0x00000003u,
        0x0000007Fu, 0x00000080u, 0x00007FFFu, 0x00008000u,
        0x7FFFFFFEu, 0x7FFFFFFFu, 0x80000000u, 0x80000001u,
        0xFFFFFFFDu, 0xFFFFFFFEu, 0xFFFFFFFFu, 0x55555555u,
        0xAAAAAAAAu, 0x12345678u, 0x87654321u
    };
    if ((rng.next32() & 7) == 0)
        return kIntCorners[rng.next32() % (sizeof(kIntCorners) / sizeof(kIntCorners[0]))];
    return rng.next32();
}

void test_alu_rot(Vppc_ex_tb* tb, Rng& rng) {
    const uint64_t N = 500000;
    for (uint64_t i = 0; i < N; i++) {
        uint32_t r = rng.next32();
        uint32_t a = gen_int32(rng);
        uint32_t b = gen_int32(rng);
        uint8_t alu_op = r % 6;
        uint8_t rot_op = (r >> 3) % 5;
        uint8_t log_op = (r >> 6) % 3;
        uint8_t cin    = (r >> 8) % 3;
        uint8_t mb     = (r >> 10) & 31;
        uint8_t me     = (r >> 15) & 31;
        uint8_t sh     = (r >> 20) & 31;
        uint8_t inv_a  = (r >> 25) & 1;
        uint8_t sh_reg = (r >> 26) & 1;
        uint8_t oe     = (r >> 27) & 1;
        uint8_t sgn    = (r >> 28) & 1;
        uint8_t ca_in  = (r >> 29) & 1;
        uint8_t so_in  = (r >> 30) & 1;
        uint8_t ext_b  = (r >> 31) & 1;

        if (alu_op == ALU_CMP) {
            inv_a = 1;
            cin = CIN_ONE;
        }
        // Exhaustively test every (mb, me) wrap-around & shift corner in first 4096 iters
        if (i < 4096) {
            alu_op = ALU_ROT;
            rot_op = (i >> 10) & 3;
            if (i >= 3072) rot_op = ROT_SRAW;
            mb = (i >> 5) & 31;
            me = i & 31;
            sh = (i * 7) & 31;
            sh_reg = (i & 1);
            if (sh_reg && (rot_op >= ROT_SLW)) b = (b & ~0x3Fu) | (i & 63);
        }

        tb->alu_op          = alu_op;
        tb->alu_inv_a       = inv_a;
        tb->alu_cin         = cin;
        tb->alu_log_op      = log_op;
        tb->alu_log_inv_b   = (rng.next32() & 1);
        tb->alu_log_inv_out = (rng.next32() & 1);
        tb->alu_rot_op      = rot_op;
        tb->alu_sh_reg      = sh_reg;
        tb->alu_sh          = sh;
        tb->alu_mb          = mb;
        tb->alu_me          = me;
        tb->alu_ext_byte    = ext_b;
        tb->alu_is_signed   = sgn;
        tb->alu_oe          = oe;
        tb->alu_a           = a;
        tb->alu_b           = b;
        tb->alu_ca_in       = ca_in;
        tb->alu_so_in       = so_in;

        uint32_t base = gen_int32(rng);
        uint32_t off  = gen_int32(rng);
        uint8_t  dcbz = rng.next32() & 1;
        tb->agu_base   = base;
        tb->agu_offset = off;
        tb->agu_dcbz   = dcbz;

        uint8_t trap_to = rng.next32() & 31;
        tb->trap_to = trap_to;

        // Branch test
        uint8_t br_kind = rng.next32() & 3;
        uint8_t br_aa   = rng.next32() & 1;
        uint8_t br_cf   = (br_kind != BR_NONE) ? (rng.next32() & 1) : 0;
        uint8_t br_bo   = rng.next32() & 31;
        if (br_cf) br_bo |= 0x04; // folded branches never count CTR
        uint8_t br_bi   = rng.next32() & 31;
        uint32_t pc     = rng.next32() & ~3u;
        uint32_t bimm   = rng.next32() & ~3u;
        uint32_t cftgt  = (rng.next32() >> 2);
        uint32_t cr     = rng.next32();
        uint32_t lr     = rng.next32();
        uint32_t ctr    = ((rng.next32() & 3) == 0) ? (rng.next32() & 3) : rng.next32();
        uint32_t pred   = ((rng.next32() & 1) == 0) ? (pc + (br_cf ? 8u : 4u)) : (rng.next32() & ~3u);

        tb->br_kind    = br_kind;
        tb->br_aa      = br_aa;
        tb->br_cf      = br_cf;
        tb->br_bo      = br_bo;
        tb->br_bi      = br_bi;
        tb->br_pc      = pc;
        tb->br_imm     = bimm;
        tb->br_cf_tgt  = cftgt;
        tb->br_cr_in   = cr;
        tb->br_lr_in   = lr;
        tb->br_ctr_in  = ctr;
        tb->br_pred_pc = pred;

        tb->eval();

        // Differential checks vs DSPPC604_alu
        bool check_ca = (alu_op == ALU_ADD) || (alu_op == ALU_CMP) ||
                        (alu_op == ALU_ROT && (rot_op == ROT_SRAW || rot_op == ROT_SRW));
        uint8_t exp_so = so_in | (oe & tb->ref_alu_ov);
        if (tb->dut_alu_result != tb->ref_alu_result ||
            tb->dut_alu_ov     != tb->ref_alu_ov ||
            tb->dut_alu_so     != exp_so ||
            tb->dut_alu_cr     != tb->ref_alu_cr ||
            (check_ca && (tb->dut_alu_ca != tb->ref_alu_ca))) {
            std::fprintf(stderr,
                "ALU mismatch iter=%llu op=%u rot=%u a=%08x b=%08x dut_res=%08x ref_res=%08x dut_ca=%u ref_ca=%u dut_cr=%x ref_cr=%x\n",
                (unsigned long long)i, alu_op, rot_op, a, b,
                tb->dut_alu_result, tb->ref_alu_result, tb->dut_alu_ca, tb->ref_alu_ca,
                tb->dut_alu_cr, tb->ref_alu_cr);
            fail("ALU differential mismatch");
        }

        // Parallel AGU check
        uint32_t exp_raw = base + off;
        uint32_t exp_ea  = dcbz ? (exp_raw & ~31u) : exp_raw;
        if (tb->dut_agu_ea_raw != exp_raw || tb->dut_agu_ea != exp_ea)
            fail("AGU mismatch");

        // Trap check
        if (alu_op == ALU_CMP) {
            bool exp_trap =
                ((trap_to & 16) && ((int32_t)a <  (int32_t)b)) ||
                ((trap_to &  8) && ((int32_t)a >  (int32_t)b)) ||
                ((trap_to &  4) && (a == b)) ||
                ((trap_to &  2) && (a <  b)) ||
                ((trap_to &  1) && (a >  b));
            if (tb->dut_trap_hit != exp_trap)
                fail("trap_hit mismatch");
        }

        // Branch check
        uint32_t exp_ctr_m1 = ctr - 1u;
        bool exp_ctr_dec = (br_kind != BR_NONE) && !br_cf && !(br_bo & 4);
        bool exp_ctr_ok  = (br_bo & 4) || ((exp_ctr_m1 != 0) ^ ((br_bo >> 1) & 1));
        bool exp_cr_bit  = (cr >> (31 - br_bi)) & 1;
        bool exp_cond_ok = (br_bo & 16) || (exp_cr_bit == ((br_bo >> 3) & 1));
        bool exp_taken   = ((br_kind != BR_NONE) || br_cf) && exp_ctr_ok && exp_cond_ok;
        uint32_t exp_tgt = (br_kind == BR_LR)  ? (lr & ~3u) :
                           (br_kind == BR_CTR) ? (ctr & ~3u) :
                           br_cf ? (cftgt << 2) : ((br_aa ? 0u : pc) + bimm);
        uint32_t exp_seq = pc + (br_cf ? 8u : 4u);
        uint32_t exp_nxt = exp_taken ? exp_tgt : exp_seq;
        bool exp_mp      = (exp_nxt != pred);
        if (tb->dut_br_taken != exp_taken ||
            tb->dut_br_ctr_dec != exp_ctr_dec ||
            tb->dut_ctr_next != (exp_ctr_dec ? exp_ctr_m1 : ctr) ||
            tb->dut_br_target != exp_tgt ||
            tb->dut_seq_pc != exp_seq ||
            tb->dut_next_pc != exp_nxt ||
            tb->dut_br_mispredict != exp_mp) {
            fail("Branch evaluation mismatch");
        }
    }
    g_total_vectors += N;
    std::printf("[PASS] ppc604_alu_rot: %llu differential vectors (ALU/Rotator/AGU/Trap/Branch)\n",
                (unsigned long long)N);
}

void run_div_one(Vppc_ex_tb* tb, bool is_signed, bool oe, bool so_in, uint32_t a, uint32_t b,
                 uint64_t& cyc_sum, uint32_t& cyc_max) {
    tb->div_start     = 1;
    tb->div_flush     = 0;
    tb->div_ack       = 0;
    tb->div_is_signed = is_signed;
    tb->div_oe        = oe;
    tb->div_so_in     = so_in;
    tb->div_a         = a;
    tb->div_b         = b;
    tick(tb);
    tb->div_start = 0;

    uint32_t dut_cyc = 0;
    bool dut_got = false, ref_got = false;
    uint32_t dut_q = 0, ref_q = 0;
    bool dut_ov = false, ref_ov = false;
    bool dut_so = false;
    uint8_t dut_cr0 = 0;

    for (uint32_t c = 1; c <= 40; c++) {
        if (!dut_got && tb->dut_div_done) {
            dut_got = true;
            dut_cyc = c;
            dut_q   = tb->dut_div_quo;
            dut_ov  = tb->dut_div_ov;
            dut_so  = tb->dut_div_so;
            dut_cr0 = tb->dut_div_cr0;
        }
        if (!ref_got && tb->ref_div_done) {
            ref_got = true;
            ref_q   = tb->ref_div_quo;
            ref_ov  = tb->ref_div_ov;
        }
        if (dut_got && ref_got) break;
        tick(tb);
    }
    if (!dut_got || !ref_got) fail("Divider timeout");

    // Acknowledge both
    tb->div_ack = 1;
    tick(tb);
    tb->div_ack = 0;
    if (!tb->dut_div_ready) fail("Divider did not return to ready after ack");

    bool exp_so = so_in | (oe & ref_ov);
    uint8_t exp_cr0 = ((ref_q >> 31) << 3) |
                      ((!(ref_q >> 31) && (ref_q != 0)) ? 4 : 0) |
                      ((ref_q == 0) ? 2 : 0) |
                      (exp_so ? 1 : 0);

    if (dut_q != ref_q || dut_ov != ref_ov || dut_so != exp_so || dut_cr0 != exp_cr0) {
        std::fprintf(stderr,
            "DIV mismatch sgn=%d oe=%d so=%d a=%08x b=%08x dut=(%08x ov=%d so=%d cr0=%x) ref=(%08x ov=%d so=%d cr0=%x)\n",
            is_signed, oe, so_in, a, b, dut_q, dut_ov, dut_so, dut_cr0, ref_q, ref_ov, exp_so, exp_cr0);
        fail("Divider differential mismatch");
    }
    cyc_sum += dut_cyc;
    if (dut_cyc > cyc_max) cyc_max = dut_cyc;
}

void test_div_r4(Vppc_ex_tb* tb, Rng& rng) {
    uint64_t cyc_sum = 0;
    uint32_t cyc_max = 0;
    uint64_t count = 0;

    // Directed undefined & boundary cases (both signed & unsigned, oe=0/1, so=0/1)
    static const std::pair<uint32_t, uint32_t> kDivCorners[] = {
        {0x00000000u, 0x00000000u}, // 0 / 0
        {0x00000001u, 0x00000000u}, // +1 / 0
        {0xFFFFFFFFu, 0x00000000u}, // -1 / 0
        {0x80000000u, 0x00000000u}, // -2^31 / 0
        {0x7FFFFFFFu, 0x00000000u}, // +max / 0
        {0x12345678u, 0x00000000u},
        {0x80000000u, 0xFFFFFFFFu}, // -2^31 / -1 (overflow -> 1)
        {0x80000000u, 0x00000001u}, // -2^31 / 1
        {0x80000000u, 0x80000000u}, // -2^31 / -2^31
        {0x80000000u, 0x00000002u},
        {0x7FFFFFFFu, 0xFFFFFFFFu},
        {0xFFFFFFFFu, 0xFFFFFFFFu},
        {0xFFFFFFFFu, 0x00000001u},
        {0xFFFFFFFFu, 0x80000000u},
        {0x00000000u, 0x00000001u},
        {0x00000000u, 0xFFFFFFFFu},
        {0x00000000u, 0x80000000u},
        {0x00000001u, 0x00000001u},
        {0x00000001u, 0xFFFFFFFFu},
        {0xFFFFFFFEu, 0xFFFFFFFFu},
        {0xDEADBEEFu, 0x00000003u},
        {0xCAFEBABEu, 0x10000001u},
    };
    for (auto [a, b] : kDivCorners) {
        for (int s = 0; s < 2; s++) {
            for (int oe = 0; oe < 2; oe++) {
                for (int so = 0; so < 2; so++) {
                    run_div_one(tb, s, oe, so, a, b, cyc_sum, cyc_max);
                    count++;
                }
            }
        }
    }

    // Flush mid-divide check
    tb->div_start = 1; tb->div_is_signed = 0; tb->div_a = 0xFFFFFFFFu; tb->div_b = 3u;
    tick(tb);
    tb->div_start = 0;
    for (int k = 0; k < 5; k++) tick(tb);
    tb->div_flush = 1;
    tick(tb);
    tb->div_flush = 0;
    if (!tb->dut_div_ready || tb->dut_div_done) fail("Divider flush recovery failed");

    // 300,000 random & biased pairs (including random x/0)
    const uint64_t NRAND = 300000;
    for (uint64_t i = 0; i < NRAND; i++) {
        uint32_t r = rng.next32();
        uint32_t a = gen_int32(rng);
        uint32_t b = ((r & 127) == 0) ? 0u : gen_int32(rng);
        if ((r & 3) == 1) a >>= (r >> 8) & 31;
        if ((r & 3) == 2) b >>= (r >> 16) & 31;
        run_div_one(tb, (r >> 2) & 1, (r >> 3) & 1, (r >> 4) & 1, a, b, cyc_sum, cyc_max);
        count++;
    }

    g_total_vectors += count;
    std::printf("[PASS] ppc604_div_r4: %llu differential vectors vs DSPPC604_div (avg %.2f cyc, max %u cyc)\n",
                (unsigned long long)count, double(cyc_sum) / double(count), cyc_max);
}

void run_fpu_one(Vppc_ex_tb* tb, uint8_t op, bool single, bool rc,
                 uint64_t a, uint64_t b, uint64_t c, uint32_t fpscr) {
    tb->fpu_flush       = 0;
    tb->fpu_req_cq_push = 0;
    tb->fpu_ctl_op      = op;
    tb->fpu_ctl_single  = single;
    tb->fpu_ctl_rc      = rc;
    tb->fpu_a           = a;
    tb->fpu_b           = b;
    tb->fpu_c           = c;
    tb->fpu_fpscr_in    = fpscr;

    // Issue to both DUT and REF (DSPPC604_fpu OPERAND_REG=1)
    tb->fpu_req_valid     = 1;
    tb->ref_fpu_req_valid = 1;
    tb->fpu_resp_ready    = 0;
    tb->ref_fpu_resp_ready = 0;

    bool dut_acc = false, ref_acc = false;
    bool dut_got = false, ref_got = false;
    uint64_t dut_res = 0, ref_res = 0;
    bool dut_we = false, ref_we = false;
    uint32_t dut_fpscr = 0, ref_fpscr = 0;
    uint8_t dut_cr = 0, ref_cr = 0;
    bool dut_fex = false, ref_fex = false;
    uint32_t dut_set = 0, ref_set = 0;
    bool dut_fr = false, ref_fr = false;
    bool dut_fi = false, ref_fi = false;
    bool dut_fprf_we = false, ref_fprf_we = false;
    uint8_t dut_fprf = 0, ref_fprf = 0;
    bool dut_cmp = false, ref_cmp = false;

    for (int cyc = 0; cyc < 200; cyc++) {
        tb->eval();
        // Check combinational/registered readiness before edge
        bool d_fire = tb->fpu_req_valid && tb->dut_fpu_req_ready;
        bool r_fire = tb->ref_fpu_req_valid && tb->ref_fpu_req_ready;

        if (!dut_got && tb->dut_fpu_resp_valid) {
            dut_got     = true;
            dut_res     = tb->dut_fpu_result;
            dut_we      = tb->dut_fpu_result_we;
            dut_fpscr   = tb->dut_fpu_fpscr_out;
            dut_cr      = tb->dut_fpu_cr_out;
            dut_fex     = tb->dut_fpu_fex;
            dut_set     = tb->dut_fpu_set_out;
            dut_fr      = tb->dut_fpu_fr_out;
            dut_fi      = tb->dut_fpu_fi_out;
            dut_fprf_we = tb->dut_fpu_fprf_we_out;
            dut_fprf    = tb->dut_fpu_fprf_out;
            dut_cmp     = tb->dut_fpu_cmp_out;
            tb->fpu_resp_ready = 1;
        }
        if (!ref_got && tb->ref_fpu_resp_valid) {
            ref_got     = true;
            ref_res     = tb->ref_fpu_result;
            ref_we      = tb->ref_fpu_result_we;
            ref_fpscr   = tb->ref_fpu_fpscr_out;
            ref_cr      = tb->ref_fpu_cr_out;
            ref_fex     = tb->ref_fpu_fex;
            ref_set     = tb->ref_fpu_set_out;
            ref_fr      = tb->ref_fpu_fr_out;
            ref_fi      = tb->ref_fpu_fi_out;
            ref_fprf_we = tb->ref_fpu_fprf_we_out;
            ref_fprf    = tb->ref_fpu_fprf_out;
            ref_cmp     = tb->ref_fpu_cmp_out;
            tb->ref_fpu_resp_ready = 1;
        }

        tick(tb);

        if (d_fire) { dut_acc = true; tb->fpu_req_valid = 0; }
        // DSPPC604_fpu simple ops (fmr/fneg/fabs/fnabs/fsel) need req_valid kept until resp taken
        bool is_ref_simple = (op >= FPU_MR && op <= FPU_SEL);
        if (r_fire && !is_ref_simple) { ref_acc = true; tb->ref_fpu_req_valid = 0; }
        if (dut_got) tb->fpu_resp_ready = 0;
        if (ref_got) { tb->ref_fpu_resp_ready = 0; tb->ref_fpu_req_valid = 0; ref_acc = true; }

        if (dut_got && ref_got && dut_acc && ref_acc) break;
    }

    if (!dut_got || !ref_got) {
        std::fprintf(stderr, "FPU timeout op=%u sgl=%d dut_got=%d ref_got=%d\n", op, single, dut_got, ref_got);
        fail("FPU timeout");
    }

    bool simple_op = (op >= FPU_MR && op <= FPU_SEL);
    bool mismatch = (dut_res != ref_res) ||
                    (dut_we != ref_we) ||
                    (dut_fpscr != ref_fpscr) ||
                    (dut_cr != ref_cr) ||
                    (dut_fex != ref_fex) ||
                    (dut_set != ref_set) ||
                    (dut_fr != ref_fr) ||
                    (dut_fi != ref_fi) ||
                    (dut_fprf_we != ref_fprf_we) ||
                    (!simple_op && dut_fprf_we && (dut_fprf != ref_fprf)) ||
                    (dut_cmp != ref_cmp);
    if (mismatch) {
        std::fprintf(stderr,
            "FPU mismatch op=%u sgl=%d rc=%d fpscr=%08x\n"
            "  a=%016llx b=%016llx c=%016llx\n"
            "  DUT: res=%016llx we=%d fpscr=%08x cr=%x fex=%d set=%08x fr=%d fi=%d fprf_we=%d fprf=%02x cmp=%d\n"
            "  REF: res=%016llx we=%d fpscr=%08x cr=%x fex=%d set=%08x fr=%d fi=%d fprf_we=%d fprf=%02x cmp=%d\n",
            op, single, rc, fpscr,
            (unsigned long long)a, (unsigned long long)b, (unsigned long long)c,
            (unsigned long long)dut_res, dut_we, dut_fpscr, dut_cr, dut_fex, dut_set, dut_fr, dut_fi, dut_fprf_we, dut_fprf, dut_cmp,
            (unsigned long long)ref_res, ref_we, ref_fpscr, ref_cr, ref_fex, ref_set, ref_fr, ref_fi, ref_fprf_we, ref_fprf, ref_cmp);
        fail("FPU differential mismatch");
    }
}

void test_fpu_wrap(Vppc_ex_tb* tb, Rng& rng) {
    // 1. 250,000 FPU arithmetic/compare/move/select/fres/frsqrte vectors vs DSPPC604_fpu
    const uint64_t NFPU = 250000;
    for (uint64_t i = 0; i < NFPU; i++) {
        uint8_t op     = static_cast<uint8_t>(i % 20);
        uint32_t r     = rng.next32();
        bool single    = (op == FPU_RES) ? true :
                         (op <= FPU_NMSUB) ? ((r & 1) != 0) : false;
        bool rc        = (r >> 1) & 1;
        uint32_t fpscr = (r & 0x000000FFu); // RN[1:0], NI[2], XE..VE[3..7]
        // Also randomize pre-existing sticky bits cleanly (maintaining valid VX/FEX summaries)
        if ((r >> 8) & 1) fpscr |= (rng.next32() & 0x80000000u);
        uint64_t a = gen_fp64(rng);
        uint64_t b = gen_fp64(rng);
        uint64_t c = gen_fp64(rng);
        run_fpu_one(tb, op, single, rc, a, b, c, fpscr);
    }
    g_total_vectors += NFPU;
    std::printf("[PASS] ppc604_fpu_wrap (FPU pipe): %llu differential vectors vs DSPPC604_fpu\n",
                (unsigned long long)NFPU);

    // 2. 50,000 FPSCR direct ops vs DSPPC604_fpscr
    const uint64_t NFSYS = 50000;
    static const uint8_t kFsysOps[] = { SYS_MTFSF, SYS_MTFSFI, SYS_MTFSB0, SYS_MTFSB1, SYS_MCRFS };
    for (uint64_t i = 0; i < NFSYS; i++) {
        uint8_t op = kFsysOps[i % 5];
        uint32_t insn  = rng.next32();
        uint32_t fpscr = rng.next32() & 0xFFFFF7FFu;
        uint32_t frb   = rng.next32();
        tb->fsys_valid    = 1;
        tb->fsys_op       = op;
        tb->fsys_insn     = insn;
        tb->fsys_fpscr_in = fpscr;
        tb->fsys_frb_lo   = frb;
        tb->eval();
        uint32_t exp_fpscr = tb->ref_fsys_fpscr_out;
        uint8_t  exp_cr    = tb->ref_fsys_cr_out;
        tick(tb); // cycle 0: input reg
        tb->fsys_valid = 0;
        tick(tb); // cycle 1: output reg
        if (!tb->dut_fsys_resp_valid ||
            tb->dut_fsys_fpscr_out != exp_fpscr ||
            tb->dut_fsys_cr_out    != exp_cr ||
            tb->dut_fsys_fex_out   != ((exp_fpscr >> 30) & 1)) {
            fail("FPSCR registered wrapper mismatch");
        }
    }
    g_total_vectors += NFSYS;
    std::printf("[PASS] ppc604_fpu_wrap (FPSCR): %llu differential vectors vs DSPPC604_fpscr\n",
                (unsigned long long)NFSYS);

    // 3. 100,000 lfs single-to-double vectors (all denormal bit positions + random)
    const uint64_t NLFS = 100000;
    for (uint64_t i = 0; i < NLFS; i++) {
        uint32_t w;
        if (i < 46) {
            // Every single denormal leading-one bit position (+ and -)
            w = ((i & 1) ? 0x80000000u : 0u) | (1u << (i >> 1));
        } else if (i < 1000) {
            w = ((rng.next32() & 1) ? 0x80000000u : 0u) | (rng.next32() & 0x007FFFFFu); // denormal
        } else {
            w = rng.next32();
        }
        tb->lfs_valid_i = 1;
        tb->lfs_word_i  = w;
        tb->eval();
        uint64_t exp_d   = tb->ref_lfs_double_o;
        uint8_t  exp_cls = tb->ref_lfs_cls_o;
        bool     exp_den = ((w & 0x7F800000u) == 0) && ((w & 0x007FFFFFu) != 0);
        tick(tb);
        tb->lfs_valid_i = 0;
        tick(tb);
        if (!tb->dut_lfs_valid_o || tb->dut_lfs_double_o != exp_d ||
            tb->dut_lfs_cls_o != exp_cls || tb->dut_lfs_is_den_o != exp_den) {
            std::fprintf(stderr, "LFS mismatch w=%08x dut=%016llx ref=%016llx\n",
                         w, (unsigned long long)tb->dut_lfs_double_o, (unsigned long long)exp_d);
            fail("LFS converter mismatch");
        }
    }
    g_total_vectors += NLFS;
    std::printf("[PASS] ppc604_fpu_wrap (lfs denormal): %llu differential vectors\n",
                (unsigned long long)NLFS);

    // 4. 100,000 stfs double-to-single vectors (including exponents 850..920)
    const uint64_t NSTFS = 100000;
    for (uint64_t i = 0; i < NSTFS; i++) {
        uint64_t d;
        if (i < 20000) {
            uint64_t sign = (rng.next32() & 1) ? (1ULL << 63) : 0ULL;
            uint64_t exp  = 850 + (i % 70);
            uint64_t frac = rng.next64() & ((1ULL << 52) - 1);
            d = sign | (exp << 52) | frac;
        } else {
            d = gen_fp64(rng);
        }
        tb->stfs_valid_i  = 1;
        tb->stfs_double_i = d;
        tb->eval();
        uint32_t exp_w = tb->ref_stfs_word_o;
        tick(tb);
        tb->stfs_valid_i = 0;
        tick(tb);
        if (!tb->dut_stfs_valid_o || tb->dut_stfs_word_o != exp_w) {
            std::fprintf(stderr, "STFS mismatch d=%016llx dut=%08x ref=%08x\n",
                         (unsigned long long)d, tb->dut_stfs_word_o, exp_w);
            fail("STFS converter mismatch");
        }
    }
    g_total_vectors += NSTFS;
    std::printf("[PASS] ppc604_fpu_wrap (stfs subnormal): %llu differential vectors\n",
                (unsigned long long)NSTFS);

    // 5. 8-entry in-order FP Completion Queue (CQ) stress + sticky FPSCR merge + flush
    // Push 6 mixed ops into CQ (including fdiv, fadd, fmul, fmr) without draining,
    // verify busy bitmap and strict in-order retirement with live arch_fpscr_in merging.
    tb->fpu_flush = 1;
    tick(tb);
    tb->fpu_flush = 0;
    tb->cq_pop_ready = 0;
    tb->cq_arch_fpscr_in = 0;

    struct CqExpect { uint32_t pc; uint8_t frd; uint64_t res; };
    std::vector<CqExpect> cq_exp = {
        {0x1000, 1, 0x4008000000000000ULL}, // 1.0 + 2.0 = 3.0
        {0x1004, 2, 0x4018000000000000ULL}, // 3.0 * 2.0 = 6.0
        {0x1008, 3, 0x3FD5555555555555ULL}, // 1.0 / 3.0 (sets XX + FX)
        {0x100C, 4, 0xBFF0000000000000ULL}, // fneg(1.0) = -1.0
    };
    const uint8_t  cq_ops[4] = { FPU_ADD, FPU_MUL, FPU_DIV, FPU_NEG };
    const uint64_t cq_a[4]   = { 0x3FF0000000000000ULL, 0x4008000000000000ULL, 0x3FF0000000000000ULL, 0 };
    const uint64_t cq_b[4]   = { 0x4000000000000000ULL, 0,                     0x4008000000000000ULL, 0x3FF0000000000000ULL };
    const uint64_t cq_c[4]   = { 0,                     0x4000000000000000ULL, 0,                     0 };

    for (int k = 0; k < 4; k++) {
        tb->fpu_req_valid    = 1;
        tb->fpu_req_cq_push  = 1;
        tb->fpu_req_pc       = cq_exp[k].pc;
        tb->fpu_req_insn     = 0xFC000000u + k;
        tb->fpu_req_frd      = cq_exp[k].frd;
        tb->fpu_req_frd_wr   = 1;
        tb->fpu_req_fpscr_wr = (cq_ops[k] != FPU_NEG);
        tb->fpu_req_cr_wr    = 0;
        tb->fpu_req_cr_fld   = 1;
        tb->fpu_ctl_op       = cq_ops[k];
        tb->fpu_ctl_single   = 0;
        tb->fpu_ctl_rc       = 0;
        tb->fpu_a            = cq_a[k];
        tb->fpu_b            = cq_b[k];
        tb->fpu_c            = cq_c[k];
        tb->fpu_fpscr_in     = 0;
        int guard = 0;
        while (true) {
            tb->eval();
            bool fire = tb->dut_fpu_req_ready;
            tick(tb);
            if (fire) break;
            if (++guard > 100) fail("CQ push timeout");
        }
        tb->fpu_req_valid = 0;
    }

    // Drain in order with live arch_fpscr_in update
    uint32_t arch_fpscr = 0;
    int popped = 0;
    for (int cyc = 0; cyc < 200 && popped < 4; cyc++) {
        tb->cq_arch_fpscr_in = arch_fpscr;
        tb->cq_pop_ready = 1;
        tb->eval();
        if (tb->cq_pop_valid) {
            if (tb->cq_pop_pc != cq_exp[popped].pc ||
                tb->cq_pop_frd != cq_exp[popped].frd ||
                tb->cq_pop_result != cq_exp[popped].res ||
                !tb->cq_pop_frd_we) {
                std::fprintf(stderr, "CQ pop %d mismatch pc=%x frd=%u res=%016llx\n",
                             popped, tb->cq_pop_pc, tb->cq_pop_frd, (unsigned long long)tb->cq_pop_result);
                fail("CQ pop order/result mismatch");
            }
            if (tb->cq_pop_fpscr_wr) arch_fpscr = tb->cq_pop_fpscr_out;
            popped++;
        }
        tick(tb);
    }
    if (popped != 4) fail("CQ failed to pop all 4 entries");
    // Entry 2 (1.0 / 3.0) must have set XX (bit 25) and FX (bit 31) in arch_fpscr
    if ((arch_fpscr & 0x82000000u) != 0x82000000u)
        fail("CQ FPSCR sticky FX/XX merge failed");
    if (!tb->cq_empty || tb->cq_fpr_busy != 0)
        fail("CQ not empty after drain");

    // Back-to-back 2-entry fpscr_wr=1 CQ drain test (checks 1-cycle FPSCR bypass & cq_fpr_busy)
    tb->cq_pop_ready = 0;
    tb->cq_arch_fpscr_in = 0;
    // Entry 0: 1.0 / 0.0 -> sets ZX (bit 26) + FX (bit 31), frd=10
    // Entry 1: 1.0 / 3.0 -> sets XX (bit 25) + FX (bit 31), frd=11
    const uint64_t b2b_a[2]   = { 0x3FF0000000000000ULL, 0x3FF0000000000000ULL };
    const uint64_t b2b_b[2]   = { 0x0000000000000000ULL, 0x4008000000000000ULL };
    const uint8_t  b2b_frd[2] = { 10, 11 };
    for (int k = 0; k < 2; k++) {
        tb->fpu_req_valid    = 1;
        tb->fpu_req_cq_push  = 1;
        tb->fpu_req_pc       = 0x2000u + 4u * k;
        tb->fpu_req_insn     = 0xFC000010u + k;
        tb->fpu_req_frd      = b2b_frd[k];
        tb->fpu_req_frd_wr   = 1;
        tb->fpu_req_fpscr_wr = 1;
        tb->fpu_req_cr_wr    = 0;
        tb->fpu_ctl_op       = FPU_DIV;
        tb->fpu_ctl_single   = 0;
        tb->fpu_ctl_rc       = 0;
        tb->fpu_a            = b2b_a[k];
        tb->fpu_b            = b2b_b[k];
        tb->fpu_c            = 0;
        tb->fpu_fpscr_in     = 0;
        int guard = 0;
        while (true) {
            tb->eval();
            bool fire = tb->dut_fpu_req_ready;
            tick(tb);
            if (fire) break;
            if (++guard > 100) fail("CQ b2b push timeout");
        }
        tb->fpu_req_valid = 0;
    }
    // Wait with cq_pop_ready=0 until Entry 0 sits in cq_pop_valid AND Entry 1 is ready in CQ
    for (int cyc = 0; cyc < 80; cyc++) tick(tb);
    tb->eval();
    if (!tb->cq_pop_valid || tb->cq_pop_frd != 10)
        fail("CQ b2b Entry 0 not staged in cq_pop_valid");
    if ((tb->cq_fpr_busy & ((1u << 10) | (1u << 11))) != ((1u << 10) | (1u << 11)))
        fail("CQ b2b cq_fpr_busy dropped uncommitted cq_pop_frd early");

    // Drain both back-to-back on consecutive cycles with WB updating arch_fpscr_in on tick()
    uint32_t b2b_arch = 0;
    tb->cq_arch_fpscr_in = b2b_arch;
    tb->cq_pop_ready = 1;
    tb->eval();
    if ((tb->cq_pop_fpscr_out & 0x84000000u) != 0x84000000u)
        fail("CQ b2b Entry 0 missing FX|ZX");
    uint32_t next_arch = tb->cq_pop_fpscr_out;
    tick(tb); // WB commits Entry 0 while CQ simultaneously pops Entry 1
    b2b_arch = next_arch;
    tb->cq_arch_fpscr_in = b2b_arch;
    tb->eval();
    if (!tb->cq_pop_valid || tb->cq_pop_frd != 11)
        fail("CQ b2b Entry 1 did not pop back-to-back");
    if ((tb->cq_fpr_busy & (1u << 11)) == 0 || (tb->cq_fpr_busy & (1u << 10)) != 0)
        fail("CQ b2b cq_fpr_busy mismatch on Entry 1 cycle");
    if ((tb->cq_pop_fpscr_out & 0x86000000u) != 0x86000000u)
        fail("CQ b2b Entry 1 dropped Entry 0 sticky ZX bit");
    tick(tb);
    tb->eval();
    if (tb->cq_pop_valid || !tb->cq_empty || tb->cq_fpr_busy != 0)
        fail("CQ b2b not cleanly empty after 2nd pop");
    std::printf("[PASS] ppc604_fpu_wrap (8-entry CQ): in-order commit, back-to-back FPSCR bypass, busy bitmap verified\n");
}

uint32_t measure_fpu_direct_latency(Vppc_ex_tb* tb, uint8_t op, bool single,
                                    uint64_t a, uint64_t b, uint64_t c, uint32_t fpscr) {
    tb->fpu_flush          = 0;
    tb->fpu_req_cq_push    = 0;
    tb->fpu_ctl_op         = op;
    tb->fpu_ctl_single     = single;
    tb->fpu_ctl_rc         = 0;
    tb->fpu_a              = a;
    tb->fpu_b              = b;
    tb->fpu_c              = c;
    tb->fpu_fpscr_in       = fpscr;
    tb->fpu_req_valid      = 1;
    tb->fpu_resp_ready     = 0;
    tb->ref_fpu_req_valid  = 0;
    tb->ref_fpu_resp_ready = 0;

    tb->eval();
    if (!tb->dut_fpu_req_ready) fail("FPU not ready at start of latency check");
    tick(tb); // cycle 0 -> 1: request accepted
    tb->fpu_req_valid = 0;

    uint32_t lat = 0;
    for (uint32_t c_idx = 1; c_idx <= 64; c_idx++) {
        tb->eval();
        if (tb->dut_fpu_resp_valid) {
            lat = c_idx;
            tb->fpu_resp_ready = 1;
            tick(tb);
            tb->fpu_resp_ready = 0;
            break;
        }
        tick(tb);
    }
    if (lat == 0) fail("FPU latency check timed out");
    return lat;
}

uint32_t measure_fpu_cq_pop_latency(Vppc_ex_tb* tb, uint8_t op, bool single,
                                    uint64_t a, uint64_t b, uint64_t c, uint32_t fpscr) {
    tb->fpu_flush          = 0;
    tb->fpu_req_cq_push    = 1;
    tb->fpu_req_pc         = 0x3000;
    tb->fpu_req_insn       = 0xFC000000u;
    tb->fpu_req_frd        = 7;
    tb->fpu_req_frd_wr     = (op != FPU_CMPU && op != FPU_CMPO);
    tb->fpu_req_fpscr_wr   = !(op >= FPU_MR && op <= FPU_SEL);
    tb->fpu_req_cr_wr      = (op == FPU_CMPU || op == FPU_CMPO);
    tb->fpu_req_cr_fld     = 1;
    tb->fpu_ctl_op         = op;
    tb->fpu_ctl_single     = single;
    tb->fpu_ctl_rc         = 0;
    tb->fpu_a              = a;
    tb->fpu_b              = b;
    tb->fpu_c              = c;
    tb->fpu_fpscr_in       = fpscr;
    tb->cq_arch_fpscr_in   = fpscr;
    tb->fpu_req_valid      = 1;
    tb->fpu_resp_ready     = 0;
    tb->cq_pop_ready       = 0;
    tb->ref_fpu_req_valid  = 0;
    tb->ref_fpu_resp_ready = 0;

    tb->eval();
    if (!tb->dut_fpu_req_ready || !tb->cq_empty) fail("CQ not empty/ready at start of CQ latency check");
    tick(tb); // cycle 0 -> 1: request accepted into empty CQ
    tb->fpu_req_valid = 0;

    uint32_t lat = 0;
    for (uint32_t c_idx = 1; c_idx <= 64; c_idx++) {
        tb->eval();
        if (tb->cq_pop_valid) {
            lat = c_idx;
            tb->cq_pop_ready = 1;
            tick(tb);
            tb->cq_pop_ready = 0;
            break;
        }
        tick(tb);
    }
    if (lat == 0) fail("CQ pop latency check timed out");
    return lat;
}

uint32_t sw_fpscr_merge(uint32_t base_f, bool fpscr_wr, bool is_cmp,
                        uint32_t set_bits, bool fr, bool fi, bool fprf_we, uint8_t fprf) {
    if (!fpscr_wr) return base_f;
    constexpr uint32_t STICKY = 0x1FF80700u;
    constexpr uint32_t VX_ALL = 0x01F80700u;
    uint32_t m = base_f;
    if (!is_cmp) {
        m = (m & ~(3u << 17)) | ((uint32_t(fr) << 18) | (uint32_t(fi) << 17));
    }
    if (fprf_we) {
        uint8_t f5 = is_cmp ? uint8_t(((base_f >> 12) & 0x10u) | (fprf & 0x0Fu)) : (fprf & 0x1Fu);
        m = (m & ~(0x1Fu << 12)) | (uint32_t(f5) << 12);
    }
    if ((set_bits & ~base_f & STICKY) != 0) m |= 0x80000000u;
    m |= (set_bits & STICKY);
    bool vx = (m & VX_ALL) != 0;
    if (vx) m |= (1u << 29); else m &= ~(1u << 29);
    bool fex = (vx && ((m >> 7) & 1)) ||
               (((m >> 28) & 1) && ((m >> 6) & 1)) ||
               (((m >> 27) & 1) && ((m >> 5) & 1)) ||
               (((m >> 26) & 1) && ((m >> 4) & 1)) ||
               (((m >> 25) & 1) && ((m >> 3) & 1));
    if (fex) m |= (1u << 30); else m &= ~(1u << 30);
    return m;
}

void test_fpu_pipelined_latency_and_cq(Vppc_ex_tb* tb, Rng& rng) {
    // 1. Exact latency assertions (non-cancelling normal operands + close-cancellation check)
    const uint64_t v_a = 0x3FF8000000000000ULL; // 1.5   (exp = 0)
    const uint64_t v_b = 0x4040200000000000ULL; // 32.25 (exp = 5)
    const uint64_t v_c = 0x400A000000000000ULL; // 3.25  (exp = 1)
    const uint64_t v_close = 0x3FF8000010000000ULL; // close cancellation (~1.5)

    uint32_t lat_fmr   = measure_fpu_direct_latency(tb, FPU_MR,    false, v_a, v_b, v_c, 0);
    uint32_t lat_fneg  = measure_fpu_direct_latency(tb, FPU_NEG,   false, v_a, v_b, v_c, 0);
    uint32_t lat_fabs  = measure_fpu_direct_latency(tb, FPU_ABS,   false, v_a, v_b, v_c, 0);
    uint32_t lat_fnabs = measure_fpu_direct_latency(tb, FPU_NABS,  false, v_a, v_b, v_c, 0);
    uint32_t lat_fsel  = measure_fpu_direct_latency(tb, FPU_SEL,   false, v_a, v_b, v_c, 0);
    uint32_t lat_fcmpu = measure_fpu_direct_latency(tb, FPU_CMPU,  false, v_a, v_b, v_c, 0);
    uint32_t lat_fcmpo = measure_fpu_direct_latency(tb, FPU_CMPO,  false, v_a, v_b, v_c, 0);

    if (lat_fmr > 2 || lat_fneg > 2 || lat_fabs > 2 || lat_fnabs > 2 ||
        lat_fsel > 2 || lat_fcmpu > 2 || lat_fcmpo > 2) {
        std::fprintf(stderr, "Fast-path latency > 2 cyc: fmr=%u fsel=%u fcmpu=%u fcmpo=%u\n",
                     lat_fmr, lat_fsel, lat_fcmpu, lat_fcmpo);
        fail("Fast-path fmr/fsel/fcmp latency exceeded 2 cycles");
    }

    uint32_t lat_fmul   = measure_fpu_direct_latency(tb, FPU_MUL,   false, v_a, v_b, v_c, 0);
    uint32_t lat_frsp   = measure_fpu_direct_latency(tb, FPU_RSP,   false, v_a, v_b, v_c, 0);
    uint32_t lat_fadd   = measure_fpu_direct_latency(tb, FPU_ADD,   false, v_a, v_b, v_c, 0);
    uint32_t lat_fsub   = measure_fpu_direct_latency(tb, FPU_SUB,   false, v_a, v_b, v_c, 0);
    uint32_t lat_fsub_p = measure_fpu_direct_latency(tb, FPU_SUB,   false, v_b, v_a, v_c, 0);
    uint32_t lat_fmadd  = measure_fpu_direct_latency(tb, FPU_MADD,  false, v_a, v_b, v_c, 0);
    uint32_t lat_fmsub  = measure_fpu_direct_latency(tb, FPU_MSUB,  false, v_a, v_b, v_c, 0);
    uint32_t lat_fnmadd = measure_fpu_direct_latency(tb, FPU_NMADD, false, v_a, v_b, v_c, 0);
    uint32_t lat_fnmsub = measure_fpu_direct_latency(tb, FPU_NMSUB, false, v_a, v_b, v_c, 0);
    uint32_t lat_cancel = measure_fpu_direct_latency(tb, FPU_SUB,   false, v_a, v_close, v_c, 0);

    uint32_t cql_fmr    = measure_fpu_cq_pop_latency(tb, FPU_MR,    false, v_a, v_b, v_c, 0);
    uint32_t cql_fmul   = measure_fpu_cq_pop_latency(tb, FPU_MUL,   false, v_a, v_b, v_c, 0);
    uint32_t cql_fadd   = measure_fpu_cq_pop_latency(tb, FPU_ADD,   false, v_a, v_b, v_c, 0);
    uint32_t cql_fsub_p = measure_fpu_cq_pop_latency(tb, FPU_SUB,   false, v_b, v_a, v_c, 0);
    uint32_t cql_fsub_z = measure_fpu_cq_pop_latency(tb, FPU_SUB,   false, v_a, v_b, v_c, 0);
    uint32_t cql_fmadd  = measure_fpu_cq_pop_latency(tb, FPU_MADD,  false, v_a, v_b, v_c, 0);

    if (lat_fmul > 5 || lat_frsp > 5 || lat_fadd > 5 || lat_fsub_p > 5 || lat_fsub > 6 ||
        lat_fmadd > 6 || lat_fmsub > 7 || lat_fnmadd > 6 || lat_fnmsub > 7 || lat_cancel > 8 ||
        cql_fmr != lat_fmr + 1 || cql_fmul != lat_fmul + 1 || cql_fadd != lat_fadd + 1 ||
        cql_fsub_p != lat_fsub_p + 1 || cql_fsub_z != lat_fsub + 1 || cql_fmadd != lat_fmadd + 1) {
        std::fprintf(stderr,
                     "Arith/CQ latency exceeded target: dir(fmul=%u fadd=%u fsub=%u/%u fmadd=%u cancel=%u) cq(fmr=%u fmul=%u fadd=%u fsub=%u/%u fmadd=%u)\n",
                     lat_fmul, lat_fadd, lat_fsub_p, lat_fsub, lat_fmadd, lat_cancel,
                     cql_fmr, cql_fmul, cql_fadd, cql_fsub_p, cql_fsub_z, cql_fmadd);
        fail("Arithmetic or empty-CQ pop latency exceeded target");
    }

    // 2. Pipelined CQ Initiation Interval (II) & Multi-In-Flight Concurrency checks
    auto measure_stream_ii = [&](uint8_t op, int n_ops, uint32_t& first_ii, uint32_t& max_ii,
                                 double& avg_ii, uint32_t& max_cq_cnt) {
        tb->fpu_flush = 1;
        tick(tb);
        tb->fpu_flush = 0;
        tb->cq_arch_fpscr_in = 0;
        tb->cq_pop_ready = 1;

        std::vector<uint32_t> fire_cyc;
        fire_cyc.reserve(n_ops);
        int issued = 0, retired = 0;
        max_cq_cnt = 0;

        for (uint32_t cyc = 0; cyc < 400 && retired < n_ops; cyc++) {
            tb->fpu_req_valid    = (issued < n_ops) ? 1 : 0;
            tb->fpu_req_cq_push  = 1;
            tb->fpu_req_pc       = 0x4000u + 4u * issued;
            tb->fpu_req_insn     = 0xFC000100u + issued;
            tb->fpu_req_frd      = issued & 31;
            tb->fpu_req_frd_wr   = (op != FPU_CMPU && op != FPU_CMPO);
            tb->fpu_req_fpscr_wr = (op < FPU_MR || op >= FPU_RES);
            tb->fpu_req_cr_wr    = 0;
            tb->fpu_req_cr_fld   = 1;
            tb->fpu_ctl_op       = op;
            tb->fpu_ctl_single   = 0;
            tb->fpu_ctl_rc       = 0;
            tb->fpu_a            = v_a;
            tb->fpu_b            = v_b;
            tb->fpu_c            = v_c;
            tb->fpu_fpscr_in     = 0;

            tb->eval();
            if (tb->cq_count > max_cq_cnt) max_cq_cnt = tb->cq_count;
            bool fire = tb->fpu_req_valid && tb->dut_fpu_req_ready;
            bool pop  = tb->cq_pop_valid && tb->cq_pop_ready;
            if (fire) {
                fire_cyc.push_back(cyc);
                issued++;
            }
            if (pop) {
                if (tb->cq_pop_fpscr_wr) tb->cq_arch_fpscr_in = tb->cq_pop_fpscr_out;
                retired++;
            }
            tick(tb);
        }
        tb->fpu_req_valid = 0;
        if (issued != n_ops || retired != n_ops) fail("CQ stream II test did not finish");
        first_ii = fire_cyc[1] - fire_cyc[0];
        max_ii = 0;
        for (int i = 1; i < n_ops; i++) {
            uint32_t d = fire_cyc[i] - fire_cyc[i - 1];
            if (d > max_ii) max_ii = d;
        }
        avg_ii = double(fire_cyc[n_ops - 1] - fire_cyc[0]) / double(n_ops - 1);
    };

    uint32_t fmadd_ii1 = 0, fmadd_iimax = 0, fmadd_maxcnt = 0;
    double   fmadd_iiavg = 0.0;
    measure_stream_ii(FPU_MADD, 32, fmadd_ii1, fmadd_iimax, fmadd_iiavg, fmadd_maxcnt);
    if (fmadd_ii1 > 4 || fmadd_iimax > 4 || fmadd_maxcnt < 2) {
        std::fprintf(stderr, "fmadd II failed: ii1=%u iimax=%u avg=%.2f max_cq_cnt=%u\n",
                     fmadd_ii1, fmadd_iimax, fmadd_iiavg, fmadd_maxcnt);
        fail("fmadd initiation interval > 4 cycles or failed multi-in-flight overlap");
    }

    uint32_t fmul_ii1 = 0, fmul_iimax = 0, fmul_maxcnt = 0;
    double   fmul_iiavg = 0.0;
    measure_stream_ii(FPU_MUL, 32, fmul_ii1, fmul_iimax, fmul_iiavg, fmul_maxcnt);
    if (fmul_iimax > 3 || fmul_maxcnt < 2)
        fail("fmul initiation interval > 3 cycles or failed multi-in-flight overlap");

    uint32_t fadd_ii1 = 0, fadd_iimax = 0, fadd_maxcnt = 0;
    double   fadd_iiavg = 0.0;
    measure_stream_ii(FPU_ADD, 32, fadd_ii1, fadd_iimax, fadd_iiavg, fadd_maxcnt);
    if (fadd_ii1 > 2 || fadd_iimax > 3 || fadd_maxcnt < 2)
        fail("fadd initiation interval > 3 cycles or first-II > 2");

    uint32_t fsel_ii1 = 0, fsel_iimax = 0, fsel_maxcnt = 0;
    double   fsel_iiavg = 0.0;
    measure_stream_ii(FPU_SEL, 32, fsel_ii1, fsel_iimax, fsel_iiavg, fsel_maxcnt);
    if (fsel_iimax > 2)
        fail("fsel initiation interval > 2 cycles");

    uint32_t fcmp_ii1 = 0, fcmp_iimax = 0, fcmp_maxcnt = 0;
    double   fcmp_iiavg = 0.0;
    measure_stream_ii(FPU_CMPO, 32, fcmp_ii1, fcmp_iimax, fcmp_iiavg, fcmp_maxcnt);
    if (fcmp_iimax > 2)
        fail("fcmpo initiation interval > 2 cycles");

    std::printf("[PASS] ppc604_fpu_wrap latency & II: fmr/fsel/fcmp=%u/%u/%u cyc (cq=%u, II=%.2f), fmul=%u cyc (cq=%u, II=%.2f), fadd=%u cyc (cq=%u, first-II=%u, II=%.2f), fsub=%u/%u cyc, fmadd=%u cyc (cq=%u, II=%.2f, max_inflight=%u)\n",
                lat_fmr, lat_fsel, lat_fcmpu, cql_fmr, fsel_iiavg,
                lat_fmul, cql_fmul, fmul_iiavg,
                lat_fadd, cql_fadd, fadd_ii1, fadd_iiavg,
                lat_fsub_p, lat_fsub,
                lat_fmadd, cql_fmadd, fmadd_iiavg, fmadd_maxcnt);

    // 3. 50,000-vector randomized multi-in-flight pipelined CQ stress vs DSPPC604_fpu
    struct CqRefVec {
        uint8_t  op;
        bool     single, rc, frd_wr, fpscr_wr, cr_wr;
        uint8_t  frd, cr_fld;
        uint32_t pc, insn;
        uint64_t a, b, c;
        uint64_t exp_res;
        bool     exp_we;
        uint32_t exp_set;
        bool     exp_fr, exp_fi, exp_fprf_we;
        uint8_t  exp_fprf;
        bool     exp_cmp;
    };

    const int NBATCH = 2500;
    const int BSIZE  = 20;
    for (int batch = 0; batch < NBATCH; batch++) {
        uint32_t mode_fpscr = rng.next32() & 0x000000FFu; // RN, NI, VE..XE
        std::vector<CqRefVec> vecs(BSIZE);

        // Step A: Collect golden per-op effects from DSPPC604_fpu
        tb->fpu_req_valid = 0;
        tb->cq_pop_ready  = 0;
        for (int k = 0; k < BSIZE; k++) {
            CqRefVec& v = vecs[k];
            uint32_t r  = rng.next32();
            v.op        = static_cast<uint8_t>(r % 20);
            v.single    = (v.op == FPU_RES) ? true : ((v.op <= FPU_NMSUB) ? (((r >> 5) & 1) != 0) : false);
            v.rc        = ((r >> 6) & 1) != 0;
            v.frd       = (r >> 7) & 31;
            v.frd_wr    = (v.op != FPU_CMPU && v.op != FPU_CMPO);
            v.fpscr_wr  = !(v.op >= FPU_MR && v.op <= FPU_SEL);
            v.cr_wr     = (v.op == FPU_CMPU || v.op == FPU_CMPO) || v.rc;
            v.cr_fld    = (v.op == FPU_CMPU || v.op == FPU_CMPO) ? ((r >> 12) & 7) : 1;
            v.pc        = 0x80000000u + uint32_t(batch * BSIZE + k) * 4u;
            v.insn      = 0xFC000000u ^ r;
            v.a         = gen_fp64(rng);
            v.b         = gen_fp64(rng);
            v.c         = gen_fp64(rng);

            tb->fpu_ctl_op         = v.op;
            tb->fpu_ctl_single     = v.single;
            tb->fpu_ctl_rc         = v.rc;
            tb->fpu_a              = v.a;
            tb->fpu_b              = v.b;
            tb->fpu_c              = v.c;
            tb->fpu_fpscr_in       = mode_fpscr;
            tb->ref_fpu_req_valid  = 1;
            tb->ref_fpu_resp_ready = 0;

            bool is_ref_simple = (v.op >= FPU_MR && v.op <= FPU_SEL);
            bool got = false;
            for (int c_idx = 0; c_idx < 80; c_idx++) {
                tb->eval();
                bool r_fire = tb->ref_fpu_req_valid && tb->ref_fpu_req_ready;
                if (tb->ref_fpu_resp_valid) {
                    got           = true;
                    v.exp_res     = tb->ref_fpu_result;
                    v.exp_we      = tb->ref_fpu_result_we;
                    v.exp_set     = tb->ref_fpu_set_out;
                    v.exp_fr      = tb->ref_fpu_fr_out;
                    v.exp_fi      = tb->ref_fpu_fi_out;
                    v.exp_fprf_we = tb->ref_fpu_fprf_we_out;
                    v.exp_fprf    = tb->ref_fpu_fprf_out;
                    v.exp_cmp     = tb->ref_fpu_cmp_out;
                    tb->ref_fpu_resp_ready = 1;
                }
                tick(tb);
                if (r_fire && !is_ref_simple) tb->ref_fpu_req_valid = 0;
                if (got) {
                    tb->ref_fpu_resp_ready = 0;
                    tb->ref_fpu_req_valid  = 0;
                    break;
                }
            }
            if (!got) fail("Reference FPU timeout during CQ stress setup");
        }

        // Step B: Stream all BSIZE ops concurrently into DUT CQ with random backpressure
        uint32_t arch_fpscr = mode_fpscr | (rng.next32() & 0x1FF9F700u);
        // Normalize initial VX / FEX summary bits on arch_fpscr
        arch_fpscr = sw_fpscr_merge(arch_fpscr, true, true, 0, false, false, false, 0);
        if ((rng.next32() & 1) != 0) arch_fpscr |= 0x80000000u;

        int issued = 0, retired = 0;
        for (int cyc = 0; cyc < 2500 && retired < BSIZE; cyc++) {
            bool pop_rdy = ((rng.next32() & 3) != 0); // 75% pop ready, 25% stall
            tb->cq_pop_ready     = pop_rdy;
            tb->cq_arch_fpscr_in = arch_fpscr;

            if (issued < BSIZE) {
                const CqRefVec& iv = vecs[issued];
                tb->fpu_req_valid    = 1;
                tb->fpu_req_cq_push  = 1;
                tb->fpu_req_pc       = iv.pc;
                tb->fpu_req_insn     = iv.insn;
                tb->fpu_req_frd      = iv.frd;
                tb->fpu_req_frd_wr   = iv.frd_wr;
                tb->fpu_req_fpscr_wr = iv.fpscr_wr;
                tb->fpu_req_cr_wr    = iv.cr_wr;
                tb->fpu_req_cr_fld   = iv.cr_fld;
                tb->fpu_ctl_op       = iv.op;
                tb->fpu_ctl_single   = iv.single;
                tb->fpu_ctl_rc       = iv.rc;
                tb->fpu_a            = iv.a;
                tb->fpu_b            = iv.b;
                tb->fpu_c            = iv.c;
                tb->fpu_fpscr_in     = mode_fpscr;
            } else {
                tb->fpu_req_valid = 0;
            }

            tb->eval();

            uint32_t exp_cnt = static_cast<uint32_t>(issued - retired);
            if (tb->cq_count != exp_cnt || tb->cq_empty != (exp_cnt == 0)) {
                std::fprintf(stderr, "CQ count/empty mismatch batch=%d cyc=%d got_cnt=%u exp_cnt=%u empty=%d\n",
                             batch, cyc, tb->cq_count, exp_cnt, tb->cq_empty);
                fail("CQ count/empty invariant violated");
            }

            // Verify cq_fpr_busy covers every unretired frd_wr op (allowing head in cq_pop_valid with exp_we==0)
            uint32_t req_busy_must = 0, req_busy_may = 0;
            for (int u = retired; u < issued; u++) {
                if (vecs[u].frd_wr) {
                    req_busy_may |= (1u << vecs[u].frd);
                    if (!(u == retired && tb->cq_pop_valid && !vecs[u].exp_we))
                        req_busy_must |= (1u << vecs[u].frd);
                }
            }
            if ((tb->cq_fpr_busy & req_busy_must) != req_busy_must ||
                (tb->cq_fpr_busy & ~req_busy_may) != 0) {
                std::fprintf(stderr, "CQ busy bitmap mismatch batch=%d got=%08x must=%08x may=%08x\n",
                             batch, tb->cq_fpr_busy, req_busy_must, req_busy_may);
                fail("CQ busy bitmap invariant violated");
            }

            bool d_fire = tb->fpu_req_valid && tb->dut_fpu_req_ready;
            bool d_pop  = tb->cq_pop_valid && pop_rdy;
            uint32_t next_arch_fpscr = arch_fpscr;

            if (d_pop) {
                const CqRefVec& rv = vecs[retired];
                uint32_t exp_fpscr = sw_fpscr_merge(arch_fpscr, rv.fpscr_wr, rv.exp_cmp,
                                                    rv.exp_set, rv.exp_fr, rv.exp_fi,
                                                    rv.exp_fprf_we, rv.exp_fprf);
                uint8_t exp_cr  = rv.exp_cmp ? (rv.exp_fprf & 0xFu) : uint8_t((exp_fpscr >> 28) & 0xFu);
                bool    exp_fex = ((exp_fpscr >> 30) & 1u) != 0;
                bool    exp_fwe = rv.frd_wr && rv.exp_we;

                if (tb->cq_pop_pc        != rv.pc ||
                    tb->cq_pop_insn      != rv.insn ||
                    tb->cq_pop_frd       != rv.frd ||
                    tb->cq_pop_frd_we    != exp_fwe ||
                    tb->cq_pop_fpscr_wr  != rv.fpscr_wr ||
                    tb->cq_pop_cr_wr     != rv.cr_wr ||
                    tb->cq_pop_cr_fld    != rv.cr_fld ||
                    tb->cq_pop_result    != rv.exp_res ||
                    tb->cq_pop_fpscr_out != exp_fpscr ||
                    tb->cq_pop_cr_out    != exp_cr ||
                    tb->cq_pop_fex       != exp_fex) {
                    std::fprintf(stderr,
                        "CQ stream mismatch batch=%d idx=%d op=%u sgl=%d\n"
                        "  DUT: res=%016llx fwe=%d fpscr=%08x cr=%x fex=%d\n"
                        "  EXP: res=%016llx fwe=%d fpscr=%08x cr=%x fex=%d\n",
                        batch, retired, rv.op, rv.single,
                        (unsigned long long)tb->cq_pop_result, tb->cq_pop_frd_we, tb->cq_pop_fpscr_out, tb->cq_pop_cr_out, tb->cq_pop_fex,
                        (unsigned long long)rv.exp_res, exp_fwe, exp_fpscr, exp_cr, exp_fex);
                    fail("Multi-in-flight CQ retirement mismatch");
                }
                if (rv.fpscr_wr) next_arch_fpscr = exp_fpscr;
            }

            tick(tb);
            if (d_fire) issued++;
            if (d_pop) {
                retired++;
                arch_fpscr = next_arch_fpscr;
            }
        }
        tb->fpu_req_valid = 0;
        if (retired != BSIZE) fail("Multi-in-flight CQ batch timed out");
        tb->eval();
        if (!tb->cq_empty || tb->cq_count != 0 || tb->cq_fpr_busy != 0 || tb->cq_pop_valid)
            fail("CQ not empty at end of stress batch");

        // Periodically test mid-flight flush recovery with multiple ops concurrently in-flight
        if ((batch & 63) == 0) {
            tb->cq_pop_ready = 0;
            for (int m = 0; m < 4; m++) {
                tb->fpu_req_valid   = 1;
                tb->fpu_req_cq_push = 1;
                tb->fpu_req_frd     = m + 1;
                tb->fpu_req_frd_wr  = 1;
                tb->fpu_ctl_op      = (m & 1) ? FPU_MADD : FPU_DIV;
                tb->fpu_a           = v_a;
                tb->fpu_b           = v_b;
                tb->fpu_c           = v_c;
                for (int w = 0; w < 10; w++) {
                    tb->eval();
                    bool f = tb->dut_fpu_req_ready;
                    tick(tb);
                    if (f) break;
                }
            }
            tb->fpu_req_valid = 0;
            tb->fpu_flush = 1;
            tick(tb);
            tb->fpu_flush = 0;
            tb->eval();
            if (!tb->cq_empty || tb->cq_count != 0 || tb->cq_fpr_busy != 0 ||
                tb->cq_pop_valid || !tb->dut_fpu_req_ready)
                fail("Multi-in-flight CQ flush recovery failed");
        }
    }
    std::printf("[PASS] ppc604_fpu_wrap (pipelined multi-in-flight CQ stress): %d randomized vectors + mid-flight flush verified\n",
                NBATCH * BSIZE);
}

void wb_reset_mode(Vppc_ex_tb* tb, bool mode_604e, uint8_t pll_cfg) {
    clear_wb_inputs(tb);
    tb->wb_reset        = 1;
    tb->wb_reset_pc     = 0xFFF00100u;
    tb->wb_mode_604e    = mode_604e;
    tb->wb_hid1_pll_cfg = pll_cfg;
    tick(tb);
    tb->wb_reset = 0;
    tb->eval();
}

void wb_mtspr(Vppc_ex_tb* tb, uint16_t spr, uint32_t val, uint32_t pc = 0x1000) {
    clear_wb_inputs(tb);
    tb->wb_valid  = 1;
    tb->wb_pc     = pc;
    tb->wb_next_pc = pc + 4;
    tb->wb_is_sys = 1;
    tb->wb_sys_op = SYS_MTSPR;
    tb->wb_spr    = spr;
    tb->wb_op_a   = val;
    tick(tb);
    clear_wb_inputs(tb);
}

uint32_t wb_mfspr(Vppc_ex_tb* tb, uint16_t spr) {
    clear_wb_inputs(tb);
    tb->wb_valid  = 1;
    tb->wb_is_sys = 1;
    tb->wb_sys_op = SYS_MFSPR;
    tb->wb_spr    = spr;
    tb->eval();
    return tb->wb_sys_rdata;
}

void wb_mtmsr(Vppc_ex_tb* tb, uint32_t val, uint32_t pc = 0x1000) {
    clear_wb_inputs(tb);
    tb->wb_valid  = 1;
    tb->wb_pc     = pc;
    tb->wb_next_pc = pc + 4;
    tb->wb_is_sys = 1;
    tb->wb_sys_op = SYS_MTMSR;
    tb->wb_op_a   = val;
    tick(tb);
    clear_wb_inputs(tb);
}

void test_spr_pmu_wb(Vppc_ex_tb* tb) {
    // ---- Test 1: MPC604 mode identity & SPR legality ----
    wb_reset_mode(tb, false, 0x4);
    if (tb->wb_pvr_o != 0x00040303u) fail("604 PVR mismatch");
    if (tb->wb_msr_o != 0x00000040u) fail("604 reset MSR mismatch");
    if (wb_mfspr(tb, 287) != 0x00040303u) fail("604 mfspr PVR mismatch");

    // 604e-only SPRs (HID1=1009, MMCR1=956, PMC3=957, PMC4=958, UPMC1=937) MUST be illegal in 604 mode
    for (uint16_t s : {uint16_t(956), uint16_t(957), uint16_t(958), uint16_t(1009), uint16_t(937)}) {
        wb_mfspr(tb, s);
        if (!tb->wb_spr_illegal || !tb->wb_exc_taken || tb->wb_exc_vector != 0x0700)
            fail("604e-only SPR did not trap as illegal in 604 mode");
    }

    // ---- Test 2: MPC604e mode PVR, live HID1 PLL ratio, MMCR1, PMC3/4, UPMU aliases ----
    wb_reset_mode(tb, true, 0xC); // 1.5:1 ratio
    if (tb->wb_pvr_o != 0x00090204u) fail("604e PVR mismatch");
    if (wb_mfspr(tb, 287) != 0x00090204u) fail("604e mfspr PVR mismatch");
    if (wb_mfspr(tb, 1009) != 0xC0000000u || tb->wb_spr_illegal) fail("604e HID1 initial ratio mismatch");
    tb->wb_hid1_pll_cfg = 0x4; // live PLL change to 2:1
    if (wb_mfspr(tb, 1009) != 0x40000000u) fail("604e HID1 live PLL update mismatch");

    // User read-only PMU aliases (936..943): readable, mtspr illegal
    wb_mtspr(tb, 956, 0xFFFFFFFFu); // MMCR1 masks to top 10 bits [31:22]
    if (wb_mfspr(tb, 956) != 0xFFC00000u || tb->wb_spr_illegal) fail("604e MMCR1 write/read mismatch");
    if (wb_mfspr(tb, 940) != 0xFFC00000u || tb->wb_spr_illegal) fail("604e UMMCR1 alias mismatch");
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_is_sys = 1; tb->wb_sys_op = SYS_MTSPR; tb->wb_spr = 940;
    tb->eval();
    if (!tb->wb_spr_illegal) fail("mtspr to UMMCR1 must be illegal");

    // ---- Test 3: MSR[SE] single-step trace & MSR[BE] branch trace (0x0D00) ----
    wb_reset_mode(tb, true, 0x4);
    wb_mtmsr(tb, 0x00001400u); // ME=1, SE=1, IP=0 (vectors at 0x0000_0nnn)
    // Non-branch instruction completes cleanly -> commits GPR AND traps to 0x0D00 with SRR0 = next_pc
    clear_wb_inputs(tb);
    tb->wb_valid   = 1;
    tb->wb_first   = 1;
    tb->wb_last    = 1;
    tb->wb_pc      = 0x00010000u;
    tb->wb_next_pc = 0x00010004u;
    tb->wb_rd_we   = 1;
    tb->wb_rd_idx  = 5;
    tb->wb_rd_val  = 0x12345678u;
    tb->eval();
    if (!tb->wb_commit_ok || !tb->wb_gpr_we || !tb->wb_exc_taken ||
        tb->wb_exc_vector != 0x0D00 || tb->wb_redir_pc != 0x00000D00u)
        fail("MSR[SE] trace exception failed");
    tick(tb);
    if (tb->wb_srr0_o != 0x00010004u || (tb->wb_msr_o & 0x00000600u) != 0)
        fail("MSR[SE] SRR0 or SE/BE clear mismatch");

    // Multi-op (wb_last=0) must NOT trace mid-instruction
    wb_mtmsr(tb, 0x00001400u); // SE=1
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_last = 0; tb->wb_pc = 0x2000; tb->wb_next_pc = 0x2004;
    tb->eval();
    if (tb->wb_exc_taken) fail("MSR[SE] traced mid-multi-op instruction");

    // rfi must NOT cause trace even when MSR[SE]=1
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_last = 1; tb->wb_is_sys = 1; tb->wb_sys_op = SYS_RFI;
    tb->eval();
    if (tb->wb_exc_taken) fail("rfi erroneously triggered trace exception");

    // MSR[BE]=1: non-branch does NOT trace; branch (taken or untaken) DOES trace to 0x0D00
    wb_mtmsr(tb, 0x00001240u); // ME=1, BE=1, IP=1
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_is_branch = 0; tb->wb_pc = 0x3000; tb->wb_next_pc = 0x3004;
    tb->eval();
    if (tb->wb_exc_taken) fail("MSR[BE] erroneously traced non-branch");

    tb->wb_is_branch = 1; tb->wb_next_pc = 0x3040;
    tb->eval();
    if (!tb->wb_commit_ok || !tb->wb_exc_taken || tb->wb_exc_vector != 0x0D00 ||
        tb->wb_redir_pc != 0xFFF00D00u)
        fail("MSR[BE] branch trace failed");
    tick(tb);
    if (tb->wb_srr0_o != 0x00003040u) fail("MSR[BE] SRR0 target mismatch");

    // mtmsr with MSR[SE]=1 keeping SE=1 while modifying EE/IP/ILE must commit first,
    // then take 0x0D00 saving post-mtmsr MSR in SRR1 and vectoring via post-mtmsr IP.
    wb_mtmsr(tb, 0x00001400u); // ME=1, SE=1, IP=0, EE=0, ILE=0
    clear_wb_inputs(tb);
    tb->wb_valid   = 1;
    tb->wb_first   = 1;
    tb->wb_last    = 1;
    tb->wb_pc      = 0x00003800u;
    tb->wb_next_pc = 0x00003804u;
    tb->wb_is_sys  = 1;
    tb->wb_sys_op  = SYS_MTMSR;
    tb->wb_op_a    = 0x00019440u; // ILE=1, EE=1, ME=1, SE=1, IP=1
    tb->eval();
    if (!tb->wb_commit_ok || !tb->wb_exc_taken || tb->wb_exc_vector != 0x0D00 ||
        tb->wb_redir_pc != 0xFFF00D00u)
        fail("mtmsr+SE trace did not vector with post-mtmsr IP");
    tick(tb);
    if (tb->wb_srr0_o != 0x00003804u || tb->wb_srr1_o != 0x00009440u ||
        tb->wb_msr_o != 0x00011041u)
        fail("mtmsr+SE trace saved stale MSR in SRR1 or MSR");

    // ---- Test 4: Machine Check (0x0200 when MSR[ME]=1, checkstop when MSR[ME]=0) ----
    wb_reset_mode(tb, true, 0x4);
    wb_mtmsr(tb, 0x00001040u); // ME=1, IP=1
    clear_wb_inputs(tb);
    tb->wb_mchk_req   = 1;
    tb->wb_mchk_cause = 0x4; // TEA (bit 18 -> SRR1[13])
    tb->wb_valid      = 1;
    tb->wb_pc         = 0x00004000u;
    tick(tb); // registers mchk_q
    tb->wb_mchk_req = 0;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0200 || tb->wb_redir_pc != 0xFFF00200u)
        fail("Machine Check 0x0200 vector failed");
    tick(tb);
    if (tb->wb_srr0_o != 0x00004000u ||
        (tb->wb_srr1_o & 0x000F0000u) != 0x00040000u ||
        (tb->wb_msr_o & 0x00001000u) != 0) // ME MUST be cleared on Machine Check entry!
        fail("Machine Check SRR0/SRR1/MSR[ME] mismatch");

    // Machine Check with MSR[ME]=0 -> checkstop with ZERO phantom exception/redirect/SRR clobber!
    uint32_t pre_cs_srr0 = tb->wb_srr0_o;
    uint32_t pre_cs_srr1 = tb->wb_srr1_o;
    uint32_t pre_cs_msr  = tb->wb_msr_o;
    clear_wb_inputs(tb);
    tb->wb_mchk_req = 1;
    tick(tb); // latches mchk_q
    tb->wb_mchk_req = 0;
    tb->wb_valid    = 1;
    tb->wb_pc       = 0x00004100u;
    tb->eval();
    if (tb->wb_exc_taken || tb->wb_redir_valid || tb->wb_commit_ok || !tb->wb_abort)
        fail("Checkstop cycle fired phantom exception/redirect or failed to abort");
    tick(tb); // latches checkstop_q
    if (!tb->wb_checkstop || tb->wb_srr0_o != pre_cs_srr0 ||
        tb->wb_srr1_o != pre_cs_srr1 || tb->wb_msr_o != pre_cs_msr)
        fail("Machine Check with MSR[ME]=0 failed to enter checkstop cleanly");

    // ---- Test 5: IABR (0x1300) and DABR DSI (0x0300, DSISR[9]=1) ----
    wb_reset_mode(tb, true, 0x4);
    wb_mtspr(tb, 1010, 0x00050002u); // IABR: addr=0x50000, BE=1, TE=0
    wb_mtspr(tb, 1013, 0x00060003u); // DABR: addr=0x60000, BT=0, DW=1, DR=1
    if (tb->wb_iabr_o != 0x00050002u || tb->wb_dabr_o != 0x00060003u) fail("IABR/DABR storage mismatch");

    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_pc = 0x00050000u; tb->wb_iabr_hit = 1;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x1300 || tb->wb_redir_pc != 0xFFF01300u || !tb->wb_abort)
        fail("IABR 0x1300 exception failed");
    tick(tb);
    if (tb->wb_srr0_o != 0x00050000u) fail("IABR SRR0 mismatch");

    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_pc = 0x00050004u;
    tb->wb_dsi = 1; tb->wb_dsi_dar = 0x00060000u; tb->wb_dsi_dsisr = 0x00400000u; // DSISR[9]
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0300 || tb->wb_redir_pc != 0xFFF00300u)
        fail("DABR DSI 0x0300 failed");
    tick(tb);
    if (tb->wb_dar_o != 0x00060000u || tb->wb_dsisr_o != 0x00400000u) fail("DABR DAR/DSISR mismatch");

    // ---- Test 6: Active PMU (PMC1..4, MSR[PM] freeze, MSB 0->1 overflow 0x0F00, SIA/SDA) ----
    wb_reset_mode(tb, true, 0x4);
    wb_mtmsr(tb, 0x00009044u); // EE=1, ME=1, IP=1, PM=1
    // Configure PMC1=cycles(1), PMC2=L1D miss(5), ENINT=1(bit26), PMC1INT=1(bit15), PMCINT=1(bit14), DMS=0, DMR=1(bit27: freeze when PM=0)
    uint32_t mmcr0 = (1u << 27) | (1u << 26) | (1u << 15) | (1u << 14) | (1u << 6) | 5u;
    // Configure 604e MMCR1: PMC3=L2 miss(7), PMC4=br_mispred(7)
    uint32_t mmcr1 = (7u << 27) | (7u << 22);
    wb_mtspr(tb, 956, mmcr1);
    wb_mtspr(tb, 953, 0x7FFFFFFDu); // PMC1 3 cycles away from 0x8000_0000
    wb_mtspr(tb, 954, 0x00000000u);
    wb_mtspr(tb, 957, 0x00000000u);
    wb_mtspr(tb, 958, 0x00000000u);
    wb_mtspr(tb, 952, mmcr0);       // Enable MMCR0 last so PMC1 starts at 0x7FFFFFFD

    // Run 2 cycles with events (L1D miss, L2 miss, br_mispred): PMC1 goes 7FFFFFFD -> 7FFFFFFE -> 7FFFFFFF (no overflow yet)
    for (int k = 0; k < 2; k++) {
        clear_wb_inputs(tb);
        tb->wb_pc = 0x00080000u + 4 * k;
        tb->wb_ea_sample = 0x00090000u + 4 * k;
        tb->pmu_ev_l1d_miss = 1;
        tb->pmu_ev_l2_miss = 1;
        tb->pmu_ev_br_mispred = 1;
        tick(tb);
    }
    if (tb->wb_pmc1_o != 0x7FFFFFFFu || tb->wb_pmc2_o != 2u || tb->wb_pmc3_o != 2u || tb->wb_pmc4_o != 2u)
        fail("PMU PMC1..4 event counting mismatch");
    if (tb->wb_pmu_irq_pending) fail("PMU IRQ fired early before MSB 0->1");

    // Cycle 3: PMC1 transitions 0x7FFFFFFF -> 0x80000000 (MSB 0->1!), captures SIA & SDA, raises pmu_irq_pending!
    clear_wb_inputs(tb);
    tb->wb_pc = 0x00081234u;
    tb->wb_ea_sample = 0x00095678u;
    tick(tb);
    if (tb->wb_pmc1_o != 0x80000000u || !tb->wb_pmu_irq_pending)
        fail("PMU PMC1 MSB 0->1 failed to arm pmu_irq_pending");
    if (tb->wb_sia_o != 0x00081234u || tb->wb_sda_o != 0x00095678u)
        fail("PMU SIA/SDA capture mismatch on overflow edge");

    // Present valid instruction in WB -> takes 0x0F00 and auto-clears MMCR0[ENINT]!
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_first = 1; tb->wb_pc = 0x00081238u;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0F00 || tb->wb_redir_pc != 0xFFF00F00u)
        fail("PMU 0x0F00 interrupt vector failed");
    tick(tb);
    if ((tb->wb_mmcr0_o & (1u << 26)) != 0 || tb->wb_pmu_irq_pending)
        fail("MMCR0[ENINT] was not auto-cleared by hardware on 0x0F00 entry");

    // Test DMR freeze: with MSR[PM]=0 and DMR=1 (mmcr0[27]=1), PMC2/3/4 must NOT increment
    uint32_t pmc2_before = tb->wb_pmc2_o;
    uint32_t pmc3_before = tb->wb_pmc3_o;
    clear_wb_inputs(tb);
    tb->pmu_ev_l1d_miss = 1; tb->pmu_ev_l2_miss = 1;
    tick(tb);
    if (tb->wb_pmc2_o != pmc2_before || tb->wb_pmc3_o != pmc3_before)
        fail("PMU DMR (MSR[PM]=0) freeze failed");

    // Test PMC4 overflow in 604e mode (0x7FFFFFFF -> 0x80000000)
    wb_mtmsr(tb, 0x00009044u); // EE=1, PM=1
    wb_mtspr(tb, 953, 0u);     // clear PMC1 MSB
    wb_mtspr(tb, 958, 0x7FFFFFFFu);
    wb_mtspr(tb, 952, (1u << 26) | (1u << 14)); // ENINT=1, PMCINTCONTROL=1
    clear_wb_inputs(tb);
    tb->pmu_ev_br_mispred = 1; tb->wb_pc = 0x000A0000u;
    tick(tb);
    if (tb->wb_pmc4_o != 0x80000000u || !tb->wb_pmu_irq_pending)
        fail("604e PMC4 overflow interrupt failed");

    // Test PMC1 wraparound 0xFFFFFFFF -> 0x00000000 (inc=1) and 0xFFFFFFFE -> 0x00000000 (inc=2):
    // MSB becomes 0 so pmu_irq_pending MUST be 0 (no 1-cycle false IRQ).
    wb_mtspr(tb, 958, 0u);          // clear PMC4 MSB
    wb_mtspr(tb, 953, 0xFFFFFFFFu); // PMC1 = 0xFFFFFFFF
    wb_mtspr(tb, 952, (1u << 26) | (1u << 15) | (1u << 6)); // ENINT=1, PMC1INT=1, PMC1SEL=1 (cycles)
    clear_wb_inputs(tb);
    tick(tb);
    if (tb->wb_pmc1_o != 0x00000000u || tb->wb_pmu_irq_pending)
        fail("PMU PMC1 0xFFFFFFFF->0x00000000 wrap raised false IRQ");

    wb_mtspr(tb, 952, 0u);          // stop counters before loading PMC1
    wb_mtspr(tb, 953, 0xFFFFFFFEu); // PMC1 = 0xFFFFFFFE
    wb_mtspr(tb, 952, (1u << 26) | (1u << 15) | (2u << 6)); // ENINT=1, PMC1INT=1, PMC1SEL=2 (retired)
    clear_wb_inputs(tb);
    tb->pmu_ev_retired = 2;
    tick(tb);
    if (tb->wb_pmc1_o != 0x00000000u || tb->wb_pmu_irq_pending)
        fail("PMU PMC1 0xFFFFFFFE+2->0x00000000 wrap raised false IRQ");

    // ---- Test 7: Remaining vectors (0x0100, 0x0400, 0x0500, 0x0600, 0x0700, 0x0800, 0x0900, 0x0C00) + HID0 flash inval + TB wrap ----
    wb_reset_mode(tb, false, 0x4);
    // HID0 ICFI/DCFI auto-clear + 1-cycle pulse
    wb_mtspr(tb, 1008, 0x0000CC00u); // ICE|DCE|ICFI|DCFI
    if (tb->wb_hid0_o != 0x0000C000u || !tb->wb_ic_flash_inval || !tb->wb_dc_flash_inval)
        fail("HID0 ICFI/DCFI pulse/auto-clear failed");
    tick(tb);
    if (tb->wb_ic_flash_inval || tb->wb_dc_flash_inval) fail("HID0 flash inval did not deassert");

    // 64-bit TB wrap + DEC 0 -> 0xFFFFFFFF -> 0x0900
    wb_mtspr(tb, 284, 0xFFFFFFFFu); // TBL
    wb_mtspr(tb, 285, 0x00000001u); // TBU
    wb_mtspr(tb, 22,  0x00000000u); // DEC = 0
    clear_wb_inputs(tb);
    tb->wb_tb_tick = 1;
    tick(tb);
    if (tb->wb_tbl_o != 0u || tb->wb_tbu_o != 2u || tb->wb_dec_o != 0xFFFFFFFFu || !tb->wb_dec_pending_o)
        fail("TB 64-bit carry or DEC pending failed");

    wb_mtmsr(tb, 0x00009040u); // EE=1
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_first = 1; tb->wb_pc = 0x7000;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0900) fail("DEC 0x0900 failed");
    tick(tb);
    if (tb->wb_dec_pending_o) fail("DEC pending not cleared after 0x0900");

    // External IRQ 0x0500
    wb_mtmsr(tb, 0x00009040u);
    clear_wb_inputs(tb); tb->wb_ext_irq = 1; tick(tb); // register ext_irq_q
    tb->wb_valid = 1; tb->wb_first = 1; tb->wb_pc = 0x7100;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0500) fail("Ext IRQ 0x0500 failed");
    tick(tb);

    // sc 0x0C00 (SRR0 = pc + 4)
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_is_sys = 1; tb->wb_sys_op = SYS_SC; tb->wb_pc = 0x7200;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0C00) fail("sc 0x0C00 failed");
    tick(tb);
    if (tb->wb_srr0_o != 0x7204u) fail("sc SRR0 != pc+4");

    // ISI 0x0400, Align 0x0600, FPU unavail 0x0800, Program trap 0x0700, FP enabled commit+trap 0x0700
    clear_wb_inputs(tb); tb->wb_valid = 1; tb->wb_isi = 1; tb->wb_isi_info = 0x40000000u; tb->wb_pc = 0x7300;
    tb->eval(); if (tb->wb_exc_vector != 0x0400) fail("ISI 0x0400 failed"); tick(tb);
    if ((tb->wb_srr1_o & 0x40000000u) == 0) fail("ISI SRR1 cause missing");

    clear_wb_inputs(tb); tb->wb_valid = 1; tb->wb_align = 1; tb->wb_align_dar = 0x1233; tb->wb_align_dsisr = 0x42;
    tb->eval(); if (tb->wb_exc_vector != 0x0600) fail("Align 0x0600 failed"); tick(tb);
    if (tb->wb_dar_o != 0x1233u || tb->wb_dsisr_o != 0x42u) fail("Align DAR/DSISR mismatch");

    clear_wb_inputs(tb); tb->wb_valid = 1; tb->wb_fp_unavail = 1;
    tb->eval(); if (tb->wb_exc_vector != 0x0800) fail("FP unavail 0x0800 failed"); tick(tb);

    clear_wb_inputs(tb); tb->wb_valid = 1; tb->wb_trap = 1;
    tb->eval(); if (tb->wb_exc_vector != 0x0700) fail("Trap 0x0700 failed"); tick(tb);
    if ((tb->wb_srr1_o & 0x00020000u) == 0) fail("Trap SRR1 bit missing");

    // Enabled FP exception on retiring op: commits FPR/FPSCR AND traps to 0x0700 with 0x0010_0000
    wb_mtmsr(tb, 0x00000840u); // FE0=1
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_fpen = 1; tb->wb_pc = 0x7400;
    tb->wb_rd_we = 1; tb->wb_rd_idx = 64 + 7; tb->wb_rd_val = 0x7FF8000000000000ULL;
    tb->wb_fpscr_we = 1; tb->wb_fpscr_val = 0xC0000080u;
    tb->eval();
    if (!tb->wb_commit_ok || !tb->wb_fpr_we || tb->wb_fpr_widx != 7 ||
        !tb->wb_exc_taken || tb->wb_exc_vector != 0x0700)
        fail("Enabled FP trap commit+trap failed");
    tick(tb);
    if (tb->wb_fpscr_o != 0xC0000080u || (tb->wb_srr1_o & 0x00100000u) == 0)
        fail("Enabled FP trap FPSCR/SRR1 mismatch");

    // Soft reset 0x0100
    clear_wb_inputs(tb); tb->wb_sreset_req = 1; tick(tb);
    tb->wb_sreset_req = 0; tb->wb_valid = 1; tb->wb_pc = 0x7500;
    tb->eval();
    if (!tb->wb_exc_taken || tb->wb_exc_vector != 0x0100) fail("Soft reset 0x0100 failed");
    tick(tb);

    // ---- Test 8: Sync-read SDP M10K backing SR[0..15], BAT[0..15], and SPRG[0..3] ----
    wb_reset_mode(tb, true, 0x4);
    wb_mtspr(tb, 272, 0xCAFEBABEu); // SPRG0 (RAM addr 32)
    wb_mtspr(tb, 275, 0x12345678u); // SPRG3 (RAM addr 35)
    wb_mtspr(tb, 528, 0xFFFFFFFFu); // IBAT0U (RAM addr 16, masked 0xFFFE1FFF)
    wb_mtspr(tb, 537, 0xFFFFFFFFu); // DBAT0L (RAM addr 25, masked 0xFFFE007B)
    // mtsr SR5 = 0xA5A55A5A (RAM addr 5)
    clear_wb_inputs(tb);
    tb->wb_valid = 1; tb->wb_is_sys = 1; tb->wb_sys_op = SYS_MTSR;
    tb->wb_sr_idx = 5; tb->wb_op_a = 0xA5A55A5Au;
    tick(tb);
    // Sync read SR5 (pre-fetch addr 5 on cycle T, read sys_rdata on cycle T+1)
    clear_wb_inputs(tb); tb->wb_ram_raddr = 5; tick(tb);
    clear_wb_inputs(tb); tb->wb_valid = 1; tb->wb_is_sys = 1; tb->wb_sys_op = SYS_MFSR; tb->wb_sr_idx = 5;
    tb->eval();
    if (tb->wb_sys_rdata != 0xA5A55A5Au) fail("Sync M10K SR5 readback mismatch");
    // Sync read IBAT0U (addr 16)
    clear_wb_inputs(tb); tb->wb_ram_raddr = 16; tick(tb);
    if (wb_mfspr(tb, 528) != 0xFFFE1FFFu) fail("Sync M10K IBAT0U masked readback mismatch");
    // Sync read DBAT0L (addr 25)
    clear_wb_inputs(tb); tb->wb_ram_raddr = 25; tick(tb);
    if (wb_mfspr(tb, 537) != 0xFFFE007Bu) fail("Sync M10K DBAT0L masked readback mismatch");
    // Sync read SPRG0 (addr 32) and SPRG3 (addr 35)
    clear_wb_inputs(tb); tb->wb_ram_raddr = 32; tick(tb);
    if (wb_mfspr(tb, 272) != 0xCAFEBABEu) fail("Sync M10K SPRG0 readback mismatch");
    clear_wb_inputs(tb); tb->wb_ram_raddr = 35; tick(tb);
    if (wb_mfspr(tb, 275) != 0x12345678u) fail("Sync M10K SPRG3 readback mismatch");

    std::printf("[PASS] ppc604_spr_pmu_wb: all 13 vectors, 604/604e SPRs, HID1, SE/BE trace, IABR/DABR, MCHK, active PMU, sync M10K SR/BAT/SPRG verified\n");
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* tb = new Vppc_ex_tb;

    tb->reset = 1;
    tb->wb_reset = 1;
    tb->wb_reset_pc = 0xFFF00100u;
    tb->div_start = 0;
    tb->div_flush = 0;
    tb->div_ack = 0;
    tb->fpu_flush = 0;
    tb->fpu_req_valid = 0;
    tb->fpu_req_cq_push = 0;
    tb->fpu_resp_ready = 0;
    tb->ref_fpu_req_valid = 0;
    tb->ref_fpu_resp_ready = 0;
    tb->cq_pop_ready = 0;
    tb->fsys_valid = 0;
    tb->lfs_valid_i = 0;
    tb->stfs_valid_i = 0;
    clear_wb_inputs(tb);
    for (int i = 0; i < 4; i++) tick(tb);
    tb->reset = 0;
    tb->wb_reset = 0;

    Rng rng(0x604E120020261230ULL);

    test_alu_rot(tb, rng);
    test_div_r4(tb, rng);
    test_fpu_wrap(tb, rng);
    test_fpu_pipelined_latency_and_cq(tb, rng);
    test_spr_pmu_wb(tb);

    std::printf("\nALL TESTS PASSED: %llu total differential vectors + full supervisor/PMU/debug suite\n",
                (unsigned long long)g_total_vectors);

    delete tb;
    return 0;
}

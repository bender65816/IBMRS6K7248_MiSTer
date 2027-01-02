//============================================================================
//
//  PowerPC 604 / 604e Pipelined Core (IF1 -> IF2 -> [FQ] -> ID -> RF
//                                     -> IS -> EX -> D1 -> D2 -> WB -> WR)
//  References: PowerPC 604 RISC Microprocessor User's Manual (MPC604UM/AD),
//              PowerPC 604e RISC Microprocessor User's Manual (MPC604EUM/AD)
//
//  - Drop-in bus, snoop, and retirement-trace interface matching DSPPC604,
//    plus Carolina-120 hooks (mode_604e, hid1_pll_cfg, bus_mchk_err,
//    fetch_pause, cpu_quiescent, mem_dcbz, pmu_l2_hit, pmu_l2_miss).
//  - Front-end: ppc604_if_vipt (16/32 KB 4-way VIPT L1I, 2048-entry BTB,
//    4096-entry ITT, 8-entry dual RAS, 0-cycle fold/cf, 4-entry FQ) and
//    ppc604_id_rf (DSPPC604_decode + DSPPC604_seq, 1024x32 rotate-mask M10K
//    ROM, 6-M10K even/odd dual-write GPR + 64-bit FPR).
//  - Issue (IS): 1-entry skid decoupling buffer (1-FF ex_ready to ID/RF),
//    D1/D2/WB operand bypass, 32-bit AGU pre-computation, one-hot decode,
//    and EX RAW hazard interlock so EX/ALU/AGU/D-cache inputs are 100%
//    registered flip-flops.
//  - Execute (EX): ppc604_alu_rot (fast ALU, rotator, branch resolver),
//    DSPPC604_mul (2-cycle DSP multiplier), ppc604_div_r4 (17-cycle radix-4
//    divider), ppc604_fpu_wrap (pipelined 4-DSP IEEE-754 FPU, registered
//    FPSCR, and WB lfs denormal converter), and L1D/DTLB launch.
//  - Memory (D1/D2): ppc604_mmu (128-entry 2-way ITLB/DTLB, 4 IBAT/4 DBAT,
//    16 SR, hardware hashed PTEG walker) + ppc604_dcache_vipt (16/32 KB
//    4-way VIPT write-back L1D, 4-entry coalescing store buffer, lwarx/
//    stwcx., DABR).
//  - Writeback / Retire (WB -> WR): ppc604_spr_pmu_wb (single precise commit
//    point, all 13 MPC604/604e exception vectors, active PMU, 604/604e SPRs)
//    with registered post-WB commit/redirect/flush/SB-commit/PMU boundaries.
//  - Deadlock-free 2-master L1-to-L2 memory arbiter (D-cache priority 1,
//    I-cache priority 2) and dual-cache L1D+L1I snoop coordinator.
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//
//============================================================================

`default_nettype none

/* verilator lint_off DECLFILENAME */
module ppc604_is_fop_bank
(
	input  logic                    clk,
	input  logic [11:0]             is_mux_en_g,
	input  DSPPC604_pkg::dec_t      rf_src_dec,
	input  logic                    rf_use_b,
	input  logic [63:0]             rf_wr_fa,
	input  logic [63:0]             rf_wr_fb,
	input  logic [63:0]             rf_wr_fc,
	input  DSPPC604_pkg::dec_t      is_dec,
	input  logic                    is_use_b,
	input  logic                    wb_fwd0_v,
	input  logic [5:0]              wb_g0_rd,
	input  logic [31:0]             wb_g0_val,
	input  logic                    wb_fwd1_v,
	input  logic [5:0]              wb_g1_rd,
	input  logic [31:0]             wb_aux32,
	input  ppc604_pkg::wb_commit_t  wr_in,
	output logic [63:0]             is_fop_a_q,
	output logic [63:0]             is_fop_b_q,
	output logic [63:0]             is_fop_c_q
);

import DSPPC604_pkg::*;
import ppc604_pkg::*;

function automatic void snoop_rf_wb_on_wr_ops(
	input  dec_t        d,
	input  logic        use_b_in,
	input  logic [63:0] wr_fa_in,
	input  logic [63:0] wr_fb_in,
	input  logic [63:0] wr_fc_in,
	input  logic        wb_g0_v,
	input  logic [5:0]  wb_g0_rd_in,
	input  logic [31:0] wb_g0_val_in,
	input  logic        wb_g1_v,
	input  logic [5:0]  wb_g1_rd_in,
	input  logic [31:0] wb_aux32_in,
	output logic [63:0] fa_out,
	output logic [63:0] fb_out,
	output logic [63:0] fc_out
);
	logic fa_wb_a0, fa_wb_a1, fa_wb_b0, fa_wb_b1;
	logic fb_wb_c0, fb_wb_c1;
	logic [31:0] wb_fa_lo, wb_fa_hi, wb_fb_lo;
	begin
		fa_wb_a0 = d.ra_rd  & wb_g0_v & (wb_g0_rd_in == d.ra);
		fa_wb_a1 = d.ra_rd  & wb_g1_v & (wb_g1_rd_in == d.ra);
		fa_wb_b0 = use_b_in & wb_g0_v & (wb_g0_rd_in == d.rb);
		fa_wb_b1 = use_b_in & wb_g1_v & (wb_g1_rd_in == d.rb);
		fb_wb_c0 = d.rc_rd  & wb_g0_v & (wb_g0_rd_in == d.rc);
		fb_wb_c1 = d.rc_rd  & wb_g1_v & (wb_g1_rd_in == d.rc);

		wb_fa_lo      = fa_wb_a0 ? wb_g0_val_in : wb_aux32_in;
		wb_fa_hi      = fa_wb_b0 ? wb_g0_val_in : wb_aux32_in;
		wb_fb_lo      = fb_wb_c0 ? wb_g0_val_in : wb_aux32_in;

		fa_out[31:0]  = (fa_wb_a0 | fa_wb_a1) ? wb_fa_lo : wr_fa_in[31:0];
		fa_out[63:32] = (fa_wb_b0 | fa_wb_b1) ? wb_fa_hi : wr_fa_in[63:32];
		fb_out[31:0]  = (fb_wb_c0 | fb_wb_c1) ? wb_fb_lo : wr_fb_in[31:0];
		fb_out[63:32] = wr_fb_in[63:32];
		fc_out        = wr_fc_in;
	end
endfunction

function automatic void snoop_is_wb_wr_ops(
	input  dec_t        d,
	input  logic        use_b_in,
	input  logic [63:0] fa_in,
	input  logic [63:0] fb_in,
	input  logic [63:0] fc_in,
	input  logic        wb_g0_v,
	input  logic [5:0]  wb_g0_rd_in,
	input  logic [31:0] wb_g0_val_in,
	input  logic        wb_g1_v,
	input  logic [5:0]  wb_g1_rd_in,
	input  logic [31:0] wb_aux32_in,
	input  wb_commit_t  wr_c,
	output logic [63:0] fa_out,
	output logic [63:0] fb_out,
	output logic [63:0] fc_out
);
	logic fa_wb_a0, fa_wb_a1, fa_wb_b0, fa_wb_b1;
	logic fa_wr_fp, fa_wr_a0, fa_wr_b0;
	logic fb_wb_c0, fb_wb_c1, fb_wr_fp, fb_wr_c0;
	logic fc_wr_fp;
	logic [31:0] wb_fa_lo, wr_fa_lo, wb_fa_hi, wr_fa_hi, wb_fb_lo, wr_fb_lo;
	begin
		fa_wb_a0 = d.ra_rd  & wb_g0_v      & (wb_g0_rd_in == d.ra);
		fa_wb_a1 = d.ra_rd  & wb_g1_v      & (wb_g1_rd_in == d.ra);
		fa_wb_b0 = use_b_in & wb_g0_v      & (wb_g0_rd_in == d.rb);
		fa_wb_b1 = use_b_in & wb_g1_v      & (wb_g1_rd_in == d.rb);
		fa_wr_fp = d.fra_rd & wr_c.fpr_we  & (wr_c.fpr_rd  == d.fra);
		fa_wr_a0 = d.ra_rd  & wr_c.gpr_we0 & (wr_c.gpr_rd0 == d.ra);
		fa_wr_b0 = use_b_in & wr_c.gpr_we0 & (wr_c.gpr_rd0 == d.rb);

		wb_fa_lo      = fa_wb_a0 ? wb_g0_val_in : wb_aux32_in;
		wr_fa_lo      = fa_wr_fp ? wr_c.fpr_wdata[31:0] : wr_c.gpr_wdata0;
		fa_out[31:0]  = (fa_wb_a0 | fa_wb_a1) ? wb_fa_lo :
		                (fa_wr_fp | fa_wr_a0) ? wr_fa_lo : fa_in[31:0];

		wb_fa_hi      = fa_wb_b0 ? wb_g0_val_in : wb_aux32_in;
		wr_fa_hi      = fa_wr_fp ? wr_c.fpr_wdata[63:32] : wr_c.gpr_wdata0;
		fa_out[63:32] = (fa_wb_b0 | fa_wb_b1) ? wb_fa_hi :
		                (fa_wr_fp | fa_wr_b0) ? wr_fa_hi : fa_in[63:32];

		fb_wb_c0 = d.rc_rd  & wb_g0_v      & (wb_g0_rd_in == d.rc);
		fb_wb_c1 = d.rc_rd  & wb_g1_v      & (wb_g1_rd_in == d.rc);
		fb_wr_fp = d.frb_rd & wr_c.fpr_we  & (wr_c.fpr_rd  == d.frb);
		fb_wr_c0 = d.rc_rd  & wr_c.gpr_we0 & (wr_c.gpr_rd0 == d.rc);

		wb_fb_lo      = fb_wb_c0 ? wb_g0_val_in : wb_aux32_in;
		wr_fb_lo      = fb_wr_fp ? wr_c.fpr_wdata[31:0] : wr_c.gpr_wdata0;
		fb_out[31:0]  = (fb_wb_c0 | fb_wb_c1) ? wb_fb_lo :
		                (fb_wr_fp | fb_wr_c0) ? wr_fb_lo : fb_in[31:0];
		fb_out[63:32] = fb_wr_fp ? wr_c.fpr_wdata[63:32] : fb_in[63:32];

		fc_wr_fp = d.frc_rd & wr_c.fpr_we & (wr_c.fpr_rd == d.frc);
		fc_out   = fc_wr_fp ? wr_c.fpr_wdata : fc_in;
	end
endfunction

logic [63:0] rf_snoop_fa, rf_snoop_fb, rf_snoop_fc;
logic [63:0] is_snoop_fa, is_snoop_fb, is_snoop_fc;

always_comb begin
	snoop_rf_wb_on_wr_ops(rf_src_dec, rf_use_b, rf_wr_fa, rf_wr_fb, rf_wr_fc,
	                      wb_fwd0_v, wb_g0_rd, wb_g0_val, wb_fwd1_v, wb_g1_rd, wb_aux32,
	                      rf_snoop_fa, rf_snoop_fb, rf_snoop_fc);
	snoop_is_wb_wr_ops(is_dec, is_use_b, is_fop_a_q, is_fop_b_q, is_fop_c_q,
	                   wb_fwd0_v, wb_g0_rd, wb_g0_val, wb_fwd1_v, wb_g1_rd, wb_aux32,
	                   wr_in, is_snoop_fa, is_snoop_fb, is_snoop_fc);
end

always_ff @(posedge clk) begin
	for (int s = 0; s < 4; s++) begin
		is_fop_a_q[16*s +: 16] <= is_mux_en_g[s]     ? rf_snoop_fa[16*s +: 16] : is_snoop_fa[16*s +: 16];
		is_fop_b_q[16*s +: 16] <= is_mux_en_g[4 + s] ? rf_snoop_fb[16*s +: 16] : is_snoop_fb[16*s +: 16];
		is_fop_c_q[16*s +: 16] <= is_mux_en_g[8 + s] ? rf_snoop_fc[16*s +: 16] : is_snoop_fc[16*s +: 16];
	end
end

endmodule

module ppc604_is_gpr_byp
(
	input  logic        ex_v_in,
	input  logic        ex_eq_in,
	input  logic        d1_hit,
	input  logic        d1b_hit,
	input  logic        d1b_ld_hit,
	input  logic        d2_hit,
	input  logic        d2_ld_hit,
	input  logic        wb0_v_in,
	input  logic        wb0_eq_in,
	input  logic        wb1_v_in,
	input  logic        wb1_eq_in,
	input  logic        d1_use_alu,
	input  logic        d1b_use_aux_in,
	input  logic        d1b_eq_in,
	input  logic        d2_use_aux_in,
	input  logic        d2_eq_in,
	input  logic [31:0] ex_val,
	input  logic [31:0] d1_alu,
	input  logic [31:0] d1_rd,
	input  logic [31:0] d1b_aux,
	input  logic [31:0] d1b_rd,
	input  logic [31:0] d2_aux,
	input  logic [31:0] d2_rd,
	input  logic [31:0] wb_rd,
	input  logic [31:0] wb_aux,
	input  logic [31:0] rf_val,
	output logic [31:0] out
);
	(* keep *) wire        ex_hit_lo_en_lc = ex_v_in & ex_eq_in;
	(* keep *) wire        ex_hit_hi_en_lc = ex_v_in & ex_eq_in;
	(* keep *) wire        sel_lo_1   = ex_hit_lo_en_lc | d1_hit | d1b_hit | d1b_ld_hit;
	(* keep *) wire        sel_lo_0   = ex_hit_lo_en_lc | d1_hit | (~(d1b_hit | d1b_ld_hit) & (d2_hit | d2_ld_hit));
	(* keep *) wire        sel_hi_1   = ex_hit_hi_en_lc | d1_hit | d1b_hit | d1b_ld_hit;
	(* keep *) wire        sel_hi_0   = ex_hit_hi_en_lc | d1_hit | (~(d1b_hit | d1b_ld_hit) & (d2_hit | d2_ld_hit));
	(* keep *) wire        wb0_hit_lo = wb0_v_in & wb0_eq_in;
	(* keep *) wire        wb0_hit_hi = wb0_v_in & wb0_eq_in;
	(* keep *) wire        wb1_hit_lo = wb1_v_in & wb1_eq_in;
	(* keep *) wire        wb1_hit_hi = wb1_v_in & wb1_eq_in;
	(* keep *) wire [31:0] v_top;
	(* keep *) wire [31:0] v_d1b;
	(* keep *) wire [31:0] v_d2;
	(* keep *) wire [31:0] v_wb;
	wire [31:0]            out_w;

	genvar gi;
	generate
		for (gi = 0; gi < 32; gi++) begin : g_byp
			wire exh = (gi >= 16) ? ex_hit_hi_en_lc : ex_hit_lo_en_lc;
			wire s1  = (gi >= 16) ? sel_hi_1        : sel_lo_1;
			wire s0  = (gi >= 16) ? sel_hi_0        : sel_lo_0;
			wire wb0 = (gi >= 16) ? wb0_hit_hi      : wb0_hit_lo;
			wire wb1 = (gi >= 16) ? wb1_hit_hi      : wb1_hit_lo;
			assign v_top[gi] = exh ? ex_val[gi] : (d1_use_alu ? d1_alu[gi] : d1_rd[gi]);
			assign v_d1b[gi] = (d1b_use_aux_in & d1b_eq_in) ? d1b_aux[gi] : d1b_rd[gi];
			assign v_d2[gi]  = (d2_use_aux_in  & d2_eq_in)  ? d2_aux[gi]  : d2_rd[gi];
			assign v_wb[gi]  = (wb0 | wb1)                  ? (wb0 ? wb_rd[gi] : wb_aux[gi]) : rf_val[gi];
			assign out_w[gi] = s1 ? (s0 ? v_top[gi] : v_d1b[gi])
			                      : (s0 ? v_d2[gi]  : v_wb[gi]);
		end
	endgenerate
	assign out = out_w;
endmodule

module ppc604_ea_agu_unit
(
	input  logic [31:0] op_a,
	input  logic [31:0] op_b,
	input  logic        is_dcbz,
	output logic [31:0] ea_out
);
	wire [31:0]           ea_raw = op_a + op_b;
	(* keep *) wire [4:0] ea_lo5 = is_dcbz ? 5'd0 : ea_raw[4:0];

	assign ea_out = {ea_raw[31:5], ea_lo5};
endmodule

module ppc604_fast_alu_unit
(
	input  logic [31:0] op_a,
	input  logic [31:0] op_b,
	input  logic        inv_a,
	input  logic        add_ci,
	input  logic        is_dcbz,
	input  logic        is_rot,
	input  logic        is_add_or_ea_sel,
	input  logic [31:0] rl_s2,
	input  logic        sh0,
	input  logic [31:0] rot_mask,
	input  logic [31:0] fc_spr,
	output logic [31:0] fast_val_out,
	output logic [32:0] sum33,
	output logic        ov_out
);
	wire [31:0]            add_a      = inv_a ? ~op_a : op_a;
	wire [33:0]            raw_sum    = {1'b0, add_a, 1'b1} + {1'b0, op_b, add_ci};
	wire [32:0]            sum_w      = raw_sum[33:1];
	wire [31:0]            rl_s2_rot1 = {rl_s2[30:0], rl_s2[31]};
	(* keep *) wire [31:0] non_rot_w;
	(* keep *) wire [31:0] fv_out_w;

	genvar gi;
	generate
		for (gi = 0; gi < 5; gi++) begin : g_fv_lo
			assign non_rot_w[gi] = is_add_or_ea_sel ? (~is_dcbz & sum_w[gi]) : fc_spr[gi];
			assign fv_out_w[gi]  = is_rot ? ((sh0 ? rl_s2_rot1[gi] : rl_s2[gi]) & rot_mask[gi]) : non_rot_w[gi];
		end
		for (gi = 5; gi < 32; gi++) begin : g_fv_hi
			assign non_rot_w[gi] = is_add_or_ea_sel ? sum_w[gi] : fc_spr[gi];
			assign fv_out_w[gi]  = is_rot ? ((sh0 ? rl_s2_rot1[gi] : rl_s2[gi]) & rot_mask[gi]) : non_rot_w[gi];
		end
	endgenerate

	assign fast_val_out = fv_out_w;
	assign sum33        = sum_w;
	assign ov_out       = (add_a[31] == op_b[31]) & (sum_w[31] != add_a[31]);
endmodule

module ppc604_ex_fop_cap_mux
(
	input  logic        s0_a,
	input  logic        s0_b,
	input  logic        s0_c,
	input  logic        s0_d,
	input  logic        s1_gld_v,
	input  logic        s1_eq,
	input  logic        s1_ex_v,
	input  logic        s1_ex_eq,
	input  logic [31:0] in0,
	input  logic [31:0] in1,
	input  logic [31:0] in2,
	output logic [31:0] out
);
	(* keep *) wire        sel0_lo = s0_a | s0_b | s0_c | s0_d;
	(* keep *) wire        sel0_hi = s0_a | s0_b | s0_c | s0_d;
	(* keep *) wire        sel1_lo = s1_gld_v & s1_eq & ~(s1_ex_v & s1_ex_eq);
	(* keep *) wire        sel1_hi = s1_gld_v & s1_eq & ~(s1_ex_v & s1_ex_eq);
	(* keep *) wire [31:0] out_w;

	genvar gi;
	generate
		for (gi = 0; gi < 32; gi++) begin : g_cap
			wire s0 = (gi >= 16) ? sel0_hi : sel0_lo;
			wire s1 = (gi >= 16) ? sel1_hi : sel1_lo;
			assign out_w[gi] = s0 ? in0[gi] : (s1 ? in1[gi] : in2[gi]);
		end
	endgenerate
	assign out = out_w;
endmodule

module ppc604_mem_addr_hi_mux
(
	input  logic         mem_active,
	input  logic         mem_owner,
	input  logic         dc_req,
	input  logic [31:20] dc_addr_hi,
	input  logic [31:20] ic_addr_hi,
	output logic [31:20] addr_hi_o
);
	(* keep *) wire [31:20] out_en_lc;
	genvar gi;
	generate
		for (gi = 20; gi < 32; gi++) begin : g_hi
			assign out_en_lc[gi] = (mem_active ? mem_owner : dc_req) ? dc_addr_hi[gi] : ic_addr_hi[gi];
		end
	endgenerate
	assign addr_hi_o = out_en_lc;
endmodule
/* verilator lint_on DECLFILENAME */

module ppc604_core
#(
	parameter int ITT_BITS = 8,
	parameter int BTB_BITS = 11,
	parameter int PERF     = 0,
	parameter int LE_MODE  = 1
)
(
	input  logic        clk,
	input  logic        reset,
	input  logic [31:0] reset_pc,

	// Carolina-120 processor identity, PLL & system control hooks
	input  logic        mode_604e,       // 0: MPC604 (16 KB/16 KB), 1: MPC604e (32 KB/32 KB)
	input  logic [3:0]  hid1_pll_cfg,    // live PLL ratio bits for MPC604e HID1[0:3]
	input  logic        ext_irq,         // external interrupt request, level
	input  logic        tb_tick,         // 1-clock timebase / decrementer tick
	input  logic        bus_mchk_err,    // bus TEA / Machine Check error (0x0200 / checkstop)
	input  logic        fetch_pause,     // pause new IF1 launches for live PLL reconfig
	output logic        cpu_quiescent,   // IF idle, store buffer drained, no bus/PTW activity
	input  logic        pmu_l2_hit,      // L2 cache hit event pulse (for PMU / PERF)
	input  logic        pmu_l2_miss,     // L2 cache miss event pulse (for PMU / PERF)

	// Unified L1 -> L2 / memory port (word 0 in [255:224], single word in [31:0])
	output logic        mem_req,
	output logic        mem_we,
	output logic        mem_line,
	output logic        mem_dcbz,
	output logic [31:2] mem_addr,
	output logic [3:0]  mem_be,
	output logic [255:0] mem_wdata,
	input  logic        mem_ack,
	input  logic [255:0] mem_rdata,

	// External L2 / DMA snoop port (forwarded to both L1D and L1I)
	input  logic        snoop_req,
	input  logic        snoop_we,
	input  logic [31:5] snoop_addr,
	output logic        snoop_ack,

	// Retirement trace (drop-in match to DSPPC604)
	output logic        trace_valid,
	output logic        trace_last,
	output logic [31:0] trace_pc,
	output logic [31:0] trace_insn,
	output logic        trace_reg2_we,
	output logic [5:0]  trace_reg2_idx,
	output logic [31:0] trace_reg2_val,
	output logic        trace_fold,
	output logic [31:0] trace_fold_insn,
	output logic        trace_reg_we,
	output logic [6:0]  trace_reg_idx,
	output logic [63:0] trace_reg_val,
	output logic [31:0] trace_cr,
	output logic [31:0] trace_xer,
	output logic [31:0] trace_lr,
	output logic [31:0] trace_ctr,
	output logic [31:0] trace_fpscr,
	output logic [31:0] trace_msr,

	// Data access trace
	output logic        trace_dreq,
	output logic        trace_dwe,
	output logic [2:0]  trace_dkind,
	output logic [31:2] trace_daddr,
	output logic [3:0]  trace_dbe,
	output logic [31:0] trace_dwdata,

	// Performance counters and debug record
	output logic [27:0][31:0] perf_cnt,
	output logic        dbg_ev,
	output logic [223:0] dbg_rec
);

import DSPPC604_pkg::*;
import ppc604_pkg::*;

// PowerPC MSR bit positions (Verilog LSB-0 indexing)
localparam int MSR_EE  = 15;
localparam int MSR_PR  = 14;
localparam int MSR_FP  = 13;
localparam int MSR_ME  = 12;
localparam int MSR_FE0 = 11;
localparam int MSR_SE  = 10;
localparam int MSR_BE  = 9;
localparam int MSR_FE1 = 8;
localparam int MSR_IP  = 6;
localparam int MSR_IR  = 5;
localparam int MSR_DR  = 4;
localparam int MSR_LE  = 0;

// =========================================================================
// Registered EX Stage Packet (IS -> EX, 100% FF-driven EX inputs, reset-free)
// Mutually exclusive operand sharing (proven by live assertions):
//   - fop_a: FPU frA when is_fpu, else {op_b, op_a}
//   - fop_b: FPU/FSYS/FP-store frB when ~rc_rd, else {*, op_c}
//   - fop_c: FPU frC when is_fpu, else {rot_mask, *} (ea stays standalone for 0-LUT AGU carry chain!)
//   - cr_bit_in: pre-selected cr_in[31 - br_bi] via nibble-first 4-bit bypass (saves 31 FFs + 80 ALMs!)
// =========================================================================
typedef struct packed {
	logic        first;
	logic        last;
	logic [31:0] pc;
	logic [31:0] insn;
	logic [31:0] pred_pc;

	// Pre-decoded one-hot unit & architectural classification
	logic        pre_exc;
	logic        is_alu;
	logic        is_mul;
	logic        is_div;
	logic        is_fpu;
	logic        is_fsys;
	logic        is_fast_unit; // ~is_mem & ~is_div & ~is_fpu & ~is_fsys (1-LUT is_ex_ready; severs FPU/DIV from IS/ID!)
	logic        is_sys_raw;   // (~isi_fault & ~illegal & unit==SYS/NONE)
	logic        is_mem;
	logic        is_mem_rd;
	logic        is_mem_wr;
	logic        is_sys_rd;
	logic        is_sys_cr_wr;
	logic        is_xer_sys_wr;
	logic        is_serial;
	logic        is_xlate;
	logic        is_sc_raw;
	logic        spr_ill;
	logic        sys_refetch_raw;
	logic        mtmsr_clr_se;
	logic        cfok_class;

	// Mutually-exclusive packed unit control payload (mem[22:0] / alu+mul+div[17:0] / fpu[6:0] / sys[5:0])
	logic [22:0] uctl;

	logic        rd_we;
	logic        rd_is_fp;
	logic [5:0]  rd;
	logic        upd_we;
	logic [5:0]  upd_ra;
	logic        has_gpr_fwd;
	logic        cr_we;
	logic [2:0]  cr_fld;
	logic        ca_we;
	logic        ov_we;
	logic        lr_we;
	logic        ctr_we;
	logic        fpscr_we;

	// Registered Branch & Predictor fields (sh/br_aa/br_lk/br_bo/br_bi/trap_to sliced from insn/cf in EX!)
	logic [1:0]  br_kind;
	logic [1:0]  orig_br;
	logic        btb_hit;
	logic        btb_way;
	logic [1:0]  btb_cnt;
	logic        itt_hit;
	logic [11:0] itt_idx;
	logic        fold;
	logic        cf;
	logic [4:0]  cf_bo;
	logic [4:0]  cf_bi;
	logic [1:0]  cf_bh;
	logic [29:0] cf_tgt;

	// Registered Pre-execution exception flags
	logic        iabr_hit;
	logic        isi;
	logic [2:0]  isi_bits;     // {SRR1[30]=NOPAGE, SRR1[28]=NOEXEC, SRR1[27]=PROT}
	logic        priv;
	logic        ill;
	logic        fp_unavail;

	// Registered Special Registers (br_ind_in carries ctr_in, or lr_in on cf BR_LR; standalone BR_LR puts lr_in in fop_a[31:0]!)
	logic        cr_bit_in;
	logic        ca_in;
	logic        so_in;
	logic [31:0] br_ind_in;
} ex_op_t;

// =========================================================================
// Lean Pipeline Stage Packet carried across D1A -> D1B -> D2 -> WB (reset-free)
//   - aux32 merges mutually exclusive ea / op_a / op_b(tlbie) / upd_val / ctr_val / fpscr_val
//   - lr_val is reconstructed from br_lk ? pc+4 : aux32
//   - br_target shares rd_val[31:0] when orig_br != BR_NONE
//   - crm/crbt/crba/crbb/crtt/spr/bi/bo/br_aa are sliced from insn
//   - WB-only D2->WB fault/control fields live in standalone wb_*_q FFs
// =========================================================================
typedef struct packed {
	logic        first;
	logic        last;
	logic [31:0] pc;
	logic [31:0] insn;
	logic [31:0] next_pc;
	logic [31:0] aux32;

	logic        is_mem;
	logic        is_mem_rd;
	logic        is_fsgl;
	logic        is_sys;
	logic [4:0]  sys_op;
	logic        is_sys_rd;
	logic        is_sys_cr_wr;
	logic        is_xer_sys_wr;
	logic        is_fpu;
	logic        is_serial;
	logic        is_rfi;
	logic        is_xlate;
	logic        is_sc_raw;
	logic        spr_ill;
	logic        sys_refetch_raw;
	logic        mtmsr_clr_se;
	logic        cfok_class;

	logic [3:0]  sr_idx;

	logic        rd_we;
	logic        rd_is_fp;
	logic [5:0]  rd;
	logic [31:0] rd_val;
	logic        upd_we;
	logic [5:0]  upd_ra;
	logic        cr_we;
	logic [2:0]  cr_fld;
	logic [3:0]  cr_val;
	logic        ca_we;
	logic        ca_val;
	logic        ov_we;
	logic        ov_val;
	logic        lr_we;
	logic        ctr_we;
	logic        fpscr_we;

	logic [1:0]  br_kind;
	logic [1:0]  orig_br;
	logic        br_taken;
	logic        pc_miss;
	logic        btb_hit;
	logic        btb_way;
	logic [1:0]  btb_cnt;
	logic        itt_hit;
	logic [11:0] itt_idx;
	logic        fold;
	logic        cf;
	logic [4:0]  cf_bo;
	logic [4:0]  cf_bi;
	logic [1:0]  cf_bh;
	logic [13:0] cf_bd14;

	logic        iabr_hit;
	logic        isi;
	logic [2:0]  isi_bits;
	logic        priv;
	logic        ill;
	logic        fp_unavail;
	logic        trap;
	logic        fpen;
	logic        may_exc;
	logic        did_early_redir;
	logic        did_cq_push;
} pipe_op_t;

// =========================================================================
// Signal Declarations (declared strictly before first use)
// =========================================================================
// Strip 115 pure-insn / unused bits from dec_t (u_id_rf already zeroes ex_pkt_q.dec on illegal/ISI -> ZERO fanout!)
function automatic dec_t strip_is_dec(input dec_t base);
	dec_t d;
	d       = base;
	d.ic.sh = 5'd0;
	d.ic.mb = 5'd0;
	d.ic.me = 5'd0;
	d.imm   = 32'd0;
	d.fra   = 5'd0;
	d.frc   = 5'd0;
	d.frd   = 5'd0;
	d.bo    = 5'd0;
	d.bi    = 5'd0;
	d.crbt  = 5'd0;
	d.crba  = 5'd0;
	d.crbb  = 5'd0;
	d.crm   = 8'd0;
	d.crtt  = 4'd0;
	d.spr   = 10'd0;
	d.rb    = 6'd0;
	return d;
endfunction

function automatic dec_t fill_is_dec(input dec_t base, input logic [31:0] insn);
	dec_t       d;
	logic [5:0] opcd;
	opcd    = insn[31:26];
	d       = base;
	d.rb    = (opcd == 6'd20) ? {1'b0, insn[20:16]} : {1'b0, insn[15:11]};
	d.ic.sh = insn[15:11];
	d.ic.mb = insn[10:6];
	d.ic.me = insn[5:1];
	d.fra   = insn[20:16];
	d.frc   = insn[10:6];
	d.frd   = insn[25:21];
	d.bo    = (opcd == 6'd18) ? 5'b10100 :
	          {insn[25:24], insn[23] | ((opcd == 6'd19) & insn[10]), insn[22:21]};
	d.bi    = insn[20:16];
	d.crbt  = insn[25:21];
	d.crba  = insn[20:16];
	d.crbb  = insn[15:11];
	d.crm   = insn[19:12];
	d.spr   = {insn[15:11],
	           insn[20] | ((opcd == 6'd31) & (insn[10:1] == 10'd371)),
	           insn[19:16]};
	return d;
endfunction

// Compact IS / RF-hold skid slot packet (drops op_a/b/c, rot_mask, cr_select, 29b srr1_info & 115b pure-insn dec fields!)
typedef struct packed {
	logic [31:0] pc;
	logic [31:0] insn;
	dec_t        dec;
	logic        illegal;
	logic        first;
	logic        last;
	logic        isi_fault;
	logic [2:0]  isi_bits;
	logic        iabr_match;
	logic [31:0] pred_pc;
	logic        btb_hit;
	logic        btb_way;
	logic [1:0]  btb_cnt;
	logic        itt_hit;
	logic [11:0] itt_idx;
	logic        fold;
	logic        cf;
	logic [1:0]  cf_kind;
	logic [4:0]  cf_bo;
	logic [4:0]  cf_bi;
	logic [1:0]  cf_bh;
	logic [29:0] cf_tgt;
} is_slot_t;

// IS stage registers (operands live in standalone is_fop_a/b/c_q; non-operand payload loads on 8-bank is_en_b!)
localparam int IS_W  = $bits(is_slot_t);
localparam int IS_SL = (IS_W + 7) / 8;
logic        is_v;
logic [IS_W-1:0] is_vec_q;
is_slot_t    is_pkt;
assign is_pkt = is_vec_q;
logic [63:0] is_fop_a_q, is_fop_b_q, is_fop_c_q;
logic        is_xer_wr_q;
logic        is_use_b_q;
logic        is_ex_gb_eq_a_q, is_ex_gb_eq_b_q, is_ex_gb_eq_c_q;
logic        is_ex_fb_eq_q, is_d1_fb_eq_q;
logic        is_ex_eq_a_q, is_d1_eq_a_q, is_d1_ld_eq_a_q, is_d1b_eq_a_q, is_d1b_ld_eq_a_q, is_d2_eq_a_q, is_d2_ld_eq_a_q, is_wb0_eq_a_q, is_wb1_eq_a_q;
logic        is_ex_eq_b_q, is_d1_eq_b_q, is_d1_ld_eq_b_q, is_d1b_eq_b_q, is_d1b_ld_eq_b_q, is_d2_eq_b_q, is_d2_ld_eq_b_q, is_wb0_eq_b_q, is_wb1_eq_b_q;
logic        is_ex_eq_c_q, is_d1_eq_c_q, is_d1_ld_eq_c_q, is_d1b_eq_c_q, is_d1b_ld_eq_c_q, is_d2_eq_c_q, is_d2_ld_eq_c_q, is_wb0_eq_c_q, is_wb1_eq_c_q;
logic        is_d1b_fld_eq_any_q, is_wb_eq_fa_q, is_wb_eq_fb_q, is_wb_eq_fc_q;
logic        is_d2_fld_eq_a_q, is_d2_fld_eq_b_q, is_d2_fld_eq_c_q;
logic [2:0]  is_cq_fb_eq_q;
logic        is_cq_pop_eq_q;
logic        is_cq_pop_eq_a_q, is_cq_pop_eq_b_q, is_cq_pop_eq_c_q;
logic        is_rd_cr_q, is_rd_ca_q, is_rd_so_q, is_rd_lr_q, is_rd_ctr_q, is_rd_fpscr_q;
logic        is_serial_raw_q, is_needs_sb_raw_q, is_tlbsync_raw_q;
logic        is_cq_cr_dep_q, is_cq_drain_dep_q;
logic        is_br_only_cr_q, is_upd_mem_q;
logic        is_fast_rot_q, is_fast_add_q, is_fast_log_q, is_fast_exts_q, is_fast_ea_q, is_fast_add_or_ea_q, is_fast_dcbz_q, is_is_fpu_q;
logic        is_mflr_q, is_mfctr_q, is_mtlr_q, is_mtctr_q, is_fast_alu_gpr_q, is_rd_busy_need_q, is_pre_exc_pkt_q, is_br_ctr_dec_q;
logic [2:0]  is_br_fld_q;
(* preserve, dont_merge *) logic rf_held_q;
(* preserve, dont_merge *) logic rf_held_dec_q;
(* preserve, dont_merge *) logic rf_held_op_q;
(* preserve, dont_merge *) logic rf_held_rf_q;
logic        rf_hold_xer_wr_q;
// 1-Entry RF->IS skid buffer (1-FF ex_ready_to_rf = ~rf_held_q completely severs u_dcache & IS from u_id_rf!)
logic [IS_W-1:0] rf_hold_vec_q;
// Shared held operands: fa holds fra or {op_b, op_a}; fb holds frb or {*, op_c}; fc holds frc or {rot_mask, 0}
logic [63:0] rf_hold_fa, rf_hold_fb, rf_hold_fc;

// EX / D1A / D1B / D2 / WB pipeline stage valid FFs (reset) & payload FFs (reset-free!)
localparam int EX_W  = $bits(ex_op_t);
localparam int EX_SL = (EX_W + 11) / 12;

logic        ex_v, d1_v, d1b_v, d2_v, wb_v;
(* dont_merge *) logic d1_v_ex_q;
logic        d1_gld_v_q, d1_fld_v_q, d1b_gld_v_q, d1b_fld_v_q, d2_gld_v_q, d2_fld_v_q;
logic        d1_dir_fpu_q, d1b_dir_fpu_q, d2_dir_fpu_q;
logic        d1_ras_op_q, d1b_ras_op_q, d2_ras_op_q, d1b_unsafe_q, d2_unsafe_q;
logic [EX_W-1:0] ex_vec_q;
ex_op_t      ex_q;
assign ex_q = ex_vec_q;
logic [63:0] ex_fop_a_q, ex_fop_b_q, ex_fop_c_q;
// Pure-FF registered D1A/D1B/D2 -> EX load-hit miss-capture flags: {fc,fb,fa,c,b,a} + EX EA adder select
(* preserve, dont_merge *) logic [5:0] ex_d2_cap_q;
(* preserve, dont_merge *) logic [2:0] ex_d1b_cap_q;
(* preserve, dont_merge *) logic [2:0] ex_d1a_cap_q;
(* preserve, dont_merge *) logic       ex_d2_any_cap_q;
(* preserve, dont_merge *) logic       ex_d1b_any_cap_q;
(* preserve, dont_merge *) logic       ex_d1a_any_cap_q;
(* preserve, dont_merge *) logic       ex_cap_busy_q;
logic        ex_use_ea_add_q;
// Registered D1A -> EX CR forwarding & stall latch (0-bubble lwz -> cmpwi -> bc!)
logic        ex_cr_from_d1_q, ex_cr_lat_v_q;
logic [3:0]  ex_cr_lat_val_q;
// 1-FF exact-alignment freshness flag matching u_dcache.d1a_from_ex_q
logic        d1_from_ex_q;
// Speculative CQ older-op shift tags & pre-registered any_pre_cq_q
logic        d1_pre_cq_q, d1b_pre_cq_q, d2_pre_cq_q, wb_pre_cq_q;
(* dont_merge, maxfan = 16 *) logic any_pre_cq_q;
(* dont_merge *) logic flush_cq_q;
wire         any_pre_cq = any_pre_cq_q;
// Registered Fast-IS -> EX 0-bubble forwarding FFs & dedicated EX EA FF (co-located to break 3-way physical tension!)
logic        ex_fast_gpr_v_q, ex_fast_cr_v_q, ex_fast_ca_v_q, ex_fast_ov_v_q, ex_fast_lr_v_q, ex_fast_ctr_v_q;
logic [5:0]  ex_fast_gpr_idx_q;
logic [3:0]  ex_fast_cr_val_q;
logic        ex_fast_ca_val_q, ex_fast_ov_val_q;
(* dont_merge *) logic [31:0] ex_fast_val_q;
(* dont_merge *) logic [31:0] ex_ea_q;
localparam int PIPE_W = $bits(pipe_op_t);
(* preserve *) logic        ex_alu_sh_reg_q;
pipe_op_t    d1_q, d1b_q, d2_q, wb_q;
logic [PIPE_W-1:0] d1_vec_q, d1b_vec_q, d2_vec_q;
assign d1_q  = d1_vec_q;
assign d1b_q = d1b_vec_q;
assign d2_q  = d2_vec_q;
logic [31:0] dir_fp_hi_q, wb_rd_hi_q;
wire  [63:0] wb_rd_val64 = {wb_rd_hi_q, wb_q.rd_val};
// WB-only D2->WB latched fault/control FFs (not carried in D1A/D1B/D2!)
logic        wb_store_alloc_q, wb_mem_exc_q, wb_mem_exc_align_q;
logic [31:0] wb_mem_dar_q, wb_mem_dsisr_q;
logic        wb_same_parity_dual_q, wb_sync_abort_q, wb_refetch_or_br_q, wb_trace_elig_q, wb_is_branch_q;
logic [31:0] d1_alu_res_q;
logic        d1_alu_ov_q, d1_alu_so_in_q, d1_alu_oe_q, d1_alu_is_cmp_q, d1_alu_signed_q;
logic        d1_use_alu_res_q, d1_use_alu_cr_q, d1_use_mul_cr_q;
logic [31:0] msr_fan_q;
(* dont_merge *) logic msr_mem_dr_q, msr_mem_pr_q, msr_mem_le_q;
(* dont_merge *) logic hid0_ice_q, hid0_ilock_q, hid0_dce_q, hid0_dlock_q;
logic        fpscr_fex_q;

// Registered 5-bit tag-match FPR/GPR busy flags (0 32-bit busy bitmaps in IS!)
logic        ex_gbusy_q, ex_fbusy_q;
logic [2:0]  cq_slot_raw_q;
logic        older_sys_cr_q, older_xer_sys_q, older_fpscr_q, older_fsys_q, older_serial_q, older_nonempty_q;
logic        pipe_was_busy_q, sb_or_ptw_busy_q, tlbsync_done_q;
logic        cq_cr_any_q;
logic        cq_any_busy_q;
logic [2:0]  cq_cr_cnt_q;
logic        fpu_cq_has_ops_q;
logic        cq_mode_en_q;
logic        wr_sp_pend_q, wr_def_v_q;
logic        fpu_direct_active_q;
logic        wb_cq_hold_q, wb_sp_hold_q;
logic        fpu_cq_has_ops, fpu_cq_all_empty;
logic        fpu_cq_pop_ready;
logic        cq_pop_fire, cq_spr_inj;
logic        ex_fpu_cq_fire_raw, ex_fpu_cq_fire, ex_fpu_dir_fire;

// Dedicated forwarding valid/index registers (WB uses pure-FF wb_v/wb_spr_v_core_q -> ZERO dc_d2_resp_valid!)
logic        d1_fwd_v, d1b_fwd_v, d2_fwd_v;
logic        d1b_ld_fwd_v, d2_ld_fwd_v;
(* dont_merge *) logic d1_fwd_is_q;
(* dont_merge *) logic d1b_fwd_is_q;
(* dont_merge *) logic d2_fwd_is_q;
(* dont_merge *) logic d1b_ld_fwd_is_q;
(* dont_merge *) logic d2_ld_fwd_is_q;
(* dont_merge *) logic d1b_aux_fwd_is_q;
(* dont_merge *) logic d2_aux_fwd_is_q;
(* dont_merge *) logic d1_lr_fwd_is_q;
(* dont_merge *) logic d1b_lr_fwd_is_q;
(* dont_merge *) logic d2_lr_fwd_is_q;
(* dont_merge *) logic wb_lr_fwd_is_q;
logic [31:0] d1_lr_val_q, d1b_lr_val_q, d2_lr_val_q, wb_lr_val_q;
logic        wb_has_g0_q, wb_has_fp_q;
logic        wb_fwd0_v, wb_fwd1_v, wb_fpr_fwd_v;
logic [5:0]  d1_fwd_idx, d1b_fwd_idx, d2_fwd_idx;

// Registered WR (post-WB) commit, redirect, flush, SB commit, trace & phase-2 serialization
wb_commit_t  wr_q;
(* preserve *) logic wr_phase2_q;
(* preserve, dont_merge *) logic       wr_rf_valid_q;
(* preserve, dont_merge *) logic       wr_rf_gpr_we1_q;
(* preserve, dont_merge *) logic       wr_rf_fpr_we_q;
(* preserve, dont_merge *) logic [4:0] wr_rf_fpr_rd_q;
(* dont_merge *) logic flush_pipe_q;
(* dont_merge *) logic flush_fe_q;
(* dont_merge, maxfan = 16 *) logic flush_dc_q;
(* dont_merge *) logic flush_ex_q;
(* dont_merge *) logic flush_spr_q;
(* dont_merge *) logic early_flush_fe_q;
(* dont_merge *) logic early_flush_ex_q;
logic        d1_early_redir;
logic [31:0] redir_pc_q;
logic [31:0] fe_redir_pc_q;
logic        last_pc_upd_q;
br_upd_t     br_upd_q;
logic        sb_commit_q;
logic [2:0]  sideband_pause_q;
(* dont_merge *) logic mchk_seen_q;
(* dont_merge *) logic mchk_dc_q;
(* dont_merge *) logic ext_irq_core_q;
logic        trace_last_q, trace_fold_q;
logic [31:0] trace_pc_q, trace_insn_q, trace_fold_insn_q;

// Pure-FF WB SPR admission, D2 mem/non-mem flags & lfs formatting/denormal state (0 LUTs before u_spr_pmu_wb/L1D!)
(* preserve, dont_merge *) logic wb_spr_v_q;
logic [9:0]  wb_spr_idx_q;
logic [4:0]  wb_sys_op_q;
(* preserve, dont_merge *) logic wb_spr_v_core_q;
(* dont_merge, maxfan = 16 *) logic wb_fwd0_v_q, wb_fwd1_v_q;
(* dont_merge *) logic wb_fwd0_is_q, wb_fwd1_is_q;
assign       wb_fwd0_v    = wb_fwd0_v_q;
assign       wb_fwd1_v    = wb_fwd1_v_q;
assign       wb_fpr_fwd_v = wb_spr_v_core_q & wb_has_fp_q;
(* dont_merge *) logic wb_valid_dc_q;
(* dont_merge *) logic wb_lfs_pend_q;
(* dont_merge *) logic wb_lfs_rd_q;
(* dont_merge *) logic wb_lfs_fpu_q;
(* preserve, dont_merge *) logic wb_lfs_is_den_q;
(* dont_merge, maxfan = 48 *) logic wb_stall_fast_q;
(* dont_merge *) logic wb_stall_dc_q;
wire         wb_hold_q = wb_lfs_pend_q | wb_cq_hold_q | wb_sp_hold_q;
wire [13:0]  wb_hold_g;
logic        pipe_quiet_cond_q;
logic        d2_is_mem_v_q;
logic        d2_non_mem_v_q;
(* dont_merge *) logic d2_is_mem_dc_q;
(* dont_merge *) logic d2_non_mem_dc_q;
logic [1:0]  lfs_st;

// Registered PMU event pulses into u_spr_pmu_wb (2-stage local split severs u_dcache -> PMU!)
logic [1:0]  pmu_ev_retired_q;
logic        pmu_disp_mem_q, pmu_disp_nonmem_q;
logic        pmu_ev_dispatched_q;
logic        pmu_ev_l1i_miss_q;
logic        pmu_ev_l1d_miss_q;
logic        pmu_ev_l2_miss_q;
logic        pmu_ev_br_mispred_q;
logic        pmu_ev_br_taken_q;
logic        pmu_ev_itlb_miss_q;
logic        pmu_ev_dtlb_miss_q;
logic        pmu_stall_dc_q, pmu_stall_core_q;
logic        pmu_ev_stall_q;
logic        pmu_ev_fpu_comp_q;
logic        pmu_ev_lwarx_q;

// Latched stwcx. store outcome for micro-op 2 (SYS_STWCX_CR)
logic        stwcx_ok_q;

// Front-end wires (IF1 -> IF2 -> FQ -> [FQ_PIPE] -> ID -> RF -> IS)
logic        if_idle;
logic        if1_req;
logic [31:0] if1_ea;
logic        if1_cancel;
tlb_xlate_t  itlb_in;
logic        if_fq_valid;
if2_to_id_t  if_fq_pkt;
logic        if_fq_ready;
logic        id_fq_ready;
logic        rf_ex_valid;
rf_to_ex_t   rf_ex_pkt;
logic        ex_ready_to_rf;
pipe_hazard_t haz_to_rf;
wb_commit_t  wb_to_rf;
logic        wb_gpr_stall;
logic        pmu_ic_access, pmu_ic_miss, pmu_hazard_stall;

// MMU & L1D wires
logic        mmu_ready, mmu_ptw_busy, mmu_tlbsync_req, mmu_tlbsync_done;
logic        mmu_if2_valid, mmu_if2_hit, mmu_if2_miss, mmu_if2_fault;
logic [19:0] mmu_if2_rpn;
logic [3:0]  mmu_if2_wimg;
logic [31:0] mmu_if2_srr1;
logic        mmu_d_req, mmu_d_store, mmu_d_is_dcbz, mmu_d_is_hint, mmu_d_is_resv, mmu_d_is_ext;
logic [31:0] mmu_d_ea;
logic        mmu_d1_valid, mmu_d1_hit, mmu_d1_miss, mmu_d1_dsi_fault, mmu_d1_align_fault;
logic [19:0] mmu_d1_rpn;
logic [3:0]  mmu_d1_wimg;
logic [31:0] mmu_d1_dsisr;
logic        ptw_req, ptw_we, ptw_ack;
logic [31:2] ptw_addr;
logic [3:0]  ptw_be;
logic [31:0] ptw_wdata, ptw_rdata;
logic        pmu_itlb_miss, pmu_dtlb_miss;

logic        dc_ready, dc_sb_drain_empty;
logic        dc_ex_valid, dc_ex_ready, dc_ex_ready_noblk, dc_ex_d2_idle;
logic [31:0] dc_ex_ea, dc_ex_insn;
logic        dc_ex_we, dc_ex_rd;
logic [2:0]  dc_ex_cop;
logic [3:0]  dc_ex_size;
logic        dc_ex_sext, dc_ex_brev, dc_ex_ljust;
logic [6:0]  dc_ex_str_bytes;
logic        dc_ex_is_fp, dc_ex_is_fsgl, dc_ex_is_multi, dc_ex_is_ext;
logic [1:0]  dc_ex_resv;
logic [63:0] dc_ex_wdata;
logic        dc_d1a_fast_valid;
logic [31:0] dc_d1a_fast_rdata;
logic        dc_d2_resp_valid, dc_wb_ready, dc_wb_older_busy;
logic [63:0] dc_d2_rdata;
logic [31:0] dc_d2_rdata_fp_lo;
logic        dc_d2_rdata_denorm, dc_d2_stwcx_ok, dc_d2_store_alloc;
logic        dc_d2_exc_valid, dc_d2_exc_is_align;
logic [31:0] dc_d2_dsisr, dc_d2_dar;
logic        dc_icbi_req, dc_icbi_ack;
logic [31:5] dc_icbi_addr;
logic        pmu_l1d_hit, pmu_l1d_miss, pmu_dcache_stall;

// L1 <-> L2 2-master arbiter & snoop coordinator wires
logic        dc_mem_req, dc_mem_we, dc_mem_line, dc_mem_dcbz, dc_mem_ack;
logic [31:2] dc_mem_addr;
logic [3:0]  dc_mem_be;
logic [255:0] dc_mem_wdata;
logic        ic_mem_req, ic_mem_we, ic_mem_line, ic_mem_ack;
logic [31:2] ic_mem_addr;
logic [3:0]  ic_mem_be;
logic [255:0] ic_mem_wdata;
logic        mem_active_q, mem_owner_q;
(* dont_merge *) logic mem_active_dc_q, mem_owner_dc_q;
logic        dc_snoop_req, dc_snoop_we, dc_snoop_ack;
logic [31:5] dc_snoop_addr;
logic        ic_snoop_req, ic_snoop_ack;
(* dont_merge *) logic snoop_req_in_q;
(* dont_merge *) logic snoop_req_dc_q;
(* preserve, dont_merge *) logic snoop_req_dc_out_q;
logic        snoop_we_in_q;
logic [31:5] snoop_addr_in_q;
logic        snp_dc_done_q, snp_ic_done_q;
logic [1:0]  ic_snp_st_q;
logic [31:5] ic_snp_addr_q;

// EX multi-cycle unit FSMs & unit wires
logic [1:0]  mul_st;
logic        div_st;
logic        fpu_st;
logic [1:0]  fsys_st;
logic [31:0] fsys_fpscr_hold_q;
logic [3:0]  fsys_cr_hold_q;
logic        fsys_fex_hold_q;

logic [31:0] alu_agu_ea_unused, alu_agu_ea_raw_unused;
logic        alu_trap_hit;
logic        alu_br_taken, alu_br_ctr_dec, alu_br_mispredict;
logic [31:0] alu_ctr_next, alu_br_target, alu_seq_pc, alu_next_pc;
logic [31:0] alu_result;
logic        alu_ca_out, alu_ov_out, alu_so_out;
logic [3:0]  alu_cr_out;

logic        mul_load;
logic [63:0] mul_product;

logic        div_start, div_ack, div_ready, div_done;
logic [31:0] div_quotient;
logic        div_overflow, div_so_out;
logic [3:0]  div_cr0_out;

logic        fpu_req_valid, fpu_req_ready, fpu_cq_req_ready, fpu_resp_valid, fpu_resp_ready;
logic [63:0] fpu_result;
logic        fpu_result_we, fpu_fex, fpu_fr_out, fpu_fi_out, fpu_fprf_we_out, fpu_cmp_out;
logic [31:0] fpu_fpscr_out, fpu_set_out;
logic [3:0]  fpu_cr_out;
logic [4:0]  fpu_fprf_out;
logic        fpu_cq_pop_valid, fpu_cq_pop_frd_we, fpu_cq_pop_fpscr_wr, fpu_cq_pop_cr_wr, fpu_cq_pop_fex;
logic [31:0] fpu_cq_pop_pc, fpu_cq_pop_insn, fpu_cq_pop_fpscr_out, fpu_cq_fpr_busy, fpu_cq_fpr_raw_busy;
logic [1:0]  fpu_cq_alloc_ptr;
logic [2:0]  fpu_cq_slot_v, fpu_cq_slot_raw_v;
logic [4:0]  fpu_cq_frd0, fpu_cq_frd1, fpu_cq_frd2, fpu_cq_head_frd;
logic        fpu_cq_pipe_byp_valid;
logic [4:0]  fpu_cq_pop_frd, fpu_cq_pipe_byp_frd;
logic [2:0]  fpu_cq_pop_cr_fld;
logic [63:0] fpu_cq_pop_result;
logic [3:0]  fpu_cq_pop_cr_out, fpu_cq_count;
logic        fpu_cq_full, fpu_cq_empty;
logic        fsys_valid, fsys_resp_valid, fsys_fex_out;
logic [31:0] fsys_fpscr_out;
logic [3:0]  fsys_cr_out;
logic        lfs_valid_i, lfs_valid_o, lfs_is_den_o;
logic [31:0] lfs_word_i;
logic [63:0] lfs_double_o;
logic [6:0]  lfs_cls_o;
logic        stfs_valid_o;
logic [31:0] stfs_word_o;

// WB SPR/PMU unit wires
logic        wb_spr_commit_ok, wb_spr_abort, wb_spr_exc_taken;
logic [12:0] wb_spr_exc_vector;
logic        wb_spr_redir_valid;
logic [31:0] wb_spr_redir_pc;
logic        wb_spr_checkstop;
logic        wb_spr_gpr_we, wb_spr_gpr2_we, wb_spr_fpr_we, wb_spr_sb_commit;
logic [5:0]  wb_spr_gpr_widx, wb_spr_gpr2_widx;
logic [31:0] wb_spr_gpr_wdata, wb_spr_gpr2_wdata;
logic [4:0]  wb_spr_fpr_widx;
logic [63:0] wb_spr_fpr_wdata;
logic [31:0] wb_spr_sys_rdata;
logic        wb_spr_spr_illegal;
logic        wb_spr_bat_we, wb_spr_sr_we, wb_spr_tlbie_pulse;
logic [3:0]  wb_spr_bat_widx, wb_spr_sr_widx;
logic [31:0] wb_spr_bat_wdata, wb_spr_sr_wdata, wb_spr_tlbie_ea;
logic        wb_spr_ic_inval, wb_spr_dc_inval;
(* dont_merge *) logic hid0_dcfi_dc_q;
logic        wb_mode_604e;
logic [31:0] wb_pvr, wb_msr, wb_cr, wb_xer, wb_lr, wb_ctr, wb_fpscr;
logic [31:0] wb_srr0, wb_srr1, wb_dar, wb_dsisr, wb_sdr1;
logic [31:0] wb_hid0, wb_hid1, wb_iabr, wb_dabr, wb_ear, wb_pir;
logic [31:0] wb_tbl, wb_tbu, wb_dec;
logic        wb_dec_pending, wb_pmu_irq_pending;
logic [31:0] wb_mmcr0, wb_mmcr1, wb_pmc1, wb_pmc2, wb_pmc3, wb_pmc4, wb_sia, wb_sda;

// 1-stage shared pipelined BAT / SR sideband bridge into u_mmu
logic        sb_bat_we_q, sb_sr_we_q;
logic [3:0]  sb_widx_q;
logic [31:0] sb_wdata_q;

// Quiescence settle counter (ensures ID/RF empty after FQ drains)
logic [1:0]  pipe_quiet_cnt;

// Last committed/redirected PC for precise asynchronous MCHK SRR0 during WB bubbles
logic [31:0] last_next_pc_q;

// =========================================================================
// Helper Functions
// =========================================================================
// Exact mirror of ppc604_spr_pmu_wb SPR legality (pre-decoded in IS for 3-LUT WB commit/redir!)
function automatic logic core_spr_known(
	input logic [9:0] n,
	input logic       is_mf,
	input logic       is_604e
);
	logic ok_lo, ok_mid, ok_bat, ok_pmu, ok_hi;
	begin
		ok_lo = (n[9:5] == 5'd0) & (
			(n[4:0] == 5'd1)  | (n[4:0] == 5'd8)  | (n[4:0] == 5'd9)  |
			(n[4:0] == 5'd18) | (n[4:0] == 5'd19) | (n[4:0] == 5'd22) |
			(n[4:0] == 5'd25) | (n[4:0] == 5'd26) | (n[4:0] == 5'd27)
		);
		ok_mid = (n[9:5] == 5'b01000) & (
			(n[4:2] == 3'b100) |
			(n[4:0] == 5'd26)  |
			(n[4:1] == 4'b1110) |
			(n[4:0] == 5'd31)  |
			(is_mf & (n[4:1] == 4'b0110))
		);
		ok_bat = (n[9:4] == 6'b100001);
		ok_pmu = (n[9:5] == 5'b11101) & (
			(is_604e & is_mf & (n[4:3] == 2'b01)) |
			((n[4:3] == 2'b11) & (~n[2] | (n[1:0] == 2'b11) | is_604e))
		);
		ok_hi = (n[9:4] == 6'b111111) & (
			(n[3:0] == 4'd0)  | (n[3:0] == 4'd2)  |
			(n[3:0] == 4'd5)  | (n[3:0] == 4'd15) |
			(is_604e & (n[3:0] == 4'd1))
		);
		core_spr_known = ok_lo | ok_mid | ok_bat | ok_pmu | ok_hi;
	end
endfunction

function automatic logic [63:0] lfs_fast_s2d(input logic [31:0] w);
	logic e_z_or_f;
	begin
		e_z_or_f     = (w[30:23] == 8'd0) | (w[30:23] == 8'hFF);
		lfs_fast_s2d = {w[31], w[30], {3{e_z_or_f ? w[30] : ~w[30]}}, w[29:0], 29'd0};
	end
endfunction

function automatic logic fpr_match_any(input dec_t d, input logic [4:0] r);
	begin
		fpr_match_any = (d.fra_rd & (d.fra == r)) |
		                (d.frb_rd & (d.frb == r)) |
		                (d.frc_rd & (d.frc == r)) |
		                (d.frd_wr & (d.frd == r));
	end
endfunction

function automatic void snoop_wr_ops(
	input  dec_t        d,
	input  logic        use_b_in,
	input  logic [63:0] fa_in,
	input  logic [63:0] fb_in,
	input  logic [63:0] fc_in,
	input  wb_commit_t  wr_in,
	output logic [63:0] fa_out,
	output logic [63:0] fb_out,
	output logic [63:0] fc_out
);
	logic fa_fp, fa_a0, fa_a1, fa_b0, fa_b1;
	logic fb_fp, fb_c0, fb_c1;
	begin
		fa_fp = d.fra_rd & wr_in.fpr_we  & (wr_in.fpr_rd  == d.fra);
		fa_a0 = d.ra_rd  & wr_in.gpr_we0 & (wr_in.gpr_rd0 == d.ra);
		fa_a1 = d.ra_rd  & wr_in.gpr_we1 & (wr_in.gpr_rd1 == d.ra);
		fa_b0 = use_b_in & wr_in.gpr_we0 & (wr_in.gpr_rd0 == d.rb);
		fa_b1 = use_b_in & wr_in.gpr_we1 & (wr_in.gpr_rd1 == d.rb);
		fa_out[31:0]  = fa_fp ? wr_in.fpr_wdata[31:0]  : fa_a0 ? wr_in.gpr_wdata0 : fa_a1 ? wr_in.gpr_wdata1 : fa_in[31:0];
		fa_out[63:32] = fa_fp ? wr_in.fpr_wdata[63:32] : fa_b0 ? wr_in.gpr_wdata0 : fa_b1 ? wr_in.gpr_wdata1 : fa_in[63:32];

		fb_fp = d.frb_rd & wr_in.fpr_we  & (wr_in.fpr_rd  == d.frb);
		fb_c0 = d.rc_rd  & wr_in.gpr_we0 & (wr_in.gpr_rd0 == d.rc);
		fb_c1 = d.rc_rd  & wr_in.gpr_we1 & (wr_in.gpr_rd1 == d.rc);
		fb_out[31:0]  = fb_fp ? wr_in.fpr_wdata[31:0]  : fb_c0 ? wr_in.gpr_wdata0 : fb_c1 ? wr_in.gpr_wdata1 : fb_in[31:0];
		fb_out[63:32] = fb_fp ? wr_in.fpr_wdata[63:32] : fb_in[63:32];

		fc_out = (d.frc_rd & wr_in.fpr_we & (wr_in.fpr_rd == d.frc)) ? wr_in.fpr_wdata : fc_in;
	end
endfunction

// =========================================================================
// Registered MMU BAT / SR Sideband Bridge (BATs & M10K SRs stored inside u_mmu)
// =========================================================================
always_ff @(posedge clk) begin
	sb_widx_q  <= wb_spr_bat_we ? wb_spr_bat_widx  : wb_spr_sr_widx;
	sb_wdata_q <= wb_spr_bat_we ? wb_spr_bat_wdata : wb_spr_sr_wdata;
end

always_ff @(posedge clk) begin
	if (reset) begin
		sb_bat_we_q <= 1'b0;
		sb_sr_we_q  <= 1'b0;
	end else begin
		sb_bat_we_q <= wb_spr_bat_we;
		sb_sr_we_q  <= wb_spr_sr_we;
	end
end

// =========================================================================
// Architectural Mode, Pause & WB Redirect Controls
// =========================================================================
// msr_fan_q breaks u_spr_pmu_wb|msr global fanout (MSR only changes on redirecting ops!)
wire msr_le_eff     = (LE_MODE != 0) ? msr_fan_q[MSR_LE] : 1'b0;
wire msr_mem_le_eff = (LE_MODE != 0) ? msr_mem_le_q      : 1'b0;
wire msr_trace      = msr_fan_q[MSR_SE] | msr_fan_q[MSR_BE];
wire fp_trap_on     = msr_fan_q[MSR_FE0] | msr_fan_q[MSR_FE1];

// All sideband pulses from u_spr_pmu_wb are registered FFs; sideband_pause_q
// holds IF1 for 2 extra cycles so mmu_bat_q/mmu_sr_q -> u_mmu.ibat_q/dbat_q settle.
wire sideband_pulse_now   = wb_spr_bat_we | wb_spr_sr_we | wb_spr_tlbie_pulse |
                            wb_spr_ic_inval | wb_spr_dc_inval | hid0_dcfi_dc_q;
wire internal_fetch_pause = fetch_pause | sideband_pulse_now | (|sideband_pause_q) |
                            ~mmu_ready | ~dc_ready | wb_spr_checkstop;

// Flat 2-level parallel WB commit / exc / redirect / SB-commit (pure-FF inputs; severs u_spr_pmu_wb 8-LUT cone!)
wire wb_v_live_fast  = wb_spr_v_core_q & ~flush_pipe_q;
wire wb_v_ok_w       = wb_v_live_fast & ~wb_spr_checkstop & ~mchk_seen_q;
wire wb_fptrap_en_w  = wb_msr[MSR_FE0] | wb_msr[MSR_FE1];
// Defer async IRQs & pending FPE while committed FPU CQ ops are draining (older pre-CQ ops take IRQs immediately!)
wire wb_first_eff    = wb_q.first & ~(fpu_cq_has_ops_q & ~any_pre_cq) & ~wb_q.did_cq_push;
wire wb_async_irq_w  = wb_first_eff & wb_msr[MSR_EE] & (ext_irq_core_q | wb_pmu_irq_pending | wb_dec_pending);
wire wb_async_fpe_w  = wb_first_eff & wb_fpscr[30] & wb_fptrap_en_w;
wire wb_sync_priv_w  = wb_sync_abort_q | (wb_q.priv & wb_msr[MSR_PR]);
wire wb_any_abort_w  = wb_sync_priv_w | wb_async_irq_w | wb_async_fpe_w;
wire wb_trace_cond_w = wb_trace_elig_q & ((wb_msr[MSR_SE] & ~wb_q.mtmsr_clr_se) | (wb_msr[MSR_BE] & wb_is_branch_q));
wire wb_post_exc_w   = (wb_q.fpen & wb_fptrap_en_w) | wb_trace_cond_w;
wire wb_mchk_exc_w   = mchk_seen_q &  wb_msr[MSR_ME];
wire wb_chkstop_w    = mchk_seen_q & ~wb_msr[MSR_ME];
wire wb_commit_fast  = wb_v_ok_w & ~wb_any_abort_w;
wire wb_exc_fast     = ~wb_spr_checkstop & ~wb_chkstop_w & (wb_mchk_exc_w | (wb_v_live_fast & (wb_any_abort_w | wb_post_exc_w)));
wire wb_br_redir     = wb_commit_fast & wb_q.last & wb_q.pc_miss;
wire wb_redir_fast   = ~wb_spr_checkstop & ~wb_chkstop_w & (wb_mchk_exc_w | (wb_v_live_fast & (wb_any_abort_w | wb_post_exc_w | wb_refetch_or_br_q)));
wire sb_commit_fast  = wb_v_ok_w & ~wb_any_abort_w & wb_store_alloc_q;
wire wb_redir_now    = wb_spr_redir_valid | (wb_spr_commit_ok & wb_v_live_fast & wb_q.last & wb_q.pc_miss & ~wb_q.did_early_redir);

// Reconstructed D1/D1B/D2/WB flags (saves 28 FFs + muxes across 4-stage pipe_op_t!)
wire d1_br_lk_w       = (d1_q.orig_br  != 2'(BR_NONE)) & d1_q.insn[0];
wire d1b_br_lk_w      = (d1b_q.orig_br != 2'(BR_NONE)) & d1b_q.insn[0];
wire d2_br_lk_w       = (d2_q.orig_br  != 2'(BR_NONE)) & d2_q.insn[0];
wire wb_br_lk_w       = (wb_q.orig_br  != 2'(BR_NONE)) & wb_q.insn[0];
wire d1b_is_mffs_w    = d1b_q.is_sys & d1b_q.rd_we & d1b_q.rd_is_fp;
wire d2_is_mffs_w     = d2_q.is_sys & d2_q.rd_we & d2_q.rd_is_fp;
wire wb_is_mffs_w     = wb_q.is_sys & wb_q.rd_we & wb_q.rd_is_fp;
wire d2_is_stwcx_w    = d2_q.is_mem & (d2_q.insn[31:26] == 6'd31) & (d2_q.insn[10:1] == 10'd150);
wire wb_is_lwarx_w    = wb_q.is_mem_rd & (wb_q.insn[31:26] == 6'd31) & (wb_q.insn[10:1] == 10'd20);
wire wb_is_icbi_w     = wb_q.is_mem & (wb_q.insn[31:26] == 6'd31) & (wb_q.insn[10:1] == 10'd982);
wire wb_is_mtmsr_w    = wb_q.is_sys & (wb_sys_op_q == 5'(SYS_MTMSR));
wire wb_is_sc_w       = wb_q.is_sc_raw & ~wb_q.iabr_hit & ~wb_q.isi & ~wb_q.ill;

// Early D1A branch misprediction redirect (-4 cycles vs WB redirect; suppresses duplicate WB redirect!)
// Fires only when no older op in D1B/D2/WB can fault/trap/redirect, no RAS op is in D1A..D2, and no IRQ/trace/FPE is active.
wire wb_async_irq_any = wb_msr[MSR_EE] & (ext_irq_core_q | wb_pmu_irq_pending | wb_dec_pending);
wire wb_fpe_pend_any  = wb_fptrap_en_w & (wb_fpscr[30] | fpscr_fex_q | older_fpscr_q);
wire d1b_unsafe_w     = d1b_unsafe_q;
wire d2_unsafe_w      = d2_unsafe_q;
// Sync-only WB hazard for d1_early_redir (async IRQ/FPE already gated directly -> severs fpu_cq_has_ops_q from dc_ex_valid!)
wire wb_sync_unsafe_w = wb_stall_fast_q | (wb_spr_v_core_q & (wb_sync_priv_w | wb_post_exc_w | wb_refetch_or_br_q));

assign d1_early_redir = d1_v & ~flush_pipe_q & ~d1_q.did_early_redir & d1_q.last & d1_q.pc_miss &
                        ~d1_q.may_exc & ~(msr_trace | wb_msr[MSR_SE] | wb_msr[MSR_BE]) &
                        ~wb_async_irq_any & ~mchk_seen_q & ~wb_spr_checkstop &
                        ~wb_fpe_pend_any & ~d1_ras_op_q & ~d1b_ras_op_q & ~d2_ras_op_q &
                        ~d1b_unsafe_q & ~d2_unsafe_q & ~wb_sync_unsafe_w & ~any_pre_cq;
// Fast 3-level redirect target (uses pure-FF wb_exc_fast/wb_q.is_rfi; severs wb_sys_op_q -> redir_pc_q[31:13]!)
wire        wb_trace_mtmsr_w = wb_v_ok_w & ~wb_any_abort_w & wb_trace_cond_w & wb_is_mtmsr_w;
wire        wb_exc_ip_w      = wb_trace_mtmsr_w ? wb_q.aux32[MSR_IP] : wb_msr[MSR_IP];
wire [31:0] wb_redir_pc_fast = {
	wb_exc_fast ? {12{wb_exc_ip_w}} : (wb_q.is_rfi ? wb_srr0[31:20] : wb_q.next_pc[31:20]),
	wb_exc_fast ? 7'd0              : (wb_q.is_rfi ? wb_srr0[19:13] : wb_q.next_pc[19:13]),
	wb_exc_fast ? wb_spr_exc_vector : (wb_q.is_rfi ? {wb_srr0[12:2], 2'b00} : wb_q.next_pc[12:0])
};

// =========================================================================
// 2-Master L1 -> L2 Memory Arbiter (Priority 1: L1D, Priority 2: L1I)
// + Unconditional L1I-Miss -> L1D Clean-Push Snoop (Both 604 & 604e Modes)
// =========================================================================
localparam logic [1:0] ICSNP_IDLE = 2'd0;
localparam logic [1:0] ICSNP_WAIT = 2'd1;
localparam logic [1:0] ICSNP_DONE = 2'd2;

wire ic_need_snp    = hid0_dce_q;
wire ic_snp_wait    = (ic_snp_st_q == ICSNP_WAIT);
wire ic_snp_match   = (ic_mem_addr[31:5] == ic_snp_addr_q);
wire ic_mem_req_eff = ic_mem_req & ~ic_snp_wait &
                      ((mem_active_q & ~mem_owner_q) | ~ic_need_snp | ((ic_snp_st_q == ICSNP_DONE) & ic_snp_match));

wire mem_grant_d = mem_active_q ?  mem_owner_q : dc_mem_req;
wire mem_grant_i = mem_active_q ? ~mem_owner_q : (~dc_mem_req & ic_mem_req_eff);

wire [31:20] mem_addr_hi_k;
ppc604_mem_addr_hi_mux u_mem_addr_hi_mux (
	.mem_active (mem_active_q),
	.mem_owner  (mem_owner_q),
	.dc_req     (dc_mem_req),
	.dc_addr_hi (dc_mem_addr[31:20]),
	.ic_addr_hi (ic_mem_addr[31:20]),
	.addr_hi_o  (mem_addr_hi_k)
);

assign mem_req    = mem_grant_d ? dc_mem_req   : (mem_grant_i ? ic_mem_req_eff : 1'b0);
assign mem_we     = mem_grant_d & dc_mem_we;
assign mem_line   = mem_grant_d ? dc_mem_line  : (mem_grant_i ? ic_mem_line    : 1'b0);
assign mem_dcbz   = mem_grant_d & dc_mem_dcbz;
assign mem_addr   = {mem_addr_hi_k, mem_grant_d ? dc_mem_addr[19:2] : ic_mem_addr[19:2]};
assign mem_be     = mem_grant_d ? dc_mem_be    : ic_mem_be;
// L1I never writes (mem_we==0 on I-grants), so drive mem_wdata directly (removes 256 loads off mem_grant_d!)
assign mem_wdata  = dc_mem_wdata;
// Dedicated local arbiter copies for u_dcache (cuts cross-chip mem_owner_q -> sb_count IC!)
assign dc_mem_ack = (mem_active_dc_q ? mem_owner_dc_q : dc_mem_req) & mem_ack;
assign ic_mem_ack = (mem_active_q    ? ~mem_owner_q   : (~dc_mem_req & ic_mem_req_eff)) & mem_ack;

always_ff @(posedge clk) begin
	if (reset) begin
		mem_active_q    <= 1'b0;
		mem_owner_q     <= 1'b1;
		mem_active_dc_q <= 1'b0;
		mem_owner_dc_q  <= 1'b1;
	end else if (~mem_active_q) begin
		if ((dc_mem_req | ic_mem_req_eff) & ~mem_ack) begin
			mem_active_q    <= 1'b1;
			mem_owner_q     <= dc_mem_req;
			mem_active_dc_q <= 1'b1;
			mem_owner_dc_q  <= dc_mem_req;
		end
	end else if (mem_ack) begin
		mem_active_q    <= 1'b0;
		mem_active_dc_q <= 1'b0;
	end
end

// =========================================================================
// Dual-Cache L1D + L1I External & L1I-Miss Snoop Coordinator (Deadlock-Free)
// =========================================================================
wire ext_dc_snoop_req = snoop_req_dc_q & ~snp_dc_done_q & ~ic_snp_wait;
assign dc_snoop_req   = snoop_req_dc_out_q;
assign dc_snoop_we    = ~ic_snp_wait & snoop_we_in_q;
assign dc_snoop_addr  = ic_snp_wait ? ic_snp_addr_q : snoop_addr_in_q;
assign ic_snoop_req   = snoop_req_in_q & ~snp_ic_done_q;
wire dc_snp_done_now  = snp_dc_done_q | (ext_dc_snoop_req & dc_snoop_ack);
wire ic_snp_done_now  = snp_ic_done_q | (ic_snoop_req & ic_snoop_ack);
wire snoop_all_done   = snoop_req_in_q & snoop_req & dc_snp_done_now & ic_snp_done_now;
assign snoop_ack      = snoop_all_done;

wire nxt_snoop_req_dc_w = ~(reset | ~snoop_req | snoop_all_done) &
                          (~snoop_req_in_q | (snoop_req_dc_q & ~(ext_dc_snoop_req & dc_snoop_ack)));
wire nxt_ic_snp_wait_w  = ~reset & (
                          ((ic_snp_st_q == ICSNP_IDLE) & ic_mem_req & ic_need_snp &
                           ~snoop_req_in_q & ~snoop_req & ~(mem_active_q & ~mem_owner_q)) |
                          ((ic_snp_st_q == ICSNP_WAIT) & ~dc_snoop_ack));

always_ff @(posedge clk) begin
	snoop_req_dc_out_q <= nxt_ic_snp_wait_w | nxt_snoop_req_dc_w;
	if (~snoop_req_in_q) begin
		snoop_we_in_q   <= snoop_we;
		snoop_addr_in_q <= snoop_addr;
	end
end

always_ff @(posedge clk) begin
	if (reset | ~snoop_req | snoop_all_done) begin
		snoop_req_in_q <= 1'b0;
		snoop_req_dc_q <= 1'b0;
		snp_dc_done_q  <= 1'b0;
		snp_ic_done_q  <= 1'b0;
	end else if (~snoop_req_in_q) begin
		snoop_req_in_q <= 1'b1;
		snoop_req_dc_q <= 1'b1;
	end else begin
		if (ext_dc_snoop_req & dc_snoop_ack) begin
			snp_dc_done_q  <= 1'b1;
			snoop_req_dc_q <= 1'b0;
		end
		if (ic_snoop_req     & ic_snoop_ack) snp_ic_done_q <= 1'b1;
	end
end

always_ff @(posedge clk) begin
	if (reset) begin
		ic_snp_st_q <= ICSNP_IDLE;
	end else begin
		case (ic_snp_st_q)
			ICSNP_IDLE: begin
				if (ic_mem_req & ic_need_snp & ~snoop_req_in_q & ~snoop_req & ~(mem_active_q & ~mem_owner_q)) begin
					ic_snp_st_q <= ICSNP_WAIT;
				end
			end
			ICSNP_WAIT: begin
				if (dc_snoop_ack)
					ic_snp_st_q <= (ic_mem_req & ic_snp_match) ? ICSNP_DONE : ICSNP_IDLE;
			end
			ICSNP_DONE: begin
				if (~ic_mem_req | ic_mem_ack | ~ic_snp_match)
					ic_snp_st_q <= ICSNP_IDLE;
			end
			default: ic_snp_st_q <= ICSNP_IDLE;
		endcase
	end
end

// Reset-free 27-bit L1I-miss snoop address latch
always_ff @(posedge clk) begin
	if ((ic_snp_st_q == ICSNP_IDLE) & ic_mem_req)
		ic_snp_addr_q <= ic_mem_addr[31:5];
end

// =========================================================================
// Front-End: ppc604_if_vipt (IF1 -> IF2 -> FQ) + ppc604_id_rf (ID -> RF)
// =========================================================================
assign itlb_in.valid      = mmu_if2_valid & mmu_if2_hit;
assign itlb_in.fault      = mmu_if2_valid & mmu_if2_fault;
assign itlb_in.align      = 1'b0;
assign itlb_in.rpn        = mmu_if2_rpn;
assign itlb_in.wimg       = mmu_if2_wimg;
assign itlb_in.srr1_dsisr = mmu_if2_srr1;

ppc604_if_vipt #(
	.BTB_BITS (BTB_BITS),
	.ITT_BITS (ITT_BITS)
) u_if_vipt (
	.clk          (clk),
	.reset        (reset),
	.reset_pc     (reset_pc),
	.mode_604e    (wb_mode_604e),
	.msr_ir       (msr_fan_q[MSR_IR]),
	.msr_le       (msr_le_eff),
	.ic_enable    (hid0_ice_q),
	.ic_lock      (hid0_ilock_q),
	.ic_inval_all (wb_spr_ic_inval),
	.iabr         (wb_iabr),
	.fetch_pause  (internal_fetch_pause),
	.if_idle      (if_idle),
	.redir_valid  (flush_fe_q | early_flush_fe_q),
	.redir_pc     (fe_redir_pc_q),
	.br_upd       (br_upd_q),
	.if1_req      (if1_req),
	.if1_ea       (if1_ea),
	.if1_cancel   (if1_cancel),
	.itlb_in      (itlb_in),
	.fq_valid     (if_fq_valid),
	.fq_pkt       (if_fq_pkt),
	.fq_ready     (if_fq_ready),
	.icbi_req     (dc_icbi_req),
	.icbi_addr    (dc_icbi_addr),
	.icbi_ack     (dc_icbi_ack),
	.snoop_req    (ic_snoop_req),
	.snoop_we     (snoop_we),
	.snoop_addr   (snoop_addr),
	.snoop_ack    (ic_snoop_ack),
	.mem_req      (ic_mem_req),
	.mem_we       (ic_mem_we),
	.mem_line     (ic_mem_line),
	.mem_addr     (ic_mem_addr),
	.mem_be       (ic_mem_be),
	.mem_wdata    (ic_mem_wdata),
	.mem_ack      (ic_mem_ack),
	.mem_rdata    (mem_rdata),
	.pmu_ic_access(pmu_ic_access),
	.pmu_ic_miss  (pmu_ic_miss)
);

// Direct FQ -> ID connection (u_if_vipt already bypasses empty fq_mem; saves 1 refill cycle & ~115 ALMs!)
assign if_fq_ready = id_fq_ready & ~(flush_fe_q | early_flush_fe_q);

ppc604_id_rf #(
	.AUTO_SCOREBOARD (1'b0)
) u_id_rf (
	.clk              (clk),
	.reset            (reset),
	.flush            (flush_fe_q | early_flush_fe_q),
	.xer_byte_cnt     (wb_xer[6:0]),
	.fq_valid         (if_fq_valid),
	.fq_pkt           (if_fq_pkt),
	.fq_ready         (id_fq_ready),
	.rf_ex_valid      (rf_ex_valid),
	.rf_ex_pkt        (rf_ex_pkt),
	.ex_ready         (ex_ready_to_rf),
	.haz_in           (haz_to_rf),
	.wb_in            (wb_to_rf),
	.wb_gpr_stall     (wb_gpr_stall),
	.pmu_hazard_stall (pmu_hazard_stall)
);

// =========================================================================
// IS Stage: Decode Prep, D1/D2/WB Operand Bypass, 32-bit AGU & RAW Check
// =========================================================================
dec_t is_dec;
assign is_dec = fill_is_dec(is_pkt.dec, is_pkt.insn);

wire [4:0] is_dec_bo_eff = (is_pkt.insn[31:26] == 6'd18) ? 5'b10100 :
                           (is_dec.br == BR_CTR)         ? (is_dec.bo | 5'b00100) :
                                                           is_dec.bo;

wire is_is_alu     = (is_dec.unit == UNIT_ALU);
wire is_is_mul     = (is_dec.unit == UNIT_MUL);
wire is_is_div     = (is_dec.unit == UNIT_DIV);
wire is_is_fpu     = (is_dec.unit == UNIT_FPU);
wire is_is_sys     = (is_dec.unit == UNIT_SYS) | (is_dec.unit == UNIT_NONE);
wire is_is_mem     = is_dec.mem_rd | is_dec.mem_wr | is_dec.mem_ext;
wire is_is_fsys    = is_is_sys & ((is_dec.sys == SYS_MTFSF)  | (is_dec.sys == SYS_MTFSFI) |
                                  (is_dec.sys == SYS_MTFSB0) | (is_dec.sys == SYS_MTFSB1) |
                                  (is_dec.sys == SYS_MCRFS));
wire is_is_sys_rd  = is_is_sys & ((is_dec.sys == SYS_MFCR)  | (is_dec.sys == SYS_MFSPR) |
                                  (is_dec.sys == SYS_MFMSR) | (is_dec.sys == SYS_MFSR));
wire is_is_mffs    = is_is_sys & (is_dec.sys == SYS_MFFS);
wire is_is_sys_cr  = is_is_sys & ((is_dec.sys == SYS_MTCRF) | (is_dec.sys == SYS_MCRF) |
                                  (is_dec.sys == SYS_CRLOG) | (is_dec.sys == SYS_MCRXR) |
                                  (is_dec.sys == SYS_STWCX_CR) | (is_is_mffs & is_dec.cr_wr));
wire is_is_xer_sys = is_is_sys & (((is_dec.sys == SYS_MTSPR) & (is_dec.spr == 10'd1)) |
                                  (is_dec.sys == SYS_MCRXR));

wire       is_op31    = (is_pkt.insn[31:26] == 6'd31);
wire [9:0] is_xo10    = is_pkt.insn[10:1];
wire is_is_sync       = is_is_sys & (is_dec.sys == SYS_NOP) & is_op31 & (is_xo10 == 10'd598);
wire is_is_eieio      = is_is_sys & (is_dec.sys == SYS_NOP) & is_op31 & (is_xo10 == 10'd854);
wire is_is_tlbsync    = is_is_sys & (is_dec.sys == SYS_NOP) & is_op31 & (is_xo10 == 10'd566);
wire is_is_rfi        = is_is_sys & (is_dec.sys == SYS_RFI);
wire is_is_mtmsr      = is_is_sys & (is_dec.sys == SYS_MTMSR);
wire is_is_mtsr       = is_is_sys & (is_dec.sys == SYS_MTSR);
wire is_is_tlbie      = is_is_sys & (is_dec.sys == SYS_TLBIE);
wire is_is_isync      = is_is_sys & (is_dec.sys == SYS_ISYNC);
wire is_is_sc         = is_is_sys & (is_dec.sys == SYS_SC);
wire is_is_mtspr      = is_is_sys & (is_dec.sys == SYS_MTSPR);
wire is_mtspr_xlate   = is_is_mtspr & ((is_dec.spr == 10'd25) | (is_dec.spr[9:4] == 6'b100001) |
                                       (is_dec.spr == 10'd1008));
wire is_mtspr_dbg     = is_is_mtspr & ((is_dec.spr == 10'd1010) | (is_dec.spr == 10'd1013) |
                                       (is_dec.spr == 10'd282)  | (is_dec.spr[9:3] == 7'b1110111));
wire is_is_xlate      = is_is_tlbie | is_is_mtsr | is_is_isync | is_mtspr_xlate;
wire is_is_icbi       = is_is_mem & (is_dec.cop == CK_ICBI);

// Pre-execution faults (evaluated in IS using pre-registered packet fault bit + local registered MSR/FEX)
wire is_fp_unavail = is_dec.fp_use & ~msr_fan_q[MSR_FP];
wire is_priv_exc   = is_dec.priv & msr_fan_q[MSR_PR];
wire is_fpe_pend   = is_pkt.first & fpscr_fex_q & fp_trap_on;
wire is_pre_exc    = is_pre_exc_pkt_q | is_priv_exc | is_fp_unavail | is_fpe_pend;

wire is_is_serial  = ~is_pre_exc & is_serial_raw_q;

// Disable branch folding when MSR[SE] or MSR[BE] single-step/branch trace is active
wire is_fold_eff = ~is_pre_exc & is_pkt.fold & ~msr_trace;
wire is_cf_eff   = ~is_pre_exc & is_pkt.cf   & ~msr_trace;

wire [1:0] is_br_kind = is_cf_eff ? ((is_pkt.cf_kind == 2'd1) ? 2'(BR_LR) :
                                     (is_pkt.cf_kind == 2'd2) ? 2'(BR_CTR) : 2'(BR_IMM))
                                  : 2'(is_dec.br);
wire [4:0] is_br_bo   = is_cf_eff ? is_pkt.cf_bo : is_dec_bo_eff;
wire [4:0] is_br_bi   = is_cf_eff ? is_pkt.cf_bi : is_dec.bi;

// ---- IS GPR Bypass (D1 > D1B > D2 > WB > is_pkt; WR already snooped on entry/hold!) ----
// D1A ALU CR0 / CMP CR / MUL CR0 evaluation from registered D1A outputs (cuts EX rot/mul -> CR0!)
wire       d1_alu_eq       = (d1_alu_res_q == 32'd0);
wire       d1_alu_so       = d1_alu_so_in_q | (d1_alu_oe_q & d1_alu_ov_q);
wire       d1_cmp_s_ge     = d1_alu_res_q[31] ^ d1_alu_ov_q;
wire       d1_cmp_lt       = (d1_alu_signed_q ? ~d1_cmp_s_ge : d1_q.ca_val) & ~d1_alu_eq;
wire       d1_cmp_gt       = ~d1_cmp_lt & ~d1_alu_eq;
wire [3:0] d1_alu_cr_calc  = d1_alu_is_cmp_q
	? {d1_cmp_lt, d1_cmp_gt, d1_alu_eq, d1_alu_so_in_q}
	: {d1_alu_res_q[31], ~d1_alu_res_q[31] & ~d1_alu_eq, d1_alu_eq, d1_alu_so};

wire       d1_mul_eq       = (d1_q.rd_val[31:0] == 32'd0);
wire       d1_mul_so       = d1_alu_so_in_q | (d1_alu_oe_q & d1_q.ov_val);
wire [3:0] d1_mul_cr0      = {d1_q.rd_val[31], ~d1_q.rd_val[31] & ~d1_mul_eq, d1_mul_eq, d1_mul_so};

// Effective D1 forwarding data/CR reads stage rd_val directly (eliminates 304 duplicate fwd/ffwd FFs!)
wire [3:0]  d1_cr_val_eff   = d1_use_alu_cr_q  ? d1_alu_cr_calc :
                              d1_use_mul_cr_q  ? d1_mul_cr0     : d1_q.cr_val;
wire [31:0] d1_rd_val_lo    = d1_use_alu_res_q ? d1_alu_res_q   : d1_q.rd_val[31:0];

// Ultra-flat 2-LUT pure-FF EX(fast-IS)/D1A/D1B/D2 + dual-port WB GPR bypass (isolated ppc604_is_gpr_byp blocks MUX_RESTRUCTURE!)
wire        ex_hit_a      = ex_fast_gpr_v_q & is_ex_eq_a_q;
wire        d1_hit_a      = d1_fwd_is_q     & is_d1_eq_a_q;
wire        d1b_hit_a     = d1b_fwd_is_q    & is_d1b_eq_a_q;
wire        d1b_ld_hit_a  = d1b_ld_fwd_is_q & is_d1b_ld_eq_a_q;
wire        d1b_any_hit_a = d1b_hit_a       | d1b_ld_hit_a;
wire        d2_hit_a      = d2_fwd_is_q     & is_d2_eq_a_q;
wire        d2_ld_hit_a   = d2_ld_fwd_is_q  & is_d2_ld_eq_a_q;
wire        wb0_hit_a     = wb_fwd0_is_q    & is_wb0_eq_a_q;
wire        wb1_hit_a     = wb_fwd1_is_q    & is_wb1_eq_a_q;
wire [31:0] is_op_a;

wire        ex_hit_b      = ex_fast_gpr_v_q & is_ex_eq_b_q;
wire        d1_hit_b      = d1_fwd_is_q     & is_d1_eq_b_q;
wire        d1b_hit_b     = d1b_fwd_is_q    & is_d1b_eq_b_q;
wire        d1b_ld_hit_b  = d1b_ld_fwd_is_q & is_d1b_ld_eq_b_q;
wire        d1b_any_hit_b = d1b_hit_b       | d1b_ld_hit_b;
wire        d2_hit_b      = d2_fwd_is_q     & is_d2_eq_b_q;
wire        d2_ld_hit_b   = d2_ld_fwd_is_q  & is_d2_ld_eq_b_q;
wire        wb0_hit_b     = wb_fwd0_is_q    & is_wb0_eq_b_q;
wire        wb1_hit_b     = wb_fwd1_is_q    & is_wb1_eq_b_q;
wire [31:0] is_op_b;

wire        ex_hit_c      = ex_fast_gpr_v_q & is_ex_eq_c_q;
wire        d1_hit_c      = d1_fwd_is_q     & is_d1_eq_c_q;
wire        d1b_hit_c     = d1b_fwd_is_q    & is_d1b_eq_c_q;
wire        d1b_ld_hit_c  = d1b_ld_fwd_is_q & is_d1b_ld_eq_c_q;
wire        d1b_any_hit_c = d1b_hit_c       | d1b_ld_hit_c;
wire        d2_hit_c      = d2_fwd_is_q     & is_d2_eq_c_q;
wire        d2_ld_hit_c   = d2_ld_fwd_is_q  & is_d2_ld_eq_c_q;
wire        wb0_hit_c     = wb_fwd0_is_q    & is_wb0_eq_c_q;
wire        wb1_hit_c     = wb_fwd1_is_q    & is_wb1_eq_c_q;
wire [31:0] c_ex_d1_w     = ex_hit_c ? ex_fast_val_q : d1_rd_val_lo;
wire [31:0] c_d1b_w       = (d1b_aux_fwd_is_q & is_d1b_eq_c_q) ? d1b_q.aux32 : d1b_q.rd_val[31:0];
wire [31:0] c_d2_w        = (d2_aux_fwd_is_q  & is_d2_eq_c_q)  ? d2_q.aux32  : d2_q.rd_val[31:0];
wire [31:0] c_wb_w        = wb0_hit_c ? wb_q.rd_val[31:0] : wb_q.aux32;
wire [31:0] c_lo_data     = (d2_hit_c | d2_ld_hit_c) ? c_d2_w : ((wb0_hit_c | wb1_hit_c) ? c_wb_w : is_fop_b_q[31:0]);
wire [31:0] is_op_c       = (ex_hit_c | d1_hit_c) ? c_ex_d1_w : (d1b_any_hit_c ? c_d1b_w : c_lo_data);

ppc604_is_gpr_byp u_gpr_byp_a (
	.ex_v_in        (ex_fast_gpr_v_q),
	.ex_eq_in       (is_ex_eq_a_q),
	.d1_hit         (d1_hit_a),
	.d1b_hit        (d1b_hit_a),
	.d1b_ld_hit     (d1b_ld_hit_a),
	.d2_hit         (d2_hit_a),
	.d2_ld_hit      (d2_ld_hit_a),
	.wb0_v_in       (wb_fwd0_is_q),
	.wb0_eq_in      (is_wb0_eq_a_q),
	.wb1_v_in       (wb_fwd1_is_q),
	.wb1_eq_in      (is_wb1_eq_a_q),
	.d1_use_alu     (d1_use_alu_res_q),
	.d1b_use_aux_in (d1b_aux_fwd_is_q),
	.d1b_eq_in      (is_d1b_eq_a_q),
	.d2_use_aux_in  (d2_aux_fwd_is_q),
	.d2_eq_in       (is_d2_eq_a_q),
	.ex_val         (ex_fast_val_q),
	.d1_alu         (d1_alu_res_q),
	.d1_rd          (d1_q.rd_val[31:0]),
	.d1b_aux        (d1b_q.aux32),
	.d1b_rd         (d1b_q.rd_val[31:0]),
	.d2_aux         (d2_q.aux32),
	.d2_rd          (d2_q.rd_val[31:0]),
	.wb_rd          (wb_q.rd_val[31:0]),
	.wb_aux         (wb_q.aux32),
	.rf_val         (is_fop_a_q[31:0]),
	.out            (is_op_a)
);

ppc604_is_gpr_byp u_gpr_byp_b (
	.ex_v_in        (ex_fast_gpr_v_q),
	.ex_eq_in       (is_ex_eq_b_q),
	.d1_hit         (d1_hit_b),
	.d1b_hit        (d1b_hit_b),
	.d1b_ld_hit     (d1b_ld_hit_b),
	.d2_hit         (d2_hit_b),
	.d2_ld_hit      (d2_ld_hit_b),
	.wb0_v_in       (wb_fwd0_is_q),
	.wb0_eq_in      (is_wb0_eq_b_q),
	.wb1_v_in       (wb_fwd1_is_q),
	.wb1_eq_in      (is_wb1_eq_b_q),
	.d1_use_alu     (d1_use_alu_res_q),
	.d1b_use_aux_in (d1b_aux_fwd_is_q),
	.d1b_eq_in      (is_d1b_eq_b_q),
	.d2_use_aux_in  (d2_aux_fwd_is_q),
	.d2_eq_in       (is_d2_eq_b_q),
	.ex_val         (ex_fast_val_q),
	.d1_alu         (d1_alu_res_q),
	.d1_rd          (d1_q.rd_val[31:0]),
	.d1b_aux        (d1b_q.aux32),
	.d1b_rd         (d1b_q.rd_val[31:0]),
	.d2_aux         (d2_q.aux32),
	.d2_rd          (d2_q.rd_val[31:0]),
	.wb_rd          (wb_q.rd_val[31:0]),
	.wb_aux         (wb_q.aux32),
	.rf_val         (is_fop_a_q[63:32]),
	.out            (is_op_b)
);

// ---- Pure-FF IS FPR Bypass (WB + 0-lag CQ pipe/pop + WR -> IS; 2 LUT5s/bit!) ----
wire        wb_lfs_is_den   = wb_lfs_is_den_q;
wire        wb_fpr_live_v   = wb_fpr_fwd_v & ~flush_pipe_q;
wire        cq_fp_pop_v     = cq_pop_fire & fpu_cq_pop_frd_we;
wire        cq_byp_ok_w     = ~flush_pipe_q & ~any_pre_cq;
wire        pipe_fpr_v      = fpu_cq_pipe_byp_valid & cq_byp_ok_w;
wire        cq_pop_fpr_v    = fpu_cq_pop_valid & fpu_cq_pop_frd_we & cq_byp_ok_w;

wire        wb_eq_fra       = is_dec.fra_rd & (wb_q.rd[4:0]          == is_dec.fra);
wire        wb_eq_frb       = is_dec.frb_rd & (wb_q.rd[4:0]          == is_dec.frb);
wire        wb_eq_frc       = is_dec.frc_rd & (wb_q.rd[4:0]          == is_dec.frc);
wire        wb_eq_frd       = is_dec.frd_wr & (wb_q.rd[4:0]          == is_dec.frd);
wire        cq_eq_fra       = is_dec.fra_rd & (fpu_cq_pop_frd        == is_dec.fra);
wire        cq_eq_frb       = is_dec.frb_rd & (fpu_cq_pop_frd        == is_dec.frb);
wire        cq_eq_frc       = is_dec.frc_rd & (fpu_cq_pop_frd        == is_dec.frc);
wire        cq_eq_frd       = is_dec.frd_wr & (fpu_cq_pop_frd        == is_dec.frd);

(* keep *) wire wb_fhit_a   = wb_fpr_fwd_v & ~flush_pipe_q & is_wb_eq_fa_q;
(* keep *) wire pipe_fhit_a = fpu_cq_pipe_byp_valid & ~flush_pipe_q & ~any_pre_cq_q & is_dec.fra_rd & (fpu_cq_pipe_byp_frd == is_dec.fra);
(* keep *) wire cq_fhit_a   = fpu_cq_pop_valid & fpu_cq_pop_frd_we & ~flush_pipe_q & ~any_pre_cq_q & is_cq_pop_eq_a_q;
wire        wr_fhit_a       = wr_q.fpr_we   & is_dec.fra_rd & (wr_q.fpr_rd           == is_dec.fra);
wire [63:0] live_fval_a     = wb_fhit_a ? wb_rd_val64 : (pipe_fhit_a ? fpu_result : fpu_cq_pop_result);
wire [63:0] is_fop_a        = (wb_fhit_a | pipe_fhit_a | cq_fhit_a) ? live_fval_a :
                              (wr_fhit_a ? wr_q.fpr_wdata : is_fop_a_q);

(* keep *) wire wb_fhit_b   = wb_fpr_fwd_v & ~flush_pipe_q & is_wb_eq_fb_q;
(* keep *) wire pipe_fhit_b = fpu_cq_pipe_byp_valid & ~flush_pipe_q & ~any_pre_cq_q & is_dec.frb_rd & (fpu_cq_pipe_byp_frd == is_dec.frb);
(* keep *) wire cq_fhit_b   = fpu_cq_pop_valid & fpu_cq_pop_frd_we & ~flush_pipe_q & ~any_pre_cq_q & is_cq_pop_eq_b_q;
wire        wr_fhit_b       = wr_q.fpr_we   & is_dec.frb_rd & (wr_q.fpr_rd           == is_dec.frb);
wire [63:0] live_fval_b     = wb_fhit_b ? wb_rd_val64 : (pipe_fhit_b ? fpu_result : fpu_cq_pop_result);
wire [63:0] is_fop_b        = (wb_fhit_b | pipe_fhit_b | cq_fhit_b) ? live_fval_b :
                              (wr_fhit_b ? wr_q.fpr_wdata : is_fop_b_q);

(* keep *) wire wb_fhit_c   = wb_fpr_fwd_v & ~flush_pipe_q & is_wb_eq_fc_q;
(* keep *) wire pipe_fhit_c = fpu_cq_pipe_byp_valid & ~flush_pipe_q & ~any_pre_cq_q & is_dec.frc_rd & (fpu_cq_pipe_byp_frd == is_dec.frc);
(* keep *) wire cq_fhit_c   = fpu_cq_pop_valid & fpu_cq_pop_frd_we & ~flush_pipe_q & ~any_pre_cq_q & is_cq_pop_eq_c_q;
wire        wr_fhit_c       = wr_q.fpr_we   & is_dec.frc_rd & (wr_q.fpr_rd           == is_dec.frc);
wire [63:0] live_fval_c     = wb_fhit_c ? wb_rd_val64 : (pipe_fhit_c ? fpu_result : fpu_cq_pop_result);
wire [63:0] is_fop_c        = (wb_fhit_c | pipe_fhit_c | cq_fhit_c) ? live_fval_c :
                              (wr_fhit_c ? wr_q.fpr_wdata : is_fop_c_q);

// ---- Special-Register Forwarding (Nibble-first 4-bit CR bypass + XER[CA/SO], LR, CTR incl. Fast-IS EX!) ----
// Selecting the single target CR field before stage bypass cuts 2 LUT levels AND ~80 ALMs!
// When is_pre_exc==1 the branch is killed in EX, so sever is_pre_exc from CR bit lookup!
wire [4:0] is_cr_bi_fast = (is_pkt.cf & ~msr_trace) ? is_pkt.cf_bi : is_dec.bi;
wire [2:0] is_br_fld     = is_br_fld_q;
wire [1:0] is_br_bit     = 2'd3 - is_cr_bi_fast[1:0];
wire       is_cr_ex_h    = ex_fast_cr_v_q & (ex_q.cr_fld  == is_br_fld);
wire       is_cr_d1_h    = d1_v  & d1_q.cr_we  & (d1_q.cr_fld  == is_br_fld);
wire       is_cr_d1b_h   = d1b_v & d1b_q.cr_we & (d1b_q.cr_fld == is_br_fld);
wire       is_cr_d2_h    = d2_v  & d2_q.cr_we  & (d2_q.cr_fld  == is_br_fld);
wire       is_cr_wb_h    = wb_v  & wb_q.cr_we  & (wb_q.cr_fld  == is_br_fld);
wire [3:0] is_cr_nib     = is_cr_ex_h  ? ex_fast_cr_val_q :
                           is_cr_d1_h  ? d1_cr_val_eff    :
                           is_cr_d1b_h ? d1b_q.cr_val     :
                           is_cr_d2_h  ? d2_q.cr_val      :
                           is_cr_wb_h  ? wb_q.cr_val      :
                                         wb_cr[31 - 4*is_br_fld -: 4];
wire       is_cr_bit_w   = is_cr_nib[is_br_bit];

wire is_ca_in = ex_fast_ca_v_q        ? ex_fast_ca_val_q :
                (d1_v  & d1_q.ca_we)  ? d1_q.ca_val      :
                (d1b_v & d1b_q.ca_we) ? d1b_q.ca_val     :
                (d2_v  & d2_q.ca_we)  ? d2_q.ca_val      :
                (wb_v  & wb_q.ca_we)  ? wb_q.ca_val      : wb_xer[29];

wire is_so_in = wb_xer[31] |
                (wb_v  & wb_q.ov_we  & wb_q.ov_val)  |
                (d2_v  & d2_q.ov_we  & d2_q.ov_val)  |
                (d1b_v & d1b_q.ov_we & d1b_q.ov_val) |
                (d1_v  & d1_q.ov_we  & d1_q.ov_val)  |
                (ex_fast_ov_v_q      & ex_fast_ov_val_q);

// Pre-added 32-bit forwarded LR + pre-registered 1-bit stage LR valid FFs (pure 2-LUT5 mux in IS, ZERO 30b adder!)
(* keep *) wire [31:0] is_lr_hi_w = ex_fast_lr_v_q ? ex_fast_val_q : (d1_lr_fwd_is_q ? d1_lr_val_q : d1b_lr_val_q);
(* keep *) wire [31:0] is_lr_lo_w = d2_lr_fwd_is_q ? d2_lr_val_q   : (wb_lr_fwd_is_q ? wb_lr_val_q : wb_lr);
wire [31:0]            is_lr_in   = (ex_fast_lr_v_q | d1_lr_fwd_is_q | d1b_lr_fwd_is_q) ? is_lr_hi_w : is_lr_lo_w;

wire [31:0] is_ctr_in  = ex_fast_ctr_v_q        ? ex_fast_val_q     :
                         (d1_v  & d1_q.ctr_we)  ? d1_q.aux32        :
                         (d1b_v & d1b_q.ctr_we) ? d1b_q.aux32       :
                         (d2_v  & d2_q.ctr_we)  ? d2_q.aux32        :
                         (wb_v  & wb_q.ctr_we)  ? wb_q.aux32        : wb_ctr;

// ---- Fast-IS 0-Bubble (1.0 IPC) ALU / Logic / EXTS / CMP / Update-EA / LR / CTR Unit ----
// Executes fast 1-cycle integer ops directly in IS into registered ex_fast_*_q FFs so EX forwards
// from pure FFs back into IS with 0 stall bubbles and zero combinational u_alu_rot -> IS path.
// Shared 32-bit adder computes ALU_ADD, ALU_CMP, and memory EA (sever is_pre_exc from datapath -> cuts 2 LUTs off ex_fast_cr_val_q!).
wire is_alu_op_raw    = is_is_alu & ~is_is_mem;
wire is_pure_alu      = ~is_pre_exc & is_alu_op_raw;
wire is_fast_alu_add  = is_pure_alu & (is_dec.ic.alu_op == ALU_ADD);
wire is_fast_alu_cmp  = is_pure_alu & (is_dec.ic.alu_op == ALU_CMP);
wire is_fast_alu_log  = is_pure_alu & (is_dec.ic.alu_op == ALU_LOGIC);
wire is_fast_alu_gpr  = ~is_pre_exc & (is_fast_add_q | is_fast_log_q | is_fast_exts_q | is_fast_rot_q);
wire is_fast_mem_upd  = ~is_pre_exc & is_is_mem & (is_dec.upd | (is_dec.mem_wr & is_dec.rd_wr));
wire is_fast_cmp_d    = is_alu_op_raw & (is_dec.ic.alu_op == ALU_CMP);

// Dedicated native Cyclone V hard carry-chain AGU (ex_ea_q) + Fast-IS ALU (ex_fast_val_q, OV, CA, CMP)
wire        is_add_inv_a = is_alu_op_raw & is_dec.ic.inv_a;
wire        is_add_ci    = is_alu_op_raw & ((is_dec.ic.cin == CIN_ONE) | ((is_dec.ic.cin == CIN_CA) & is_ca_in));
wire [31:0] is_ea_ff_in_w;
wire [32:0] is_add_sum;
wire        is_add_ov;

ppc604_ea_agu_unit u_ea_agu (
	.op_a    (is_op_a),
	.op_b    (is_op_b),
	.is_dcbz (is_fast_dcbz_q),
	.ea_out  (is_ea_ff_in_w)
);

// Fast logical & sign-extend + 1-LUT6 truth-table is_z_vec + 2-LUT6 zero-detect tree (cuts 3 serial LUTs off ex_fast_cr_val_q!)
wire [31:0]            is_log_b   = is_dec.ic.log_inv_b ? ~is_op_b : is_op_b;
wire [31:0]            is_log_raw = (is_dec.ic.log_op == LOG_OR)  ? (is_op_a | is_log_b) :
                                    (is_dec.ic.log_op == LOG_XOR) ? (is_op_a ^ is_log_b) :
                                                                    (is_op_a & is_log_b);
(* keep *) wire [31:0] is_log_res = is_dec.ic.log_inv_out ? ~is_log_raw : is_log_raw;
wire [3:0]             is_log_b_tt  = is_dec.ic.log_inv_b ? 4'b0101 : 4'b1010;
wire [3:0]             is_log_raw_tt = (is_dec.ic.log_op == LOG_OR)  ? (4'b1100 | is_log_b_tt) :
                                       (is_dec.ic.log_op == LOG_XOR) ? (4'b1100 ^ is_log_b_tt) :
                                                                       (4'b1100 & is_log_b_tt);
(* keep *) wire [3:0]  is_z_tt    = is_fast_cmp_d ? 4'b0110 :
                                    (is_dec.ic.log_inv_out ? ~is_log_raw_tt : is_log_raw_tt);
(* keep *) wire [31:0] is_z_vec;
genvar gi_zv;
generate
	for (gi_zv = 0; gi_zv < 32; gi_zv++) begin : g_is_z_vec
		assign is_z_vec[gi_zv] = is_op_a[gi_zv]
		                         ? (is_op_b[gi_zv] ? is_z_tt[3] : is_z_tt[2])
		                         : (is_op_b[gi_zv] ? is_z_tt[1] : is_z_tt[0]);
	end
endgenerate
(* keep *) wire [5:0]  is_z_grp = {
	|is_z_vec[31:30],
	|is_z_vec[29:24],
	|is_z_vec[23:18],
	|is_z_vec[17:12],
	|is_z_vec[11:6],
	|is_z_vec[5:0]
};
(* keep *) wire        is_fast_z_w = ~(|is_z_grp);

wire [31:0] is_exts_res  = is_dec.ic.ext_byte ? {{24{is_op_a[7]}},  is_op_a[7:0]} :
                                                {{16{is_op_a[15]}}, is_op_a[15:0]};

// Fast-IS 0-bubble immediate rlwinm (2 explicit (* keep *) LUT stages: 0/8/16/24 -> 0/2/4/6; stage-3 0/1 & mask folded into u_fast_alu!)
wire [4:0]             is_sh5   = is_pkt.insn[15:11];
(* keep *) wire [31:0] is_rl_s1 = is_sh5[4]
                                  ? (is_sh5[3] ? {is_op_a[7:0],   is_op_a[31:8]}   : {is_op_a[15:0],  is_op_a[31:16]})
                                  : (is_sh5[3] ? {is_op_a[23:0],  is_op_a[31:24]}  : is_op_a);
(* keep *) wire [31:0] is_rl_s2 = is_sh5[2]
                                  ? (is_sh5[1] ? {is_rl_s1[25:0], is_rl_s1[31:26]} : {is_rl_s1[27:0], is_rl_s1[31:28]})
                                  : (is_sh5[1] ? {is_rl_s1[29:0], is_rl_s1[31:30]} : is_rl_s1);

// Registered D1A -> EX (1-bubble 32-bit integer L1D hit!) + D2 -> EX (int miss + 64-bit lfd) load forwarding
// D1A int hits also latch into d1b_q.rd_val[31:0] at D1A->D1B so D1B/D2 consumers get 0-bubble pure-FF IS bypass!
// Pure single-bit stage load valid FFs (d1_gld_v_q..d2_fld_v_q) sever d1_vec_q/d2_vec_q from all IS/busy paths!
wire ex_gld_v       = ex_v  & ex_q.is_mem_rd  & ex_q.rd_we  & ~ex_q.rd_is_fp;
wire d1_gld_v       = d1_gld_v_q;
wire d1b_gld_miss_v = d1b_gld_v_q & ~d1b_ld_fwd_v;
wire d1b_fld_miss_v = d1b_fld_v_q;
wire d2_gld_v       = d2_gld_v_q;
wire d2_fld_v       = d2_fld_v_q;
wire d2_gld_miss_v  = d2_gld_v_q & ~d2_ld_fwd_v;
wire d2_fld_miss_v  = d2_fld_v_q;

wire d1_eq_rc    = is_dec.rc_rd & (d1_q.rd  == is_dec.rc);
wire d2_eq_rc    = is_dec.rc_rd & (d2_q.rd  == is_dec.rc);

wire d2_eq_fra   = is_dec.fra_rd & (d2_q.rd[4:0]  == is_dec.fra);
wire d2_eq_frb   = is_dec.frb_rd & (d2_q.rd[4:0]  == is_dec.frb);
wire d2_eq_frc   = is_dec.frc_rd & (d2_q.rd[4:0]  == is_dec.frc);
wire d2_eq_frd   = is_dec.frd_wr & (d2_q.rd[4:0]  == is_dec.frd);

// Operand mux selects omit ~is_pre_exc (ex_fop_a/b/c_q are don't-care on pre-exc -> cuts 192 fanouts off is_pre_exc!)
wire is_d1a_ld_a  = d1_gld_v_q & is_d1_ld_eq_a_q & ~ex_hit_a;
wire is_d1a_ld_b  = d1_gld_v_q & is_d1_ld_eq_b_q & ~ex_hit_b;
wire is_d1a_ld_c  = d1_gld_v_q & is_d1_ld_eq_c_q & ~ex_hit_c;

wire is_d2_ld_a   = d2_gld_miss_v & is_d2_ld_eq_a_q & ~(ex_hit_a | d1_hit_a | (d1_gld_v_q & is_d1_ld_eq_a_q) | d1b_any_hit_a);
wire is_d2_ld_b   = d2_gld_miss_v & is_d2_ld_eq_b_q & ~(ex_hit_b | d1_hit_b | (d1_gld_v_q & is_d1_ld_eq_b_q) | d1b_any_hit_b);
wire is_d2_ld_c   = d2_gld_miss_v & is_d2_ld_eq_c_q & ~(ex_hit_c | d1_hit_c | (d1_gld_v_q & is_d1_ld_eq_c_q) | d1b_any_hit_c);

wire is_d2_fld_a  = d2_fld_miss_v & is_d2_fld_eq_a_q;
wire is_d2_fld_b  = d2_fld_miss_v & is_d2_fld_eq_b_q;
wire is_d2_fld_c  = d2_fld_miss_v & is_d2_fld_eq_c_q;

wire       dc_d1a_hit_ok      = dc_d1a_fast_valid & d1_from_ex_q;
// 1-LUT6 pure-FF conservative load-on-A/B indicator (severs d2_vec_q, ex_hit_a/b & is_dec from all_gbusy_q/fast_v!)
wire       is_uses_ld_ab_fast = (d1_gld_v_q & (is_d1_ld_eq_a_q | is_d1_ld_eq_b_q)) |
                                (d2_gld_miss_v & (is_d2_ld_eq_a_q | is_d2_ld_eq_b_q));
wire [2:0] is_d1a_miss_vec    = {3{~is_pre_exc & ~dc_d1a_hit_ok}} & {is_d1a_ld_c, is_d1a_ld_b, is_d1a_ld_a};
wire [5:0] is_d2_cap_vec      = {6{~is_pre_exc}} & {is_d2_fld_c, is_d2_fld_b, is_d2_fld_a, is_d2_ld_c, is_d2_ld_b, is_d2_ld_a};

// Pure-FF 1-LUT6 D1B integer load miss & update-load base guard
wire is_wait_d1b_ld  = d1b_gld_miss_v & (is_d1b_ld_eq_a_q | is_d1b_ld_eq_b_q | is_d1b_ld_eq_c_q);
wire is_wait_ld_haz  = is_wait_d1b_ld | (is_upd_mem_q & is_uses_ld_ab_fast);

// Fast-IS 0-bubble mflr / mfctr (pre-registered in RF->IS -> ZERO is_dec.spr decoder on ex_fop_c_q/all_gbusy_q!)
wire is_is_mflr     = ~is_pre_exc & is_mflr_q;
wire is_is_mfctr    = ~is_pre_exc & is_mfctr_q;
wire is_fast_spr_rd = is_is_mflr | is_is_mfctr;

// Fast GPR result (4:1 mux per bit!) & carry-free fused CMP/LOG CR0 outputs
// Suppress fast-IS ALU/CR/CA/OV/LR/CTR forwarding when op_a/op_b depends on D1A/D2 load (resolved in EX -> D1A!).
wire        is_fast_alu_gpr_eff = ~is_pre_exc & is_fast_alu_gpr_q & ~is_uses_ld_ab_fast;
wire        is_fast_gpr_v   = is_fast_alu_gpr_eff | (is_fast_mem_upd & ~is_uses_ld_ab_fast) | is_fast_spr_rd;
wire [5:0]  is_fast_gpr_idx = is_dec.upd ? is_dec.ra : is_dec.rd;

wire        is_cmp_s_ge     = is_add_sum[31] ^ is_add_ov;
wire        is_cmp_lt_raw   = is_dec.ic.is_signed ? ~is_cmp_s_ge : is_add_sum[32];
wire        is_fast_cr_v    = ~is_uses_ld_ab_fast & is_dec.cr_wr & (is_fast_alu_cmp | is_fast_alu_log);
wire [3:0]  is_fast_cr_val  = {
	is_fast_cmp_d ? (is_cmp_lt_raw & ~is_fast_z_w) : is_log_res[31],
	(is_fast_cmp_d ? ~is_cmp_lt_raw : ~is_log_res[31]) & ~is_fast_z_w,
	is_fast_z_w,
	is_so_in
};

wire        is_fast_ca_v    = ~is_uses_ld_ab_fast & is_fast_alu_add & is_dec.ca_wr;
wire        is_fast_ca_val  = is_add_sum[32];
wire        is_fast_ov_v    = ~is_uses_ld_ab_fast & is_fast_alu_add & is_dec.ov_wr;
wire        is_fast_ov_val  = is_add_ov;

wire        is_fast_lr_v    = ~is_pre_exc & ~is_uses_ld_ab_fast & (is_dec.br_lk | is_mtlr_q);
wire        is_br_ctr_dec_w = is_br_ctr_dec_q;
wire        is_fast_ctr_v   = ~is_fast_lr_v & ~is_pre_exc & ~is_uses_ld_ab_fast & (is_br_ctr_dec_q | is_mtctr_q);
// Single shared 32-bit adder for fast LR (pc+4) and CTR (ctr-1) updates (mutually exclusive -> saves 30-bit adder!)
wire [31:0] is_br_spr_sum   = (is_dec.br_lk ? is_pkt.pc : is_ctr_in) + (is_dec.br_lk ? 32'd4 : 32'hFFFF_FFFF);
// Dedicated Fast-IS integer/SPR feeder for ex_fast_val_q (native 33-bit carry chain + 1-LUT post-adder mux!)
(* keep *) wire [31:0] is_spr_fc_w = (is_dec.br_lk | is_br_ctr_dec_q) ? is_br_spr_sum :
                                     (is_mtlr_q | is_mtctr_q)         ? is_op_a       :
                                     is_mflr_q                        ? is_lr_in      :
                                     is_mfctr_q                       ? is_ctr_in     : is_exts_res;
(* keep *) wire [31:0] is_fc_spr_w = is_fast_log_q ? is_log_res : is_spr_fc_w;
wire [31:0] is_fast_val_w;

ppc604_fast_alu_unit u_fast_alu (
	.op_a             (is_op_a),
	.op_b             (is_op_b),
	.inv_a            (is_add_inv_a),
	.add_ci           (is_add_ci),
	.is_dcbz          (is_fast_dcbz_q),
	.is_rot           (is_fast_rot_q),
	.is_add_or_ea_sel (is_fast_add_or_ea_q),
	.rl_s2            (is_rl_s2),
	.sh0              (is_sh5[0]),
	.rot_mask         (is_fop_c_q[63:32]),
	.fc_spr           (is_fc_spr_w),
	.fast_val_out     (is_fast_val_w),
	.sum33            (is_add_sum),
	.ov_out           (is_add_ov)
);

// ---- Ultra-Flat Pure-FF 5-Bit Tag IS RAW + Hazard Tree (ZERO 32-bit FPR bitmaps!) ----
wire raw_gpr_ex      = ex_v  & ex_gbusy_q & (is_ex_gb_eq_a_q | is_ex_gb_eq_b_q | is_ex_gb_eq_c_q);
wire raw_fpr_ex      = ex_v  & ex_fbusy_q & is_ex_fb_eq_q;
wire raw_fpr_d1      = d1_v  & d1_q.rd_we  & d1_q.rd_is_fp  & is_d1_fb_eq_q;
wire raw_fpr_d1b     = d1b_v & d1b_q.rd_we & d1b_q.rd_is_fp & is_d1b_fld_eq_any_q;
wire d2_fp_wr_v      = d2_v  & d2_q.rd_we  & d2_q.rd_is_fp;
wire raw_fpr_d2      = d2_fp_wr_v & (d2_eq_frd | (~d2_fld_v_q & (is_d2_fld_eq_a_q | is_d2_fld_eq_b_q | is_d2_fld_eq_c_q)));
wire wb_fp_wait_v    = wb_v  & wb_q.rd_we  & wb_q.rd_is_fp  & (wb_hold_g[0] | wb_is_mffs_w);
wire raw_fpr_wb      = wb_fp_wait_v & (is_wb_eq_fa_q | is_wb_eq_fb_q | is_wb_eq_fc_q | wb_eq_frd);
wire [2:0] cq_s_busy = any_pre_cq ? fpu_cq_slot_v : cq_slot_raw_q;
wire raw_fpr_cq      = (cq_s_busy[0] & is_cq_fb_eq_q[0]) |
                       (cq_s_busy[1] & is_cq_fb_eq_q[1]) |
                       (cq_s_busy[2] & is_cq_fb_eq_q[2]) |
                       (any_pre_cq & fpu_cq_pop_valid & fpu_cq_pop_frd_we & is_cq_pop_eq_q);

// D1A -> EX CR forwarding for non-FPU/FSYS EX CR writers (0-bubble lwz -> cmpwi -> bc!)
wire is_cr_from_d1_w = ~is_pre_exc & is_rd_cr_q & ex_v & ~ex_q.is_fpu & ~ex_q.is_fsys &
                       ex_q.cr_we & ~ex_fast_cr_v_q & (ex_q.cr_fld == is_br_fld);
wire raw_spec_a = ex_v & ((is_rd_cr_q & ex_q.cr_we & (ex_q.is_fpu | ex_q.is_fsys) & (ex_q.cr_fld == is_br_fld) & ~ex_fast_cr_v_q) |
                          (is_rd_ca_q & ex_q.ca_we & ~ex_fast_ca_v_q));
wire raw_spec_b = ex_v & ((is_rd_so_q & ex_q.ov_we & ~ex_fast_ov_v_q) |
                          (is_rd_lr_q & ex_q.lr_we & ~ex_fast_lr_v_q));
wire raw_spec_c = ex_v & (is_rd_ctr_q & ex_q.ctr_we & ~ex_fast_ctr_v_q);
wire raw_spec_ex = raw_spec_a | raw_spec_b | raw_spec_c;

// ---- Special-Register, Serializing & FPU CQ Hazard Stalls in IS (all pre-registered FFs!) ----
// In CQ mode (MSR[FE0,FE1]==0), independent FPU ops only wait on older fsys (mtfs*/mcrfs), NOT older FPU ops!
// FPR WAW against CQ ops is enforced at 0 extra LUTs via frd_wr in fpr_need_mask_of & all_fbusy_q!
wire is_wait_fpscr  = (is_is_fpu & ~fp_trap_on) ? older_fsys_q
                                                : (is_rd_fpscr_q & (older_fpscr_q | cq_any_busy_q));
wire is_wait_serial = older_serial_q |
                      (is_serial_raw_q & (older_nonempty_q | pipe_was_busy_q |
                                          (is_needs_sb_raw_q & sb_or_ptw_busy_q) |
                                          (is_tlbsync_raw_q & ~msr_fan_q[MSR_PR] & ~tlbsync_done_q)));
// Pure-FF CR/CQ wait folded into 1 free input of is_blk3 (ZERO u_fpu_wrap paths into IS!)
wire is_wait_a      = (is_rd_cr_q & older_sys_cr_q) |
                      (is_cq_cr_dep_q & cq_cr_any_q) |
                      (is_cq_drain_dep_q & cq_any_busy_q);
wire is_cq_waw_haz  = is_dec.frd_wr & (~is_is_fpu_q | fp_trap_on) &
                      ((fpu_cq_pipe_byp_valid & (fpu_cq_pipe_byp_frd == is_dec.frd)) |
                       (fpu_cq_pop_valid & fpu_cq_pop_frd_we & cq_eq_frd));
wire is_wait_b      = ((is_rd_ca_q | is_rd_so_q) & older_xer_sys_q) | is_wait_fpscr | is_cq_waw_haz;

// Balanced IS unblock tree from pure-FF 5-bit tag matches
wire is_blk0   = raw_gpr_ex | raw_fpr_ex | raw_fpr_d1 | raw_fpr_d1b;
wire is_blk1   = raw_fpr_d2 | raw_fpr_wb;
wire is_blk2   = raw_fpr_cq;
wire is_blk3   = is_wait_a | is_wait_b;
wire is_go_hi  = ~(is_wait_serial | is_wait_ld_haz | raw_spec_ex | flush_pipe_q);
wire is_ready_go = is_v & is_go_hi & ~(is_blk0 | is_blk1 | is_blk2 | is_blk3);

// Assemble registered EX packet (IS -> EX)
ex_op_t is_to_ex_pkt;
always_comb begin
	is_to_ex_pkt               = '0;
	is_to_ex_pkt.first         = is_pkt.first;
	is_to_ex_pkt.last          = is_pkt.last;
	is_to_ex_pkt.pc            = is_pkt.pc;
	is_to_ex_pkt.insn          = is_pkt.insn;
	is_to_ex_pkt.pred_pc       = is_pkt.pred_pc;

	is_to_ex_pkt.pre_exc       = is_pre_exc;
	is_to_ex_pkt.is_alu        = ~is_pre_exc & is_is_alu & ~is_is_mem;
	is_to_ex_pkt.is_mul        = ~is_pre_exc & is_is_mul;
	is_to_ex_pkt.is_div        = ~is_pre_exc & is_is_div;
	is_to_ex_pkt.is_fpu        = ~is_pre_exc & is_is_fpu;
	is_to_ex_pkt.is_fsys       = ~is_pre_exc & is_is_fsys;
	is_to_ex_pkt.is_fast_unit  = is_pre_exc | ~(is_is_mem | is_is_div | is_is_fpu | is_is_fsys);
	is_to_ex_pkt.is_sys_raw    = ~is_pkt.isi_fault & ~is_pkt.illegal & is_is_sys & ~is_is_mem;
	is_to_ex_pkt.is_mem        = ~is_pre_exc & is_is_mem;
	is_to_ex_pkt.is_mem_rd     = ~is_pre_exc & is_dec.mem_rd;
	is_to_ex_pkt.is_mem_wr     = ~is_pre_exc & is_dec.mem_wr;
	is_to_ex_pkt.is_sys_rd     = ~is_pre_exc & is_is_sys_rd & ~is_fast_spr_rd;
	is_to_ex_pkt.is_sys_cr_wr  = ~is_pre_exc & is_is_sys_cr;
	is_to_ex_pkt.is_xer_sys_wr = ~is_pre_exc & is_is_xer_sys;
	is_to_ex_pkt.is_serial     = is_is_serial;
	is_to_ex_pkt.is_xlate      = ~is_pre_exc & is_is_xlate;
	is_to_ex_pkt.is_sc_raw     = ~is_pkt.isi_fault & ~is_pkt.illegal & is_is_sc;
	is_to_ex_pkt.spr_ill       = (~is_pkt.isi_fault & ~is_pkt.illegal & is_is_sys) &
	                             ((is_dec.sys == SYS_MFSPR) | (is_dec.sys == SYS_MTSPR)) &
	                             ~core_spr_known(is_dec.spr, (is_dec.sys == SYS_MFSPR), wb_mode_604e);
	is_to_ex_pkt.sys_refetch_raw = (~is_pkt.isi_fault & ~is_pkt.illegal & is_is_sys) &
	                               (is_is_rfi | is_is_mtmsr | is_is_xlate);
	is_to_ex_pkt.mtmsr_clr_se  = (~is_pkt.isi_fault & ~is_pkt.illegal & is_is_sys) &
	                             is_is_mtmsr & ~is_op_a[MSR_SE];
	is_to_ex_pkt.cfok_class    = is_is_alu | is_is_mul | is_is_div | is_is_fpu |
	                             ((is_dec.mem_rd | is_dec.mem_wr) & (is_dec.cop == CK_WORD));

	if (is_is_mem) begin
		is_to_ex_pkt.uctl = {2'(is_dec.resv), is_dec.mem_ext, (is_dec.seq == SEQ_MULTI),
		                     is_dec.mem_fsgl, is_dec.mem_fp, is_dec.str_bytes,
		                     is_dec.mem_ljust, is_dec.mem_brev, is_dec.mem_sext,
		                     is_dec.mem_n, 3'(is_dec.cop)};
	end else if (is_is_alu | is_is_mul | is_is_div) begin
		is_to_ex_pkt.uctl = {5'd0, is_dec.trap, is_dec.ic.mul_high, is_dec.ic.oe,
		                     is_dec.ic.is_signed, is_dec.ic.ext_byte, 3'(is_dec.ic.rot_op),
		                     is_dec.ic.log_inv_out, is_dec.ic.log_inv_b, 2'(is_dec.ic.log_op),
		                     2'(is_dec.ic.cin), is_dec.ic.inv_a, 3'(is_dec.ic.alu_op)};
	end else if (is_is_fpu) begin
		is_to_ex_pkt.uctl = {16'd0, is_dec.fc.rc, is_dec.fc.single, 5'(is_dec.fc.op)};
	end else begin
		is_to_ex_pkt.uctl = {17'd0, is_dec.rb_rd, 5'(is_dec.sys)};
	end

	is_to_ex_pkt.rd_we         = ~is_pre_exc & (is_dec.rd_wr | is_dec.frd_wr);
	is_to_ex_pkt.rd_is_fp      = is_dec.frd_wr;
	is_to_ex_pkt.rd            = is_dec.frd_wr ? {1'b0, is_dec.frd} : is_dec.rd;
	is_to_ex_pkt.upd_we        = ~is_pre_exc & is_dec.upd;
	is_to_ex_pkt.upd_ra        = is_dec.ra;
	is_to_ex_pkt.has_gpr_fwd   = ~is_pre_exc & ((is_dec.rd_wr & ~is_dec.mem_rd & ~(is_is_sys_rd & ~is_fast_spr_rd)) | is_dec.upd);
	is_to_ex_pkt.cr_we         = ~is_pre_exc & ((is_is_sys & ~is_is_fsys) ? (is_is_mffs & is_dec.cr_wr) : is_dec.cr_wr);
	is_to_ex_pkt.cr_fld        = is_dec.cr_fld;
	is_to_ex_pkt.ca_we         = ~is_pre_exc & is_is_alu & is_dec.ca_wr;
	is_to_ex_pkt.ov_we         = ~is_pre_exc & (is_is_alu | is_is_mul | is_is_div) & is_dec.ov_wr;
	is_to_ex_pkt.lr_we         = ~is_pre_exc & is_is_sys & ~is_is_fsys &
	                             (is_dec.br_lk | (is_is_mtspr & (is_dec.spr == 10'd8)));
	is_to_ex_pkt.ctr_we        = ~is_pre_exc & is_is_sys & ~is_is_fsys &
	                             (((is_br_kind != 2'(BR_NONE)) & ~is_br_bo[2]) |
	                              (is_is_mtspr & (is_dec.spr == 10'd9)));
	is_to_ex_pkt.fpscr_we      = ~is_pre_exc & (is_is_fpu | is_is_fsys) & is_dec.fpscr_wr;

	is_to_ex_pkt.br_kind       = is_br_kind;
	is_to_ex_pkt.orig_br       = 2'(is_dec.br);
	is_to_ex_pkt.btb_hit       = is_pkt.btb_hit;
	is_to_ex_pkt.btb_way       = is_pkt.btb_way;
	is_to_ex_pkt.btb_cnt       = is_pkt.btb_cnt;
	is_to_ex_pkt.itt_hit       = is_pkt.itt_hit;
	is_to_ex_pkt.itt_idx       = is_pkt.itt_idx;
	is_to_ex_pkt.fold          = is_fold_eff;
	is_to_ex_pkt.cf            = is_cf_eff;
	is_to_ex_pkt.cf_bo         = is_pkt.cf_bo;
	is_to_ex_pkt.cf_bi         = is_pkt.cf_bi;
	is_to_ex_pkt.cf_bh         = is_pkt.cf_bh;
	is_to_ex_pkt.cf_tgt        = is_pkt.cf_tgt;

	is_to_ex_pkt.iabr_hit      = is_pkt.iabr_match;
	is_to_ex_pkt.isi           = is_pkt.isi_fault;
	is_to_ex_pkt.isi_bits      = is_pkt.isi_bits;
	is_to_ex_pkt.priv          = is_dec.priv;
	is_to_ex_pkt.ill           = is_pkt.illegal;
	is_to_ex_pkt.fp_unavail    = is_fp_unavail;

	is_to_ex_pkt.cr_bit_in     = is_cr_bit_w;
	is_to_ex_pkt.ca_in         = is_ca_in;
	is_to_ex_pkt.so_in         = is_so_in;
	is_to_ex_pkt.br_ind_in     = (is_cf_eff & (is_pkt.cf_kind == 2'd1)) ? is_lr_in : is_ctr_in;
end

wire [EX_W-1:0] is_to_ex_vec = is_to_ex_pkt;

// Shared 3x64b EX operand inputs (1-LUT kept base leaves + isolated ppc604_ex_fop_cap_mux block MUX_RESTRUCTURE!)
(* keep *) wire [31:0] is_base_fop_a_lo = is_dec.fra_rd ? is_fop_a[31:0]  : ((is_dec.br == BR_LR) ? is_lr_in : is_op_a);
(* keep *) wire [31:0] is_base_fop_a_hi = is_dec.fra_rd ? is_fop_a[63:32] : is_op_b;
(* keep *) wire [31:0] is_base_fop_b_lo = is_dec.rc_rd  ? is_op_c         : is_fop_b[31:0];
wire [63:0] is_base_fop_a = {is_base_fop_a_hi, is_base_fop_a_lo};
wire [63:0] is_base_fop_b = {is_fop_b[63:32], is_base_fop_b_lo};
wire [31:0] is_base_fop_c_hi = is_is_fpu_q ? is_fop_c[63:32] : is_fop_c_q[63:32];
(* keep *) wire [31:0] d2_fop_a_hi_w = (ex_d2_cap_q[1] | is_d2_ld_b) ? dc_d2_rdata[31:0] : dc_d2_rdata[63:32];
wire [31:0] ex_fop_a_lo_nxt_w, ex_fop_a_hi_nxt_w, ex_fop_b_lo_nxt_w;

ppc604_ex_fop_cap_mux u_cap_fop_a_lo (
	.s0_a     (ex_d2_cap_q[0]),
	.s0_b     (ex_d2_cap_q[3]),
	.s0_c     (is_d2_ld_a),
	.s0_d     (is_d2_fld_a),
	.s1_gld_v (d1_gld_v_q),
	.s1_eq    (is_d1_ld_eq_a_q),
	.s1_ex_v  (ex_fast_gpr_v_q),
	.s1_ex_eq (is_ex_eq_a_q),
	.in0      (dc_d2_rdata[31:0]),
	.in1      (dc_d1a_fast_rdata),
	.in2      (is_base_fop_a[31:0]),
	.out      (ex_fop_a_lo_nxt_w)
);

ppc604_ex_fop_cap_mux u_cap_fop_a_hi (
	.s0_a     (ex_d2_cap_q[1]),
	.s0_b     (ex_d2_cap_q[3]),
	.s0_c     (is_d2_ld_b),
	.s0_d     (is_d2_fld_a),
	.s1_gld_v (d1_gld_v_q),
	.s1_eq    (is_d1_ld_eq_b_q),
	.s1_ex_v  (ex_fast_gpr_v_q),
	.s1_ex_eq (is_ex_eq_b_q),
	.in0      (d2_fop_a_hi_w),
	.in1      (dc_d1a_fast_rdata),
	.in2      (is_base_fop_a[63:32]),
	.out      (ex_fop_a_hi_nxt_w)
);

ppc604_ex_fop_cap_mux u_cap_fop_b_lo (
	.s0_a     (ex_d2_cap_q[2]),
	.s0_b     (ex_d2_cap_q[4]),
	.s0_c     (is_d2_ld_c),
	.s0_d     (is_d2_fld_b),
	.s1_gld_v (d1_gld_v_q),
	.s1_eq    (is_d1_ld_eq_c_q),
	.s1_ex_v  (ex_fast_gpr_v_q),
	.s1_ex_eq (is_ex_eq_c_q),
	.in0      (dc_d2_rdata[31:0]),
	.in1      (dc_d1a_fast_rdata),
	.in2      (is_base_fop_b[31:0]),
	.out      (ex_fop_b_lo_nxt_w)
);

// =========================================================================
// EX Stage: 100% FF-Driven ALU/Rotator, Mul, Div-R4, FPU & L1D Launch
// =========================================================================
wire        ex_cap_busy    = ex_cap_busy_q;
wire [31:0] ex_op_a_w      = ex_fop_a_q[31:0];
wire [31:0] ex_op_b_w      = ex_fop_a_q[63:32];
wire [31:0] ex_ea_sum_w    = ex_op_a_w + ex_op_b_w;
wire [31:0] ex_ea_add_w    = (ex_q.uctl[2:0] == 3'(CK_ZERO)) ? {ex_ea_sum_w[31:5], 5'b00000} : ex_ea_sum_w;
wire [31:0] ex_ea_w        = ex_use_ea_add_q ? ex_ea_add_w : ex_ea_q;
wire [31:0] ex_rmask_w     = ex_fop_c_q[63:32];
wire [31:0] ex_br_imm_w = (ex_q.insn[31:26] == 6'd18)
	? {{6{ex_q.insn[25]}},  ex_q.insn[25:2], 2'b00}
	: {{16{ex_q.insn[15]}}, ex_q.insn[15:2], 2'b00};

// Unpack mutually-exclusive EX unit controls & insn-derived branch/sys flags (saves 186 FFs across EX + EX_SKID!)
wire [2:0]  ex_mem_cop_w     = ex_q.uctl[2:0];
wire [3:0]  ex_mem_size_w    = ex_q.uctl[6:3];
wire        ex_mem_sext_w    = ex_q.uctl[7];
wire        ex_mem_brev_w    = ex_q.uctl[8];
wire        ex_mem_ljust_w   = ex_q.uctl[9];
wire [6:0]  ex_str_bytes_w   = ex_q.uctl[16:10];
wire        ex_mem_fp_w      = ex_q.uctl[17];
wire        ex_mem_fsgl_w    = ex_q.uctl[18];
wire        ex_mem_multi_w   = ex_q.uctl[19];
wire        ex_mem_ext_w     = ex_q.uctl[20];
wire [1:0]  ex_mem_resv_w    = ex_q.uctl[22:21];

wire [2:0]  ex_alu_op_w      = ex_q.uctl[2:0];
wire        ex_inv_a_w       = ex_q.uctl[3];
wire [1:0]  ex_cin_w         = ex_q.uctl[5:4];
wire [1:0]  ex_log_op_w      = ex_q.uctl[7:6];
wire        ex_log_inv_b_w   = ex_q.uctl[8];
wire        ex_log_inv_out_w = ex_q.uctl[9];
wire [2:0]  ex_rot_op_w      = ex_q.uctl[12:10];
wire        ex_ext_byte_w    = ex_q.uctl[13];
wire        ex_is_signed_w   = ex_q.uctl[14];
wire        ex_oe_w          = ex_q.uctl[15];
wire        ex_mul_high_w    = ex_q.uctl[16];
wire        ex_trap_op_w     = ex_q.uctl[17];

wire [4:0]  ex_fc_op_w       = ex_q.uctl[4:0];
wire        ex_fc_single_w   = ex_q.uctl[5];
wire        ex_fc_rc_w       = ex_q.uctl[6];

wire [4:0]  ex_sys_op_w      = ex_q.is_sys_raw ? ex_q.uctl[4:0] : 5'd0;
wire        ex_sr_ind_w      = ex_q.uctl[5];

wire        ex_br_aa_w       = (ex_q.orig_br == 2'(BR_IMM)) & ex_q.insn[1];
wire        ex_br_lk_w       = (ex_q.orig_br != 2'(BR_NONE)) & ex_q.insn[0];
wire [4:0]  ex_br_bi_w       = ex_q.cf ? ex_q.cf_bi : ex_q.insn[20:16];
wire [4:0]  ex_br_bo_w       = ex_q.cf ? ex_q.cf_bo :
                               (ex_q.insn[31:26] == 6'd18)  ? 5'b10100 :
                               (ex_q.orig_br == 2'(BR_CTR)) ? (ex_q.insn[25:21] | 5'b00100) :
                                                              ex_q.insn[25:21];
wire [31:0] ex_lr_in_w       = (ex_q.orig_br == 2'(BR_LR)) ? ex_op_a_w : ex_q.br_ind_in;
wire [31:0] ex_ctr_in_w      = ex_q.br_ind_in;

wire        ex_is_lwarx_w    = ex_q.is_mem_rd & (ex_mem_resv_w == 2'(RESV_SET));
wire        ex_is_stwcx_w    = ex_q.is_mem_wr & (ex_mem_resv_w == 2'(RESV_STORE));
wire        ex_is_icbi_w     = ex_q.is_mem    & (ex_mem_cop_w  == 3'(CK_ICBI));
wire        ex_is_mcrfs_w    = ex_q.is_fsys   & (ex_sys_op_w   == 5'(SYS_MCRFS));
wire        ex_is_mffs_w     = ~ex_q.pre_exc & ex_q.is_sys_raw & (ex_sys_op_w == 5'(SYS_MFFS));
wire        ex_is_rfi_w      = ~ex_q.pre_exc & ex_q.is_sys_raw & (ex_sys_op_w == 5'(SYS_RFI));
wire        ex_is_mtmsr_w    = ~ex_q.pre_exc & ex_q.is_sys_raw & (ex_sys_op_w == 5'(SYS_MTMSR));
wire        ex_is_sc_w       = ~ex_q.pre_exc & ex_q.is_sys_raw & (ex_sys_op_w == 5'(SYS_SC));

wire [3:0]  ex_d1_cr_nib     = ex_cr_lat_v_q ? ex_cr_lat_val_q : d1_cr_val_eff;
wire        ex_cr_bit_eff    = ex_cr_from_d1_q ? ex_d1_cr_nib[2'd3 - ex_br_bi_w[1:0]] : ex_q.cr_bit_in;

ppc604_alu_rot u_alu_rot (
	.alu_op          (ex_alu_op_w),
	.inv_a           (ex_inv_a_w),
	.cin             (ex_cin_w),
	.log_op          (ex_log_op_w),
	.log_inv_b       (ex_log_inv_b_w),
	.log_inv_out     (ex_log_inv_out_w),
	.rot_op          (ex_rot_op_w),
	.sh_reg          (ex_alu_sh_reg_q),
	.sh              (ex_q.insn[15:11]),
	.prefetched_mask (ex_rmask_w),
	.ext_byte        (ex_ext_byte_w),
	.is_signed       (ex_is_signed_w),
	.oe              (ex_oe_w),
	.a               (ex_op_a_w),
	.b               (ex_op_b_w),
	.ca_in           (ex_q.ca_in),
	.so_in           (ex_q.so_in),
	.agu_base        (32'd0),
	.agu_offset      (32'd0),
	.agu_dcbz        (1'b0),
	.agu_ea          (alu_agu_ea_unused),
	.agu_ea_raw      (alu_agu_ea_raw_unused),
	.trap_to         (ex_q.insn[25:21]),
	.trap_hit        (alu_trap_hit),
	.br_kind         (ex_q.br_kind),
	.br_aa           (ex_br_aa_w),
	.br_cf           (ex_q.cf),
	.br_bo           (ex_br_bo_w),
	.br_bi           (ex_br_bi_w),
	.pc              (ex_q.pc),
	.br_imm          (ex_br_imm_w),
	.br_cf_tgt       (ex_q.cf_tgt),
	.cr_in           ({32{ex_cr_bit_eff}}),
	.lr_in           (ex_lr_in_w),
	.ctr_in          (ex_ctr_in_w),
	.pred_pc         (ex_q.pred_pc),
	.br_taken        (alu_br_taken),
	.br_ctr_dec      (alu_br_ctr_dec),
	.ctr_next        (alu_ctr_next),
	.br_target       (alu_br_target),
	.seq_pc          (alu_seq_pc),
	.next_pc         (alu_next_pc),
	.br_mispredict   (alu_br_mispredict),
	.result          (alu_result),
	.ca_out          (alu_ca_out),
	.ov_out          (alu_ov_out),
	.so_out          (alu_so_out),
	.cr_out          (alu_cr_out)
);

// Folded unconditional branch (was_fold=1, br_taken=0) matches pred_pc by definition
wire [31:0] ex_next_pc = ex_q.fold ? ex_q.pred_pc : alu_next_pc;
wire        ex_pc_miss = alu_br_taken ? alu_br_mispredict : (~ex_q.fold & alu_br_mispredict);

// ---- 2-Cycle Pipelined DSP Multiplier (DSPPC604_mul) ----
assign mul_load = ex_v & ex_q.is_mul & ~ex_cap_busy &
                  ~flush_ex_q & ~early_flush_ex_q & ~d1_early_redir & (mul_st == 2'd0);

DSPPC604_mul u_mul (
	.clk       (clk),
	.load      (mul_st == 2'd0),
	.is_signed (ex_is_signed_w),
	.a         (ex_op_a_w),
	.b         (ex_op_b_w),
	.product   (mul_product)
);

wire [31:0] mul_res  = ex_mul_high_w ? mul_product[63:32] : mul_product[31:0];
wire        mul_ov   = (mul_product[63:32] != {32{mul_product[31]}});
wire        mul_zero = (mul_res == 32'd0);
wire        mul_neg  = mul_res[31];
wire [3:0]  mul_cr0  = {mul_neg, ~mul_neg & ~mul_zero, mul_zero, ex_q.so_in | (ex_oe_w & mul_ov)};

// ---- 17-Cycle Radix-4 Integer Divider (ppc604_div_r4) ----
assign div_start = ex_v & ex_q.is_div & ~ex_cap_busy &
                   ~flush_ex_q & ~early_flush_ex_q & ~d1_early_redir & ~div_st & div_ready;

ppc604_div_r4 u_div_r4 (
	.clk       (clk),
	.reset     (reset),
	.start     (div_start),
	.flush     (flush_ex_q | early_flush_ex_q),
	.ack       (div_ack),
	.is_signed (ex_is_signed_w),
	.oe        (ex_oe_w),
	.so_in     (ex_q.so_in),
	.a         (ex_op_a_w),
	.b         (ex_op_b_w),
	.ready     (div_ready),
	.done      (div_done),
	.quotient  (div_quotient),
	.overflow  (div_overflow),
	.so_out    (div_so_out),
	.cr0_out   (div_cr0_out)
);

// ---- Pipelined 4-DSP FPU + Elastic Completion Queue (Track 1 + Speculative CQ Push), Registered FPSCR & WB lfs ----
// Two-mode CQ invariant (100% precise exceptions):
//   - Empty -> Committed (older_faultable_cq_w==0): pops freely, never flushed on younger redirects.
//   - Empty -> Speculative (older_faultable_cq_w==1): stamps pre_cq on all valid D1A..WB ops; holds cq_pop_ready=0
//     until all older ops retire (becoming Committed), or flushes entire CQ via flush_cq_q if an older op faults/redirects!
//   - Never mixes committed and speculative CQ ops (~fpu_cq_has_ops_q | ~older_unmarked_blk).
assign fpu_cq_has_ops   = ~fpu_cq_empty | fpu_cq_pop_valid;
assign fpu_cq_all_empty =  fpu_cq_empty & ~fpu_cq_pop_valid;

wire d1_cq_blk_w          = d1_v & (d1_q.may_exc | (d1_q.pc_miss & ~d1_q.did_early_redir));
wire wb_cq_blk_w          = wb_sync_unsafe_w;
wire older_faultable_cq_w = d1_cq_blk_w | d1b_unsafe_w | d2_unsafe_w | wb_cq_blk_w;
wire older_unmarked_blk   = (d1_cq_blk_w & ~d1_pre_cq_q) | (d1b_unsafe_w & ~d1b_pre_cq_q) |
                            (d2_unsafe_w & ~d2_pre_cq_q) | (wb_cq_blk_w  & ~wb_pre_cq_q);
wire ex_fpu_use_cq_w      = cq_mode_en_q & ~wb_async_irq_any;
wire ex_cq_push_ok_w      = ex_fpu_use_cq_w & (~fpu_cq_has_ops_q | ~older_unmarked_blk) &
                            ~mchk_seen_q & ~bus_mchk_err & ~wb_spr_checkstop & ~fpu_direct_active_q;

wire d1_fast_free         = ~d1_v | ~d1b_v | ~d2_v | (~wb_stall_fast_q & ~d2_q.is_mem);
(* keep *) wire ex_fpu_cq_pre_w = ex_v & ex_q.is_fpu & ~ex_cap_busy & ~fpu_st & ex_cq_push_ok_w &
                                  d1_fast_free & ~flush_pipe_q & ~flush_ex_q & ~early_flush_ex_q;
assign ex_fpu_cq_fire_raw = ex_fpu_cq_pre_w & fpu_cq_req_ready;
assign ex_fpu_cq_fire     = ex_fpu_cq_fire_raw & ~d1_early_redir & ~wb_redir_fast;
wire dir_fpu_inflight_w   = d1_dir_fpu_q | d1b_dir_fpu_q | d2_dir_fpu_q;
assign ex_fpu_dir_fire    = ex_v & ex_q.is_fpu & ~ex_cap_busy & ~fpu_st & ~ex_fpu_use_cq_w & fpu_cq_all_empty &
                            ~dir_fpu_inflight_w &
                            fpu_req_ready & ~flush_pipe_q & ~flush_ex_q & ~early_flush_ex_q & ~d1_early_redir & ~wb_redir_fast;

assign fpu_req_valid      = ex_fpu_cq_fire | ex_fpu_dir_fire;
assign fsys_valid         = ex_v & ex_q.is_fsys & ~ex_cap_busy & ~flush_ex_q & ~early_flush_ex_q & ~d1_early_redir & (fsys_st == 2'd0);

// Flush u_fpu_wrap on uncommitted direct FPU/fsys/lfs kill, MCHK, or speculative CQ flush (NEVER committed CQ ops!)
wire fpu_wrap_flush       = (((fpu_direct_active_q | (fsys_st != 2'd0)) & (flush_ex_q | early_flush_ex_q)) |
                             (wb_lfs_pend_q & flush_ex_q) | mchk_seen_q | flush_cq_q);

// Zero-bubble CQ pop arbitration onto wr_q.fpr_we & u_spr_pmu_wb (blocked while speculative any_pre_cq==1!)
wire wb_is_mfcr_w         = wb_q.is_sys & (wb_sys_op_q == 5'(SYS_MFCR));
wire cq_blk_fpr_w         = fpu_cq_pop_frd_we & wb_commit_fast & wb_q.rd_we & wb_q.rd_is_fp;
wire cq_blk_cr_w          = fpu_cq_pop_cr_wr & wb_v_live_fast &
                            (wb_q.cr_we | wb_q.is_sys_cr_wr | wb_is_mfcr_w);
wire cq_blk_fpscr_w       = fpu_cq_pop_fpscr_wr & wb_v_live_fast &
                            (wb_q.fpscr_we | wb_is_mffs_w);
wire cq_blk_wb_abort_w    = wb_v_live_fast & (~wb_commit_fast | wb_exc_fast);
assign fpu_cq_pop_ready   = ~mchk_seen_q & ~wb_spr_checkstop & ~any_pre_cq & ~flush_cq_q &
                            ~cq_blk_fpr_w & ~cq_blk_cr_w & ~cq_blk_fpscr_w & ~cq_blk_wb_abort_w;
assign cq_pop_fire        = fpu_cq_pop_valid & fpu_cq_pop_ready;
// Pure-FF CQ SPR inject (active only when ~wb_v_live_fast & ~any_pre_cq & ~flush_cq_q!)
assign cq_spr_inj         = ~wb_v_live_fast & fpu_cq_pop_valid & ~mchk_seen_q & ~wb_spr_checkstop & ~any_pre_cq & ~flush_cq_q &
                            (fpu_cq_pop_fpscr_wr | fpu_cq_pop_cr_wr);

ppc604_fpu_wrap u_fpu_wrap (
	.clk              (clk),
	.reset            (reset),
	.flush            (fpu_wrap_flush),
	.req_valid        (fpu_req_valid),
	.req_ready        (fpu_req_ready),
	.cq_req_ready_o   (fpu_cq_req_ready),
	.req_cq_push      (ex_cq_push_ok_w),
	.req_pc           (ex_q.pc),
	.req_insn         (ex_q.insn),
	.req_frd          (ex_q.rd[4:0]),
	.req_frd_wr       (ex_q.rd_we & ex_q.rd_is_fp),
	.req_fpscr_wr     (ex_q.fpscr_we),
	.req_cr_wr        (ex_q.cr_we),
	.req_cr_fld       (ex_q.cr_fld),
	.ctl_op           (ex_fc_op_w),
	.ctl_single       (ex_fc_single_w),
	.ctl_rc           (ex_fc_rc_w),
	.a                (ex_fop_a_q),
	.b                (ex_fop_b_q),
	.c                (ex_fop_c_q),
	.fpscr_in         (wb_fpscr),
	.resp_valid       (fpu_resp_valid),
	.resp_ready       (fpu_resp_ready),
	.result           (fpu_result),
	.result_we        (fpu_result_we),
	.fpscr_out        (fpu_fpscr_out),
	.cr_out           (fpu_cr_out),
	.fex              (fpu_fex),
	.set_out          (fpu_set_out),
	.fr_out           (fpu_fr_out),
	.fi_out           (fpu_fi_out),
	.fprf_we_out      (fpu_fprf_we_out),
	.fprf_out         (fpu_fprf_out),
	.cmp_out          (fpu_cmp_out),
	.arch_fpscr_in    (wb_fpscr),
	.cq_pop_ready     (fpu_cq_pop_ready),
	.cq_pop_valid     (fpu_cq_pop_valid),
	.cq_pop_pc        (fpu_cq_pop_pc),
	.cq_pop_insn      (fpu_cq_pop_insn),
	.cq_pop_frd       (fpu_cq_pop_frd),
	.cq_pop_frd_we    (fpu_cq_pop_frd_we),
	.cq_pop_fpscr_wr  (fpu_cq_pop_fpscr_wr),
	.cq_pop_cr_wr     (fpu_cq_pop_cr_wr),
	.cq_pop_cr_fld    (fpu_cq_pop_cr_fld),
	.cq_pop_result    (fpu_cq_pop_result),
	.cq_pop_fpscr_out (fpu_cq_pop_fpscr_out),
	.cq_pop_cr_out    (fpu_cq_pop_cr_out),
	.cq_pop_fex       (fpu_cq_pop_fex),
	.cq_fpr_busy      (fpu_cq_fpr_busy),
	.cq_fpr_raw_busy  (fpu_cq_fpr_raw_busy),
	.cq_alloc_ptr_o   (fpu_cq_alloc_ptr),
	.cq_slot_v_o      (fpu_cq_slot_v),
	.cq_slot_raw_v_o  (fpu_cq_slot_raw_v),
	.cq_slot_frd0_o   (fpu_cq_frd0),
	.cq_slot_frd1_o   (fpu_cq_frd1),
	.cq_slot_frd2_o   (fpu_cq_frd2),
	.cq_head_frd_o    (fpu_cq_head_frd),
	.cq_pipe_byp_valid(fpu_cq_pipe_byp_valid),
	.cq_pipe_byp_frd  (fpu_cq_pipe_byp_frd),
	.cq_count         (fpu_cq_count),
	.cq_full          (fpu_cq_full),
	.cq_empty         (fpu_cq_empty),
	.fsys_valid       (fsys_valid),
	.fsys_op          (ex_sys_op_w),
	.fsys_insn        (ex_q.insn),
	.fsys_fpscr_in    (wb_fpscr),
	.fsys_frb_lo      (ex_fop_b_q[31:0]),
	.fsys_resp_valid  (fsys_resp_valid),
	.fsys_fpscr_out   (fsys_fpscr_out),
	.fsys_cr_out      (fsys_cr_out),
	.fsys_fex_out     (fsys_fex_out),
	.lfs_valid_i      (lfs_valid_i),
	.lfs_word_i       (lfs_word_i),
	.lfs_valid_o      (lfs_valid_o),
	.lfs_double_o     (lfs_double_o),
	.lfs_cls_o        (lfs_cls_o),
	.lfs_is_den_o     (lfs_is_den_o),
	.stfs_valid_i     (1'b0),
	.stfs_double_i    (64'd0),
	.stfs_valid_o     (stfs_valid_o),
	.stfs_word_o      (stfs_word_o)
);

wire [31:0] fsys_fpscr_fin = fsys_resp_valid ? fsys_fpscr_out : fsys_fpscr_hold_q;
wire [3:0]  fsys_cr_fin    = fsys_resp_valid ? fsys_cr_out    : fsys_cr_hold_q;
wire        fsys_fex_fin   = fsys_resp_valid ? fsys_fex_out   : fsys_fex_hold_q;

// =========================================================================
// Pipeline Flow Control (IS -> EX -> D1 -> D2 -> WB -> WR)
// =========================================================================
// Pure-FF WB stall: same-parity dual-GPR (1 cycle) or lfs load WB formatting (1 single FF!)
wire wb_stall_fast    = wb_stall_fast_q;

// Registered WB lfs denormal converter trigger (from registered wb_q.rd_val[31:0]!)
assign lfs_valid_i = wb_lfs_fpu_q & wb_lfs_is_den & (lfs_st == 2'd0) & ~flush_ex_q;
assign lfs_word_i  = wb_q.rd_val[31:0];

// D2 / D1B / D1A / EX / IS advance controls (10 parallel dc_d2_resp_valid lcell buffers block cross-group CSE daisy-chaining!)
wire dc_resp_dctrl_w, dc_resp_d2_w, dc_resp_d1b_w, dc_resp_d1_w, dc_resp_deq_w;
wire dc_resp_ex_w, dc_resp_cap_w, dc_resp_is_w, dc_resp_ismux_w, dc_resp_rf_w;
`ifdef VERILATOR
assign dc_resp_dctrl_w = dc_d2_resp_valid;
assign dc_resp_d2_w    = dc_d2_resp_valid;
assign dc_resp_d1b_w   = dc_d2_resp_valid;
assign dc_resp_d1_w    = dc_d2_resp_valid;
assign dc_resp_deq_w   = dc_d2_resp_valid;
assign dc_resp_ex_w    = dc_d2_resp_valid;
assign dc_resp_cap_w   = dc_d2_resp_valid;
assign dc_resp_is_w    = dc_d2_resp_valid;
assign dc_resp_ismux_w = dc_d2_resp_valid;
assign dc_resp_rf_w    = dc_d2_resp_valid;
`else
lcell u_resp_dctrl_en_lc (.in(dc_d2_resp_valid), .out(dc_resp_dctrl_w));
lcell u_resp_d2_en_lc    (.in(dc_d2_resp_valid), .out(dc_resp_d2_w));
lcell u_resp_d1b_en_lc   (.in(dc_d2_resp_valid), .out(dc_resp_d1b_w));
lcell u_resp_d1_en_lc    (.in(dc_d2_resp_valid), .out(dc_resp_d1_w));
lcell u_resp_deq_en_lc   (.in(dc_d2_resp_valid), .out(dc_resp_deq_w));
lcell u_resp_ex_en_lc    (.in(dc_d2_resp_valid), .out(dc_resp_ex_w));
lcell u_resp_cap_en_lc   (.in(dc_d2_resp_valid), .out(dc_resp_cap_w));
lcell u_resp_is_en_lc    (.in(dc_d2_resp_valid), .out(dc_resp_is_w));
lcell u_resp_ismux_en_lc (.in(dc_d2_resp_valid), .out(dc_resp_ismux_w));
lcell u_resp_rf_en_lc    (.in(dc_d2_resp_valid), .out(dc_resp_rf_w));
`endif

wire d2_wb_blk        = d2_v & wb_stall_fast;
wire d2_mem_wait      = d2_is_mem_v_q & ~dc_d2_resp_valid;
wire d2_slot_ready;
`ifdef VERILATOR
assign d2_slot_ready  = ~(d2_wb_blk | d2_mem_wait);
`else
wire d2_ctrl_in_w     = ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_dctrl_w));
lcell u_d2_ctrl_en_lc (.in(d2_ctrl_in_w), .out(d2_slot_ready));
`endif
wire d2_advance       = d2_v & d2_slot_ready & ~flush_pipe_q;
wire d1b_slot_ready   = ~d1b_v | d2_slot_ready;
wire d1_slot_ready    = ~d1_v  | d1b_slot_ready;
wire d1_advance       = d1_v & d1b_slot_ready & ~flush_pipe_q;

wire [3:0] d2_en_g;
wire [3:0] d1b_en_g;
wire [3:0] d1_en_g;
wire       d2_eq_en_w;
wire       d1b_eq_en_w;
wire       d1_eq_en_w;
logic [15:0] d2_en_b;
logic [15:0] d1b_en_b;
logic [15:0] d1_en_b;
genvar gi_d_en;
generate
	for (gi_d_en = 0; gi_d_en < 4; gi_d_en++) begin : g_dstage_en_lc
		wire d2_in  = ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_d2_w));
		wire d1b_in = ~d1b_v | ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_d1b_w));
		wire d1_in  = ~d1_v  | ~d1b_v | ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_d1_w));
`ifdef VERILATOR
		assign d2_en_g[gi_d_en]  = d2_in;
		assign d1b_en_g[gi_d_en] = d1b_in;
		assign d1_en_g[gi_d_en]  = d1_in;
`else
		lcell u_d2_en_lc  (.in(d2_in),  .out(d2_en_g[gi_d_en]));
		lcell u_d1b_en_lc (.in(d1b_in), .out(d1b_en_g[gi_d_en]));
		lcell u_d1_en_lc  (.in(d1_in),  .out(d1_en_g[gi_d_en]));
`endif
	end
endgenerate
`ifdef VERILATOR
assign d2_eq_en_w  = ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_deq_w));
assign d1b_eq_en_w = ~d1b_v | ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_deq_w));
assign d1_eq_en_w  = ~d1_v  | ~d1b_v | ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_deq_w));
`else
wire d2_eq_in_w  = ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_deq_w));
wire d1b_eq_in_w = ~d1b_v | ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_deq_w));
wire d1_eq_in_w  = ~d1_v  | ~d1b_v | ~((d2_v & wb_stall_fast_q) | (d2_is_mem_v_q & ~dc_resp_deq_w));
lcell u_d2_eq_en_lc  (.in(d2_eq_in_w),  .out(d2_eq_en_w));
lcell u_d1b_eq_en_lc (.in(d1b_eq_in_w), .out(d1b_eq_en_w));
lcell u_d1_eq_en_lc  (.in(d1_eq_in_w),  .out(d1_eq_en_w));
`endif
always_comb begin
	for (int b = 0; b < 16; b++) begin
		d2_en_b[b]  = d2_en_g[b >> 2];
		d1b_en_b[b] = d1b_en_g[b >> 2];
		d1_en_b[b]  = d1_en_g[b >> 2];
	end
end

// Flat parallel multi-cycle unit busy check (CQ FPU ops vacate EX in 1 cycle on ex_fpu_cq_fire_raw!)
wire ex_unit_busy     = ex_cap_busy |
                        (ex_q.is_mul  & (mul_st != 2'd2)) |
                        (ex_q.is_div  & ~(div_st & div_done)) |
                        (ex_q.is_fpu  & ~(ex_fpu_cq_fire_raw | (fpu_st & fpu_resp_valid))) |
                        (ex_q.is_fsys & ~(((fsys_st == 2'd2) & fsys_resp_valid) | (fsys_st == 2'd3)));
wire ex_unit_done     = ~ex_unit_busy;

// Pure-FF d1_fast_free (defined above u_fpu_wrap; severs u_dcache from all_*busy_q!)
// ex_en_b omits ~d1_early_redir (ex_v clears to 0 on d1_early_redir -> cuts d1_early_redir off all 600 EX FFs!).
wire ex_mem_leave_raw     = ex_v &  ex_q.is_mem & ~ex_cap_busy & dc_ex_ready & d1_slot_ready & ~flush_pipe_q;
wire ex_non_mem_leave_raw = ex_v & ~ex_q.is_mem & ex_unit_done &
                            (ex_q.is_fast_unit ? d1_slot_ready : d1_fast_free) & ~flush_pipe_q;
wire ex_mem_leave         = ex_mem_leave_raw     & ~d1_early_redir;
wire ex_non_mem_leave     = ex_non_mem_leave_raw & ~d1_early_redir;
wire ex_slow_leave        = ex_v & ~ex_q.is_mem & ex_unit_done & d1_fast_free & ~flush_pipe_q & ~d1_early_redir;
wire ex_can_leave         = ex_mem_leave | ex_non_mem_leave;

// Standalone pure-ENA=1 D1/D1B/D2 valid FFs with dc_d2_resp_valid Shannon-cofactored at |D
wire d2_hold_r0_ff = (d2_v & wb_stall_fast_q) | d2_is_mem_v_q;
wire d2_hold_r1_ff = (d2_v & wb_stall_fast_q);
wire d2_v_r0_w     = ~flush_pipe_q & (d1b_v | d2_hold_r0_ff);
wire d2_v_r1_w     = ~flush_pipe_q & (d1b_v | d2_hold_r1_ff);
wire d2_v_nxt      = dc_d2_resp_valid ? d2_v_r1_w : d2_v_r0_w;

wire d1b_v_r0_w    = ~flush_pipe_q & (d1_v | (d1b_v & d2_hold_r0_ff));
wire d1b_v_r1_w    = ~flush_pipe_q & (d1_v | (d1b_v & d2_hold_r1_ff));
wire d1b_v_nxt     = dc_d2_resp_valid ? d1b_v_r1_w : d1b_v_r0_w;

wire dc_ex_rdy_r0  = dc_ex_ready_noblk & dc_ex_d2_idle;
wire dc_ex_rdy_r1  = dc_ex_ready_noblk & (dc_ex_d2_idle | dc_wb_ready);

wire d1_nmem_w     = ~flush_pipe_q & (ex_v & ~ex_q.is_mem & ex_unit_done & ~d1_early_redir &
                                      (ex_q.is_fast_unit | d1_fast_free));
wire d1_mem_w      = ~flush_pipe_q & (ex_v & ex_q.is_mem & ~ex_cap_busy & ~d1_early_redir);
wire d1_h_r0_w     = ~flush_pipe_q & d1_v & d1b_v & d2_hold_r0_ff;
wire d1_h_r1_w     = ~flush_pipe_q & d1_v & d1b_v & d2_hold_r1_ff;
wire d1_v_r0_w     = d1_nmem_w | (d1_mem_w & dc_ex_rdy_r0) | d1_h_r0_w;
wire d1_v_r1_w     = d1_nmem_w | (d1_mem_w & dc_ex_rdy_r1) | d1_h_r1_w;
wire d1_v_nxt      = dc_d2_resp_valid ? d1_v_r1_w : d1_v_r0_w;

always_ff @(posedge clk) begin
	if (reset) begin
		d2_v      <= 1'b0;
		d1b_v     <= 1'b0;
		d1_v      <= 1'b0;
		d1_v_ex_q <= 1'b0;
	end else begin
		d2_v      <= d2_v_nxt;
		d1b_v     <= d1b_v_nxt;
		d1_v      <= d1_v_nxt;
		d1_v_ex_q <= d1_v_nxt;
	end
end

/* synthesis translate_off */
always_ff @(posedge clk) begin
	if (~reset) begin
		if (d2_v_nxt  != (~flush_pipe_q & (d1b_v | d2_wb_blk | d2_mem_wait)))
			$fatal(1, "ppc604_core: d2_v_nxt cofactor mismatch");
		if (d1b_v_nxt != (~flush_pipe_q & (d1_v | (d1b_v & (d2_wb_blk | d2_mem_wait)))))
			$fatal(1, "ppc604_core: d1b_v_nxt cofactor mismatch");
		if (d1_v_nxt  != (~flush_pipe_q & (d1_slot_ready ? ex_can_leave : d1_v)))
			$fatal(1, "ppc604_core: d1_v_nxt cofactor mismatch");
		if (d1_v_ex_q != d1_v)
			$fatal(1, "ppc604_core: d1_v_ex_q mismatch");
		if ((wb_fwd0_v != (wb_v & wb_has_g0_q)) | (wb_fwd1_v != (wb_v & wb_q.upd_we)))
			$fatal(1, "ppc604_core: wb_fwd0/1_v_q mismatch");
		if ((wb_fwd0_is_q != wb_fwd0_v) | (wb_fwd1_is_q != wb_fwd1_v) |
		    (d1_fwd_is_q != d1_fwd_v) | (d1b_fwd_is_q != d1b_fwd_v) | (d2_fwd_is_q != d2_fwd_v) |
		    (d1b_ld_fwd_is_q != d1b_ld_fwd_v) | (d2_ld_fwd_is_q != d2_ld_fwd_v))
			$fatal(1, "ppc604_core: IS dedicated fwd replica mismatch");
		if ((dc_d2_resp_valid ? dc_ex_rdy_r1 : dc_ex_rdy_r0) != dc_ex_ready)
			$fatal(1, "ppc604_core: dc_ex_rdy_r0/r1 cofactor mismatch");
		if ((ex_fpu_cq_pre_w & fpu_cq_req_ready) != (ex_fpu_cq_pre_w & fpu_req_ready))
			$fatal(1, "ppc604_core: fpu_cq_req_ready mismatch");
		if ((rf_held_dec_q != rf_held_q) | (rf_held_op_q != rf_held_q) | (rf_held_rf_q != rf_held_q))
			$fatal(1, "ppc604_core: rf_held*_q replica mismatch");
	end
end
/* synthesis translate_on */

// Direct 1.0-IPC IS -> EX fast/mem/CQ-FPU admission factored into ONE SINGLE 6-input LUT6 from {dc_ex_ready, dc_d2_resp_valid}!
// Adding ex_fpu_cq_fire_raw lets independent FPU ops issue back-to-back at 1.0 IPC with 0 dead EX bubbles!
wire d1_free_no_m  = ~d1_v_ex_q | ~d1b_v | ~d2_v | (~wb_stall_fast_q & ~d2_is_mem_v_q);
wire d1_need_hit   = d1_v_ex_q & d1b_v & d2_v & ~wb_stall_fast_q & d2_is_mem_v_q;
(* keep *) wire ex_free2_no_fpu_w = ~ex_v | (ex_v & ex_q.is_fast_unit & ~ex_cap_busy &
                                             (~ex_q.is_mul | mul_st[1]) & ~flush_pipe_q & d1_free_no_m);
wire ex_free2_w    = ex_free2_no_fpu_w | (ex_fpu_cq_pre_w & fpu_cq_req_ready);
wire ex_mem_d1_w   = ex_v & ex_q.is_mem & ~ex_cap_busy & ~flush_pipe_q & d1_free_no_m;
wire ex_fast_hit_w = ex_v & ex_q.is_fast_unit & ~ex_cap_busy &
                                    (~ex_q.is_mul | mul_st[1]) & ~flush_pipe_q & d1_need_hit;
wire ex_mem_hit_w  = ex_v & ex_q.is_mem & ~ex_cap_busy & ~flush_pipe_q & d1_need_hit;

// Fold is_go_hi with ex_*_w so is_go_*_w are 1-LUT6 straight from is_blk0..3 (cuts 2 LUTs off all_*busy_q & cq_cr_any_q -> u_id_rf!)
wire ctl_free2_w    = is_go_hi & ex_free2_w;
wire ctl_mem_d1_w   = is_go_hi & ex_mem_d1_w;
wire ctl_fast_hit_w = is_go_hi & ex_fast_hit_w;
wire ctl_mem_hit_w  = is_go_hi & ex_mem_hit_w;

wire is_go_free2_w    = ~is_v | (ctl_free2_w    & ~(is_blk0 | is_blk1 | is_blk2 | is_blk3));
wire is_go_mem_d1_w   =  is_v &  ctl_mem_d1_w   & ~(is_blk0 | is_blk1 | is_blk2 | is_blk3);
wire is_go_fast_hit_w =  is_v &  ctl_fast_hit_w & ~(is_blk0 | is_blk1 | is_blk2 | is_blk3);
wire is_go_mem_hit_w  =  is_v &  ctl_mem_hit_w  & ~(is_blk0 | is_blk1 | is_blk2 | is_blk3);

wire ex_rdy_r0_w      = ex_free2_w | (ex_mem_d1_w & dc_ex_rdy_r0);
wire ex_rdy_r1_base_w = ex_free2_w | ((ex_mem_d1_w | ex_mem_hit_w) & dc_ex_rdy_r1);
wire ex_rdy_r1_w      = ex_rdy_r1_base_w | ex_fast_hit_w;
wire is_rdy_r0_w      = is_go_free2_w | (is_go_mem_d1_w & dc_ex_rdy_r0);
wire is_rdy_r1_w      = is_go_free2_w | ((is_go_mem_d1_w | is_go_mem_hit_w) & dc_ex_rdy_r1) | is_go_fast_hit_w;

wire is_ex_ready      = dc_d2_resp_valid ? ex_rdy_r1_w : ex_rdy_r0_w;
wire is_fire          = is_ready_go & is_ex_ready;

// Standalone pure-ENA=1 EX valid FF with dc_d2_resp_valid Shannon-cofactored at |D
wire d1_rdy_r0_w   = ~d1_v | ~d1b_v | ~d2_hold_r0_ff;
wire d1_rdy_r1_w   = ~d1_v | ~d1b_v | ~d2_hold_r1_ff;
wire ex_leave_r0_w = (ex_v & ~ex_q.is_mem & ex_unit_done & ~flush_pipe_q & ~d1_early_redir &
                      (ex_q.is_fast_unit ? d1_rdy_r0_w : d1_fast_free)) |
                     (ex_v &  ex_q.is_mem & ~ex_cap_busy & ~flush_pipe_q & ~d1_early_redir &
                      dc_ex_rdy_r0 & d1_rdy_r0_w);
wire ex_leave_r1_w = (ex_v & ~ex_q.is_mem & ex_unit_done & ~flush_pipe_q & ~d1_early_redir &
                      (ex_q.is_fast_unit ? d1_rdy_r1_w : d1_fast_free)) |
                     (ex_v &  ex_q.is_mem & ~ex_cap_busy & ~flush_pipe_q & ~d1_early_redir &
                      dc_ex_rdy_r1 & d1_rdy_r1_w);
wire ex_v_r0_w     = ~flush_pipe_q & ~d1_early_redir & ((is_ready_go & ex_rdy_r0_w) | (ex_v & ~ex_leave_r0_w));
wire ex_v_r1_w     = ~flush_pipe_q & ~d1_early_redir & ((is_ready_go & ex_rdy_r1_w) | (ex_v & ~ex_leave_r1_w));
wire ex_v_nxt      = dc_d2_resp_valid ? ex_v_r1_w : ex_v_r0_w;

(* keep *) wire d1_fwd_r0_w     = ~flush_pipe_q & (d1_rdy_r0_w ? (ex_leave_r0_w & ex_q.has_gpr_fwd) : d1_fwd_v);
(* keep *) wire d1_fwd_r1_w     = ~flush_pipe_q & (d1_rdy_r1_w ? (ex_leave_r1_w & ex_q.has_gpr_fwd) : d1_fwd_v);
wire            d1_fwd_nxt      = dc_d2_resp_valid ? d1_fwd_r1_w : d1_fwd_r0_w;
wire            d1b_fwd_nxt     = ~flush_pipe_q & (d1b_slot_ready ? d1_fwd_v                  : d1b_fwd_v);
wire            d2_fwd_nxt      = ~flush_pipe_q & (d2_slot_ready  ? d1b_fwd_v                 : d2_fwd_v);
wire            d1b_ld_fwd_nxt  = ~flush_pipe_q & (d1b_slot_ready ? (d1_gld_v & dc_d1a_hit_ok) : d1b_ld_fwd_v);
wire            d2_ld_fwd_nxt   = ~flush_pipe_q & (d2_slot_ready  ? d1b_ld_fwd_v              : d2_ld_fwd_v);
wire            d1b_aux_fwd_nxt = ~flush_pipe_q & (d1b_slot_ready ? (d1_fwd_v & d1_q.upd_we)  : d1b_aux_fwd_is_q);
wire            d2_aux_fwd_nxt  = ~flush_pipe_q & (d2_slot_ready  ? d1b_aux_fwd_is_q          : d2_aux_fwd_is_q);
(* keep *) wire d1_lr_r0_en_lc  = ~flush_pipe_q & (d1_rdy_r0_w    ? (ex_leave_r0_w & ex_q.lr_we) : d1_lr_fwd_is_q);
(* keep *) wire d1_lr_r1_en_lc  = ~flush_pipe_q & (d1_rdy_r1_w    ? (ex_leave_r1_w & ex_q.lr_we) : d1_lr_fwd_is_q);
wire            d1_lr_fwd_nxt   = dc_d2_resp_valid ? d1_lr_r1_en_lc : d1_lr_r0_en_lc;
wire            d1b_lr_fwd_nxt  = ~flush_pipe_q & (d1b_slot_ready ? d1_lr_fwd_is_q            : d1b_lr_fwd_is_q);
wire            d2_lr_fwd_nxt   = ~flush_pipe_q & (d2_slot_ready  ? d1b_lr_fwd_is_q           : d2_lr_fwd_is_q);
(* keep *) wire wb_lr_r0_en_lc  = ~flush_pipe_q & (wb_hold_g[0]   ? wb_lr_fwd_is_q            : (~wb_stall_fast_q & ~d2_is_mem_v_q & d2_lr_fwd_is_q));
(* keep *) wire wb_lr_r1_en_lc  = ~flush_pipe_q & (wb_hold_g[0]   ? wb_lr_fwd_is_q            : (~wb_stall_fast_q & d2_lr_fwd_is_q));
wire            wb_lr_fwd_nxt   = dc_d2_resp_valid ? wb_lr_r1_en_lc : wb_lr_r0_en_lc;

wire            ex_f_clr_r0_w    = ~ex_v | ex_leave_r0_w;
wire            ex_f_clr_r1_w    = ~ex_v | ex_leave_r1_w;
wire            ex_f_load_r0_w   = ex_f_clr_r0_w & is_ready_go & ex_rdy_r0_w;
wire            ex_f_load_r1_w   = ex_f_clr_r1_w & is_ready_go & ex_rdy_r1_w;
(* keep *) wire ex_fast_gpr_r0_w = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r0_w & is_fast_gpr_v) | (~ex_f_clr_r0_w & ex_fast_gpr_v_q));
(* keep *) wire ex_fast_gpr_r1_w = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r1_w & is_fast_gpr_v) | (~ex_f_clr_r1_w & ex_fast_gpr_v_q));
(* keep *) wire ex_fast_cr_r0_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r0_w & is_fast_cr_v)  | (~ex_f_clr_r0_w & ex_fast_cr_v_q));
(* keep *) wire ex_fast_cr_r1_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r1_w & is_fast_cr_v)  | (~ex_f_clr_r1_w & ex_fast_cr_v_q));
(* keep *) wire ex_fast_ca_r0_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r0_w & is_fast_ca_v)  | (~ex_f_clr_r0_w & ex_fast_ca_v_q));
(* keep *) wire ex_fast_ca_r1_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r1_w & is_fast_ca_v)  | (~ex_f_clr_r1_w & ex_fast_ca_v_q));
(* keep *) wire ex_fast_ov_r0_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r0_w & is_fast_ov_v)  | (~ex_f_clr_r0_w & ex_fast_ov_v_q));
(* keep *) wire ex_fast_ov_r1_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r1_w & is_fast_ov_v)  | (~ex_f_clr_r1_w & ex_fast_ov_v_q));
(* keep *) wire ex_fast_lr_r0_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r0_w & is_fast_lr_v)  | (~ex_f_clr_r0_w & ex_fast_lr_v_q));
(* keep *) wire ex_fast_lr_r1_w  = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r1_w & is_fast_lr_v)  | (~ex_f_clr_r1_w & ex_fast_lr_v_q));
(* keep *) wire ex_fast_ctr_r0_w = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r0_w & is_fast_ctr_v) | (~ex_f_clr_r0_w & ex_fast_ctr_v_q));
(* keep *) wire ex_fast_ctr_r1_w = ~flush_pipe_q & ~d1_early_redir & ((ex_f_load_r1_w & is_fast_ctr_v) | (~ex_f_clr_r1_w & ex_fast_ctr_v_q));
wire            ex_fast_gpr_nxt  = dc_d2_resp_valid ? ex_fast_gpr_r1_w : ex_fast_gpr_r0_w;
wire            ex_fast_cr_nxt   = dc_d2_resp_valid ? ex_fast_cr_r1_w  : ex_fast_cr_r0_w;
wire            ex_fast_ca_nxt   = dc_d2_resp_valid ? ex_fast_ca_r1_w  : ex_fast_ca_r0_w;
wire            ex_fast_ov_nxt   = dc_d2_resp_valid ? ex_fast_ov_r1_w  : ex_fast_ov_r0_w;
wire            ex_fast_lr_nxt   = dc_d2_resp_valid ? ex_fast_lr_r1_w  : ex_fast_lr_r0_w;
wire            ex_fast_ctr_nxt  = dc_d2_resp_valid ? ex_fast_ctr_r1_w : ex_fast_ctr_r0_w;

// Shannon-cofactored D1A/D1B/D2 load-capture masks + double-cofactored 1-LUT6 ex_cap_busy_q on (dc_resp_cap_w, dc_d1a_fast_valid)!
wire                  cap_keep_w      = ~flush_pipe_q & ~d1_early_redir;
wire                  d2_slot_r0_w    = ~d2_hold_r0_ff;
wire                  d2_slot_r1_w    = ~d2_hold_r1_ff;
wire                  d1b_slot_r0_w   = ~d1b_v | d2_slot_r0_w;
wire                  d1b_slot_r1_w   = ~d1b_v | d2_slot_r1_w;
wire                  is_d1a_any_raw_w = ~is_pre_exc & (is_d1a_ld_c | is_d1a_ld_b | is_d1a_ld_a);
wire                  is_d2_any_raw_w  = |is_d2_cap_vec;
wire [2:0]            is_d1a_raw_vec   = {3{~is_pre_exc}} & {is_d1a_ld_c, is_d1a_ld_b, is_d1a_ld_a};
wire [2:0]            nxt_d1a_cap;
wire [2:0]            nxt_d1b_cap;
genvar gi_cap;
generate
	for (gi_cap = 0; gi_cap < 3; gi_cap++) begin : g_d1_cap_cof
		(* keep *) wire d1a_r0_h0_en_lc = cap_keep_w & ~d1b_slot_r0_w &
		                                  (ex_f_clr_r0_w ? (ex_f_load_r0_w & is_d1a_raw_vec[gi_cap]) : ex_d1a_cap_q[gi_cap]);
		(* keep *) wire d1a_r0_h1_en_lc = cap_keep_w & ~d1b_slot_r0_w &
		                                  (ex_f_clr_r0_w ? (ex_f_load_r0_w & ~d1_from_ex_q & is_d1a_raw_vec[gi_cap]) : ex_d1a_cap_q[gi_cap]);
		(* keep *) wire d1a_r1_h0_en_lc = cap_keep_w & ~d1b_slot_r1_w &
		                                  (ex_f_clr_r1_w ? (ex_f_load_r1_w & is_d1a_raw_vec[gi_cap]) : ex_d1a_cap_q[gi_cap]);
		(* keep *) wire d1a_r1_h1_en_lc = cap_keep_w & ~d1b_slot_r1_w &
		                                  (ex_f_clr_r1_w ? (ex_f_load_r1_w & ~d1_from_ex_q & is_d1a_raw_vec[gi_cap]) : ex_d1a_cap_q[gi_cap]);
		assign nxt_d1a_cap[gi_cap]      = dc_resp_cap_w
		                                  ? (dc_d1a_fast_valid ? d1a_r1_h1_en_lc : d1a_r1_h0_en_lc)
		                                  : (dc_d1a_fast_valid ? d1a_r0_h1_en_lc : d1a_r0_h0_en_lc);

		(* keep *) wire d1b_r0_h0_en_lc = cap_keep_w &
		                                  (ex_f_clr_r0_w ? (ex_f_load_r0_w & d1b_slot_r0_w & is_d1a_raw_vec[gi_cap])
		                                                 : (d1b_slot_r0_w ? ex_d1a_cap_q[gi_cap] : ex_d1b_cap_q[gi_cap]));
		(* keep *) wire d1b_r0_h1_en_lc = cap_keep_w &
		                                  (ex_f_clr_r0_w ? (ex_f_load_r0_w & d1b_slot_r0_w & ~d1_from_ex_q & is_d1a_raw_vec[gi_cap])
		                                                 : (d1b_slot_r0_w ? ex_d1a_cap_q[gi_cap] : ex_d1b_cap_q[gi_cap]));
		(* keep *) wire d1b_r1_h0_en_lc = cap_keep_w &
		                                  (ex_f_clr_r1_w ? (ex_f_load_r1_w & d1b_slot_r1_w & is_d1a_raw_vec[gi_cap])
		                                                 : (d1b_slot_r1_w ? ex_d1a_cap_q[gi_cap] : ex_d1b_cap_q[gi_cap]));
		(* keep *) wire d1b_r1_h1_en_lc = cap_keep_w &
		                                  (ex_f_clr_r1_w ? (ex_f_load_r1_w & d1b_slot_r1_w & ~d1_from_ex_q & is_d1a_raw_vec[gi_cap])
		                                                 : (d1b_slot_r1_w ? ex_d1a_cap_q[gi_cap] : ex_d1b_cap_q[gi_cap]));
		assign nxt_d1b_cap[gi_cap]      = dc_resp_cap_w
		                                  ? (dc_d1a_fast_valid ? d1b_r1_h1_en_lc : d1b_r1_h0_en_lc)
		                                  : (dc_d1a_fast_valid ? d1b_r0_h1_en_lc : d1b_r0_h0_en_lc);
	end
endgenerate

(* keep *) wire [5:0] nxt_d2_cap_r0   = {6{cap_keep_w}} &
                                        (ex_f_clr_r0_w ? ({6{ex_f_load_r0_w & ~d2_slot_r0_w}} & is_d2_cap_vec)
                                                       : (d2_slot_r0_w ? {3'd0, ex_d1b_cap_q} : ex_d2_cap_q));
(* keep *) wire [5:0] nxt_d2_cap_r1   = {6{cap_keep_w}} &
                                        (ex_f_clr_r1_w ? ({6{ex_f_load_r1_w & ~d2_slot_r1_w}} & is_d2_cap_vec)
                                                       : (d2_slot_r1_w ? {3'd0, ex_d1b_cap_q} : ex_d2_cap_q));
wire [5:0]            nxt_d2_cap      = dc_resp_cap_w ? nxt_d2_cap_r1  : nxt_d2_cap_r0;

(* keep *) wire       d1a_any_r0_h0_en_lc = cap_keep_w & ~d1b_slot_r0_w &
                                            (ex_f_clr_r0_w ? (ex_f_load_r0_w & is_d1a_any_raw_w) : ex_d1a_any_cap_q);
(* keep *) wire       d1a_any_r0_h1_en_lc = cap_keep_w & ~d1b_slot_r0_w &
                                            (ex_f_clr_r0_w ? (ex_f_load_r0_w & ~d1_from_ex_q & is_d1a_any_raw_w) : ex_d1a_any_cap_q);
(* keep *) wire       d1a_any_r1_h0_en_lc = cap_keep_w & ~d1b_slot_r1_w &
                                            (ex_f_clr_r1_w ? (ex_f_load_r1_w & is_d1a_any_raw_w) : ex_d1a_any_cap_q);
(* keep *) wire       d1a_any_r1_h1_en_lc = cap_keep_w & ~d1b_slot_r1_w &
                                            (ex_f_clr_r1_w ? (ex_f_load_r1_w & ~d1_from_ex_q & is_d1a_any_raw_w) : ex_d1a_any_cap_q);
wire                  nxt_d1a_any_cap     = dc_resp_cap_w
                                            ? (dc_d1a_fast_valid ? d1a_any_r1_h1_en_lc : d1a_any_r1_h0_en_lc)
                                            : (dc_d1a_fast_valid ? d1a_any_r0_h1_en_lc : d1a_any_r0_h0_en_lc);

(* keep *) wire       d1b_any_r0_h0_en_lc = cap_keep_w &
                                            (ex_f_clr_r0_w ? (ex_f_load_r0_w & d1b_slot_r0_w & is_d1a_any_raw_w)
                                                           : (d1b_slot_r0_w ? ex_d1a_any_cap_q : ex_d1b_any_cap_q));
(* keep *) wire       d1b_any_r0_h1_en_lc = cap_keep_w &
                                            (ex_f_clr_r0_w ? (ex_f_load_r0_w & d1b_slot_r0_w & ~d1_from_ex_q & is_d1a_any_raw_w)
                                                           : (d1b_slot_r0_w ? ex_d1a_any_cap_q : ex_d1b_any_cap_q));
(* keep *) wire       d1b_any_r1_h0_en_lc = cap_keep_w &
                                            (ex_f_clr_r1_w ? (ex_f_load_r1_w & d1b_slot_r1_w & is_d1a_any_raw_w)
                                                           : (d1b_slot_r1_w ? ex_d1a_any_cap_q : ex_d1b_any_cap_q));
(* keep *) wire       d1b_any_r1_h1_en_lc = cap_keep_w &
                                            (ex_f_clr_r1_w ? (ex_f_load_r1_w & d1b_slot_r1_w & ~d1_from_ex_q & is_d1a_any_raw_w)
                                                           : (d1b_slot_r1_w ? ex_d1a_any_cap_q : ex_d1b_any_cap_q));
wire                  nxt_d1b_any_cap     = dc_resp_cap_w
                                            ? (dc_d1a_fast_valid ? d1b_any_r1_h1_en_lc : d1b_any_r1_h0_en_lc)
                                            : (dc_d1a_fast_valid ? d1b_any_r0_h1_en_lc : d1b_any_r0_h0_en_lc);

(* keep *) wire       d2_any_r0_en_lc     = cap_keep_w &
                                            (ex_f_clr_r0_w ? (ex_f_load_r0_w & ~d2_slot_r0_w & is_d2_any_raw_w)
                                                           : (d2_slot_r0_w ? ex_d1b_any_cap_q : ex_d2_any_cap_q));
(* keep *) wire       d2_any_r1_en_lc     = cap_keep_w &
                                            (ex_f_clr_r1_w ? (ex_f_load_r1_w & ~d2_slot_r1_w & is_d2_any_raw_w)
                                                           : (d2_slot_r1_w ? ex_d1b_any_cap_q : ex_d2_any_cap_q));
wire                  nxt_d2_any_cap      = dc_resp_cap_w ? d2_any_r1_en_lc : d2_any_r0_en_lc;

wire                  cb_hold_r0_w        = cap_keep_w &
                                            (ex_d1a_any_cap_q |
                                             (d2_slot_r0_w ? ex_d1b_any_cap_q : ((~d1b_slot_r0_w & ex_d1b_any_cap_q) | ex_d2_any_cap_q)));
wire                  cb_hold_r1_w        = cap_keep_w &
                                            (ex_d1a_any_cap_q |
                                             (d2_slot_r1_w ? ex_d1b_any_cap_q : ((~d1b_slot_r1_w & ex_d1b_any_cap_q) | ex_d2_any_cap_q)));
(* keep *) wire       cb_r0_h0_en_lc      = ex_f_clr_r0_w
                                            ? (cap_keep_w & ex_f_load_r0_w & (is_d1a_any_raw_w | (~d2_slot_r0_w & is_d2_any_raw_w)))
                                            : cb_hold_r0_w;
(* keep *) wire       cb_r0_h1_en_lc      = ex_f_clr_r0_w
                                            ? (cap_keep_w & ex_f_load_r0_w & ((~d1_from_ex_q & is_d1a_any_raw_w) | (~d2_slot_r0_w & is_d2_any_raw_w)))
                                            : cb_hold_r0_w;
(* keep *) wire       cb_r1_h0_en_lc      = ex_f_clr_r1_w
                                            ? (cap_keep_w & ex_f_load_r1_w & (is_d1a_any_raw_w | (~d2_slot_r1_w & is_d2_any_raw_w)))
                                            : cb_hold_r1_w;
(* keep *) wire       cb_r1_h1_en_lc      = ex_f_clr_r1_w
                                            ? (cap_keep_w & ex_f_load_r1_w & ((~d1_from_ex_q & is_d1a_any_raw_w) | (~d2_slot_r1_w & is_d2_any_raw_w)))
                                            : cb_hold_r1_w;
wire                  nxt_cap_busy        = dc_resp_cap_w
                                            ? (dc_d1a_fast_valid ? cb_r1_h1_en_lc : cb_r1_h0_en_lc)
                                            : (dc_d1a_fast_valid ? cb_r0_h1_en_lc : cb_r0_h0_en_lc);

always_ff @(posedge clk) begin
	if (reset) begin
		ex_v             <= 1'b0;
		d1_fwd_v         <= 1'b0;
		d1_fwd_is_q      <= 1'b0;
		d1b_fwd_v        <= 1'b0;
		d1b_fwd_is_q     <= 1'b0;
		d2_fwd_v         <= 1'b0;
		d2_fwd_is_q      <= 1'b0;
		d1b_ld_fwd_v     <= 1'b0;
		d1b_ld_fwd_is_q  <= 1'b0;
		d2_ld_fwd_v      <= 1'b0;
		d2_ld_fwd_is_q   <= 1'b0;
		d1b_aux_fwd_is_q <= 1'b0;
		d2_aux_fwd_is_q  <= 1'b0;
		d1_lr_fwd_is_q   <= 1'b0;
		d1b_lr_fwd_is_q  <= 1'b0;
		d2_lr_fwd_is_q   <= 1'b0;
		wb_lr_fwd_is_q   <= 1'b0;
		ex_fast_gpr_v_q  <= 1'b0;
		ex_fast_cr_v_q   <= 1'b0;
		ex_fast_ca_v_q   <= 1'b0;
		ex_fast_ov_v_q   <= 1'b0;
		ex_fast_lr_v_q   <= 1'b0;
		ex_fast_ctr_v_q  <= 1'b0;
		ex_d2_cap_q      <= 6'd0;
		ex_d1b_cap_q     <= 3'd0;
		ex_d1a_cap_q     <= 3'd0;
		ex_d2_any_cap_q  <= 1'b0;
		ex_d1b_any_cap_q <= 1'b0;
		ex_d1a_any_cap_q <= 1'b0;
		ex_cap_busy_q    <= 1'b0;
	end else begin
		ex_v             <= ex_v_nxt;
		d1_fwd_v         <= d1_fwd_nxt;
		d1_fwd_is_q      <= d1_fwd_nxt;
		d1b_fwd_v        <= d1b_fwd_nxt;
		d1b_fwd_is_q     <= d1b_fwd_nxt;
		d2_fwd_v         <= d2_fwd_nxt;
		d2_fwd_is_q      <= d2_fwd_nxt;
		d1b_ld_fwd_v     <= d1b_ld_fwd_nxt;
		d1b_ld_fwd_is_q  <= d1b_ld_fwd_nxt;
		d2_ld_fwd_v      <= d2_ld_fwd_nxt;
		d2_ld_fwd_is_q   <= d2_ld_fwd_nxt;
		d1b_aux_fwd_is_q <= d1b_aux_fwd_nxt;
		d2_aux_fwd_is_q  <= d2_aux_fwd_nxt;
		d1_lr_fwd_is_q   <= d1_lr_fwd_nxt;
		d1b_lr_fwd_is_q  <= d1b_lr_fwd_nxt;
		d2_lr_fwd_is_q   <= d2_lr_fwd_nxt;
		wb_lr_fwd_is_q   <= wb_lr_fwd_nxt;
		ex_fast_gpr_v_q  <= ex_fast_gpr_nxt;
		ex_fast_cr_v_q   <= ex_fast_cr_nxt;
		ex_fast_ca_v_q   <= ex_fast_ca_nxt;
		ex_fast_ov_v_q   <= ex_fast_ov_nxt;
		ex_fast_lr_v_q   <= ex_fast_lr_nxt;
		ex_fast_ctr_v_q  <= ex_fast_ctr_nxt;
		ex_d2_cap_q      <= nxt_d2_cap;
		ex_d1b_cap_q     <= nxt_d1b_cap;
		ex_d1a_cap_q     <= nxt_d1a_cap;
		ex_d2_any_cap_q  <= nxt_d2_any_cap;
		ex_d1b_any_cap_q <= nxt_d1b_any_cap;
		ex_d1a_any_cap_q <= nxt_d1a_any_cap;
		ex_cap_busy_q    <= nxt_cap_busy;
	end
end

/* synthesis translate_off */
always_ff @(posedge clk) begin
	if (~reset) begin
		if (ex_v_nxt != (~flush_pipe_q & ~d1_early_redir & (ex_can_leave ? is_fire : (ex_v | is_fire))))
			$fatal(1, "ppc604_core: ex_v_nxt cofactor mismatch");
		if (d1_fwd_nxt != (~flush_pipe_q & (d1_slot_ready ? (ex_can_leave & ex_q.has_gpr_fwd) : d1_fwd_v)))
			$fatal(1, "ppc604_core: d1_fwd_nxt cofactor mismatch");
		if ((d1b_aux_fwd_is_q != (d1b_fwd_is_q & d1b_q.upd_we)) |
		    (d2_aux_fwd_is_q  != (d2_fwd_is_q  & d2_q.upd_we)))
			$fatal(1, "ppc604_core: d1b/d2_aux_fwd_is_q mismatch");
		if ((ex_fast_gpr_nxt != (~flush_pipe_q & ~d1_early_redir & ((~ex_v | ex_can_leave) ? (is_fire & is_fast_gpr_v) : ex_fast_gpr_v_q))) |
		    (ex_fast_cr_nxt  != (~flush_pipe_q & ~d1_early_redir & ((~ex_v | ex_can_leave) ? (is_fire & is_fast_cr_v)  : ex_fast_cr_v_q)))  |
		    (ex_fast_ca_nxt  != (~flush_pipe_q & ~d1_early_redir & ((~ex_v | ex_can_leave) ? (is_fire & is_fast_ca_v)  : ex_fast_ca_v_q)))  |
		    (ex_fast_ov_nxt  != (~flush_pipe_q & ~d1_early_redir & ((~ex_v | ex_can_leave) ? (is_fire & is_fast_ov_v)  : ex_fast_ov_v_q)))  |
		    (ex_fast_lr_nxt  != (~flush_pipe_q & ~d1_early_redir & ((~ex_v | ex_can_leave) ? (is_fire & is_fast_lr_v)  : ex_fast_lr_v_q)))  |
		    (ex_fast_ctr_nxt != (~flush_pipe_q & ~d1_early_redir & ((~ex_v | ex_can_leave) ? (is_fire & is_fast_ctr_v) : ex_fast_ctr_v_q))))
			$fatal(1, "ppc604_core: ex_fast_*_nxt cofactor mismatch");
		if (ex_cap_busy_q != ((|ex_d2_cap_q) | (|ex_d1b_cap_q) | (|ex_d1a_cap_q)))
			$fatal(1, "ppc604_core: ex_cap_busy_q mismatch");
		if ((ex_d2_any_cap_q  != (|ex_d2_cap_q))  |
		    (ex_d1b_any_cap_q != (|ex_d1b_cap_q)) |
		    (ex_d1a_any_cap_q != (|ex_d1a_cap_q)))
			$fatal(1, "ppc604_core: ex_d*_any_cap_q mismatch");
		if ((d1_lr_fwd_is_q  != (d1_v  & d1_q.lr_we))  |
		    (d1b_lr_fwd_is_q != (d1b_v & d1b_q.lr_we)) |
		    (d2_lr_fwd_is_q  != (d2_v  & d2_q.lr_we))  |
		    (wb_lr_fwd_is_q  != (wb_v  & wb_q.lr_we)))
			$fatal(1, "ppc604_core: *_lr_fwd_is_q mismatch");
		begin : sim_lr_chk_blk
			automatic logic        s_lr_d1, s_lr_d1b, s_lr_d2, s_lr_wb, s_lr_any, s_lr_lk;
			automatic logic [31:0] s_lr_pc, s_lr_aux, s_lr_ref;
			s_lr_d1  = d1_v  & d1_q.lr_we;
			s_lr_d1b = d1b_v & d1b_q.lr_we;
			s_lr_d2  = d2_v  & d2_q.lr_we;
			s_lr_wb  = wb_v  & wb_q.lr_we;
			s_lr_any = s_lr_d1 | s_lr_d1b | s_lr_d2 | s_lr_wb;
			s_lr_lk  = s_lr_d1 ? d1_br_lk_w : s_lr_d1b ? d1b_br_lk_w : s_lr_d2 ? d2_br_lk_w : wb_br_lk_w;
			s_lr_pc  = s_lr_d1 ? d1_q.pc    : s_lr_d1b ? d1b_q.pc    : s_lr_d2 ? d2_q.pc    : wb_q.pc;
			s_lr_aux = s_lr_d1 ? d1_q.aux32 : s_lr_d1b ? d1b_q.aux32 : s_lr_d2 ? d2_q.aux32 : wb_q.aux32;
			s_lr_ref = ex_fast_lr_v_q ? ex_fast_val_q :
			           ~s_lr_any      ? wb_lr         :
			           s_lr_lk        ? {s_lr_pc[31:2] + 30'd1, 2'b00} : s_lr_aux;
			if (is_lr_in != s_lr_ref)
				$fatal(1, "ppc604_core: is_lr_in pre-add mismatch");
		end
		if ((nxt_d1a_cap != ((flush_pipe_q | d1_early_redir) ? 3'd0 : ((~ex_v | ex_can_leave) ? ((is_fire & ~d1b_slot_ready) ? is_d1a_miss_vec : 3'd0) : (d1b_slot_ready ? 3'd0 : ex_d1a_cap_q)))) |
		    (nxt_d1b_cap != ((flush_pipe_q | d1_early_redir) ? 3'd0 : ((~ex_v | ex_can_leave) ? ((is_fire &  d1b_slot_ready) ? is_d1a_miss_vec : 3'd0) : (d1b_slot_ready ? ex_d1a_cap_q : ex_d1b_cap_q)))) |
		    (nxt_d2_cap  != ((flush_pipe_q | d1_early_redir) ? 6'd0 : ((~ex_v | ex_can_leave) ? ((is_fire & ~d2_slot_ready)  ? is_d2_cap_vec   : 6'd0) : (d2_slot_ready  ? {3'd0, ex_d1b_cap_q} : ex_d2_cap_q)))))
			$fatal(1, "ppc604_core: nxt_d*_cap cofactor mismatch");
	end
end
/* synthesis translate_on */

// Fold integer + 64b lfd D2 miss-capture enables directly into ex_en_b[12..17] (pure dedicated FF ENA!)
wire [5:0] ex_cap_hit_w = {
	ex_fast_hit_w | (ex_d2_cap_q[5] & ~wb_stall_fast_q),
	ex_fast_hit_w | (ex_d2_cap_q[5] & ~wb_stall_fast_q),
	ex_fast_hit_w | (ex_d2_cap_q[4] & ~wb_stall_fast_q),
	ex_fast_hit_w | ((ex_d2_cap_q[2] | ex_d2_cap_q[4]) & ~wb_stall_fast_q),
	ex_fast_hit_w | ((ex_d2_cap_q[1] | ex_d2_cap_q[3]) & ~wb_stall_fast_q),
	ex_fast_hit_w | ((ex_d2_cap_q[0] | ex_d2_cap_q[3]) & ~wb_stall_fast_q)
};

// Explicit un-merged lcell fanout buffers (REMOVE_REDUNDANT_LOGIC_CELLS OFF on *en_lc*):
// <=80 loads per ENA bank, <=16 loads per IS DATA-mux select, and <=10 loads per dedicated tag-eq select!
wire [3:0]  ex_en_g;
wire [1:0]  ex_eq_en_g;
wire [4:0]  ex_cap_en_g;
wire [8:0]  is_en_g;
wire [15:0] is_mux_en_g;
logic [20:0] ex_en_b;
logic [10:0] is_en_b;
genvar gi_en;
generate
	for (gi_en = 0; gi_en < 4; gi_en++) begin : g_ex_en_lc
		wire ex_in = dc_resp_ex_w ? ex_rdy_r1_w : ex_rdy_r0_w;
`ifdef VERILATOR
		assign ex_en_g[gi_en] = ex_in;
`else
		lcell u_ex_en_lc (.in(ex_in), .out(ex_en_g[gi_en]));
`endif
	end
	for (gi_en = 0; gi_en < 2; gi_en++) begin : g_ex_eq_en_lc
		wire ex_eq_in = dc_resp_ex_w ? ex_rdy_r1_w : ex_rdy_r0_w;
`ifdef VERILATOR
		assign ex_eq_en_g[gi_en] = ex_eq_in;
`else
		lcell u_ex_eq_en_lc (.in(ex_eq_in), .out(ex_eq_en_g[gi_en]));
`endif
	end
	for (gi_en = 0; gi_en < 9; gi_en++) begin : g_is_en_lc
		wire is_in = dc_resp_is_w ? is_rdy_r1_w : is_rdy_r0_w;
`ifdef VERILATOR
		assign is_en_g[gi_en] = is_in;
`else
		lcell u_is_en_lc (.in(is_in), .out(is_en_g[gi_en]));
`endif
	end
	for (gi_en = 0; gi_en < 16; gi_en++) begin : g_is_mux_en_lc
		wire is_mux_in = ((gi_en >= 12 && gi_en <= 15) ? dc_d2_resp_valid : dc_resp_ismux_w) ? is_rdy_r1_w : is_rdy_r0_w;
`ifdef VERILATOR
		assign is_mux_en_g[gi_en] = is_mux_in;
`else
		lcell u_is_mux_en_lc (.in(is_mux_in), .out(is_mux_en_g[gi_en]));
`endif
	end
	for (gi_en = 0; gi_en < 5; gi_en++) begin : g_ex_cap_en_lc
		wire cap_in = dc_resp_cap_w ? (ex_rdy_r1_base_w | ex_cap_hit_w[gi_en]) : ex_rdy_r0_w;
`ifdef VERILATOR
		assign ex_cap_en_g[gi_en] = cap_in;
`else
		lcell u_ex_cap_en_lc (.in(cap_in), .out(ex_cap_en_g[gi_en]));
`endif
	end
	for (gi_en = 0; gi_en < 14; gi_en++) begin : g_wb_hold_en_lc
		wire wb_hold_in = wb_lfs_pend_q | wb_cq_hold_q | wb_sp_hold_q;
`ifdef VERILATOR
		assign wb_hold_g[gi_en] = wb_hold_in;
`else
		lcell u_wb_hold_en_lc (.in(wb_hold_in), .out(wb_hold_g[gi_en]));
`endif
	end
endgenerate
always_comb begin
	for (int b = 0; b < 12; b++) ex_en_b[b] = ex_en_g[b / 4];
	for (int k = 0; k < 5; k++)  ex_en_b[12 + k] = ex_cap_en_g[k];
	ex_en_b[17] = ex_cap_en_g[4];
	for (int b = 18; b < 21; b++) ex_en_b[b] = ex_en_g[3];
	for (int b = 0; b < 8; b++)   is_en_b[b] = is_en_g[b];
	for (int b = 8; b < 11; b++)  is_en_b[b] = is_en_g[8];
end
wire is_load_en;
`ifdef VERILATOR
assign is_load_en = dc_resp_rf_w ? is_rdy_r1_w : is_rdy_r0_w;
`else
wire is_rf_en_in_w = dc_resp_rf_w ? is_rdy_r1_w : is_rdy_r0_w;
lcell u_is_rf_en_lc (.in(is_rf_en_in_w), .out(is_load_en));
`endif
// 1-FF RF->IS skid handshake to u_id_rf: 100% severs u_dcache & IS from u_id_rf with 0 latency penalty!
assign ex_ready_to_rf = ~rf_held_rf_q;

// Unit-dedicated handshakes (severs u_div_r4 / mul / fsys cross-unit cones from u_fpu_wrap & u_div_r4!)
assign div_ack        = ex_v & ex_q.is_div & div_st & div_done & ~ex_cap_busy & d1_fast_free & ~flush_ex_q & ~d1_early_redir;
assign fpu_resp_ready = ex_v & ex_q.is_fpu & fpu_st & fpu_resp_valid & ~ex_cap_busy & d1_fast_free & ~flush_ex_q & ~d1_early_redir;

// D-cache EX launch (100% FF-driven EA, wdata, and controls!)
assign dc_ex_valid      = ex_v & ex_q.is_mem & ~ex_cap_busy & d1_slot_ready & ~flush_dc_q & ~d1_early_redir;
assign dc_ex_ea         = ex_ea_w;
assign dc_ex_insn       = ex_q.insn;
assign dc_ex_we         = ex_q.is_mem_wr;
assign dc_ex_rd         = ex_q.is_mem_rd | (ex_mem_ext_w & ~ex_q.is_mem_wr);
assign dc_ex_cop        = ex_mem_cop_w;
assign dc_ex_size       = ex_mem_size_w;
assign dc_ex_sext       = ex_mem_sext_w;
assign dc_ex_brev       = ex_mem_brev_w;
assign dc_ex_ljust      = ex_mem_ljust_w;
assign dc_ex_str_bytes  = ex_str_bytes_w;
assign dc_ex_is_fp      = ex_mem_fp_w;
assign dc_ex_is_fsgl    = ex_mem_fsgl_w;
assign dc_ex_is_multi   = ex_mem_multi_w;
assign dc_ex_is_ext     = ex_mem_ext_w;
assign dc_ex_resv       = ex_mem_resv_w;
assign dc_ex_wdata      = ex_fop_b_q;

assign dc_wb_ready      = d2_is_mem_dc_q & ~wb_stall_dc_q & ~flush_dc_q;
assign dc_wb_older_busy = wb_valid_dc_q | d2_non_mem_dc_q |
                          sb_commit_q | flush_dc_q | bus_mchk_err | mchk_dc_q;

// =========================================================================
// Memory Subsystem: ppc604_mmu + ppc604_dcache_vipt
// =========================================================================
assign mmu_tlbsync_req = is_v & ~is_pre_exc & is_tlbsync_raw_q;

ppc604_mmu #(
	.USE_PORT_SR_BAT (1'b0)
) u_mmu (
	.clk            (clk),
	.reset          (reset),
	.mmu_ready      (mmu_ready),
	.ptw_busy       (mmu_ptw_busy),
	.msr_ir         (msr_fan_q[MSR_IR]),
	.msr_dr         (msr_mem_dr_q),
	.msr_pr         (msr_mem_pr_q),
	.bat            ('0),
	.sr             ('0),
	.bat_we_i       (sb_bat_we_q),
	.sr_we_i        (sb_sr_we_q),
	.sb_widx_i      (sb_widx_q),
	.sb_wdata_i     (sb_wdata_q),
	.sdr1           (wb_sdr1),
	.tlbie_req      (wb_spr_tlbie_pulse),
	.tlbie_ea       (wb_spr_tlbie_ea),
	.tlbsync_req    (mmu_tlbsync_req),
	.tlbsync_done   (mmu_tlbsync_done),
	.if1_req        (if1_req),
	.if1_ea         (if1_ea),
	.if_flush       (if1_cancel),
	.if2_valid      (mmu_if2_valid),
	.if2_hit        (mmu_if2_hit),
	.if2_miss       (mmu_if2_miss),
	.if2_rpn        (mmu_if2_rpn),
	.if2_wimg       (mmu_if2_wimg),
	.if2_fault      (mmu_if2_fault),
	.if2_srr1       (mmu_if2_srr1),
	.ex_d1_req      (mmu_d_req),
	.ex_d1_ea       (mmu_d_ea),
	.ex_d1_store    (mmu_d_store),
	.ex_d1_is_dcbz  (mmu_d_is_dcbz),
	.ex_d1_is_hint  (mmu_d_is_hint),
	.ex_d1_is_resv  (mmu_d_is_resv),
	.ex_d1_is_ext   (mmu_d_is_ext),
	.ear_enable     (wb_ear[31]),
	.d_flush        (flush_dc_q),
	.d1_valid       (mmu_d1_valid),
	.d1_hit         (mmu_d1_hit),
	.d1_miss        (mmu_d1_miss),
	.d1_rpn         (mmu_d1_rpn),
	.d1_wimg        (mmu_d1_wimg),
	.d1_dsi_fault   (mmu_d1_dsi_fault),
	.d1_align_fault (mmu_d1_align_fault),
	.d1_dsisr       (mmu_d1_dsisr),
	.ptw_req        (ptw_req),
	.ptw_we         (ptw_we),
	.ptw_addr       (ptw_addr),
	.ptw_be         (ptw_be),
	.ptw_wdata      (ptw_wdata),
	.ptw_ack        (ptw_ack),
	.ptw_rdata      (ptw_rdata),
	.pmu_itlb_miss  (pmu_itlb_miss),
	.pmu_dtlb_miss  (pmu_dtlb_miss)
);

ppc604_dcache_vipt u_dcache (
	.clk                (clk),
	.reset              (reset),
	.mode_604e          (wb_mode_604e),
	.msr_le             (msr_mem_le_eff),
	.msr_dr             (msr_mem_dr_q),
	.hid0_dce           (hid0_dce_q),
	.hid0_dlock         (hid0_dlock_q),
	.hid0_dcfi          (hid0_dcfi_dc_q),
	.dabr               (wb_dabr),
	.dcache_ready       (dc_ready),
	.sb_drain_empty     (dc_sb_drain_empty),
	.ex_valid           (dc_ex_valid),
	.ex_is_mem_ff       (ex_v & ex_q.is_mem),
	.ex_rdw_set2        (ex_ea_q[6:5]),
	.ex_rdw_force       (ex_use_ea_add_q),
	.ex_ready           (dc_ex_ready),
	.ex_ready_noblk     (dc_ex_ready_noblk),
	.ex_d2_idle         (dc_ex_d2_idle),
	.ex_ea              (dc_ex_ea),
	.ex_insn            (dc_ex_insn),
	.ex_we              (dc_ex_we),
	.ex_rd              (dc_ex_rd),
	.ex_cop             (dc_ex_cop),
	.ex_size            (dc_ex_size),
	.ex_sext            (dc_ex_sext),
	.ex_brev            (dc_ex_brev),
	.ex_ljust           (dc_ex_ljust),
	.ex_str_bytes       (dc_ex_str_bytes),
	.ex_is_fp           (dc_ex_is_fp),
	.ex_is_fsgl         (dc_ex_is_fsgl),
	.ex_wconv_pre       (1'b0),
	.ex_is_multi        (dc_ex_is_multi),
	.ex_is_ext          (dc_ex_is_ext),
	.ex_resv            (dc_ex_resv),
	.ex_wdata           (dc_ex_wdata),
	.mmu_d_req          (mmu_d_req),
	.mmu_d_ea           (mmu_d_ea),
	.mmu_d_store        (mmu_d_store),
	.mmu_d_is_dcbz      (mmu_d_is_dcbz),
	.mmu_d_is_hint      (mmu_d_is_hint),
	.mmu_d_is_resv      (mmu_d_is_resv),
	.mmu_d_is_ext       (mmu_d_is_ext),
	.mmu_d1_valid       (mmu_d1_valid),
	.mmu_d1_hit         (mmu_d1_hit),
	.mmu_d1_miss        (mmu_d1_miss),
	.mmu_d1_rpn         (mmu_d1_rpn),
	.mmu_d1_wimg        (mmu_d1_wimg),
	.mmu_d1_dsi_fault   (mmu_d1_dsi_fault),
	.mmu_d1_align_fault (mmu_d1_align_fault),
	.mmu_d1_dsisr       (mmu_d1_dsisr),
	.mmu_ptw_busy       (mmu_ptw_busy),
	.ptw_req            (ptw_req),
	.ptw_we             (ptw_we),
	.ptw_addr           (ptw_addr),
	.ptw_be             (ptw_be),
	.ptw_wdata          (ptw_wdata),
	.ptw_ack            (ptw_ack),
	.ptw_rdata          (ptw_rdata),
	.d1a_fast_ld_valid  (dc_d1a_fast_valid),
	.d1a_fast_ld_rdata  (dc_d1a_fast_rdata),
	.d2_resp_valid      (dc_d2_resp_valid),
	.wb_ready           (dc_wb_ready),
	.wb_older_busy      (dc_wb_older_busy),
	.d2_rdata           (dc_d2_rdata),
	.d2_rdata_fp_lo     (dc_d2_rdata_fp_lo),
	.d2_rdata_denorm    (dc_d2_rdata_denorm),
	.d2_stwcx_ok        (dc_d2_stwcx_ok),
	.d2_store_alloc     (dc_d2_store_alloc),
	.d2_exc_valid       (dc_d2_exc_valid),
	.d2_exc_is_align    (dc_d2_exc_is_align),
	.d2_dsisr           (dc_d2_dsisr),
	.d2_dar             (dc_d2_dar),
	.wb_store_commit    (sb_commit_q),
	.wb_flush           (flush_dc_q),
	.icbi_req           (dc_icbi_req),
	.icbi_addr          (dc_icbi_addr),
	.icbi_ack           (dc_icbi_ack),
	.snoop_req          (dc_snoop_req),
	.snoop_we           (dc_snoop_we),
	.snoop_addr         (dc_snoop_addr),
	.snoop_ack          (dc_snoop_ack),
	.mem_req            (dc_mem_req),
	.mem_we             (dc_mem_we),
	.mem_line           (dc_mem_line),
	.mem_dcbz           (dc_mem_dcbz),
	.mem_addr           (dc_mem_addr),
	.mem_be             (dc_mem_be),
	.mem_wdata          (dc_mem_wdata),
	.mem_ack            (dc_mem_ack),
	.mem_rdata          (mem_rdata),
	.pmu_l1d_hit        (pmu_l1d_hit),
	.pmu_l1d_miss       (pmu_l1d_miss),
	.pmu_dcache_stall   (pmu_dcache_stall)
);

// =========================================================================
// Scoreboard Hazard Signals to ppc604_id_rf (Zero Comb Decoders into RF!)
// All GPR/FPR load-use and SYS_MF* hazards are enforced cleanly in IS via
// 3-LUT registered one-hot bitmaps, severing all core -> u_id_rf|rf_ready paths.
// =========================================================================
assign haz_to_rf.ex_load_valid = 1'b0;
assign haz_to_rf.ex_load_fp    = 1'b0;
assign haz_to_rf.ex_load_rd    = 6'd0;
assign haz_to_rf.d1_load_valid = 1'b0;
assign haz_to_rf.d1_load_fp    = 1'b0;
assign haz_to_rf.d1_load_rd    = 6'd0;
assign haz_to_rf.d2_load_stall = 1'b0;
assign haz_to_rf.d2_load_fp    = 1'b0;
assign haz_to_rf.d2_load_rd    = 6'd0;
assign haz_to_rf.gpr_busy_mask = 33'd0;
assign haz_to_rf.fpr_busy_mask = 32'd0;
assign haz_to_rf.xer_busy      = older_xer_sys_q | (is_v & is_xer_wr_q) | (rf_held_q & rf_hold_xer_wr_q);

// =========================================================================
// WB Stage: Precise Commit, Exception Vector, SPR & Active PMU Unit
// =========================================================================
// mffs reads wb_fpscr directly; lfs has already placed its 64-bit double in wb_rd_val64!
wire [63:0] wb_fpr_val_direct = wb_is_mffs_w   ? {32'hFFF8_0000, wb_fpscr} : wb_rd_val64;
wire [3:0]  wb_cr_val_eff     = wb_is_mffs_w   ? wb_fpscr[31:28] : wb_q.cr_val;

// Put flush_pipe_q FIRST so an async interrupt/MCHK on a flush cycle sees redir_pc_q (not flushed wb_q.pc)!
wire [31:0] last_next_pc_eff = last_pc_upd_q ? redir_pc_q : last_next_pc_q;
wire [31:0] wb_pc_eff = flush_pipe_q ? redir_pc_q :
                        wb_v         ? wb_q.pc :
                        d2_v         ? d2_q.pc :
                        d1b_v        ? d1b_q.pc :
                        d1_v         ? d1_q.pc :
                        ex_v         ? ex_q.pc : last_next_pc_eff;

// Reconstruct pc+4, cf BR_IMM target, LR value, ISI cause bits, and folded trace word once in WB!
wire [31:0] wb_pc4         = {wb_q.pc[31:2] + 30'd1, 2'b00};
wire [29:0] wb_cf_tgt_w    = wb_pc4[31:2] + {{16{wb_q.cf_bd14[13]}}, wb_q.cf_bd14};
wire [31:0] wb_lr_val_eff  = wb_br_lk_w ? wb_pc4 : wb_q.aux32;
wire [31:0] wb_isi_info_w  = {1'b0, wb_q.isi_bits[2], 1'b0, wb_q.isi_bits[1], wb_q.isi_bits[0], 27'd0};
wire [31:0] wb_fold_bd     = wb_q.next_pc - wb_pc4;
wire [31:0] wb_fold_insn_w = wb_q.cf
	? ((wb_q.br_kind == 2'(BR_IMM))
		? {6'd16, wb_q.cf_bo, wb_q.cf_bi, wb_q.cf_bd14, 2'b00}
		: {6'd19, wb_q.cf_bo, wb_q.cf_bi, 3'b000, wb_q.cf_bh,
		   (wb_q.br_kind == 2'(BR_CTR)) ? 10'd528 : 10'd16, 1'b0})
	: (wb_q.fold ? {6'd18, wb_fold_bd[25:2], 2'b00} : 32'd0);
wire [4:0]  wb_br_bo_w     = (wb_q.insn[31:26] == 6'd18) ? 5'b10100 :
                             (wb_q.orig_br == 2'(BR_CTR)) ? (wb_q.insn[25:21] | 5'b00100) :
                                                            wb_q.insn[25:21];

// D2 pre-fetch read address for single 64x32 sync-read SDP M10K in u_spr_pmu_wb (0..15 SR, 16..31 BAT, 32..35 SPRG)
wire [9:0]  d2_spr_w       = {d2_q.insn[15:11], d2_q.insn[20:16]};
wire [5:0]  d2_ram_raddr   = (d2_q.sys_op == 5'(SYS_MFSR)) ? {2'b00, d2_q.sr_idx} :
                             (d2_spr_w[9:4] == 6'b100001)  ? {2'b01, d2_spr_w[3:0]} :
                                                             {4'b1000, d2_spr_w[1:0]};

// Pure-FF gate for u_spr_pmu_wb non-CQ inputs (severs cq_spr_inj/cq_pop_fire from u_spr_pmu_wb exception/MSR cone!)
wire wb_spr_en_w      = wb_spr_v_q & ~flush_spr_q;
wire cq_pop_cr_hit    = cq_pop_fire & fpu_cq_pop_cr_wr;
wire cq_pop_fpscr_hit = cq_pop_fire & fpu_cq_pop_fpscr_wr;

ppc604_spr_pmu_wb #(
	.CORE_FAST_LR_CTR_MFFS (1'b1)
) u_spr_pmu_wb (
	.clk               (clk),
	.reset             (reset),
	.reset_pc          (reset_pc),
	.mode_604e         (mode_604e),
	.hid1_pll_cfg      (hid1_pll_cfg),
	.ext_irq           (ext_irq),
	.tb_tick           (tb_tick),
	.sreset_req        (1'b0),
	.mchk_req          (bus_mchk_err),
	.mchk_cause        (4'b0100),
	.wb_valid          (wb_spr_en_w | cq_spr_inj),
	.wb_first          (wb_spr_en_w & wb_first_eff),
	.wb_last           (wb_spr_en_w & wb_q.last),
	.wb_pc             (wb_pc_eff),
	.wb_next_pc        (wb_q.next_pc),
	.wb_ea_sample      (wb_q.aux32),
	.wb_is_branch      (wb_is_branch_q),
	.wb_sys_op         (wb_sys_op_q),
	.wb_is_sys         (wb_spr_en_w & wb_q.is_sys),
	.wb_spr            (wb_spr_idx_q),
	.wb_crm            (wb_q.insn[19:12]),
	.wb_crbt           (wb_q.insn[25:21]),
	.wb_crba           (wb_q.insn[20:16]),
	.wb_crbb           (wb_q.insn[15:11]),
	.wb_crtt           (wb_q.insn[9:6]),
	.wb_sr_idx         (wb_q.sr_idx),
	.wb_ram_raddr      (d2_ram_raddr),
	.wb_op_a           (wb_q.aux32),
	.wb_op_b           (wb_q.aux32),
	.wb_stwcx_ok       (stwcx_ok_q),
	.wb_cr_we          ((wb_spr_en_w & wb_q.cr_we) | cq_pop_cr_hit),
	.wb_cr_fld         (cq_pop_cr_hit ? fpu_cq_pop_cr_fld : wb_q.cr_fld),
	.wb_cr_val         (cq_pop_cr_hit ? fpu_cq_pop_cr_out : wb_cr_val_eff),
	.wb_ca_we          (wb_spr_en_w & wb_q.ca_we),
	.wb_ca_val         (wb_q.ca_val),
	.wb_ov_we          (wb_spr_en_w & wb_q.ov_we),
	.wb_ov_val         (wb_q.ov_val),
	.wb_lr_we          (wb_spr_en_w & wb_q.lr_we),
	.wb_lr_val         (wb_lr_val_eff),
	.wb_ctr_we         (wb_spr_en_w & wb_q.ctr_we),
	.wb_ctr_val        (wb_q.aux32),
	.wb_fpscr_we       ((wb_spr_en_w & wb_q.fpscr_we) | cq_pop_fpscr_hit),
	.wb_fpscr_val      (cq_pop_fpscr_hit ? fpu_cq_pop_fpscr_out : wb_q.aux32),
	.wb_rd_we          (wb_spr_en_w & wb_q.rd_we),
	.wb_rd_idx         ({wb_q.rd_is_fp, wb_q.rd}),
	.wb_rd_val         (64'd0),
	.wb_upd_we         (wb_spr_en_w & wb_q.upd_we),
	.wb_upd_ra         (wb_q.upd_ra),
	.wb_upd_val        (wb_q.aux32),
	.wb_store_req      (wb_spr_en_w & wb_store_alloc_q),
	.wb_iabr_hit       (wb_spr_en_w & wb_q.iabr_hit),
	.wb_isi            (wb_spr_en_w & wb_q.isi),
	.wb_isi_info       (wb_isi_info_w),
	.wb_priv           (wb_spr_en_w & wb_q.priv),
	.wb_ill            (wb_spr_en_w & wb_q.ill),
	.wb_fp_unavail     (wb_spr_en_w & wb_q.fp_unavail),
	.wb_trap           (wb_spr_en_w & wb_q.trap),
	.wb_align          (wb_spr_en_w & wb_mem_exc_q & wb_mem_exc_align_q),
	.wb_align_dar      (wb_mem_dar_q),
	.wb_align_dsisr    (wb_mem_dsisr_q),
	.wb_dsi            (wb_spr_en_w & wb_mem_exc_q & ~wb_mem_exc_align_q),
	.wb_dsi_dar        (wb_mem_dar_q),
	.wb_dsi_dsisr      (wb_mem_dsisr_q),
	.wb_fpen           (wb_spr_en_w & wb_q.fpen),
	.pmu_ev_retired    (pmu_ev_retired_q),
	.pmu_ev_dispatched (pmu_ev_dispatched_q),
	.pmu_ev_l1i_miss   (pmu_ev_l1i_miss_q),
	.pmu_ev_l1d_miss   (pmu_ev_l1d_miss_q),
	.pmu_ev_l2_miss    (pmu_ev_l2_miss_q),
	.pmu_ev_br_mispred (pmu_ev_br_mispred_q),
	.pmu_ev_br_taken   (pmu_ev_br_taken_q),
	.pmu_ev_itlb_miss  (pmu_ev_itlb_miss_q),
	.pmu_ev_dtlb_miss  (pmu_ev_dtlb_miss_q),
	.pmu_ev_stall      (pmu_ev_stall_q),
	.pmu_ev_fpu_comp   (pmu_ev_fpu_comp_q),
	.pmu_ev_lwarx      (pmu_ev_lwarx_q),
	.wb_commit_ok      (wb_spr_commit_ok),
	.wb_abort          (wb_spr_abort),
	.exc_taken         (wb_spr_exc_taken),
	.exc_vector        (wb_spr_exc_vector),
	.redir_valid       (wb_spr_redir_valid),
	.redir_pc          (wb_spr_redir_pc),
	.checkstop         (wb_spr_checkstop),
	.gpr_we            (wb_spr_gpr_we),
	.gpr_widx          (wb_spr_gpr_widx),
	.gpr_wdata         (wb_spr_gpr_wdata),
	.gpr2_we           (wb_spr_gpr2_we),
	.gpr2_widx         (wb_spr_gpr2_widx),
	.gpr2_wdata        (wb_spr_gpr2_wdata),
	.fpr_we            (wb_spr_fpr_we),
	.fpr_widx          (wb_spr_fpr_widx),
	.fpr_wdata         (wb_spr_fpr_wdata),
	.sb_commit_pulse   (wb_spr_sb_commit),
	.sys_rdata         (wb_spr_sys_rdata),
	.spr_illegal       (wb_spr_spr_illegal),
	.bat_we            (wb_spr_bat_we),
	.bat_widx          (wb_spr_bat_widx),
	.bat_wdata         (wb_spr_bat_wdata),
	.sr_we             (wb_spr_sr_we),
	.sr_widx           (wb_spr_sr_widx),
	.sr_wdata          (wb_spr_sr_wdata),
	.tlbie_pulse       (wb_spr_tlbie_pulse),
	.tlbie_ea          (wb_spr_tlbie_ea),
	.ic_flash_inval    (wb_spr_ic_inval),
	.dc_flash_inval    (wb_spr_dc_inval),
	.mode_604e_o       (wb_mode_604e),
	.pvr_o             (wb_pvr),
	.msr_o             (wb_msr),
	.cr_o              (wb_cr),
	.xer_o             (wb_xer),
	.lr_o              (wb_lr),
	.ctr_o             (wb_ctr),
	.fpscr_o           (wb_fpscr),
	.srr0_o            (wb_srr0),
	.srr1_o            (wb_srr1),
	.dar_o             (wb_dar),
	.dsisr_o           (wb_dsisr),
	.sdr1_o            (wb_sdr1),
	.hid0_o            (wb_hid0),
	.hid1_o            (wb_hid1),
	.iabr_o            (wb_iabr),
	.dabr_o            (wb_dabr),
	.ear_o             (wb_ear),
	.pir_o             (wb_pir),
	.tbl_o             (wb_tbl),
	.tbu_o             (wb_tbu),
	.dec_o             (wb_dec),
	.dec_pending_o     (wb_dec_pending),
	.mmcr0_o           (wb_mmcr0),
	.mmcr1_o           (wb_mmcr1),
	.pmc1_o            (wb_pmc1),
	.pmc2_o            (wb_pmc2),
	.pmc3_o            (wb_pmc3),
	.pmc4_o            (wb_pmc4),
	.sia_o             (wb_sia),
	.sda_o             (wb_sda),
	.pmu_irq_pending   (wb_pmu_irq_pending)
);

// Registered WR -> RF commit packet (dedicated u_id_rf shadow FFs cut cross-chip wr_q -> u_id_rf FPR bypass!)
assign wb_to_rf.valid      = wr_rf_valid_q;
assign wb_to_rf.gpr_we0    = wr_q.gpr_we0;
assign wb_to_rf.gpr_rd0    = wr_q.gpr_rd0;
assign wb_to_rf.gpr_wdata0 = wr_q.gpr_wdata0;
assign wb_to_rf.gpr_we1    = wr_rf_gpr_we1_q;
assign wb_to_rf.gpr_rd1    = wr_q.gpr_rd1;
assign wb_to_rf.gpr_wdata1 = wr_q.gpr_wdata1;
assign wb_to_rf.fpr_we     = wr_rf_fpr_we_q;
assign wb_to_rf.fpr_rd     = wr_rf_fpr_rd_q;
assign wb_to_rf.fpr_wdata  = wr_q.fpr_wdata;

// =========================================================================
// Next-Stage Packet Assembly (EX -> D1 and D2 -> WB)
// =========================================================================
// Non-ALU result muxes (0 LUTs on u_alu_rot outputs! d1_alu_res_q captures directly!)
// Branches (orig_br != BR_NONE) never write GPR/FPR, so rd_val[31:0] carries br_target!
wire [31:0] ex_non_alu_gpr_w = (ex_q.orig_br != 2'(BR_NONE)) ? alu_br_target :
                               ex_q.is_mul                   ? mul_res :
                               ex_q.is_div                   ? div_quotient :
                               ex_q.is_mem                   ? ex_ea_w :
                                                               ex_fast_val_q;

wire [3:0] ex_non_alu_cr_w = ex_q.is_fpu  ? (fpu_cmp_out ? fpu_cr_out : fpu_fpscr_out[31:28]) :
                             ex_q.is_fsys ? (ex_is_mcrfs_w ? fsys_cr_fin : fsys_fpscr_fin[31:28]) :
                                            div_cr0_out;

wire        ex_is_tlbie = ex_q.is_sys_raw & (ex_sys_op_w == 5'(SYS_TLBIE));
wire [31:0] ex_aux32_w  = ex_q.is_mem                  ? ex_ea_w :
                          ex_q.fpscr_we                ? (ex_q.is_fpu ? fpu_fpscr_out : fsys_fpscr_fin) :
                          ex_is_tlbie                  ? ex_op_b_w :
                          (ex_q.ctr_we & alu_br_ctr_dec) ? alu_ctr_next :
                                                         ex_op_a_w;
wire [31:0] ex_lr_val_w = ex_br_lk_w ? {ex_q.pc[31:2] + 30'd1, 2'b00} : ex_aux32_w;
wire [13:0] ex_cf_bd14  = ex_q.cf_tgt[13:0] - (ex_q.pc[15:2] + 14'd1);

pipe_op_t ex_out_pkt;

always_comb begin
	ex_out_pkt               = '0;
	ex_out_pkt.first         = ex_q.first;
	ex_out_pkt.last          = ex_q.last;
	ex_out_pkt.pc            = ex_q.pc;
	ex_out_pkt.insn          = ex_q.insn;
	ex_out_pkt.next_pc       = ex_next_pc;
	ex_out_pkt.aux32         = ex_aux32_w;

	ex_out_pkt.is_mem        = ex_q.is_mem;
	ex_out_pkt.is_mem_rd     = ex_q.is_mem_rd;
	ex_out_pkt.is_fsgl       = ex_q.is_mem & ex_mem_fsgl_w;
	ex_out_pkt.is_sys        = ex_q.is_sys_raw;
	ex_out_pkt.sys_op        = ex_sys_op_w;
	ex_out_pkt.is_sys_rd     = ex_q.is_sys_rd;
	ex_out_pkt.is_sys_cr_wr  = ex_q.is_sys_cr_wr;
	ex_out_pkt.is_xer_sys_wr = ex_q.is_xer_sys_wr;
	ex_out_pkt.is_fpu        = ex_q.is_fpu;
	ex_out_pkt.is_serial     = ex_q.is_serial;
	ex_out_pkt.is_rfi        = ex_is_rfi_w;
	ex_out_pkt.is_xlate      = ex_q.is_xlate;
	ex_out_pkt.is_sc_raw     = ex_q.is_sc_raw;
	ex_out_pkt.spr_ill       = ex_q.spr_ill;
	ex_out_pkt.sys_refetch_raw = ex_q.sys_refetch_raw;
	ex_out_pkt.mtmsr_clr_se  = ex_q.mtmsr_clr_se;
	ex_out_pkt.cfok_class    = ex_q.cfok_class;

	ex_out_pkt.sr_idx        = ex_sr_ind_w ? ex_op_b_w[31:28] : ex_q.insn[19:16];

	ex_out_pkt.rd_is_fp      = ex_q.rd_is_fp;
	ex_out_pkt.rd            = ex_q.rd;
	ex_out_pkt.rd_we         = ex_fpu_cq_fire ? 1'b0 : (ex_q.is_fpu ? (ex_q.rd_we & fpu_result_we) : ex_q.rd_we);
	ex_out_pkt.rd_val        = ex_q.is_fpu ? fpu_result[31:0] : ex_non_alu_gpr_w;
	ex_out_pkt.upd_we        = ex_q.upd_we;
	ex_out_pkt.upd_ra        = ex_q.upd_ra;

	ex_out_pkt.cr_we         = ex_fpu_cq_fire ? 1'b0 : ex_q.cr_we;
	ex_out_pkt.cr_fld        = ex_q.cr_fld;
	ex_out_pkt.cr_val        = ex_non_alu_cr_w;
	ex_out_pkt.ca_we         = ex_q.ca_we;
	ex_out_pkt.ca_val        = alu_ca_out;
	ex_out_pkt.ov_we         = ex_q.ov_we;
	ex_out_pkt.ov_val        = ex_q.is_mul ? mul_ov : (ex_q.is_div ? div_overflow : alu_ov_out);
	ex_out_pkt.lr_we         = ex_q.lr_we;
	ex_out_pkt.ctr_we        = ex_q.ctr_we;
	ex_out_pkt.fpscr_we      = ex_fpu_cq_fire ? 1'b0 : ex_q.fpscr_we;
	ex_out_pkt.trap          = ex_q.is_alu & ex_trap_op_w & alu_trap_hit;
	ex_out_pkt.fpen          = ex_fpu_cq_fire ? 1'b0 :
	                           (ex_q.fpscr_we & (ex_q.is_fpu ? fpu_fex : (ex_q.is_fsys ? fsys_fex_fin : 1'b0)));

	ex_out_pkt.br_kind       = ex_q.br_kind;
	ex_out_pkt.orig_br       = ex_q.orig_br;
	ex_out_pkt.br_taken      = ~ex_q.pre_exc & alu_br_taken;
	ex_out_pkt.pc_miss       = ~ex_q.pre_exc & ex_pc_miss;
	ex_out_pkt.btb_hit       = ex_q.btb_hit;
	ex_out_pkt.btb_way       = ex_q.btb_way;
	ex_out_pkt.btb_cnt       = ex_q.btb_cnt;
	ex_out_pkt.itt_hit       = ex_q.itt_hit;
	ex_out_pkt.itt_idx       = ex_q.itt_idx;
	ex_out_pkt.fold          = ex_q.fold;
	ex_out_pkt.cf            = ex_q.cf;
	ex_out_pkt.cf_bo         = ex_q.cf_bo;
	ex_out_pkt.cf_bi         = ex_q.cf_bi;
	ex_out_pkt.cf_bh         = ex_q.cf_bh;
	ex_out_pkt.cf_bd14       = ex_cf_bd14;

	ex_out_pkt.iabr_hit      = ex_q.iabr_hit;
	ex_out_pkt.isi           = ex_q.isi;
	ex_out_pkt.isi_bits      = ex_q.isi_bits;
	ex_out_pkt.priv          = ex_q.priv;
	ex_out_pkt.ill           = ex_q.ill;
	ex_out_pkt.fp_unavail    = ex_q.fp_unavail;
	ex_out_pkt.may_exc       = ex_fpu_cq_fire ? 1'b0 :
	                           (ex_q.pre_exc | ex_q.is_mem | ex_q.is_serial |
	                            ex_q.is_sc_raw | ex_q.spr_ill | ex_q.sys_refetch_raw | ex_q.priv |
	                            (ex_q.is_alu & ex_trap_op_w & alu_trap_hit) |
	                            (ex_q.fpscr_we & (ex_q.is_fpu ? fpu_fex : (ex_q.is_fsys ? fsys_fex_fin : 1'b0))));
	ex_out_pkt.did_early_redir = 1'b0;
	ex_out_pkt.did_cq_push     = ex_fpu_cq_fire;
end

wire [PIPE_W-1:0] ex_out_vec = ex_out_pkt;

// Pack incoming RF packet (stripped of 115 pure-insn dec bits) & select active RF-hold skid vs fresh u_id_rf!
is_slot_t rf_in_slot_w;
always_comb begin
	rf_in_slot_w.pc         = rf_ex_pkt.pc;
	rf_in_slot_w.insn       = rf_ex_pkt.insn;
	rf_in_slot_w.dec        = strip_is_dec(rf_ex_pkt.dec);
	rf_in_slot_w.illegal    = rf_ex_pkt.illegal;
	rf_in_slot_w.first      = rf_ex_pkt.first;
	rf_in_slot_w.last       = rf_ex_pkt.last;
	rf_in_slot_w.isi_fault  = rf_ex_pkt.isi_fault;
	rf_in_slot_w.isi_bits   = {rf_ex_pkt.srr1_info[30], rf_ex_pkt.srr1_info[28], rf_ex_pkt.srr1_info[27]};
	rf_in_slot_w.iabr_match = rf_ex_pkt.iabr_match;
	rf_in_slot_w.pred_pc    = rf_ex_pkt.pred_pc;
	rf_in_slot_w.btb_hit    = rf_ex_pkt.btb_hit;
	rf_in_slot_w.btb_way    = rf_ex_pkt.btb_way;
	rf_in_slot_w.btb_cnt    = rf_ex_pkt.btb_cnt;
	rf_in_slot_w.itt_hit    = rf_ex_pkt.itt_hit;
	rf_in_slot_w.itt_idx    = rf_ex_pkt.itt_idx;
	rf_in_slot_w.fold       = rf_ex_pkt.fold;
	rf_in_slot_w.cf         = rf_ex_pkt.cf;
	rf_in_slot_w.cf_kind    = rf_ex_pkt.cf_kind;
	rf_in_slot_w.cf_bo      = rf_ex_pkt.cf_bo;
	rf_in_slot_w.cf_bi      = rf_ex_pkt.cf_bi;
	rf_in_slot_w.cf_bh      = rf_ex_pkt.cf_bh;
	rf_in_slot_w.cf_tgt     = rf_ex_pkt.cf_tgt;
end
wire [IS_W-1:0] rf_in_slot_vec = rf_in_slot_w;
wire [IS_W-1:0] rf_slot_vec    = rf_held_dec_q ? rf_hold_vec_q : rf_in_slot_vec;
is_slot_t       rf_slot_w;
assign rf_slot_w = rf_slot_vec;
dec_t           rf_src_dec_w;
assign rf_src_dec_w = fill_is_dec(rf_slot_w.dec, rf_slot_w.insn);

// u_id_rf (AUTO_SCOREBOARD=0) already packs mutually-exclusive operands into fop_a/b/c with live WR snoop!
wire rf_is_fpu_w = (rf_ex_pkt.dec.unit == UNIT_FPU);
wire rf_use_b_w  = rf_src_dec_w.rb_rd & ~rf_src_dec_w.b_imm;
wire rf_in_xer_w = ((rf_ex_pkt.dec.unit == UNIT_SYS) | (rf_ex_pkt.dec.unit == UNIT_NONE)) &
                   (((rf_ex_pkt.dec.sys == SYS_MTSPR) & (rf_ex_pkt.insn[15:11] == 5'd0) & (rf_ex_pkt.insn[20:16] == 5'd1)) |
                    (rf_ex_pkt.dec.sys == SYS_MCRXR));
wire [63:0] rf_pack_fa = rf_ex_pkt.fop_a;
wire [63:0] rf_pack_fb = rf_ex_pkt.fop_b;
wire [63:0] rf_pack_fc = rf_ex_pkt.fop_c;

wire [63:0] rf_base_fa = rf_held_op_q ? rf_hold_fa : rf_pack_fa;
wire [63:0] rf_base_fb = rf_held_op_q ? rf_hold_fb : rf_pack_fb;
wire [63:0] rf_base_fc = rf_held_op_q ? rf_hold_fc : rf_pack_fc;

// Flat 2-level parallel RF (WR) snoop + isolated u_is_fop_bank (MUX_RESTRUCTURE OFF -> 1-LUT outer is_mux_en_g mux!)
logic [63:0] rf_wr_fa, rf_wr_fb, rf_wr_fc;
always_comb begin
	snoop_wr_ops(rf_src_dec_w, rf_use_b_w, rf_base_fa, rf_base_fb, rf_base_fc, wr_q, rf_wr_fa, rf_wr_fb, rf_wr_fc);
end

ppc604_is_fop_bank u_is_fop_bank (
	.clk        (clk),
	.is_mux_en_g(is_mux_en_g[11:0]),
	.rf_src_dec (rf_src_dec_w),
	.rf_use_b   (rf_use_b_w),
	.rf_wr_fa   (rf_wr_fa),
	.rf_wr_fb   (rf_wr_fb),
	.rf_wr_fc   (rf_wr_fc),
	.is_dec     (is_dec),
	.is_use_b   (is_use_b_q),
	.wb_fwd0_v  (wb_fwd0_v),
	.wb_g0_rd   (wb_q.rd),
	.wb_g0_val  (wb_q.rd_val),
	.wb_fwd1_v  (wb_fwd1_v),
	.wb_g1_rd   (wb_q.upd_ra),
	.wb_aux32   (wb_q.aux32),
	.wr_in      (wr_q),
	.is_fop_a_q (is_fop_a_q),
	.is_fop_b_q (is_fop_b_q),
	.is_fop_c_q (is_fop_c_q)
);

// Pre-registered 1-bit IS GPR/FPR bypass match signals:
// ALL 30 signals are 100% Shannon-cofactored BEFORE ex_eq_en_g / d1_eq_en_w / d1b_eq_en_w / d2_eq_en_w
// so {is_mux_en_g, stage_eq_en} selects among 4 pure-FF booleans in ONE single 6-LUT (0.22 ns) right at FF D!
wire [5:0] is_dst_rd_w      = is_dec.frd_wr ? {1'b0, is_dec.frd} : is_dec.rd;
wire [5:0] next_d1_fidx_w   = (ex_q.rd_we & ~ex_q.rd_is_fp & ~ex_q.is_sys_rd & ~ex_q.upd_we)
                              ? ex_q.rd : ex_q.upd_ra;
wire [5:0] next_wb0_fidx_w  = ~wb_hold_g[0] ? d2_q.rd     : wb_q.rd;
wire [5:0] next_wb1_fidx_w  = ~wb_hold_g[0] ? d2_q.upd_ra : wb_q.upd_ra;

wire rf_ex_gb_new_a   = rf_src_dec_w.ra_rd & (is_dst_rd_w == rf_src_dec_w.ra);
wire rf_ex_gb_old_a   = rf_src_dec_w.ra_rd & (ex_q.rd     == rf_src_dec_w.ra);
wire rf_ex_gb_new_b   = rf_use_b_w         & (is_dst_rd_w == rf_src_dec_w.rb);
wire rf_ex_gb_old_b   = rf_use_b_w         & (ex_q.rd     == rf_src_dec_w.rb);
wire rf_ex_gb_new_c   = rf_src_dec_w.rc_rd & (is_dst_rd_w == rf_src_dec_w.rc);
wire rf_ex_gb_old_c   = rf_src_dec_w.rc_rd & (ex_q.rd     == rf_src_dec_w.rc);
wire is_ex_gb_new_a   = is_dec.ra_rd       & (is_dst_rd_w == is_dec.ra);
wire is_ex_gb_old_a   = is_dec.ra_rd       & (ex_q.rd     == is_dec.ra);
wire is_ex_gb_new_b   = is_use_b_q         & (is_dst_rd_w == is_dec.rb);
wire is_ex_gb_old_b   = is_use_b_q         & (ex_q.rd     == is_dec.rb);
wire is_ex_gb_new_c   = is_dec.rc_rd       & (is_dst_rd_w == is_dec.rc);
wire is_ex_gb_old_c   = is_dec.rc_rd       & (ex_q.rd     == is_dec.rc);

wire rf_ex_gb_eq_a_w  = ex_eq_en_g[0] ? rf_ex_gb_new_a : rf_ex_gb_old_a;
wire rf_ex_gb_eq_b_w  = ex_eq_en_g[0] ? rf_ex_gb_new_b : rf_ex_gb_old_b;
wire rf_ex_gb_eq_c_w  = ex_eq_en_g[1] ? rf_ex_gb_new_c : rf_ex_gb_old_c;
wire is_ex_gb_eq_a_w  = ex_eq_en_g[0] ? is_ex_gb_new_a : is_ex_gb_old_a;
wire is_ex_gb_eq_b_w  = ex_eq_en_g[0] ? is_ex_gb_new_b : is_ex_gb_old_b;
wire is_ex_gb_eq_c_w  = ex_eq_en_g[1] ? is_ex_gb_new_c : is_ex_gb_old_c;

wire rf_ex_eq_a_w     = rf_src_dec_w.ra_rd & (ex_eq_en_g[0] ? (is_fast_gpr_idx   == rf_src_dec_w.ra) : (ex_fast_gpr_idx_q == rf_src_dec_w.ra));
wire rf_d1_eq_a_w     = rf_src_dec_w.ra_rd & (d1_eq_en_w    ? (next_d1_fidx_w    == rf_src_dec_w.ra) : (d1_fwd_idx        == rf_src_dec_w.ra));
wire rf_d1_ld_eq_a_w  = rf_src_dec_w.ra_rd & (d1_eq_en_w    ? (ex_q.rd           == rf_src_dec_w.ra) : (d1_q.rd           == rf_src_dec_w.ra));
wire rf_d1b_eq_a_w    = rf_src_dec_w.ra_rd & (d1b_eq_en_w   ? (d1_fwd_idx        == rf_src_dec_w.ra) : (d1b_fwd_idx       == rf_src_dec_w.ra));
wire rf_d1b_ld_eq_a_w = rf_src_dec_w.ra_rd & (d1b_eq_en_w   ? (d1_q.rd           == rf_src_dec_w.ra) : (d1b_q.rd          == rf_src_dec_w.ra));
wire rf_d2_eq_a_w     = rf_src_dec_w.ra_rd & (d2_eq_en_w    ? (d1b_fwd_idx       == rf_src_dec_w.ra) : (d2_fwd_idx        == rf_src_dec_w.ra));
wire rf_d2_ld_eq_a_w  = rf_src_dec_w.ra_rd & (d2_eq_en_w    ? (d1b_q.rd          == rf_src_dec_w.ra) : (d2_q.rd           == rf_src_dec_w.ra));
wire rf_wb0_eq_a_w    = rf_src_dec_w.ra_rd & (next_wb0_fidx_w == rf_src_dec_w.ra);
wire rf_wb1_eq_a_w    = rf_src_dec_w.ra_rd & (next_wb1_fidx_w == rf_src_dec_w.ra);

wire rf_ex_eq_b_w     = rf_use_b_w & (ex_eq_en_g[0] ? (is_fast_gpr_idx   == rf_src_dec_w.rb) : (ex_fast_gpr_idx_q == rf_src_dec_w.rb));
wire rf_d1_eq_b_w     = rf_use_b_w & (d1_eq_en_w    ? (next_d1_fidx_w    == rf_src_dec_w.rb) : (d1_fwd_idx        == rf_src_dec_w.rb));
wire rf_d1_ld_eq_b_w  = rf_use_b_w & (d1_eq_en_w    ? (ex_q.rd           == rf_src_dec_w.rb) : (d1_q.rd           == rf_src_dec_w.rb));
wire rf_d1b_eq_b_w    = rf_use_b_w & (d1b_eq_en_w   ? (d1_fwd_idx        == rf_src_dec_w.rb) : (d1b_fwd_idx       == rf_src_dec_w.rb));
wire rf_d1b_ld_eq_b_w = rf_use_b_w & (d1b_eq_en_w   ? (d1_q.rd           == rf_src_dec_w.rb) : (d1b_q.rd          == rf_src_dec_w.rb));
wire rf_d2_eq_b_w     = rf_use_b_w & (d2_eq_en_w    ? (d1b_fwd_idx       == rf_src_dec_w.rb) : (d2_fwd_idx        == rf_src_dec_w.rb));
wire rf_d2_ld_eq_b_w  = rf_use_b_w & (d2_eq_en_w    ? (d1b_q.rd          == rf_src_dec_w.rb) : (d2_q.rd           == rf_src_dec_w.rb));
wire rf_wb0_eq_b_w    = rf_use_b_w & (next_wb0_fidx_w == rf_src_dec_w.rb);
wire rf_wb1_eq_b_w    = rf_use_b_w & (next_wb1_fidx_w == rf_src_dec_w.rb);

wire is_ex_eq_a_w     = is_dec.ra_rd & (ex_eq_en_g[0] ? (is_fast_gpr_idx   == is_dec.ra) : (ex_fast_gpr_idx_q == is_dec.ra));
wire is_d1_eq_a_w     = is_dec.ra_rd & (d1_eq_en_w    ? (next_d1_fidx_w    == is_dec.ra) : (d1_fwd_idx        == is_dec.ra));
wire is_d1_ld_eq_a_w  = is_dec.ra_rd & (d1_eq_en_w    ? (ex_q.rd           == is_dec.ra) : (d1_q.rd           == is_dec.ra));
wire is_d1b_eq_a_w    = is_dec.ra_rd & (d1b_eq_en_w   ? (d1_fwd_idx        == is_dec.ra) : (d1b_fwd_idx       == is_dec.ra));
wire is_d1b_ld_eq_a_w = is_dec.ra_rd & (d1b_eq_en_w   ? (d1_q.rd           == is_dec.ra) : (d1b_q.rd          == is_dec.ra));
wire is_d2_eq_a_w     = is_dec.ra_rd & (d2_eq_en_w    ? (d1b_fwd_idx       == is_dec.ra) : (d2_fwd_idx        == is_dec.ra));
wire is_d2_ld_eq_a_w  = is_dec.ra_rd & (d2_eq_en_w    ? (d1b_q.rd          == is_dec.ra) : (d2_q.rd           == is_dec.ra));
wire is_wb0_eq_a_w    = is_dec.ra_rd & (next_wb0_fidx_w == is_dec.ra);
wire is_wb1_eq_a_w    = is_dec.ra_rd & (next_wb1_fidx_w == is_dec.ra);

wire is_ex_eq_b_w     = is_use_b_q & (ex_eq_en_g[0] ? (is_fast_gpr_idx   == is_dec.rb) : (ex_fast_gpr_idx_q == is_dec.rb));
wire is_d1_eq_b_w     = is_use_b_q & (d1_eq_en_w    ? (next_d1_fidx_w    == is_dec.rb) : (d1_fwd_idx        == is_dec.rb));
wire is_d1_ld_eq_b_w  = is_use_b_q & (d1_eq_en_w    ? (ex_q.rd           == is_dec.rb) : (d1_q.rd           == is_dec.rb));
wire is_d1b_eq_b_w    = is_use_b_q & (d1b_eq_en_w   ? (d1_fwd_idx        == is_dec.rb) : (d1b_fwd_idx       == is_dec.rb));
wire is_d1b_ld_eq_b_w = is_use_b_q & (d1b_eq_en_w   ? (d1_q.rd           == is_dec.rb) : (d1b_q.rd          == is_dec.rb));
wire is_d2_eq_b_w     = is_use_b_q & (d2_eq_en_w    ? (d1b_fwd_idx       == is_dec.rb) : (d2_fwd_idx        == is_dec.rb));
wire is_d2_ld_eq_b_w  = is_use_b_q & (d2_eq_en_w    ? (d1b_q.rd          == is_dec.rb) : (d2_q.rd           == is_dec.rb));
wire is_wb0_eq_b_w    = is_use_b_q & (next_wb0_fidx_w == is_dec.rb);
wire is_wb1_eq_b_w    = is_use_b_q & (next_wb1_fidx_w == is_dec.rb);

wire rf_ex_eq_c_w     = rf_src_dec_w.rc_rd & (ex_eq_en_g[1] ? (is_fast_gpr_idx   == rf_src_dec_w.rc) : (ex_fast_gpr_idx_q == rf_src_dec_w.rc));
wire rf_d1_eq_c_w     = rf_src_dec_w.rc_rd & (d1_eq_en_w    ? (next_d1_fidx_w    == rf_src_dec_w.rc) : (d1_fwd_idx        == rf_src_dec_w.rc));
wire rf_d1_ld_eq_c_w  = rf_src_dec_w.rc_rd & (d1_eq_en_w    ? (ex_q.rd           == rf_src_dec_w.rc) : (d1_q.rd           == rf_src_dec_w.rc));
wire rf_d1b_eq_c_w    = rf_src_dec_w.rc_rd & (d1b_eq_en_w   ? (d1_fwd_idx        == rf_src_dec_w.rc) : (d1b_fwd_idx       == rf_src_dec_w.rc));
wire rf_d2_eq_c_w     = rf_src_dec_w.rc_rd & (d2_eq_en_w    ? (d1b_fwd_idx       == rf_src_dec_w.rc) : (d2_fwd_idx        == rf_src_dec_w.rc));
wire rf_d2_ld_eq_c_w  = rf_src_dec_w.rc_rd & (d2_eq_en_w    ? (d1b_q.rd          == rf_src_dec_w.rc) : (d2_q.rd           == rf_src_dec_w.rc));
wire rf_wb0_eq_c_w    = rf_src_dec_w.rc_rd & (next_wb0_fidx_w == rf_src_dec_w.rc);
wire rf_wb1_eq_c_w    = rf_src_dec_w.rc_rd & (next_wb1_fidx_w == rf_src_dec_w.rc);

wire is_ex_eq_c_w     = is_dec.rc_rd & (ex_eq_en_g[1] ? (is_fast_gpr_idx   == is_dec.rc) : (ex_fast_gpr_idx_q == is_dec.rc));
wire is_d1_eq_c_w     = is_dec.rc_rd & (d1_eq_en_w    ? (next_d1_fidx_w    == is_dec.rc) : (d1_fwd_idx        == is_dec.rc));
wire is_d1_ld_eq_c_w  = is_dec.rc_rd & (d1_eq_en_w    ? (ex_q.rd           == is_dec.rc) : (d1_q.rd           == is_dec.rc));
wire is_d1b_eq_c_w    = is_dec.rc_rd & (d1b_eq_en_w   ? (d1_fwd_idx        == is_dec.rc) : (d1b_fwd_idx       == is_dec.rc));
wire is_d2_eq_c_w     = is_dec.rc_rd & (d2_eq_en_w    ? (d1b_fwd_idx       == is_dec.rc) : (d2_fwd_idx        == is_dec.rc));
wire is_d2_ld_eq_c_w  = is_dec.rc_rd & (d2_eq_en_w    ? (d1b_q.rd          == is_dec.rc) : (d2_q.rd           == is_dec.rc));
wire is_wb0_eq_c_w    = is_dec.rc_rd & (next_wb0_fidx_w == is_dec.rc);
wire is_wb1_eq_c_w    = is_dec.rc_rd & (next_wb1_fidx_w == is_dec.rc);

wire rf_wb_eq_fa_w    = rf_src_dec_w.fra_rd & (next_wb0_fidx_w[4:0] == rf_src_dec_w.fra);
wire rf_wb_eq_fb_w    = rf_src_dec_w.frb_rd & (next_wb0_fidx_w[4:0] == rf_src_dec_w.frb);
wire rf_wb_eq_fc_w    = rf_src_dec_w.frc_rd & (next_wb0_fidx_w[4:0] == rf_src_dec_w.frc);
wire is_wb_eq_fa_w    = is_dec.fra_rd       & (next_wb0_fidx_w[4:0] == is_dec.fra);
wire is_wb_eq_fb_w    = is_dec.frb_rd       & (next_wb0_fidx_w[4:0] == is_dec.frb);
wire is_wb_eq_fc_w    = is_dec.frc_rd       & (next_wb0_fidx_w[4:0] == is_dec.frc);

wire rf_ex_fb_new        = fpr_match_any(rf_src_dec_w, is_dec.frd);
wire rf_ex_fb_old        = fpr_match_any(rf_src_dec_w, ex_q.rd[4:0]);
wire is_ex_fb_new        = fpr_match_any(is_dec,       is_dec.frd);
wire is_ex_fb_old        = fpr_match_any(is_dec,       ex_q.rd[4:0]);
wire cq0_from_ex         = ~fpu_cq_slot_v[0] & (fpu_cq_alloc_ptr == 2'd0);
wire cq1_from_ex         = ~fpu_cq_slot_v[1] & (fpu_cq_alloc_ptr == 2'd1);
wire cq2_from_ex         = ~fpu_cq_slot_v[2] & (fpu_cq_alloc_ptr == 2'd2);
wire rf_cq0_fb_w         = cq0_from_ex ? rf_ex_fb_old : fpr_match_any(rf_src_dec_w, fpu_cq_frd0);
wire rf_cq1_fb_w         = cq1_from_ex ? rf_ex_fb_old : fpr_match_any(rf_src_dec_w, fpu_cq_frd1);
wire rf_cq2_fb_w         = cq2_from_ex ? rf_ex_fb_old : fpr_match_any(rf_src_dec_w, fpu_cq_frd2);
wire is_cq0_fb_w         = cq0_from_ex ? is_ex_fb_old : fpr_match_any(is_dec,       fpu_cq_frd0);
wire is_cq1_fb_w         = cq1_from_ex ? is_ex_fb_old : fpr_match_any(is_dec,       fpu_cq_frd1);
wire is_cq2_fb_w         = cq2_from_ex ? is_ex_fb_old : fpr_match_any(is_dec,       fpu_cq_frd2);
wire cq_pop_from_head    = ~fpu_cq_pop_valid | fpu_cq_pop_ready;
wire rf_cq_pop_eq_w      = cq_pop_from_head ? fpr_match_any(rf_src_dec_w, fpu_cq_head_frd)
                                            : fpr_match_any(rf_src_dec_w, fpu_cq_pop_frd);
wire is_cq_pop_eq_w      = cq_pop_from_head ? fpr_match_any(is_dec,       fpu_cq_head_frd)
                                            : fpr_match_any(is_dec,       fpu_cq_pop_frd);
wire [4:0] next_cq_pop_frd_w = cq_pop_from_head ? fpu_cq_head_frd : fpu_cq_pop_frd;
wire rf_cq_pop_eq_a_w    = rf_src_dec_w.fra_rd & (next_cq_pop_frd_w == rf_src_dec_w.fra);
wire rf_cq_pop_eq_b_w    = rf_src_dec_w.frb_rd & (next_cq_pop_frd_w == rf_src_dec_w.frb);
wire rf_cq_pop_eq_c_w    = rf_src_dec_w.frc_rd & (next_cq_pop_frd_w == rf_src_dec_w.frc);
wire is_cq_pop_eq_a_w    = is_dec.fra_rd       & (next_cq_pop_frd_w == is_dec.fra);
wire is_cq_pop_eq_b_w    = is_dec.frb_rd       & (next_cq_pop_frd_w == is_dec.frb);
wire is_cq_pop_eq_c_w    = is_dec.frc_rd       & (next_cq_pop_frd_w == is_dec.frc);

wire rf_d2_fld_new_a     = rf_src_dec_w.fra_rd & (d1b_q.rd[4:0] == rf_src_dec_w.fra);
wire rf_d2_fld_old_a     = rf_src_dec_w.fra_rd & (d2_q.rd[4:0]  == rf_src_dec_w.fra);
wire rf_d2_fld_new_b     = rf_src_dec_w.frb_rd & (d1b_q.rd[4:0] == rf_src_dec_w.frb);
wire rf_d2_fld_old_b     = rf_src_dec_w.frb_rd & (d2_q.rd[4:0]  == rf_src_dec_w.frb);
wire rf_d2_fld_new_c     = rf_src_dec_w.frc_rd & (d1b_q.rd[4:0] == rf_src_dec_w.frc);
wire rf_d2_fld_old_c     = rf_src_dec_w.frc_rd & (d2_q.rd[4:0]  == rf_src_dec_w.frc);
wire is_d2_fld_new_a     = is_dec.fra_rd       & (d1b_q.rd[4:0] == is_dec.fra);
wire is_d2_fld_old_a     = is_dec.fra_rd       & (d2_q.rd[4:0]  == is_dec.fra);
wire is_d2_fld_new_b     = is_dec.frb_rd       & (d1b_q.rd[4:0] == is_dec.frb);
wire is_d2_fld_old_b     = is_dec.frb_rd       & (d2_q.rd[4:0]  == is_dec.frb);
wire is_d2_fld_new_c     = is_dec.frc_rd       & (d1b_q.rd[4:0] == is_dec.frc);
wire is_d2_fld_old_c     = is_dec.frc_rd       & (d2_q.rd[4:0]  == is_dec.frc);
wire rf_d2_fld_eq_a_w    = d2_eq_en_w ? rf_d2_fld_new_a : rf_d2_fld_old_a;
wire rf_d2_fld_eq_b_w    = d2_eq_en_w ? rf_d2_fld_new_b : rf_d2_fld_old_b;
wire rf_d2_fld_eq_c_w    = d2_eq_en_w ? rf_d2_fld_new_c : rf_d2_fld_old_c;
wire is_d2_fld_eq_a_w    = d2_eq_en_w ? is_d2_fld_new_a : is_d2_fld_old_a;
wire is_d2_fld_eq_b_w    = d2_eq_en_w ? is_d2_fld_new_b : is_d2_fld_old_b;
wire is_d2_fld_eq_c_w    = d2_eq_en_w ? is_d2_fld_new_c : is_d2_fld_old_c;
wire rf_d1_fb_old        = fpr_match_any(rf_src_dec_w, d1_q.rd[4:0]);
wire is_d1_fb_old        = fpr_match_any(is_dec,       d1_q.rd[4:0]);
wire rf_d1b_fld_old      = fpr_match_any(rf_src_dec_w, d1b_q.rd[4:0]);
wire is_d1b_fld_old      = fpr_match_any(is_dec,       d1b_q.rd[4:0]);
wire rf_d1b_ld_new_c     = rf_src_dec_w.rc_rd & (d1_q.rd  == rf_src_dec_w.rc);
wire rf_d1b_ld_old_c     = rf_src_dec_w.rc_rd & (d1b_q.rd == rf_src_dec_w.rc);
wire is_d1b_ld_new_c     = is_dec.rc_rd       & (d1_q.rd  == is_dec.rc);
wire is_d1b_ld_old_c     = is_dec.rc_rd       & (d1b_q.rd == is_dec.rc);

wire rf_ex_fb_eq_w       = ex_eq_en_g[1] ? rf_ex_fb_new    : rf_ex_fb_old;
wire is_ex_fb_eq_w       = ex_eq_en_g[1] ? is_ex_fb_new    : is_ex_fb_old;
wire rf_d1_fb_eq_w       = d1_eq_en_w    ? rf_ex_fb_old    : rf_d1_fb_old;
wire is_d1_fb_eq_w       = d1_eq_en_w    ? is_ex_fb_old    : is_d1_fb_old;
wire rf_d1b_ld_eq_c_w    = d1b_eq_en_w   ? rf_d1b_ld_new_c : rf_d1b_ld_old_c;
wire is_d1b_ld_eq_c_w    = d1b_eq_en_w   ? is_d1b_ld_new_c : is_d1b_ld_old_c;
wire rf_d1b_fld_eq_any_w = d1b_eq_en_w   ? rf_d1_fb_old    : rf_d1b_fld_old;
wire is_d1b_fld_eq_any_w = d1b_eq_en_w   ? is_d1_fb_old    : is_d1b_fld_old;

// Pre-decode incoming IS serializing & control flags (0 32-bit FPR/GPR decoders in IS!)

wire [4:0] in_bo_eff_w = (rf_slot_w.insn[31:26] == 6'd18) ? 5'b10100 :
                         (rf_src_dec_w.br == BR_CTR)      ? (rf_src_dec_w.bo | 5'b00100) :
                                                            rf_src_dec_w.bo;
wire in_is_sys_w       = (rf_src_dec_w.unit == UNIT_SYS) | (rf_src_dec_w.unit == UNIT_NONE);
wire in_is_alu_w       = (rf_src_dec_w.unit == UNIT_ALU);
wire in_is_mul_w       = (rf_src_dec_w.unit == UNIT_MUL);
wire in_is_div_w       = (rf_src_dec_w.unit == UNIT_DIV);
wire in_is_fpu_w       = (rf_src_dec_w.unit == UNIT_FPU);
wire in_is_fsys_w      = in_is_sys_w & ((rf_src_dec_w.sys == SYS_MTFSF)  | (rf_src_dec_w.sys == SYS_MTFSFI) |
                                        (rf_src_dec_w.sys == SYS_MTFSB0) | (rf_src_dec_w.sys == SYS_MTFSB1) |
                                        (rf_src_dec_w.sys == SYS_MCRFS));
wire in_is_xer_sys_w   = in_is_sys_w & (((rf_src_dec_w.sys == SYS_MTSPR) & (rf_src_dec_w.spr == 10'd1)) |
                                        (rf_src_dec_w.sys == SYS_MCRXR));
wire in_op31_w         = (rf_slot_w.insn[31:26] == 6'd31);
wire [9:0] in_xo10_w   = rf_slot_w.insn[10:1];
wire in_is_sync_w      = in_is_sys_w & (rf_src_dec_w.sys == SYS_NOP) & in_op31_w & (in_xo10_w == 10'd598);
wire in_is_eieio_w     = in_is_sys_w & (rf_src_dec_w.sys == SYS_NOP) & in_op31_w & (in_xo10_w == 10'd854);
wire in_is_tlbsync_w   = in_is_sys_w & (rf_src_dec_w.sys == SYS_NOP) & in_op31_w & (in_xo10_w == 10'd566);
wire in_is_mtspr_w     = in_is_sys_w & (rf_src_dec_w.sys == SYS_MTSPR);
wire in_mtspr_priv_w   = in_is_mtspr_w & rf_src_dec_w.spr[4];
wire in_is_icbi_w      = (rf_src_dec_w.mem_rd | rf_src_dec_w.mem_wr | rf_src_dec_w.mem_ext) &
                         (rf_src_dec_w.cop == CK_ICBI);
wire in_is_xlate_w     = (in_is_sys_w & ((rf_src_dec_w.sys == SYS_TLBIE) | (rf_src_dec_w.sys == SYS_MTSR) |
                                         (rf_src_dec_w.sys == SYS_ISYNC))) | in_mtspr_priv_w;
wire in_serial_raw_w   = (in_is_sys_w & ((rf_src_dec_w.sys == SYS_RFI) | (rf_src_dec_w.sys == SYS_MTMSR) |
                                         (rf_src_dec_w.sys == SYS_SC))) | in_is_xlate_w |
                         in_is_sync_w | in_is_eieio_w | in_is_tlbsync_w | in_is_icbi_w;
wire in_needs_sb_raw_w = in_is_sync_w | in_is_eieio_w | in_is_tlbsync_w | in_is_icbi_w |
                         (in_is_sys_w & ((rf_src_dec_w.sys == SYS_RFI) | (rf_src_dec_w.sys == SYS_MTMSR) |
                                         (rf_src_dec_w.sys == SYS_TLBIE))) | in_mtspr_priv_w;

wire in_use_b_w        = rf_src_dec_w.rb_rd & ~rf_src_dec_w.b_imm;
wire in_rd_cr_w        = ((rf_src_dec_w.br != BR_NONE) & ~in_bo_eff_w[4]) | (rf_slot_w.cf & ~rf_slot_w.cf_bo[4]);
wire in_rd_ca_w        = in_is_alu_w & (rf_src_dec_w.ic.cin == CIN_CA);
wire in_rd_so_w        = (in_is_alu_w | in_is_mul_w | in_is_div_w) & (rf_src_dec_w.cr_wr | rf_src_dec_w.ov_wr);
wire in_rd_lr_w        = (rf_src_dec_w.br == BR_LR)  | (rf_slot_w.cf & (rf_slot_w.cf_kind == 2'd1)) |
                         (in_is_sys_w & (rf_src_dec_w.sys == SYS_MFSPR) & (rf_src_dec_w.spr == 10'd8));
wire in_rd_ctr_w       = (rf_src_dec_w.br == BR_CTR) | ((rf_src_dec_w.br != BR_NONE) & ~in_bo_eff_w[2]) |
                         (rf_slot_w.cf & (rf_slot_w.cf_kind == 2'd2)) |
                         (in_is_sys_w & (rf_src_dec_w.sys == SYS_MFSPR) & (rf_src_dec_w.spr == 10'd9));
wire in_rd_fpscr_w     = in_is_fpu_w | in_is_fsys_w;
wire in_is_mffs_w      = in_is_sys_w & (rf_src_dec_w.sys == SYS_MFFS);
wire in_is_sys_cr_w    = in_is_sys_w & ((rf_src_dec_w.sys == SYS_MTCRF) | (rf_src_dec_w.sys == SYS_MCRF) |
                                        (rf_src_dec_w.sys == SYS_CRLOG) | (rf_src_dec_w.sys == SYS_MCRXR) |
                                        (rf_src_dec_w.sys == SYS_STWCX_CR));
wire in_cq_cr_dep_w    = in_rd_cr_w | rf_src_dec_w.cr_wr | in_is_sys_cr_w |
                         (in_is_sys_w & (rf_src_dec_w.sys == SYS_MFCR));
wire in_br_only_cr_w   = in_rd_cr_w & ~rf_src_dec_w.cr_wr & ~in_is_sys_cr_w &
                         ~(in_is_sys_w & (rf_src_dec_w.sys == SYS_MFCR));
wire in_cq_drain_dep_w = in_is_mffs_w | in_is_fsys_w | in_serial_raw_w;
wire in_is_mem_w       = rf_src_dec_w.mem_rd | rf_src_dec_w.mem_wr | rf_src_dec_w.mem_ext;
wire in_upd_mem_w      = in_is_mem_w & (rf_src_dec_w.upd | (rf_src_dec_w.mem_wr & rf_src_dec_w.rd_wr));
wire in_fast_rot_w     = in_is_alu_w & ~in_is_mem_w & (rf_src_dec_w.ic.alu_op == ALU_ROT) &
                         (rf_src_dec_w.ic.rot_op == ROT_RLWINM) & ~rf_src_dec_w.ic.sh_reg & rf_src_dec_w.rd_wr;
wire in_fast_add_w     = in_is_alu_w & ~in_is_mem_w & (rf_src_dec_w.ic.alu_op == ALU_ADD) & rf_src_dec_w.rd_wr;
wire in_fast_log_w     = in_is_alu_w & ~in_is_mem_w & (rf_src_dec_w.ic.alu_op == ALU_LOGIC) & rf_src_dec_w.rd_wr;
wire in_fast_exts_w    = in_is_alu_w & ~in_is_mem_w & (rf_src_dec_w.ic.alu_op == ALU_EXTS) & rf_src_dec_w.rd_wr;
wire in_fast_dcbz_w    = in_is_mem_w & (rf_src_dec_w.cop == CK_ZERO);
wire in_mflr_w         = in_is_sys_w & (rf_src_dec_w.sys == SYS_MFSPR) & (rf_src_dec_w.spr == 10'd8);
wire in_mfctr_w        = in_is_sys_w & (rf_src_dec_w.sys == SYS_MFSPR) & (rf_src_dec_w.spr == 10'd9);
wire in_mtlr_w         = in_is_mtspr_w & (rf_src_dec_w.spr == 10'd8);
wire in_mtctr_w        = in_is_mtspr_w & (rf_src_dec_w.spr == 10'd9);
wire in_fast_alu_gpr_w = in_fast_add_w | in_fast_log_w | in_fast_exts_w | in_fast_rot_w;
wire in_rd_busy_need_w = rf_src_dec_w.rd_wr & ~(in_fast_alu_gpr_w | in_mflr_w | in_mfctr_w | (in_is_mem_w & rf_src_dec_w.mem_wr));
wire in_pre_exc_pkt_w  = rf_slot_w.iabr_match | rf_slot_w.isi_fault | rf_slot_w.illegal;
wire in_br_ctr_dec_w   = (rf_src_dec_w.br != BR_NONE) & ~rf_slot_w.cf & ~in_bo_eff_w[2];
wire [2:0] in_br_fld_w = (rf_slot_w.cf & ~msr_trace) ? rf_slot_w.cf_bi[4:2] : rf_src_dec_w.bi[4:2];

// Pure-FF IS -> EX destination busy flags (1-FF ex_gbusy_q + 1-FF ex_fbusy_q replace all 32/33-bit bitmaps!)
wire        is_ex_gmask_en   = ~is_pre_exc & (is_rd_busy_need_q | (is_fast_alu_gpr_q & is_uses_ld_ab_fast));
wire        is_ex_fbusy_en   = ~is_pre_exc & is_dec.frd_wr;

// Pure-FF 1-LUT6 conservative supersets of next-cycle older_* hazard flags!
// Completely severs dc_d2_resp_valid, dc_ex_ready, ex_can_leave, d1_advance, d2_advance, u_fpu_wrap & u_div_r4 from older_*!
wire wb_spr_v_live_w    = wb_spr_v_core_q & ~flush_pipe_q;

wire ex_front_live_w  = ~d1_early_redir;
wire next_older_syscr = ~flush_pipe_q & ((is_ready_go & ex_front_live_w & is_to_ex_pkt.is_sys_cr_wr) |
                                         (ex_v & ex_front_live_w & ex_q.is_sys_cr_wr) |
                                         (d1_v & d1_q.is_sys_cr_wr) | (d1b_v & d1b_q.is_sys_cr_wr) |
                                         (d2_v & d2_q.is_sys_cr_wr) | (wb_v & wb_q.is_sys_cr_wr));
wire next_older_xer   = ~flush_pipe_q & ((is_ready_go & ex_front_live_w & is_to_ex_pkt.is_xer_sys_wr) |
                                         (ex_v & ex_front_live_w & ex_q.is_xer_sys_wr) |
                                         (d1_v & d1_q.is_xer_sys_wr) | (d1b_v & d1b_q.is_xer_sys_wr) |
                                         (d2_v & d2_q.is_xer_sys_wr) | (wb_v & wb_q.is_xer_sys_wr));
wire next_older_fpscr = ~flush_pipe_q & ((is_ready_go & ex_front_live_w & is_to_ex_pkt.fpscr_we) |
                                         (ex_v & ex_front_live_w & ex_q.fpscr_we) |
                                         (d1_v & d1_q.fpscr_we) | (d1b_v & d1b_q.fpscr_we) |
                                         (d2_v & d2_q.fpscr_we) | (wb_v & wb_q.fpscr_we));
wire next_older_fsys  = ~flush_pipe_q & ((is_ready_go & ex_front_live_w & is_to_ex_pkt.is_fsys) |
                                         (ex_v & ex_front_live_w & ex_q.is_fsys) |
                                         (d1_v & d1_q.fpscr_we & ~d1_q.is_fpu) |
                                         (d1b_v & d1b_q.fpscr_we & ~d1b_q.is_fpu) |
                                         (d2_v & d2_q.fpscr_we & ~d2_q.is_fpu) |
                                         (wb_v & wb_q.fpscr_we & ~wb_q.is_fpu));
wire next_older_ser   = (~flush_pipe_q & ((is_ready_go & ex_front_live_w & (is_to_ex_pkt.is_serial | is_to_ex_pkt.is_sys_rd)) |
                                          (ex_v & ex_front_live_w & (ex_q.is_serial | ex_q.is_sys_rd)) |
                                          (d1_v & (d1_q.is_serial | d1_q.is_sys_rd)) |
                                          (d1b_v & (d1b_q.is_serial | d1b_q.is_sys_rd)) |
                                          (d2_v & (d2_q.is_serial | d2_q.is_sys_rd)) |
                                          (wb_v & (wb_q.is_serial | wb_q.is_sys_rd)))) |
                        sideband_pulse_now | (|sideband_pause_q[1:0]);
wire next_older_ne    = (~flush_pipe_q & (((is_ready_go | ex_v) & ex_front_live_w) | d1_v | d1b_v | d2_v)) |
                        wb_v | wr_sp_pend_q | wr_def_v_q | fpu_cq_has_ops;

wire d2_sync_abort_w   = d2_q.iabr_hit | d2_q.isi | d2_q.ill | d2_q.spr_ill |
                         d2_q.fp_unavail | d2_q.is_sc_raw | d2_q.trap |
                         (d2_q.is_mem & dc_d2_exc_valid) | (d2_q.priv & wb_msr[MSR_PR]);
wire d2_next_cq_hold_w = fpu_cq_has_ops_q & ~d2_pre_cq_q & (d2_sync_abort_w | d2_q.sys_refetch_raw);
wire d2_next_lfs_w     = d2_q.is_mem & ~dc_d2_exc_valid & d2_q.is_mem_rd & d2_q.is_fsgl;
wire d2_next_sp_dual_w = d2_q.is_mem & ~dc_d2_exc_valid & d2_q.rd_we & ~d2_q.rd_is_fp &
                         d2_q.upd_we & (d2_q.rd[0] == d2_q.upd_ra[0]) &
                         (d2_q.rd[5:1] != d2_q.upd_ra[5:1]);
// 0-stall deferred same-parity bank hold: ONLY stalls WB if D2 immediately writes the SAME bank as WB's deferred upd_ra!
wire d2_hits_wb_bank_w = (d2_q.rd_we & ~d2_q.rd_is_fp & (d2_q.rd[0] == wb_q.upd_ra[0])) |
                         (d2_q.upd_we & (d2_q.upd_ra[0] == wb_q.upd_ra[0]));
wire d2_next_sp_hold_w = wb_commit_fast & wb_same_parity_dual_q & d2_hits_wb_bank_w & ~d2_next_cq_hold_w & ~d2_next_lfs_w;

wire d2_sync_nonmem_w    = d2_q.iabr_hit | d2_q.isi | d2_q.ill | d2_q.spr_ill |
                           d2_q.fp_unavail | d2_q.is_sc_raw | d2_q.trap | (d2_q.priv & wb_msr[MSR_PR]);
wire d2_stall_base_ff_w  = (fpu_cq_has_ops_q & ~d2_pre_cq_q & (d2_sync_nonmem_w | d2_q.sys_refetch_raw)) |
                           (wb_commit_fast & wb_same_parity_dual_q & d2_hits_wb_bank_w);
wire d2_stall_e0_ff_w    = ~flush_pipe_q & (d2_stall_base_ff_w | (d2_q.is_mem & d2_q.is_mem_rd & d2_q.is_fsgl));
wire d2_stall_e1_ff_w    = ~flush_pipe_q & (d2_stall_base_ff_w | (fpu_cq_has_ops_q & ~d2_pre_cq_q & d2_q.is_mem));
wire wb_hold_keep_ff_w   = ~flush_pipe_q & (wb_cq_hold_q ? fpu_cq_has_ops_q :
                           (wb_lfs_pend_q ? (wb_lfs_is_den & ~((lfs_st == 2'd2) & lfs_valid_o)) : 1'b0));
(* keep *) wire wb_stall_r0_ff_w       = wb_hold_g[0] ? wb_hold_keep_ff_w : (d2_non_mem_dc_q & ~flush_pipe_q & d2_stall_base_ff_w);
(* keep *) wire wb_stall_r1_e0_ff_w    = wb_hold_g[0] ? wb_hold_keep_ff_w : (d2_v & d2_stall_e0_ff_w);
(* keep *) wire wb_stall_r1_e1_ff_w    = wb_hold_g[0] ? wb_hold_keep_ff_w : (d2_v & d2_stall_e1_ff_w);
(* keep *) wire wb_stall_nxt_0_en_lc   = ~dc_d2_resp_valid ? wb_stall_r0_ff_w :
                                         (dc_d2_exc_valid  ? wb_stall_r1_e1_ff_w : wb_stall_r1_e0_ff_w);
(* keep *) wire wb_stall_nxt_1_en_lc   = ~dc_d2_resp_valid ? wb_stall_r0_ff_w :
                                         (dc_d2_exc_valid  ? wb_stall_r1_e1_ff_w : wb_stall_r1_e0_ff_w);

wire            wb_hold_rel_ff_w       = ~flush_pipe_q & ~wb_hold_keep_ff_w;
(* keep *) wire wb_spr_v_r0_ff_w       = wb_hold_g[0] ? wb_hold_rel_ff_w
                                                      : (d2_non_mem_dc_q & ~flush_pipe_q & ~d2_stall_base_ff_w);
(* keep *) wire wb_spr_v_r1_e0_ff_w    = wb_hold_g[0] ? wb_hold_rel_ff_w
                                                      : (d2_v & ~flush_pipe_q & ~(d2_stall_base_ff_w | (d2_q.is_mem & d2_q.is_mem_rd & d2_q.is_fsgl)));
(* keep *) wire wb_spr_v_r1_e1_ff_w    = wb_hold_g[0] ? wb_hold_rel_ff_w
                                                      : (d2_v & ~flush_pipe_q & ~(d2_stall_base_ff_w | (fpu_cq_has_ops_q & ~d2_pre_cq_q & d2_q.is_mem)));
(* keep *) wire wb_spr_v_nxt_0_en_lc   = ~dc_d2_resp_valid ? wb_spr_v_r0_ff_w :
                                         (dc_d2_exc_valid  ? wb_spr_v_r1_e1_ff_w : wb_spr_v_r1_e0_ff_w);
(* keep *) wire wb_spr_v_nxt_1_en_lc   = ~dc_d2_resp_valid ? wb_spr_v_r0_ff_w :
                                         (dc_d2_exc_valid  ? wb_spr_v_r1_e1_ff_w : wb_spr_v_r1_e0_ff_w);

(* keep *) wire d2_lfs_ez0_w = (dc_d2_rdata[30:25] == 6'd0);
(* keep *) wire d2_lfs_ez1_w = d2_q.is_mem_rd & (dc_d2_rdata[24:23] == 2'd0);
(* keep *) wire d2_lfs_mz0_w = (dc_d2_rdata[5:0]   != 6'd0);
(* keep *) wire d2_lfs_mz1_w = (dc_d2_rdata[11:6]  != 6'd0);
(* keep *) wire d2_lfs_mz2_w = (dc_d2_rdata[17:12] != 6'd0);
(* keep *) wire d2_lfs_mz3_w = (dc_d2_rdata[22:18] != 5'd0);

always_ff @(posedge clk) begin
	if (reset) begin
		wb_stall_fast_q <= 1'b0;
		wb_stall_dc_q   <= 1'b0;
		wb_spr_v_q      <= 1'b0;
		wb_spr_v_core_q <= 1'b0;
		wb_lfs_is_den_q <= 1'b0;
	end else begin
		wb_stall_fast_q <= wb_stall_nxt_0_en_lc;
		wb_stall_dc_q   <= wb_stall_nxt_1_en_lc;
		wb_spr_v_q      <= wb_spr_v_nxt_0_en_lc;
		wb_spr_v_core_q <= wb_spr_v_nxt_1_en_lc;
		if (~wb_lfs_rd_q & ~wb_hold_g[13])
			wb_lfs_is_den_q <= d2_lfs_ez0_w & d2_lfs_ez1_w &
			                   (d2_lfs_mz0_w | d2_lfs_mz1_w | d2_lfs_mz2_w | d2_lfs_mz3_w);
	end
end

pipe_op_t d1_to_d1b_w;
always_comb begin
	d1_to_d1b_w                 = d1_q;
	d1_to_d1b_w.rd_val          = d1_q.is_mem_rd ? dc_d1a_fast_rdata : d1_rd_val_lo;
	d1_to_d1b_w.cr_val          = d1_cr_val_eff;
	d1_to_d1b_w.did_early_redir = d1_q.did_early_redir | d1_early_redir;
end
wire [PIPE_W-1:0] d1_to_d1b_vec = d1_to_d1b_w;

// =========================================================================
// Reset-Free, Flush-Free Data-Path Payload Registers
// Zero reset/flush fanout; zero dc_d2_resp_valid on WB/D1A/EX payloads!
// Every register below is strictly qualified by a reset valid FF.
// =========================================================================
// 1-LUT4 WB-vs-CQ FPR data/rd mux select (mutually exclusive -> cuts ext_irq & fpu_cq_has_ops_q off wr_q.fpr_rd/wdata!)
wire        wr_fpr_sel_wb = wb_spr_v_core_q & ~flush_pipe_q & wb_q.rd_we & wb_q.rd_is_fp;
wire [63:0] wb_lfs_s2d_w  = lfs_fast_s2d(wb_q.rd_val);

always_ff @(posedge clk) begin
	redir_pc_q        <= wb_redir_pc_fast;
	fe_redir_pc_q     <= wb_redir_fast ? wb_redir_pc_fast : d1_q.next_pc;
	trace_last_q      <= wb_q.last;
	trace_pc_q        <= wb_q.pc;
	trace_insn_q      <= wb_q.insn;
	trace_fold_q      <= wb_q.fold | wb_q.cf;
	trace_fold_insn_q <= wb_fold_insn_w;
	wr_rf_fpr_rd_q    <= wr_fpr_sel_wb ? wb_q.rd[4:0] : fpu_cq_pop_frd;

	if ((fsys_st == 2'd2) & fsys_resp_valid) begin
		fsys_fpscr_hold_q <= fsys_fpscr_out;
		fsys_cr_hold_q    <= fsys_cr_out;
		fsys_fex_hold_q   <= fsys_fex_out;
	end

	if (ex_non_mem_leave & ex_q.is_fpu & ~ex_fpu_cq_fire)
		dir_fp_hi_q <= fpu_result[63:32];

	// D2 -> WB payload (13 dedicated <=34-load u_wb_hold_en_lc banks -> ZERO 312-load wb_cq_hold_q~0 fanout!)
	if (~wb_hold_g[1])  wb_q.pc      <= d2_q.pc;
	if (~wb_hold_g[2])  wb_q.insn    <= d2_q.insn;
	if (~wb_hold_g[3])  wb_q.next_pc <= d2_q.next_pc;
	if (~wb_hold_g[4]) begin
		wb_q.aux32  <= d2_q.aux32;
		wb_lr_val_q <= d2_lr_val_q;
	end
	if (~wb_hold_g[5]) begin
		wb_q.first           <= d2_q.first;
		wb_q.last            <= d2_q.last;
		wb_q.is_mem          <= d2_q.is_mem;
		wb_q.is_mem_rd       <= d2_q.is_mem_rd;
		wb_q.is_fsgl         <= d2_q.is_fsgl;
		wb_q.is_sys          <= d2_q.is_sys;
		wb_q.sys_op          <= d2_q.sys_op;
		wb_q.is_sys_rd       <= d2_q.is_sys_rd;
		wb_q.is_sys_cr_wr    <= d2_q.is_sys_cr_wr;
		wb_q.is_xer_sys_wr   <= d2_q.is_xer_sys_wr;
		wb_q.is_fpu          <= d2_q.is_fpu;
		wb_q.is_serial       <= d2_q.is_serial;
		wb_q.is_rfi          <= d2_q.is_rfi;
		wb_q.is_xlate        <= d2_q.is_xlate;
		wb_q.is_sc_raw       <= d2_q.is_sc_raw;
		wb_q.spr_ill         <= d2_q.spr_ill;
		wb_q.sys_refetch_raw <= d2_q.sys_refetch_raw;
		wb_q.mtmsr_clr_se    <= d2_q.mtmsr_clr_se;
		wb_q.cfok_class      <= d2_q.cfok_class;
		wb_q.sr_idx          <= d2_q.sr_idx;
	end
	if (~wb_hold_g[6]) begin
		wb_q.rd_we    <= d2_q.rd_we;
		wb_q.rd_is_fp <= d2_q.rd_is_fp;
		wb_q.rd       <= d2_q.rd;
		wb_q.upd_we   <= d2_q.upd_we;
		wb_q.upd_ra   <= d2_q.upd_ra;
		wb_q.cr_we    <= d2_q.cr_we;
		wb_q.cr_fld   <= d2_q.cr_fld;
		wb_q.cr_val   <= d2_q.cr_val;
		wb_q.ca_we    <= d2_q.ca_we;
		wb_q.ca_val   <= d2_q.ca_val;
		wb_q.ov_we    <= d2_q.ov_we;
		wb_q.ov_val   <= d2_q.ov_val;
		wb_q.lr_we    <= d2_q.lr_we;
		wb_q.ctr_we   <= d2_q.ctr_we;
		wb_q.fpscr_we <= d2_q.fpscr_we;
	end
	if (~wb_hold_g[7]) begin
		wb_q.br_kind  <= d2_q.br_kind;
		wb_q.orig_br  <= d2_q.orig_br;
		wb_q.br_taken <= d2_q.br_taken;
		wb_q.pc_miss  <= d2_q.pc_miss;
		wb_q.btb_hit  <= d2_q.btb_hit;
		wb_q.btb_way  <= d2_q.btb_way;
		wb_q.btb_cnt  <= d2_q.btb_cnt;
		wb_q.itt_hit  <= d2_q.itt_hit;
		wb_q.itt_idx  <= d2_q.itt_idx;
		wb_q.fold     <= d2_q.fold;
		wb_q.cf       <= d2_q.cf;
		wb_q.cf_bo    <= d2_q.cf_bo;
		wb_q.cf_bi    <= d2_q.cf_bi;
		wb_q.cf_bh    <= d2_q.cf_bh;
	end
	if (~wb_hold_g[8]) begin
		wb_q.cf_bd14          <= d2_q.cf_bd14;
		wb_q.iabr_hit         <= d2_q.iabr_hit;
		wb_q.isi              <= d2_q.isi;
		wb_q.isi_bits         <= d2_q.isi_bits;
		wb_q.priv             <= d2_q.priv;
		wb_q.ill              <= d2_q.ill;
		wb_q.fp_unavail       <= d2_q.fp_unavail;
		wb_q.trap             <= d2_q.trap;
		wb_q.fpen             <= d2_q.fpen;
		wb_q.may_exc          <= d2_q.may_exc;
		wb_q.did_early_redir  <= d2_q.did_early_redir;
		wb_q.did_cq_push      <= d2_q.did_cq_push;
		wb_sync_abort_q       <= d2_q.iabr_hit | d2_q.isi | d2_q.ill | d2_q.spr_ill |
		                         d2_q.fp_unavail | d2_q.is_sc_raw | d2_q.trap |
		                         (d2_q.is_mem & dc_d2_exc_valid);
		wb_refetch_or_br_q    <= d2_q.last & ((d2_q.pc_miss & ~d2_q.did_early_redir) | d2_q.sys_refetch_raw);
		wb_trace_elig_q       <= d2_q.last & ~(d2_q.is_sys & (d2_q.sys_op == 5'(SYS_RFI)));
		wb_is_branch_q        <= (d2_q.orig_br != 2'(BR_NONE));
		wb_store_alloc_q      <= d2_q.is_mem & dc_d2_store_alloc;
	end
	if (~wb_hold_g[9])  wb_mem_dar_q   <= dc_d2_dar;
	if (~wb_hold_g[10]) wb_mem_dsisr_q <= dc_d2_dsisr;
	if (~wb_hold_g[11]) begin
		wb_mem_exc_q          <= d2_q.is_mem & dc_d2_exc_valid;
		wb_mem_exc_align_q    <= dc_d2_exc_is_align;
		wb_same_parity_dual_q <= d2_next_sp_dual_w;
		wb_spr_idx_q          <= {d2_q.insn[15:11], d2_q.insn[20:16]};
		wb_sys_op_q           <= d2_q.sys_op;
		wb_has_g0_q           <= d2_q.rd_we & ~d2_q.rd_is_fp & ~d2_q.is_sys_rd;
		wb_has_fp_q           <= d2_q.rd_we &  d2_q.rd_is_fp & ~d2_is_mffs_w;
	end
	if (wb_lfs_rd_q) begin
		if (~wb_lfs_is_den) begin
			wb_rd_hi_q  <= wb_lfs_s2d_w[63:32];
			wb_q.rd_val <= wb_lfs_s2d_w[31:0];
		end else if ((lfs_st == 2'd2) & lfs_valid_o) begin
			wb_rd_hi_q  <= lfs_double_o[63:32];
			wb_q.rd_val <= lfs_double_o[31:0];
		end
	end else begin
		if (~wb_hold_g[12])
			wb_rd_hi_q  <= d2_q.is_mem_rd ? dc_d2_rdata[63:32] : ((d2_q.is_fpu & d2_q.rd_is_fp) ? dir_fp_hi_q : 32'd0);
		if (~wb_hold_g[13])
			wb_q.rd_val <= d2_q.is_mem_rd ? dc_d2_rdata[31:0]  : d2_q.rd_val;
	end
	if (d2_advance & ~wb_hold_g[0] & d2_is_stwcx_w & ~dc_d2_exc_valid)
		stwcx_ok_q <= dc_d2_stwcx_ok;

	// D1B -> D2 payload & load masks (4-bank coarsened ENA -> ~100 FFs / 5 full LABs per bank!)
	if (d2_en_b[0])  d2_vec_q[23:0]         <= d1b_vec_q[23:0];
	if (d2_en_b[1])  d2_vec_q[47:24]        <= d1b_vec_q[47:24];
	if (d2_en_b[2])  d2_vec_q[71:48]        <= d1b_vec_q[71:48];
	if (d2_en_b[3])  d2_vec_q[95:72]        <= d1b_vec_q[95:72];
	if (d2_en_b[4])  d2_vec_q[119:96]       <= d1b_vec_q[119:96];
	if (d2_en_b[5])  d2_vec_q[143:120]      <= d1b_vec_q[143:120];
	if (d2_en_b[6])  d2_vec_q[167:144]      <= d1b_vec_q[167:144];
	if (d2_en_b[7])  d2_vec_q[191:168]      <= d1b_vec_q[191:168];
	if (d2_en_b[8])  d2_vec_q[215:192]      <= d1b_vec_q[215:192];
	if (d2_en_b[9])  d2_vec_q[239:216]      <= d1b_vec_q[239:216];
	if (d2_en_b[10]) d2_vec_q[263:240]      <= d1b_vec_q[263:240];
	if (d2_en_b[11]) d2_vec_q[PIPE_W-1:264] <= d1b_vec_q[PIPE_W-1:264];
	if (d2_en_b[14]) begin
		d2_fwd_idx  <= d1b_fwd_idx;
		d2_lr_val_q <= d1b_lr_val_q;
	end

	// D1A -> D1B payload & load masks (4-bank coarsened ENA -> ~100 FFs / 5 full LABs per bank!)
	if (d1b_en_b[0])  d1b_vec_q[23:0]         <= d1_to_d1b_vec[23:0];
	if (d1b_en_b[1])  d1b_vec_q[47:24]        <= d1_to_d1b_vec[47:24];
	if (d1b_en_b[2])  d1b_vec_q[71:48]        <= d1_to_d1b_vec[71:48];
	if (d1b_en_b[3])  d1b_vec_q[95:72]        <= d1_to_d1b_vec[95:72];
	if (d1b_en_b[4])  d1b_vec_q[119:96]       <= d1_to_d1b_vec[119:96];
	if (d1b_en_b[5])  d1b_vec_q[143:120]      <= d1_to_d1b_vec[143:120];
	if (d1b_en_b[6])  d1b_vec_q[167:144]      <= d1_to_d1b_vec[167:144];
	if (d1b_en_b[7])  d1b_vec_q[191:168]      <= d1_to_d1b_vec[191:168];
	if (d1b_en_b[8])  d1b_vec_q[215:192]      <= d1_to_d1b_vec[215:192];
	if (d1b_en_b[9])  d1b_vec_q[239:216]      <= d1_to_d1b_vec[239:216];
	if (d1b_en_b[10]) d1b_vec_q[263:240]      <= d1_to_d1b_vec[263:240];
	if (d1b_en_b[11]) d1b_vec_q[PIPE_W-1:264] <= d1_to_d1b_vec[PIPE_W-1:264];
	if (d1b_en_b[14]) begin
		d1b_fwd_idx  <= d1_fwd_idx;
		d1b_lr_val_q <= d1_lr_val_q;
	end

	// EX -> D1A payload, ALU results & load masks (4-bank coarsened ENA!)
	if (d1_en_b[0])  d1_vec_q[23:0]         <= ex_out_vec[23:0];
	if (d1_en_b[1])  d1_vec_q[47:24]        <= ex_out_vec[47:24];
	if (d1_en_b[2])  d1_vec_q[71:48]        <= ex_out_vec[71:48];
	if (d1_en_b[3])  d1_vec_q[95:72]        <= ex_out_vec[95:72];
	if (d1_en_b[4])  d1_vec_q[119:96]       <= ex_out_vec[119:96];
	if (d1_en_b[5])  d1_vec_q[143:120]      <= ex_out_vec[143:120];
	if (d1_en_b[6])  d1_vec_q[167:144]      <= ex_out_vec[167:144];
	if (d1_en_b[7])  d1_vec_q[191:168]      <= ex_out_vec[191:168];
	if (d1_en_b[8])  d1_vec_q[215:192]      <= ex_out_vec[215:192];
	if (d1_en_b[9])  d1_vec_q[239:216]      <= ex_out_vec[239:216];
	if (d1_en_b[10]) d1_vec_q[263:240]      <= ex_out_vec[263:240];
	if (d1_en_b[11]) d1_vec_q[PIPE_W-1:264] <= ex_out_vec[PIPE_W-1:264];
	if (d1_en_b[13]) begin
		d1_fwd_idx       <= next_d1_fidx_w;
		d1_lr_val_q      <= ex_lr_val_w;
	end
	if (d1_en_b[15]) begin
		d1_alu_res_q     <= alu_result;
		d1_alu_ov_q      <= alu_ov_out;
		d1_alu_so_in_q   <= ex_q.so_in;
		d1_alu_oe_q      <= ex_oe_w;
		d1_alu_is_cmp_q  <= (ex_alu_op_w == 3'(ALU_CMP));
		d1_alu_signed_q  <= ex_is_signed_w;
		d1_use_alu_res_q <= ex_q.is_alu & ~ex_q.is_mem;
		d1_use_alu_cr_q  <= ex_q.is_alu;
		d1_use_mul_cr_q  <= ex_q.is_mul;
	end

	// Direct IS -> EX payload, pure-FF D2 load-hit operand capture (GPR + offset-0 EA + 64b lfd), fast-IS & writer masks
	for (int b = 0; b < 12; b++) begin
		if (ex_en_b[b]) begin
			for (int k = 0; k < EX_SL; k++) begin
				if (b*EX_SL + k < EX_W)
					ex_vec_q[b*EX_SL + k] <= is_to_ex_vec[b*EX_SL + k];
			end
		end
	end
	// Pure dedicated ENA + isolated 1-LUT5 ppc604_ex_fop_cap_mux for D1A int32 + D2 int32/lfd EX operand capture!
	if (ex_en_b[12]) ex_fop_a_q[31:0]  <= ex_fop_a_lo_nxt_w;
	if (ex_en_b[13]) ex_fop_a_q[63:32] <= ex_fop_a_hi_nxt_w;
	if (ex_en_b[14]) ex_fop_b_q[31:0]  <= ex_fop_b_lo_nxt_w;
	if (ex_en_b[15]) ex_fop_b_q[63:32] <= (ex_d2_cap_q[4] | is_d2_fld_b) ? dc_d2_rdata[63:32] : is_base_fop_b[63:32];
	if (ex_en_b[16]) ex_fop_c_q[31:0]  <= (ex_d2_cap_q[5] | is_d2_fld_c) ? dc_d2_rdata_fp_lo  : is_fop_c[31:0];
	if (ex_en_b[17]) ex_fop_c_q[63:32] <= (ex_d2_cap_q[5] | is_d2_fld_c) ? dc_d2_rdata[63:32] : is_base_fop_c_hi;
	if (ex_en_b[18]) begin
		ex_ea_q           <= is_ea_ff_in_w;
		ex_fast_val_q     <= is_fast_val_w;
		ex_gbusy_q        <= is_ex_gmask_en;
		ex_fast_gpr_idx_q <= is_fast_gpr_idx;
		ex_fast_cr_val_q  <= is_fast_cr_val;
		ex_fast_ca_val_q  <= is_fast_ca_val;
		ex_fast_ov_val_q  <= is_fast_ov_val;
		ex_use_ea_add_q   <= is_is_mem & is_uses_ld_ab_fast;
	end
	if (ex_en_b[19]) begin
		ex_fbusy_q        <= is_ex_fbusy_en;
		ex_alu_sh_reg_q   <= is_dec.ic.sh_reg;
	end
	if (ex_cr_from_d1_q & ~ex_cr_lat_v_q & d1b_slot_ready)
		ex_cr_lat_val_q <= d1_cr_val_eff;

	// 1-Entry RF->IS skid payload (1-FF CE ~rf_held_q) + unconditional WR-snoop operand capture (0 dc_ex_ready in RF-hold!)
	if (~rf_held_q) begin
		rf_hold_vec_q    <= rf_in_slot_vec;
		rf_hold_xer_wr_q <= rf_in_xer_w;
	end
	rf_hold_fa <= rf_wr_fa;
	rf_hold_fb <= rf_wr_fb;
	rf_hold_fc <= rf_wr_fc;

	// IS payload FFs (16-bank replicated is_en_b, <=80 FFs/bank; parallel snoops resolved BEFORE is_en_b[11..15]!)
	for (int b = 0; b < 8; b++) begin
		if (is_en_b[b]) begin
			for (int k = 0; k < IS_SL; k++) begin
				if (b*IS_SL + k < IS_W)
					is_vec_q[b*IS_SL + k] <= rf_slot_vec[b*IS_SL + k];
			end
		end
	end
	if (is_en_b[10]) begin
		is_xer_wr_q       <= in_is_xer_sys_w;
		is_use_b_q        <= in_use_b_w;
		is_rd_cr_q        <= in_rd_cr_w;
		is_rd_ca_q        <= in_rd_ca_w;
		is_rd_so_q        <= in_rd_so_w;
		is_rd_lr_q        <= in_rd_lr_w;
		is_rd_ctr_q       <= in_rd_ctr_w;
		is_rd_fpscr_q     <= in_rd_fpscr_w;
		is_serial_raw_q   <= in_serial_raw_w;
		is_needs_sb_raw_q <= in_needs_sb_raw_w;
		is_tlbsync_raw_q  <= in_is_tlbsync_w;
		is_cq_cr_dep_q    <= in_cq_cr_dep_w;
		is_cq_drain_dep_q <= in_cq_drain_dep_w;
		is_br_only_cr_q   <= in_br_only_cr_w;
		is_upd_mem_q      <= in_upd_mem_w;
		is_fast_rot_q       <= in_fast_rot_w;
		is_fast_add_q       <= in_fast_add_w;
		is_fast_log_q       <= in_fast_log_w;
		is_fast_exts_q      <= in_fast_exts_w;
		is_fast_ea_q        <= in_is_mem_w;
		is_fast_add_or_ea_q <= in_fast_add_w | in_is_mem_w;
		is_fast_dcbz_q      <= in_fast_dcbz_w;
		is_is_fpu_q       <= in_is_fpu_w;
		is_mflr_q         <= in_mflr_w;
		is_mfctr_q        <= in_mfctr_w;
		is_mtlr_q         <= in_mtlr_w;
		is_mtctr_q        <= in_mtctr_w;
		is_fast_alu_gpr_q <= in_fast_alu_gpr_w;
		is_rd_busy_need_q <= in_rd_busy_need_w;
		is_pre_exc_pkt_q  <= in_pre_exc_pkt_w;
		is_br_ctr_dec_q   <= in_br_ctr_dec_w;
		is_br_fld_q       <= in_br_fld_w;
	end

	// Pre-registered 1-bit IS GPR/FPR bypass match FFs (dedicated is_mux_en_g[12..14] leaf LUTs -> <=11 loads/LUT!)
	is_ex_eq_a_q        <= is_mux_en_g[12] ? rf_ex_eq_a_w        : is_ex_eq_a_w;
	is_d1_eq_a_q        <= is_mux_en_g[12] ? rf_d1_eq_a_w        : is_d1_eq_a_w;
	is_d1_ld_eq_a_q     <= is_mux_en_g[14] ? rf_d1_ld_eq_a_w     : is_d1_ld_eq_a_w;
	is_d1b_eq_a_q       <= is_mux_en_g[12] ? rf_d1b_eq_a_w       : is_d1b_eq_a_w;
	is_d1b_ld_eq_a_q    <= is_mux_en_g[14] ? rf_d1b_ld_eq_a_w    : is_d1b_ld_eq_a_w;
	is_d2_eq_a_q        <= is_mux_en_g[12] ? rf_d2_eq_a_w        : is_d2_eq_a_w;
	is_d2_ld_eq_a_q     <= is_mux_en_g[14] ? rf_d2_ld_eq_a_w     : is_d2_ld_eq_a_w;
	is_wb0_eq_a_q       <= is_mux_en_g[12] ? rf_wb0_eq_a_w       : is_wb0_eq_a_w;
	is_wb1_eq_a_q       <= is_mux_en_g[12] ? rf_wb1_eq_a_w       : is_wb1_eq_a_w;

	is_ex_eq_b_q        <= is_mux_en_g[13] ? rf_ex_eq_b_w        : is_ex_eq_b_w;
	is_d1_eq_b_q        <= is_mux_en_g[13] ? rf_d1_eq_b_w        : is_d1_eq_b_w;
	is_d1_ld_eq_b_q     <= is_mux_en_g[14] ? rf_d1_ld_eq_b_w     : is_d1_ld_eq_b_w;
	is_d1b_eq_b_q       <= is_mux_en_g[13] ? rf_d1b_eq_b_w       : is_d1b_eq_b_w;
	is_d1b_ld_eq_b_q    <= is_mux_en_g[14] ? rf_d1b_ld_eq_b_w    : is_d1b_ld_eq_b_w;
	is_d2_eq_b_q        <= is_mux_en_g[13] ? rf_d2_eq_b_w        : is_d2_eq_b_w;
	is_d2_ld_eq_b_q     <= is_mux_en_g[14] ? rf_d2_ld_eq_b_w     : is_d2_ld_eq_b_w;
	is_wb0_eq_b_q       <= is_mux_en_g[13] ? rf_wb0_eq_b_w       : is_wb0_eq_b_w;
	is_wb1_eq_b_q       <= is_mux_en_g[13] ? rf_wb1_eq_b_w       : is_wb1_eq_b_w;
	is_ex_gb_eq_a_q     <= is_mux_en_g[12] ? rf_ex_gb_eq_a_w     : is_ex_gb_eq_a_w;
	is_ex_gb_eq_b_q     <= is_mux_en_g[13] ? rf_ex_gb_eq_b_w     : is_ex_gb_eq_b_w;
	is_ex_gb_eq_c_q     <= is_mux_en_g[14] ? rf_ex_gb_eq_c_w     : is_ex_gb_eq_c_w;
	is_d1b_ld_eq_c_q    <= is_mux_en_g[14] ? rf_d1b_ld_eq_c_w    : is_d1b_ld_eq_c_w;
	is_d1b_fld_eq_any_q <= is_mux_en_g[14] ? rf_d1b_fld_eq_any_w : is_d1b_fld_eq_any_w;
	is_ex_fb_eq_q       <= is_mux_en_g[14] ? rf_ex_fb_eq_w       : is_ex_fb_eq_w;
	is_d1_fb_eq_q       <= is_mux_en_g[14] ? rf_d1_fb_eq_w       : is_d1_fb_eq_w;
	is_wb_eq_fa_q       <= is_mux_en_g[14] ? rf_wb_eq_fa_w       : is_wb_eq_fa_w;
	is_wb_eq_fb_q       <= is_mux_en_g[14] ? rf_wb_eq_fb_w       : is_wb_eq_fb_w;
	is_wb_eq_fc_q       <= is_mux_en_g[14] ? rf_wb_eq_fc_w       : is_wb_eq_fc_w;
	is_d2_fld_eq_a_q    <= is_mux_en_g[12] ? rf_d2_fld_eq_a_w    : is_d2_fld_eq_a_w;
	is_d2_fld_eq_b_q    <= is_mux_en_g[13] ? rf_d2_fld_eq_b_w    : is_d2_fld_eq_b_w;
	is_d2_fld_eq_c_q    <= is_mux_en_g[14] ? rf_d2_fld_eq_c_w    : is_d2_fld_eq_c_w;

	is_ex_eq_c_q        <= is_mux_en_g[15] ? rf_ex_eq_c_w        : is_ex_eq_c_w;
	is_d1_eq_c_q        <= is_mux_en_g[15] ? rf_d1_eq_c_w        : is_d1_eq_c_w;
	is_d1_ld_eq_c_q     <= is_mux_en_g[15] ? rf_d1_ld_eq_c_w     : is_d1_ld_eq_c_w;
	is_d1b_eq_c_q       <= is_mux_en_g[15] ? rf_d1b_eq_c_w       : is_d1b_eq_c_w;
	is_d2_eq_c_q        <= is_mux_en_g[15] ? rf_d2_eq_c_w        : is_d2_eq_c_w;
	is_d2_ld_eq_c_q     <= is_mux_en_g[15] ? rf_d2_ld_eq_c_w     : is_d2_ld_eq_c_w;
	is_wb0_eq_c_q       <= is_mux_en_g[15] ? rf_wb0_eq_c_w       : is_wb0_eq_c_w;
	is_wb1_eq_c_q       <= is_mux_en_g[15] ? rf_wb1_eq_c_w       : is_wb1_eq_c_w;
	is_cq_fb_eq_q[0]    <= is_mux_en_g[15] ? rf_cq0_fb_w         : is_cq0_fb_w;
	is_cq_fb_eq_q[1]    <= is_mux_en_g[15] ? rf_cq1_fb_w         : is_cq1_fb_w;
	is_cq_fb_eq_q[2]    <= is_mux_en_g[15] ? rf_cq2_fb_w         : is_cq2_fb_w;
	is_cq_pop_eq_q      <= is_mux_en_g[15] ? rf_cq_pop_eq_w      : is_cq_pop_eq_w;
	is_cq_pop_eq_a_q    <= is_mux_en_g[12] ? rf_cq_pop_eq_a_w    : is_cq_pop_eq_a_w;
	is_cq_pop_eq_b_q    <= is_mux_en_g[13] ? rf_cq_pop_eq_b_w    : is_cq_pop_eq_b_w;
	is_cq_pop_eq_c_q    <= is_mux_en_g[15] ? rf_cq_pop_eq_c_w    : is_cq_pop_eq_c_w;
end

// Pre-registered WB -> IS GPR forwarding valid FFs + standalone pure-ENA=1 rf_held_*_q skid FFs
// Dedicated 1-to-1 (* keep *) *_en_lc LUT4 per FF forces 100% 0.000 ns combout -> |d packing (ZERO shared LUT -> |asdata!)
(* keep *) wire rf_arm_0_en_lc = ~flush_pipe_q & ~d1_early_redir & ~early_flush_fe_q & (rf_held_q     | rf_ex_valid);
(* keep *) wire rf_arm_1_en_lc = ~flush_pipe_q & ~d1_early_redir & ~early_flush_fe_q & (rf_held_dec_q | rf_ex_valid);
(* keep *) wire rf_arm_2_en_lc = ~flush_pipe_q & ~d1_early_redir & ~early_flush_fe_q & (rf_held_op_q  | rf_ex_valid);
(* keep *) wire rf_arm_3_en_lc = ~flush_pipe_q & ~d1_early_redir & ~early_flush_fe_q & (rf_held_rf_q  | rf_ex_valid);
(* keep *) wire rf_nxt_0_en_lc = ~(dc_resp_rf_w ? is_rdy_r1_w : is_rdy_r0_w) & rf_arm_0_en_lc;
(* keep *) wire rf_nxt_1_en_lc = ~(dc_resp_rf_w ? is_rdy_r1_w : is_rdy_r0_w) & rf_arm_1_en_lc;
(* keep *) wire rf_nxt_2_en_lc = ~(dc_resp_rf_w ? is_rdy_r1_w : is_rdy_r0_w) & rf_arm_2_en_lc;
(* keep *) wire rf_nxt_3_en_lc = ~(dc_resp_rf_w ? is_rdy_r1_w : is_rdy_r0_w) & rf_arm_3_en_lc;

always_ff @(posedge clk) begin
	if (reset) begin
		rf_held_q     <= 1'b0;
		rf_held_dec_q <= 1'b0;
		rf_held_op_q  <= 1'b0;
		rf_held_rf_q  <= 1'b0;
	end else begin
		rf_held_q     <= rf_nxt_0_en_lc;
		rf_held_dec_q <= rf_nxt_1_en_lc;
		rf_held_op_q  <= rf_nxt_2_en_lc;
		rf_held_rf_q  <= rf_nxt_3_en_lc;
	end
end

always_ff @(posedge clk) begin
	if (reset) begin
		wb_fwd0_v_q  <= 1'b0;
		wb_fwd1_v_q  <= 1'b0;
		wb_fwd0_is_q <= 1'b0;
		wb_fwd1_is_q <= 1'b0;
	end else if (flush_pipe_q) begin
		wb_fwd0_v_q  <= 1'b0;
		wb_fwd1_v_q  <= 1'b0;
		wb_fwd0_is_q <= 1'b0;
		wb_fwd1_is_q <= 1'b0;
	end else if (~wb_hold_g[0]) begin
		wb_fwd0_v_q  <= d2_advance & d2_q.rd_we & ~d2_q.rd_is_fp & ~d2_q.is_sys_rd;
		wb_fwd1_v_q  <= d2_advance & d2_q.upd_we;
		wb_fwd0_is_q <= d2_advance & d2_q.rd_we & ~d2_q.rd_is_fp & ~d2_q.is_sys_rd;
		wb_fwd1_is_q <= d2_advance & d2_q.upd_we;
	end
end

// =========================================================================
// Sequential Control, Valid, Mask & Multi-Cycle Unit State Registers
// =========================================================================
always_ff @(posedge clk) begin
	if (reset) begin
		is_v                <= 1'b0;
		ex_cr_from_d1_q     <= 1'b0;
		ex_cr_lat_v_q       <= 1'b0;
		d1_gld_v_q          <= 1'b0;
		d1_fld_v_q          <= 1'b0;
		d1b_gld_v_q         <= 1'b0;
		d1b_fld_v_q         <= 1'b0;
		d2_gld_v_q          <= 1'b0;
		d2_fld_v_q          <= 1'b0;
		d1_dir_fpu_q        <= 1'b0;
		d1b_dir_fpu_q       <= 1'b0;
		d2_dir_fpu_q        <= 1'b0;
		d1_ras_op_q         <= 1'b0;
		d1b_ras_op_q        <= 1'b0;
		d2_ras_op_q         <= 1'b0;
		d1b_unsafe_q        <= 1'b0;
		d2_unsafe_q         <= 1'b0;
		wb_v                <= 1'b0;
		d1_from_ex_q        <= 1'b0;
		d1_pre_cq_q         <= 1'b0;
		d1b_pre_cq_q        <= 1'b0;
		d2_pre_cq_q         <= 1'b0;
		wb_pre_cq_q         <= 1'b0;
		any_pre_cq_q        <= 1'b0;
		flush_cq_q          <= 1'b0;
		msr_fan_q           <= 32'h0000_0040;
		msr_mem_dr_q        <= 1'b0;
		msr_mem_pr_q        <= 1'b0;
		msr_mem_le_q        <= 1'b0;
		hid0_ice_q          <= 1'b0;
		hid0_ilock_q        <= 1'b0;
		hid0_dce_q          <= 1'b0;
		hid0_dlock_q        <= 1'b0;
		hid0_dcfi_dc_q      <= 1'b0;
		fpscr_fex_q         <= 1'b0;
		cq_slot_raw_q       <= 3'd0;
		older_sys_cr_q      <= 1'b0;
		older_xer_sys_q     <= 1'b0;
		older_fpscr_q       <= 1'b0;
		older_fsys_q        <= 1'b0;
		older_serial_q      <= 1'b0;
		older_nonempty_q    <= 1'b0;
		pipe_was_busy_q     <= 1'b0;
		sb_or_ptw_busy_q    <= 1'b0;
		tlbsync_done_q      <= 1'b1;
		cq_cr_any_q         <= 1'b0;
		cq_any_busy_q       <= 1'b0;
		cq_cr_cnt_q         <= 3'd0;
		fpu_cq_has_ops_q    <= 1'b0;
		cq_mode_en_q        <= 1'b1;
		wr_sp_pend_q        <= 1'b0;
		wr_def_v_q          <= 1'b0;
		fpu_direct_active_q <= 1'b0;
		wb_cq_hold_q        <= 1'b0;
		wb_sp_hold_q        <= 1'b0;
		wr_q.valid          <= 1'b0;
		wr_q.gpr_we0        <= 1'b0;
		wr_q.gpr_we1        <= 1'b0;
		wr_q.fpr_we         <= 1'b0;
		wr_phase2_q         <= 1'b0;
		wr_rf_valid_q       <= 1'b0;
		wr_rf_gpr_we1_q     <= 1'b0;
		wr_rf_fpr_we_q      <= 1'b0;
		flush_pipe_q        <= 1'b0;
		flush_fe_q          <= 1'b0;
		flush_dc_q          <= 1'b0;
		flush_ex_q          <= 1'b0;
		flush_spr_q         <= 1'b0;
		early_flush_fe_q    <= 1'b0;
		early_flush_ex_q    <= 1'b0;
		last_pc_upd_q       <= 1'b0;
		br_upd_q.valid      <= 1'b0;
		sb_commit_q         <= 1'b0;
		sideband_pause_q    <= 3'd0;
		mchk_seen_q         <= 1'b0;
		mchk_dc_q           <= 1'b0;
		ext_irq_core_q      <= 1'b0;
		wb_valid_dc_q       <= 1'b0;
		wb_lfs_pend_q       <= 1'b0;
		wb_lfs_rd_q         <= 1'b0;
		wb_lfs_fpu_q        <= 1'b0;
		d2_is_mem_v_q       <= 1'b0;
		d2_non_mem_v_q      <= 1'b0;
		d2_is_mem_dc_q      <= 1'b0;
		d2_non_mem_dc_q     <= 1'b0;
		lfs_st              <= 2'd0;
		mul_st              <= 2'd0;
		div_st              <= 1'b0;
		fpu_st              <= 1'b0;
		fsys_st             <= 2'd0;
		pmu_ev_retired_q    <= 2'd0;
		pmu_disp_mem_q      <= 1'b0;
		pmu_disp_nonmem_q   <= 1'b0;
		pmu_ev_dispatched_q <= 1'b0;
		pmu_ev_l1i_miss_q   <= 1'b0;
		pmu_ev_l1d_miss_q   <= 1'b0;
		pmu_ev_l2_miss_q    <= 1'b0;
		pmu_ev_br_mispred_q <= 1'b0;
		pmu_ev_br_taken_q   <= 1'b0;
		pmu_ev_itlb_miss_q  <= 1'b0;
		pmu_ev_dtlb_miss_q  <= 1'b0;
		pmu_stall_dc_q      <= 1'b0;
		pmu_stall_core_q    <= 1'b0;
		pmu_ev_stall_q      <= 1'b0;
		pmu_ev_fpu_comp_q   <= 1'b0;
		pmu_ev_lwarx_q      <= 1'b0;
		pipe_quiet_cond_q   <= 1'b0;
		pipe_quiet_cnt      <= 2'd0;
		last_next_pc_q      <= reset_pc;
	end else begin
		// Sideband settle pause (3 cycles for 2-stage BAT/SR bridge + u_mmu), MCHK/IRQ & MSR/HID0 fanout FFs
		sideband_pause_q <= {sideband_pause_q[1:0], sideband_pulse_now};
		mchk_seen_q      <= bus_mchk_err;
		mchk_dc_q        <= bus_mchk_err;
		ext_irq_core_q   <= ext_irq;
		msr_fan_q        <= wb_msr;
		msr_mem_dr_q     <= wb_msr[MSR_DR];
		msr_mem_pr_q     <= wb_msr[MSR_PR];
		msr_mem_le_q     <= wb_msr[MSR_LE];
		hid0_ice_q       <= wb_hid0[15];
		hid0_ilock_q     <= wb_hid0[13];
		hid0_dce_q       <= wb_hid0[14];
		hid0_dlock_q     <= wb_hid0[12];
		hid0_dcfi_dc_q   <= wb_spr_dc_inval;
		fpscr_fex_q      <= wb_fpscr[30];

		// Registered PMU event pulses into u_spr_pmu_wb (2-stage local split severs u_dcache -> PMU!)
		pmu_ev_retired_q    <= (wb_commit_fast & wb_q.last) ? ((wb_q.fold | wb_q.cf) ? 2'd2 : 2'd1) : 2'd0;
		pmu_disp_mem_q      <= ex_mem_leave;
		pmu_disp_nonmem_q   <= ex_non_mem_leave;
		pmu_ev_dispatched_q <= pmu_disp_mem_q | pmu_disp_nonmem_q;
		pmu_ev_l1i_miss_q   <= pmu_ic_miss;
		pmu_ev_l1d_miss_q   <= pmu_l1d_miss;
		pmu_ev_l2_miss_q    <= pmu_l2_miss;
		pmu_ev_br_mispred_q <= wb_br_redir;
		pmu_ev_br_taken_q   <= wb_commit_fast & wb_q.last & wb_q.br_taken;
		pmu_ev_itlb_miss_q  <= pmu_itlb_miss;
		pmu_ev_dtlb_miss_q  <= pmu_dtlb_miss;
		pmu_stall_dc_q      <= pmu_dcache_stall | (ex_v & ex_q.is_mem & ~dc_ex_ready);
		pmu_stall_core_q    <= pmu_hazard_stall | (ex_v & ~ex_q.is_mem & ~ex_non_mem_leave) |
		                       (ex_v & ex_q.is_mem & (~d1_slot_ready | flush_pipe_q)) | ~is_load_en;
		pmu_ev_stall_q      <= pmu_stall_dc_q | pmu_stall_core_q;
		pmu_ev_fpu_comp_q   <= wb_commit_fast & wb_q.is_fpu;
		pmu_ev_lwarx_q      <= wb_commit_fast & wb_is_lwarx_w;

		// Last committed/redirected PC tracker (pure-FF update from redir_pc_q cuts u_spr_pmu_wb -> 32b FFs!)
		last_pc_upd_q       <= wb_exc_fast | (wb_commit_fast & wb_q.last);
		if (last_pc_upd_q)
			last_next_pc_q  <= redir_pc_q;

		// Registered post-WB (WR) outputs (2-level fast commit/redirect/SB — zero 8-LUT u_spr_pmu_wb cone!)
		flush_pipe_q        <= wb_redir_fast;
		flush_fe_q          <= wb_redir_fast;
		flush_dc_q          <= wb_redir_fast;
		flush_ex_q          <= wb_redir_fast;
		flush_spr_q         <= wb_redir_fast;
		flush_cq_q          <= wb_redir_fast & any_pre_cq;
		early_flush_fe_q    <= d1_early_redir;
		early_flush_ex_q    <= d1_early_redir;
		sb_commit_q         <= sb_commit_fast;

		wr_q.valid          <= wb_commit_fast;
		wr_q.gpr_we0        <= wb_commit_fast & wb_q.rd_we & ~wb_q.rd_is_fp;
		wr_q.gpr_rd0        <= wb_q.rd;
		wr_q.gpr_wdata0     <= wb_q.is_sys_rd ? wb_spr_sys_rdata : wb_q.rd_val[31:0];
		wr_q.gpr_we1        <= wb_commit_fast & wb_q.upd_we;
		wr_q.gpr_rd1        <= wb_q.upd_ra;
		wr_q.gpr_wdata1     <= wb_q.aux32;
		wr_q.fpr_we         <= (wb_commit_fast & wb_q.rd_we & wb_q.rd_is_fp) | (cq_pop_fire & fpu_cq_pop_frd_we);
		wr_q.fpr_rd         <= wr_fpr_sel_wb ? wb_q.rd[4:0]      : fpu_cq_pop_frd;
		wr_q.fpr_wdata      <= wr_fpr_sel_wb ? wb_fpr_val_direct : fpu_cq_pop_result;

		wr_rf_valid_q       <= wb_commit_fast | (cq_pop_fire & fpu_cq_pop_frd_we);
		wr_rf_gpr_we1_q     <= wb_commit_fast & wb_q.upd_we;
		wr_rf_fpr_we_q      <= (wb_commit_fast & wb_q.rd_we & wb_q.rd_is_fp) | (cq_pop_fire & fpu_cq_pop_frd_we);

		// 1-FF registered CQ mode, empty & deferred same-parity bank mirrors (0-lag clear on final cq_pop_fire!)
		begin : cq_busy_upd_blk
			automatic logic cq_will_empty_w;
			cq_will_empty_w     = fpu_cq_empty & (~fpu_cq_pop_valid | cq_pop_fire);
			fpu_cq_has_ops_q    <= (~cq_will_empty_w | ex_fpu_cq_fire) & ~(mchk_seen_q | flush_cq_q);
			cq_mode_en_q        <= ~(wb_msr[MSR_FE0] | wb_msr[MSR_FE1] | wb_msr[MSR_SE] | wb_msr[MSR_BE]);
			wr_sp_pend_q        <= wb_commit_fast & wb_same_parity_dual_q;
			wr_def_v_q          <= wr_sp_pend_q;

			// Single 3-bit FPU CQ CR-writer counter (survives younger redirects; clears on reset, MCHK, or speculative CQ flush!)
			if (mchk_seen_q | flush_cq_q) begin
				cq_cr_cnt_q <= 3'd0;
				cq_cr_any_q <= 1'b0;
			end else begin
				logic inc_cr, dec_cr;
				logic [2:0] cnt_n;
				inc_cr = ex_fpu_cq_fire & ex_q.cr_we;
				dec_cr = cq_pop_fire & fpu_cq_pop_cr_wr;
				cnt_n  = cq_cr_cnt_q + {2'd0, inc_cr} - {2'd0, dec_cr};
				cq_cr_cnt_q <= cnt_n;
				cq_cr_any_q <= (cnt_n != 3'd0) |
				               (~flush_pipe_q & ~d1_early_redir &
				                ((is_ready_go & is_is_fpu & ~is_pre_exc & is_dec.cr_wr) |
				                 (ex_v & ex_q.is_fpu & ex_q.cr_we)));
			end

			for (int s = 0; s < 3; s++) begin
				cq_slot_raw_q[s] <= ~(mchk_seen_q | flush_cq_q) &
				                    (fpu_cq_slot_raw_v[s] |
				                     (~flush_pipe_q & ex_fpu_cq_fire & (fpu_cq_alloc_ptr == 2'(s)) & ex_q.rd_we & ex_q.rd_is_fp));
			end
			cq_any_busy_q       <= (mchk_seen_q | flush_cq_q) ? 1'b0 :
			                       flush_pipe_q ? ~cq_will_empty_w :
			                       (~cq_will_empty_w |
			                        (is_ready_go & is_is_fpu & ~is_pre_exc & ~d1_early_redir) |
			                        (ex_v & ex_q.is_fpu & ~d1_early_redir));
		end
		older_sys_cr_q      <= next_older_syscr;
		older_xer_sys_q     <= next_older_xer;
		older_fpscr_q       <= next_older_fpscr;
		older_fsys_q        <= next_older_fsys;
		older_serial_q      <= next_older_ser;
		older_nonempty_q    <= next_older_ne;
		pipe_was_busy_q     <= older_nonempty_q;
		sb_or_ptw_busy_q    <= ~dc_sb_drain_empty | mmu_ptw_busy;
		tlbsync_done_q      <= mmu_tlbsync_done;

		wr_phase2_q         <= wb_gpr_stall;

		// Registered non-speculative WB -> IF1 Branch Predictor Update (cycle-locked with flush!)
		br_upd_q.valid      <= wb_spr_v_live_w;
		br_upd_q.final_ok   <= wb_commit_fast & ~wb_exc_fast & wb_q.last;
		br_upd_q.first_uop  <= wb_q.first;
		br_upd_q.fault_kill <= (wb_v_live_fast & (wb_any_abort_w | wb_spr_checkstop | mchk_seen_q)) | wb_exc_fast;
		br_upd_q.epoch_step <= wb_commit_fast & ((wb_q.last & wb_q.is_xlate) | wb_is_icbi_w);
		br_upd_q.is_rfi     <= wb_q.is_rfi;
		br_upd_q.is_mtmsr   <= wb_is_mtmsr_w;
		br_upd_q.is_xlate   <= wb_q.is_xlate | wb_is_icbi_w;
		br_upd_q.is_sc      <= wb_is_sc_w;
		br_upd_q.pc         <= wb_q.pc;
		br_upd_q.insn       <= wb_q.insn;
		br_upd_q.br_kind    <= br_t'(wb_q.br_kind);
		br_upd_q.orig_br    <= br_t'(wb_q.orig_br);
		br_upd_q.br_aa      <= (wb_q.orig_br == 2'(BR_IMM)) & wb_q.insn[1];
		br_upd_q.br_lk      <= wb_br_lk_w;
		br_upd_q.bo         <= wb_br_bo_w;
		br_upd_q.bi         <= wb_q.insn[20:16];
		br_upd_q.br_taken   <= wb_q.br_taken;
		br_upd_q.br_target  <= wb_q.cf ? {wb_cf_tgt_w, 2'b00} : wb_q.rd_val[31:0];
		br_upd_q.next_pc    <= wb_q.next_pc;
		br_upd_q.pc_miss    <= wb_q.pc_miss;
		br_upd_q.btb_hit    <= wb_q.btb_hit;
		br_upd_q.btb_way    <= wb_q.btb_way;
		br_upd_q.btb_cnt    <= wb_q.btb_cnt;
		br_upd_q.itt_hit    <= wb_q.itt_hit;
		br_upd_q.itt_idx    <= wb_q.itt_idx;
		br_upd_q.was_fold   <= wb_q.fold;
		br_upd_q.was_cf     <= wb_q.cf;
		br_upd_q.cf_bo      <= wb_q.cf_bo;
		br_upd_q.cf_bi      <= wb_q.cf_bi;
		br_upd_q.cf_bh      <= wb_q.cf_bh;
		br_upd_q.cfok_class <= wb_q.cfok_class;
		br_upd_q.cr_wr      <= wb_q.cr_we;
		br_upd_q.cr_fld     <= wb_q.cr_fld;

		// ---- Pipeline Stage Control Bits (IS, EX_SKID, EX, D1A, D1B, D2, WB; payload FFs are reset/flush-free!) ----
		if (flush_pipe_q) begin
			is_v              <= 1'b0;
			ex_cr_from_d1_q     <= 1'b0;
			ex_cr_lat_v_q       <= 1'b0;
			d1_gld_v_q        <= 1'b0;
			d1_fld_v_q        <= 1'b0;
			d1b_gld_v_q       <= 1'b0;
			d1b_fld_v_q       <= 1'b0;
			d2_gld_v_q        <= 1'b0;
			d2_fld_v_q        <= 1'b0;
			d1_dir_fpu_q      <= 1'b0;
			d1b_dir_fpu_q     <= 1'b0;
			d2_dir_fpu_q      <= 1'b0;
			d1_ras_op_q       <= 1'b0;
			d1b_ras_op_q      <= 1'b0;
			d2_ras_op_q       <= 1'b0;
			d1b_unsafe_q      <= 1'b0;
			d2_unsafe_q       <= 1'b0;
			d1_from_ex_q      <= 1'b0;
			d1_pre_cq_q       <= 1'b0;
			d1b_pre_cq_q      <= 1'b0;
			d2_pre_cq_q       <= 1'b0;
			wb_pre_cq_q       <= 1'b0;
			any_pre_cq_q      <= 1'b0;
			d2_is_mem_v_q     <= 1'b0;
			d2_non_mem_v_q    <= 1'b0;
			d2_is_mem_dc_q    <= 1'b0;
			d2_non_mem_dc_q   <= 1'b0;
			wb_v            <= 1'b0;
			wb_valid_dc_q   <= 1'b0;
			wb_lfs_pend_q       <= 1'b0;
			wb_lfs_rd_q         <= 1'b0;
			wb_lfs_fpu_q        <= 1'b0;
			wb_cq_hold_q        <= 1'b0;
			wb_sp_hold_q        <= 1'b0;
			lfs_st              <= 2'd0;
			mul_st              <= 2'd0;
			div_st              <= 1'b0;
			fpu_st              <= 1'b0;
			fpu_direct_active_q <= 1'b0;
			fsys_st             <= 2'd0;
		end else begin
			// EX multi-cycle unit FSMs (CQ FPU ops leave in 1 cycle with fpu_st=0 & fpu_direct_active_q=0!)
			if (ex_non_mem_leave | d1_early_redir) begin
				mul_st              <= 2'd0;
				div_st              <= 1'b0;
				fpu_st              <= 1'b0;
				fpu_direct_active_q <= 1'b0;
				fsys_st             <= 2'd0;
			end else begin
				if (mul_load)               mul_st <= 2'd1;
				else if (mul_st == 2'd1)    mul_st <= 2'd2;

				if (div_start)              div_st <= 1'b1;
				if (ex_fpu_dir_fire) begin
					fpu_st              <= 1'b1;
					fpu_direct_active_q <= 1'b1;
				end

				if (fsys_valid)             fsys_st <= 2'd1;
				else if (fsys_st == 2'd1)   fsys_st <= 2'd2;
				else if ((fsys_st == 2'd2) & fsys_resp_valid)
					fsys_st <= 2'd3;
			end

			// D2 -> WB valid & control FFs (wb_cq_hold_q drains older CQ ops before taking younger sync exc/refetch!)
			wb_v          <= wb_hold_g[0] | d2_advance;
			wb_valid_dc_q <= wb_hold_g[0] | d2_advance;
			if (wb_cq_hold_q) begin
				if (~fpu_cq_has_ops_q) begin
					wb_cq_hold_q    <= 1'b0;
				end
			end else if (wb_lfs_pend_q) begin
				if (~wb_lfs_is_den) begin
					wb_lfs_pend_q   <= 1'b0;
					wb_lfs_rd_q     <= 1'b0;
					wb_lfs_fpu_q    <= 1'b0;
					lfs_st          <= 2'd0;
				end else if (lfs_st == 2'd0) begin
					lfs_st <= 2'd1;
				end else if (lfs_st == 2'd1) begin
					lfs_st <= 2'd2;
				end else if ((lfs_st == 2'd2) & lfs_valid_o) begin
					wb_lfs_pend_q   <= 1'b0;
					wb_lfs_rd_q     <= 1'b0;
					wb_lfs_fpu_q    <= 1'b0;
					lfs_st          <= 2'd0;
				end
			end else if (wb_sp_hold_q) begin
				wb_sp_hold_q    <= 1'b0;
			end else if (d2_advance) begin
				wb_cq_hold_q    <= d2_next_cq_hold_w;
				wb_lfs_pend_q   <= d2_next_lfs_w;
				wb_lfs_rd_q     <= d2_next_lfs_w;
				wb_lfs_fpu_q    <= d2_next_lfs_w;
				wb_sp_hold_q    <= d2_next_sp_hold_w;
				lfs_st          <= 2'd0;
			end else begin
				wb_cq_hold_q     <= 1'b0;
				wb_sp_hold_q     <= 1'b0;
				wb_lfs_pend_q    <= 1'b0;
				wb_lfs_rd_q      <= 1'b0;
				wb_lfs_fpu_q     <= 1'b0;
				lfs_st           <= 2'd0;
			end

			// D1B -> D2 fast 1-LUT valid/flag transitions (d2_q payload & masks are reset/flush-free above!)
			d2_gld_v_q      <= d2_slot_ready ? d1b_gld_v_q             : d2_gld_v_q;
			d2_fld_v_q      <= d2_slot_ready ? d1b_fld_v_q             : d2_fld_v_q;
			d2_dir_fpu_q    <= d2_slot_ready ? d1b_dir_fpu_q           : d2_dir_fpu_q;
			d2_ras_op_q     <= d2_slot_ready ? d1b_ras_op_q            : d2_ras_op_q;
			d2_unsafe_q     <= d2_slot_ready ? d1b_unsafe_q            : d2_unsafe_q;
			d2_is_mem_v_q   <= d2_slot_ready ? (d1b_v &  d1b_q.is_mem) : d2_is_mem_v_q;
			d2_non_mem_v_q  <= d2_slot_ready ? (d1b_v & ~d1b_q.is_mem) : d2_non_mem_v_q;
			d2_is_mem_dc_q  <= d2_slot_ready ? (d1b_v &  d1b_q.is_mem) : d2_is_mem_dc_q;
			d2_non_mem_dc_q <= d2_slot_ready ? (d1b_v & ~d1b_q.is_mem) : d2_non_mem_dc_q;

			// D1A -> D1B fast 1-LUT valid/flag transitions (D1A L1D hits promote straight into pure-FF D1B/D2 IS bypass incl. update loads!)
			d1b_gld_v_q     <= d1b_slot_ready ? d1_gld_v_q                : d1b_gld_v_q;
			d1b_fld_v_q     <= d1b_slot_ready ? d1_fld_v_q                : d1b_fld_v_q;
			d1b_dir_fpu_q   <= d1b_slot_ready ? d1_dir_fpu_q              : d1b_dir_fpu_q;
			d1b_ras_op_q    <= d1b_slot_ready ? d1_ras_op_q               : d1b_ras_op_q;
			d1b_unsafe_q    <= d1b_slot_ready ? (d1_v & (d1_q.may_exc | (d1_q.pc_miss & ~d1_q.did_early_redir & ~d1_early_redir))) : d1b_unsafe_q;

			// EX -> D1A valid/fwd FFs (1-IPC streaming via d1_slot_ready; registered 1-FF d1_fwd_v!)
			if (d1_slot_ready) begin
				d1_gld_v_q   <= ex_can_leave & ex_q.is_mem_rd & ex_q.rd_we & ~ex_q.rd_is_fp;
				d1_fld_v_q   <= ex_can_leave & ex_q.is_mem_rd & ex_q.rd_we &  ex_q.rd_is_fp & ~ex_mem_fsgl_w;
				d1_dir_fpu_q <= ex_can_leave & ex_q.is_fpu & ~ex_fpu_cq_fire & ex_q.rd_we & fpu_result_we;
				d1_ras_op_q  <= ex_can_leave & (ex_br_lk_w | (ex_q.br_kind == 2'(BR_LR)));
			end
			// 1-FF exact-alignment freshness flag matching u_dcache.d1a_from_ex_q
			d1_from_ex_q  <= d1_slot_ready & ex_mem_leave;

			// Speculative CQ older-op shift flags (stamps all live D1A..WB ops when pushing behind older faultable ops!)
			begin : pre_cq_shift_blk
				automatic logic cq_spec_stamp, d1_tag_cur, d1b_tag_cur, d2_tag_cur, wb_tag_cur;
				automatic logic wb_pre_nxt, d2_pre_nxt, d1b_pre_nxt, d1_pre_nxt;
				cq_spec_stamp = ex_fpu_cq_fire & ~fpu_cq_has_ops_q & older_faultable_cq_w;
				d1_tag_cur    = d1_v  & (d1_pre_cq_q  | cq_spec_stamp);
				d1b_tag_cur   = d1b_v & (d1b_pre_cq_q | cq_spec_stamp);
				d2_tag_cur    = d2_v  & (d2_pre_cq_q  | cq_spec_stamp);
				wb_tag_cur    = wb_v  & (wb_pre_cq_q  | cq_spec_stamp);
				wb_pre_nxt    = wb_hold_g[0]   ? wb_tag_cur  : (d2_advance ? d2_tag_cur : 1'b0);
				d2_pre_nxt    = d2_slot_ready  ? d1b_tag_cur : d2_tag_cur;
				d1b_pre_nxt   = d1b_slot_ready ? d1_tag_cur  : d1b_tag_cur;
				d1_pre_nxt    = d1_slot_ready  ? 1'b0        : d1_tag_cur;
				wb_pre_cq_q  <= wb_pre_nxt;
				d2_pre_cq_q  <= d2_pre_nxt;
				d1b_pre_cq_q <= d1b_pre_nxt;
				d1_pre_cq_q  <= d1_pre_nxt;
				any_pre_cq_q <= wb_pre_nxt | d2_pre_nxt | d1b_pre_nxt | d1_pre_nxt;
			end

			// IS -> EX valid flags, D1A/D1B/D2 load-capture masks, D1A->EX CR & Fast-IS forwarding valid bits (killed on d1_early_redir!)
			if (d1_early_redir) begin
				ex_cr_from_d1_q <= 1'b0;
				ex_cr_lat_v_q   <= 1'b0;
				is_v            <= 1'b0;
			end else begin
				if (~ex_v | ex_can_leave) begin
					ex_cr_from_d1_q <= is_fire & is_cr_from_d1_w;
					ex_cr_lat_v_q   <= 1'b0;
				end else begin
					if (ex_cr_from_d1_q & ~ex_cr_lat_v_q & d1b_slot_ready)
						ex_cr_lat_v_q <= 1'b1;
				end

				// 1-Entry RF->IS skid & IS valid handshake (squashes stale u_id_rf output on early_flush_fe_q!)
				if (early_flush_fe_q) begin
					is_v <= 1'b0;
				end else if (is_load_en) begin
					is_v <= rf_held_q | rf_ex_valid;
				end
			end
		end

		// 1-stage pipelined quiescence settle counter (severs 27-input idle condition from pipe_quiet_cnt!)
		pipe_quiet_cond_q <= if_idle & dc_ready & dc_sb_drain_empty & ~dc_mem_req & ~ic_mem_req &
		                     (ic_snp_st_q == ICSNP_IDLE) &
		                     ~mem_active_q & ~mmu_ptw_busy & ~if_fq_valid & ~rf_ex_valid & ~rf_held_q &
		                     ~is_v & ~ex_v & ~d1_v & ~d1b_v & ~d2_v &
		                     ~wb_v & ~wr_q.valid & ~wr_q.fpr_we & ~wr_sp_pend_q & ~wr_def_v_q & ~sb_commit_q &
		                     fpu_cq_all_empty & ~flush_pipe_q & ~early_flush_fe_q & ~early_flush_ex_q;
		if (pipe_quiet_cond_q) begin
			if (pipe_quiet_cnt != 2'd2)
				pipe_quiet_cnt <= pipe_quiet_cnt + 2'd1;
		end else begin
			pipe_quiet_cnt <= 2'd0;
		end
	end
end

assign cpu_quiescent = (pipe_quiet_cnt == 2'd2);

// =========================================================================
// Retirement & Data Access Trace (100% FF-driven from WR!) + Optional PERF
// =========================================================================
assign trace_valid     = wr_q.valid;
assign trace_last      = trace_last_q;
assign trace_pc        = trace_pc_q;
assign trace_insn      = trace_insn_q;
assign trace_reg2_we   = wr_q.gpr_we1;
assign trace_reg2_idx  = wr_q.gpr_rd1;
assign trace_reg2_val  = wr_q.gpr_wdata1;
assign trace_fold      = trace_fold_q;
assign trace_fold_insn = trace_fold_insn_q;
assign trace_reg_we    = wr_q.gpr_we0 | wr_q.fpr_we;
assign trace_reg_idx   = wr_q.fpr_we ? {2'b10, wr_q.fpr_rd} : {1'b0, wr_q.gpr_rd0};
assign trace_reg_val   = wr_q.fpr_we ? wr_q.fpr_wdata : {32'd0, wr_q.gpr_wdata0};
assign trace_cr        = wb_cr;
assign trace_xer       = wb_xer;
assign trace_lr        = wb_lr;
assign trace_ctr       = wb_ctr;
assign trace_fpscr     = wb_fpscr;
assign trace_msr       = wb_msr;

assign trace_dreq      = dc_ex_valid & dc_ex_ready;
assign trace_dwe       = dc_ex_we;
assign trace_dkind     = dc_ex_cop;
assign trace_daddr     = dc_ex_ea[31:2];
assign trace_dbe       = (dc_ex_size == 4'd1) ? 4'b0001 :
                         (dc_ex_size == 4'd2) ? 4'b0011 : 4'b1111;
assign trace_dwdata    = dc_ex_wdata[31:0];

generate
	if (PERF != 0) begin : g_perf
		logic [27:0] perf_ev;
		always_comb begin
			perf_ev     = 28'd0;
			perf_ev[0]  = 1'b1;                                   // cycles
			perf_ev[1]  = wb_commit_fast & wb_q.last;             // retired instructions
			perf_ev[2]  = wb_commit_fast & wb_q.last & (wb_q.fold | wb_q.cf); // folded branches
			perf_ev[3]  = pmu_ic_access;                          // L1I accesses
			perf_ev[4]  = pmu_ic_miss;                            // L1I misses
			perf_ev[5]  = pmu_l1d_hit;                            // L1D hits
			perf_ev[6]  = pmu_l1d_miss;                           // L1D misses
			perf_ev[7]  = pmu_itlb_miss;                          // ITLB misses
			perf_ev[8]  = pmu_dtlb_miss;                          // DTLB misses
			perf_ev[9]  = pmu_l2_hit;                             // L2 hits
			perf_ev[10] = pmu_l2_miss;                            // L2 misses
			perf_ev[11] = pmu_hazard_stall;                       // RF hazard stalls
			perf_ev[12] = pmu_dcache_stall;                       // D-cache EX stalls
			perf_ev[13] = wb_br_redir;                            // branch mispredicts
			perf_ev[14] = wb_spr_exc_taken;                       // exceptions taken
			perf_ev[15] = wb_commit_fast & wb_q.is_fpu;           // FPU ops
			perf_ev[16] = wb_commit_fast & wb_is_lwarx_w;         // lwarx ops
			perf_ev[17] = snoop_all_done;                         // snoops completed
		end
		DSPPC604_perf #(.N(28)) u_perf (
			.clk   (clk),
			.reset (reset),
			.ev    (perf_ev),
			.cnt   (perf_cnt)
		);
	end else begin : g_no_perf
		assign perf_cnt = '0;
	end
endgenerate

assign dbg_ev  = 1'b0;
assign dbg_rec = 224'd0;

// =========================================================================
// Simulation-Only Pipeline Lockstep & Invariant Assertions
// =========================================================================
/* synthesis translate_off */
logic [1:0]  sim_dc_inflight;
logic [2:0]  sim_cq_inflight;
logic [3:0]  sim_d1_alu_cr_q;
logic [3:0]  sim_d1_mul_cr_q;
logic [31:0] sim_d1_fp_hi_q, sim_d1b_fp_hi_q, sim_d2_fp_hi_q;
logic [31:0] sim_ex_fold_insn_q, sim_d1_fold_insn_q, sim_d1b_fold_insn_q, sim_d2_fold_insn_q, sim_wb_fold_insn_q;
logic [29:0] sim_ex_cf_tgt_q, sim_d1_cf_tgt_q, sim_d1b_cf_tgt_q, sim_d2_cf_tgt_q, sim_wb_cf_tgt_q;
logic [31:0] sim_ex_dec_imm_q;
logic [31:0] sim_is_pc4_w, sim_is_cf_bd_w, sim_is_fold_bd_w, sim_is_fold_insn_w;
assign sim_is_pc4_w       = is_pkt.pc + 32'd4;
assign sim_is_cf_bd_w     = {is_pkt.cf_tgt, 2'b00} - sim_is_pc4_w;
assign sim_is_fold_bd_w   = is_pkt.pred_pc - sim_is_pc4_w;
assign sim_is_fold_insn_w = is_cf_eff
	? ((is_pkt.cf_kind == 2'd0)
		? {6'd16, is_pkt.cf_bo, is_pkt.cf_bi, sim_is_cf_bd_w[15:2], 2'b00}
		: {6'd19, is_pkt.cf_bo, is_pkt.cf_bi, 3'b000, is_pkt.cf_bh,
		   (is_pkt.cf_kind == 2'd2) ? 10'd528 : 10'd16, 1'b0})
	: (is_fold_eff ? {6'd18, sim_is_fold_bd_w[25:2], 2'b00} : 32'd0);

logic [31:0] sim_rf_hold_imm_q, sim_is_dec_imm_q;
pipe_op_t    sim_wb_chk_q;

function automatic dec_t sim_strip_imm_crtt(input dec_t base, input logic zero_non_rb);
	dec_t d;
	d      = base;
	d.imm  = 32'd0;
	d.crtt = 4'd0;
	if (zero_non_rb) begin
		d.ic.sh = 5'd0;
		d.ic.mb = 5'd0;
		d.ic.me = 5'd0;
		d.fra   = 5'd0;
		d.frc   = 5'd0;
		d.frd   = 5'd0;
		d.bo    = 5'd0;
		d.bi    = 5'd0;
		d.crbt  = 5'd0;
		d.crba  = 5'd0;
		d.crbb  = 5'd0;
		d.crm   = 8'd0;
		d.spr   = 10'd0;
	end
	return d;
endfunction

always_ff @(posedge clk) begin
	if (~rf_held_q)
		sim_rf_hold_imm_q <= rf_ex_pkt.dec.imm;
	if (is_load_en)
		sim_is_dec_imm_q  <= rf_held_q ? sim_rf_hold_imm_q : rf_ex_pkt.dec.imm;
	if (~ex_v | ex_can_leave) begin
		sim_ex_fold_insn_q <= sim_is_fold_insn_w;
		sim_ex_cf_tgt_q    <= is_pkt.cf_tgt;
		sim_ex_dec_imm_q   <= sim_is_dec_imm_q;
	end
	if (d1_slot_ready) begin
		sim_d1_alu_cr_q    <= alu_cr_out;
		sim_d1_mul_cr_q    <= mul_cr0;
		sim_d1_fold_insn_q <= sim_ex_fold_insn_q;
		sim_d1_cf_tgt_q    <= sim_ex_cf_tgt_q;
		sim_d1_fp_hi_q     <= fpu_result[63:32];
	end
	if (d1b_slot_ready) begin
		sim_d1b_fold_insn_q <= sim_d1_fold_insn_q;
		sim_d1b_cf_tgt_q    <= sim_d1_cf_tgt_q;
		sim_d1b_fp_hi_q     <= sim_d1_fp_hi_q;
	end
	if (d2_slot_ready) begin
		sim_d2_fold_insn_q  <= sim_d1b_fold_insn_q;
		sim_d2_cf_tgt_q     <= sim_d1b_cf_tgt_q;
		sim_d2_fp_hi_q      <= sim_d1b_fp_hi_q;
	end
	if (~wb_hold_q) begin
		sim_wb_fold_insn_q  <= sim_d2_fold_insn_q;
		sim_wb_cf_tgt_q     <= sim_d2_cf_tgt_q;
		sim_wb_chk_q        <= d2_q;
	end

	if (reset | mchk_seen_q | flush_cq_q) begin
		sim_cq_inflight <= 3'd0;
	end else begin
		case ({ex_fpu_cq_fire, cq_pop_fire})
			2'b10:   sim_cq_inflight <= sim_cq_inflight + 3'd1;
			2'b01:   sim_cq_inflight <= sim_cq_inflight - 3'd1;
			default: ;
		endcase
	end

	if (reset | flush_pipe_q) begin
		sim_dc_inflight <= 2'd0;
	end else begin
		case ({dc_ex_valid & dc_ex_ready, dc_d2_resp_valid & dc_wb_ready})
			2'b10:   sim_dc_inflight <= sim_dc_inflight + 2'd1;
			2'b01:   sim_dc_inflight <= sim_dc_inflight - 2'd1;
			default: ;
		endcase
		// Track 4 diet invariants: mutual exclusion & bit-exact reconstruction
		if (rf_ex_valid & rf_ex_pkt.dec.fra_rd & (rf_ex_pkt.dec.ra_rd | rf_ex_pkt.dec.rb_rd | rf_ex_pkt.dec.b_imm | rf_ex_pkt.dec.rc_rd))
			$fatal(1, "ppc604_core: fra_rd overlapped GPR operand pc=%08x insn=%08x", rf_ex_pkt.pc, rf_ex_pkt.insn);
		if (rf_ex_valid & rf_is_fpu_w & (rf_ex_pkt.dec.unit == UNIT_ALU | rf_ex_pkt.dec.mem_rd | rf_ex_pkt.dec.mem_wr | rf_ex_pkt.dec.mem_ext))
			$fatal(1, "ppc604_core: fpu overlapped alu/mem pc=%08x insn=%08x", rf_ex_pkt.pc, rf_ex_pkt.insn);
		if (d1_early_redir & ~d1b_slot_ready)
			$fatal(1, "ppc604_core: d1_early_redir asserted while d1b_slot_ready=0");
		if (d1_early_redir & wb_redir_fast)
			$fatal(1, "ppc604_core: simultaneous d1_early_redir and wb_redir_fast");
		if (any_pre_cq_q != (d1_pre_cq_q | d1b_pre_cq_q | d2_pre_cq_q | wb_pre_cq_q))
			$fatal(1, "ppc604_core: any_pre_cq_q mismatch got=%0b exp=%0b",
			       any_pre_cq_q, (d1_pre_cq_q | d1b_pre_cq_q | d2_pre_cq_q | wb_pre_cq_q));
		if ((d1_dir_fpu_q  != (d1_v  & d1_q.is_fpu  & d1_q.rd_we))  |
		    (d1b_dir_fpu_q != (d1b_v & d1b_q.is_fpu & d1b_q.rd_we)) |
		    (d2_dir_fpu_q  != (d2_v  & d2_q.is_fpu  & d2_q.rd_we)))
			$fatal(1, "ppc604_core: dir_fpu_q mismatch");
		if (early_flush_ex_q & (wb_lfs_pend_q | (lfs_st != 2'd0)))
			$fatal(1, "ppc604_core: early_flush_ex_q overlapped WB lfs denormal");
		if ((ex_fast_gpr_v_q | ex_fast_cr_v_q | ex_fast_ca_v_q | ex_fast_ov_v_q | ex_fast_lr_v_q | ex_fast_ctr_v_q) & ~ex_v)
			$fatal(1, "ppc604_core: ex_fast_*_v_q asserted while ex_v=0");
		if (ex_fast_gpr_v_q & ((ex_fast_gpr_idx_q != (ex_q.upd_we ? ex_q.upd_ra : ex_q.rd)) |
		                       (ex_fast_val_q     != ((ex_q.is_alu & ~ex_q.is_mem) ? alu_result :
		                                              ex_q.is_mem                  ? ex_ea_w    : ex_non_alu_gpr_w))))
			$fatal(1, "ppc604_core: ex_fast_gpr mismatch pc=%08x insn=%08x got idx=%0d val=%08x exp idx=%0d val=%08x",
			       ex_q.pc, ex_q.insn, ex_fast_gpr_idx_q, ex_fast_val_q,
			       (ex_q.upd_we ? ex_q.upd_ra : ex_q.rd),
			       ((ex_q.is_alu & ~ex_q.is_mem) ? alu_result : (ex_q.is_mem ? ex_ea_w : ex_non_alu_gpr_w)));
		if (ex_fast_cr_v_q & (~ex_q.cr_we | ~ex_q.is_alu | (ex_fast_cr_val_q != alu_cr_out)))
			$fatal(1, "ppc604_core: ex_fast_cr mismatch pc=%08x insn=%08x got=%h exp=%h",
			       ex_q.pc, ex_q.insn, ex_fast_cr_val_q, alu_cr_out);
		if (ex_fast_ca_v_q & (~ex_q.ca_we | ~ex_q.is_alu | (ex_fast_ca_val_q != alu_ca_out)))
			$fatal(1, "ppc604_core: ex_fast_ca mismatch pc=%08x insn=%08x got=%b exp=%b",
			       ex_q.pc, ex_q.insn, ex_fast_ca_val_q, alu_ca_out);
		if (ex_fast_ov_v_q & (~ex_q.ov_we | ~ex_q.is_alu | (ex_fast_ov_val_q != alu_ov_out)))
			$fatal(1, "ppc604_core: ex_fast_ov mismatch pc=%08x insn=%08x got=%b exp=%b",
			       ex_q.pc, ex_q.insn, ex_fast_ov_val_q, alu_ov_out);
		if (ex_fast_lr_v_q & (~ex_q.lr_we | (ex_fast_val_q != (ex_br_lk_w ? {ex_q.pc[31:2] + 30'd1, 2'b00} : ex_op_a_w))))
			$fatal(1, "ppc604_core: ex_fast_lr mismatch pc=%08x insn=%08x got=%08x exp=%08x",
			       ex_q.pc, ex_q.insn, ex_fast_val_q, (ex_br_lk_w ? {ex_q.pc[31:2] + 30'd1, 2'b00} : ex_op_a_w));
		if (ex_fast_ctr_v_q & (~ex_q.ctr_we | (ex_fast_val_q != (alu_br_ctr_dec ? alu_ctr_next : ex_op_a_w))))
			$fatal(1, "ppc604_core: ex_fast_ctr mismatch pc=%08x insn=%08x got=%08x exp=%08x",
			       ex_q.pc, ex_q.insn, ex_fast_val_q, (alu_br_ctr_dec ? alu_ctr_next : ex_op_a_w));
		if (is_v &
		    ((ex_hit_a  != (ex_fast_gpr_v_q & is_dec.ra_rd & (ex_fast_gpr_idx_q == is_dec.ra))) |
		     (d1_hit_a  != (d1_fwd_v        & is_dec.ra_rd & (d1_fwd_idx        == is_dec.ra))) |
		     (d1b_hit_a != (d1b_fwd_v       & is_dec.ra_rd & (d1b_fwd_idx       == is_dec.ra))) |
		     (d2_hit_a  != (d2_fwd_v        & is_dec.ra_rd & (d2_fwd_idx        == is_dec.ra))) |
		     (wb0_hit_a != (wb_fwd0_v       & is_dec.ra_rd & (wb_q.rd           == is_dec.ra))) |
		     (wb1_hit_a != (wb_fwd1_v       & is_dec.ra_rd & (wb_q.upd_ra       == is_dec.ra))) |
		     (ex_hit_b  != (ex_fast_gpr_v_q & is_use_b_q   & (ex_fast_gpr_idx_q == is_dec.rb))) |
		     (d1_hit_b  != (d1_fwd_v        & is_use_b_q   & (d1_fwd_idx        == is_dec.rb))) |
		     (d1b_hit_b != (d1b_fwd_v       & is_use_b_q   & (d1b_fwd_idx       == is_dec.rb))) |
		     (d2_hit_b  != (d2_fwd_v        & is_use_b_q   & (d2_fwd_idx        == is_dec.rb))) |
		     (wb0_hit_b    != (wb_fwd0_v       & is_use_b_q   & (wb_q.rd           == is_dec.rb))) |
		     (wb1_hit_b    != (wb_fwd1_v       & is_use_b_q   & (wb_q.upd_ra       == is_dec.rb))) |
		     (ex_hit_c     != (ex_fast_gpr_v_q & is_dec.rc_rd & (ex_fast_gpr_idx_q == is_dec.rc))) |
		     (d1_hit_c     != (d1_fwd_v        & is_dec.rc_rd & (d1_fwd_idx        == is_dec.rc))) |
		     (d1b_hit_c    != (d1b_fwd_v       & is_dec.rc_rd & (d1b_fwd_idx       == is_dec.rc))) |
		     (d1b_ld_hit_c != (d1b_ld_fwd_v    & is_dec.rc_rd & (d1b_q.rd          == is_dec.rc))) |
		     (d2_hit_c     != (d2_fwd_v        & is_dec.rc_rd & (d2_fwd_idx        == is_dec.rc))) |
		     (d2_ld_hit_c  != (d2_ld_fwd_v     & is_dec.rc_rd & (d2_q.rd           == is_dec.rc))) |
		     (wb0_hit_c    != (wb_fwd0_v       & is_dec.rc_rd & (wb_q.rd           == is_dec.rc))) |
		     (wb1_hit_c    != (wb_fwd1_v       & is_dec.rc_rd & (wb_q.upd_ra       == is_dec.rc))) |
		     (is_d1_ld_eq_c_q != d1_eq_rc) | (is_d2_ld_eq_c_q != d2_eq_rc)))
			$fatal(1, "ppc604_core: pre-registered IS bypass hit mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (is_v & (wb_fpr_live_v | wb_fp_wait_v) &
		    ((is_wb_eq_fa_q != wb_eq_fra) | (is_wb_eq_fb_q != wb_eq_frb) | (is_wb_eq_fc_q != wb_eq_frc)))
			$fatal(1, "ppc604_core: pre-registered IS WB FPR hit mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (is_v &
		    (raw_fpr_cq != ((cq_s_busy[0] & fpr_match_any(is_dec, fpu_cq_frd0)) |
		                    (cq_s_busy[1] & fpr_match_any(is_dec, fpu_cq_frd1)) |
		                    (cq_s_busy[2] & fpr_match_any(is_dec, fpu_cq_frd2)) |
		                    (any_pre_cq & fpu_cq_pop_valid & fpu_cq_pop_frd_we & (cq_eq_fra | cq_eq_frb | cq_eq_frc | cq_eq_frd)))))
			$fatal(1, "ppc604_core: pre-registered raw_fpr_cq mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (is_v & ((is_d2_fld_eq_a_q != d2_eq_fra) | (is_d2_fld_eq_b_q != d2_eq_frb) | (is_d2_fld_eq_c_q != d2_eq_frc)))
			$fatal(1, "ppc604_core: pre-registered is_d2_fld_eq mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (is_v & cq_pop_fpr_v & ((is_cq_pop_eq_a_q != cq_eq_fra) | (is_cq_pop_eq_b_q != cq_eq_frb) | (is_cq_pop_eq_c_q != cq_eq_frc)))
			$fatal(1, "ppc604_core: pre-registered is_cq_pop_eq_a/b/c mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (wb_v) begin : sim_wb_split_chk_blk
			automatic pipe_op_t a_wb, b_wb;
			a_wb        = wb_q;
			b_wb        = sim_wb_chk_q;
			a_wb.rd_val = 32'd0;
			b_wb.rd_val = 32'd0;
			if (a_wb != b_wb)
				$fatal(1, "ppc604_core: split wb_hold_g wb_q field mismatch");
		end
		begin : sim_csel_byp_chk_blk
			automatic logic [31:0] sim_add_a;
			automatic logic [32:0] sim_add_sum;
			automatic logic [31:0] sim_add_or_ea;
			automatic logic [31:0] sim_op_a, sim_op_b, sim_op_c;
			automatic logic [31:0] sim_fop_a_lo, sim_fop_a_hi, sim_fop_b_lo;
			automatic logic        sim_ov;
			sim_add_a     = is_add_inv_a ? ~is_op_a : is_op_a;
			sim_add_sum   = {1'b0, sim_add_a} + {1'b0, is_op_b} + {32'd0, is_add_ci};
			sim_add_or_ea = {sim_add_sum[31:5], is_fast_dcbz_q ? 5'd0 : sim_add_sum[4:0]};
			sim_ov        = (sim_add_a[31] == is_op_b[31]) & (sim_add_sum[31] != sim_add_a[31]);
			sim_op_a      = (ex_hit_a | d1_hit_a) ? (ex_hit_a ? ex_fast_val_q : d1_rd_val_lo) :
			                d1b_any_hit_a         ? ((d1b_hit_a & d1b_q.upd_we) ? d1b_q.aux32 : d1b_q.rd_val[31:0]) :
			                (d2_hit_a | d2_ld_hit_a) ? ((d2_hit_a & d2_q.upd_we) ? d2_q.aux32 : d2_q.rd_val[31:0]) :
			                (wb0_hit_a | wb1_hit_a)  ? (wb0_hit_a ? wb_q.rd_val[31:0] : wb_q.aux32) : is_fop_a_q[31:0];
			sim_op_b      = (ex_hit_b | d1_hit_b) ? (ex_hit_b ? ex_fast_val_q : d1_rd_val_lo) :
			                d1b_any_hit_b         ? ((d1b_hit_b & d1b_q.upd_we) ? d1b_q.aux32 : d1b_q.rd_val[31:0]) :
			                (d2_hit_b | d2_ld_hit_b) ? ((d2_hit_b & d2_q.upd_we) ? d2_q.aux32 : d2_q.rd_val[31:0]) :
			                (wb0_hit_b | wb1_hit_b)  ? (wb0_hit_b ? wb_q.rd_val[31:0] : wb_q.aux32) : is_fop_a_q[63:32];
			sim_op_c      = (ex_hit_c | d1_hit_c) ? (ex_hit_c ? ex_fast_val_q : d1_rd_val_lo) :
			                d1b_any_hit_c         ? ((d1b_hit_c & d1b_q.upd_we) ? d1b_q.aux32 : d1b_q.rd_val[31:0]) :
			                (d2_hit_c | d2_ld_hit_c) ? ((d2_hit_c & d2_q.upd_we) ? d2_q.aux32 : d2_q.rd_val[31:0]) :
			                (wb0_hit_c | wb1_hit_c)  ? (wb0_hit_c ? wb_q.rd_val[31:0] : wb_q.aux32) : is_fop_b_q[31:0];
			sim_fop_a_lo  = (ex_d2_cap_q[0] | ex_d2_cap_q[3] | is_d2_ld_a | is_d2_fld_a) ? dc_d2_rdata[31:0] :
			                is_d1a_ld_a ? dc_d1a_fast_rdata : is_base_fop_a[31:0];
			sim_fop_a_hi  = (ex_d2_cap_q[1] | is_d2_ld_b)  ? dc_d2_rdata[31:0]  :
			                (ex_d2_cap_q[3] | is_d2_fld_a) ? dc_d2_rdata[63:32] :
			                is_d1a_ld_b ? dc_d1a_fast_rdata : is_base_fop_a[63:32];
			sim_fop_b_lo  = (ex_d2_cap_q[2] | ex_d2_cap_q[4] | is_d2_ld_c | is_d2_fld_b) ? dc_d2_rdata[31:0] :
			                is_d1a_ld_c ? dc_d1a_fast_rdata : is_base_fop_b[31:0];
			if ((is_op_a != sim_op_a) | (is_op_b != sim_op_b) | (is_op_c != sim_op_c))
				$fatal(1, "ppc604_core: ppc604_is_gpr_byp mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
			if (is_v & is_is_mem & (is_ea_ff_in_w != sim_add_or_ea))
				$fatal(1, "ppc604_core: is_ea_ff_in_w mismatch pc=%08x got=%08x exp=%08x", is_pkt.pc, is_ea_ff_in_w, sim_add_or_ea);
			if (is_fast_val_w != (is_fast_rot_q ? ((is_sh5[0] ? {is_rl_s2[30:0], is_rl_s2[31]} : is_rl_s2) & is_fop_c_q[63:32]) : (is_fast_add_or_ea_q ? sim_add_or_ea : is_fc_spr_w)))
				$fatal(1, "ppc604_core: is_fast_val_w mismatch pc=%08x got=%08x", is_pkt.pc, is_fast_val_w);
			if ((is_add_sum != sim_add_sum) | (is_add_ov != sim_ov))
				$fatal(1, "ppc604_core: u_fast_alu sum33/ov mismatch pc=%08x", is_pkt.pc);
			if ((ex_fop_a_lo_nxt_w != sim_fop_a_lo) | (ex_fop_a_hi_nxt_w != sim_fop_a_hi) | (ex_fop_b_lo_nxt_w != sim_fop_b_lo))
				$fatal(1, "ppc604_core: ppc604_ex_fop_cap_mux mismatch pc=%08x", is_pkt.pc);
			if (is_v & (is_fast_add_or_ea_q != (is_fast_add_q | is_fast_ea_q)))
				$fatal(1, "ppc604_core: is_fast_add_or_ea_q mismatch pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
			if (((ex_v & ex_d2_cap_q[5]) | (is_v & is_d2_fld_c)) & (dc_d2_rdata_fp_lo != dc_d2_rdata[31:0]))
				$fatal(1, "ppc604_core: dc_d2_rdata_fp_lo mismatch got=%08x exp=%08x", dc_d2_rdata_fp_lo, dc_d2_rdata[31:0]);
			if (is_z_vec != (is_fast_cmp_d ? (is_op_a ^ is_op_b) : is_log_res))
				$fatal(1, "ppc604_core: is_z_vec truth-table mismatch pc=%08x", is_pkt.pc);
		end
		begin : sim_rl_chk_blk
			automatic logic [63:0] sim_rl64;
			automatic logic [31:0] sim_rl_s3;
			sim_rl64  = {is_op_a, is_op_a} << is_sh5;
			sim_rl_s3 = (is_sh5[0] ? {is_rl_s2[30:0], is_rl_s2[31]} : is_rl_s2) & is_fop_c_q[63:32];
			if (is_v & (sim_rl_s3 != (sim_rl64[63:32] & is_fop_c_q[63:32])))
				$fatal(1, "ppc604_core: is_rl_s3 mismatch pc=%08x insn=%08x got=%08x exp=%08x",
				       is_pkt.pc, is_pkt.insn, sim_rl_s3, (sim_rl64[63:32] & is_fop_c_q[63:32]));
		end
		if (wb_spr_bat_we & wb_spr_sr_we)
			$fatal(1, "ppc604_core: simultaneous bat_we and sr_we");
		if ((wb_spr_v_q & ~flush_spr_q) & d2_v & wb_q.is_sys &
		    (((wb_sys_op_q == 5'(SYS_MTSPR)) & wb_spr_idx_q[4]) | (wb_sys_op_q == 5'(SYS_MTSR))))
			$fatal(1, "ppc604_core: non-empty D2 behind serializing mtsprg/mtbat/mtsr (M10K RDW safety)");
		if (is_v & is_dec.rc_rd & (is_dec.frb_rd | is_is_fpu | is_is_fsys | is_dec.mem_fp))
			$fatal(1, "ppc604_core: rc_rd overlapped frb_rd/fpu/fsys/mem_fp pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (is_v & (is_dec.upd | is_dec.rd_wr) & (is_dec.cop == CK_ZERO))
			$fatal(1, "ppc604_core: dcbz with upd/rd_wr pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (rf_ex_valid & rf_ex_pkt.isi_fault & ((rf_ex_pkt.srr1_info & ~32'h5800_0000) != 32'd0))
			$fatal(1, "ppc604_core: unexpected ISI srr1_info bits %08x", rf_ex_pkt.srr1_info);
		if (ex_v & (ex_q.orig_br == 2'(BR_IMM)) & (ex_br_imm_w != sim_ex_dec_imm_q))
			$fatal(1, "ppc604_core: ex_br_imm_w %08x != dec.imm %08x insn=%08x", ex_br_imm_w, sim_ex_dec_imm_q, ex_q.insn);
		if (ex_v & (ex_q.orig_br != 2'(BR_NONE)) & (ex_q.rd_we | ex_q.upd_we | ex_q.is_mem | ex_q.is_fpu | ex_q.is_mul | ex_q.is_div | ex_q.is_alu))
			$fatal(1, "ppc604_core: branch overlapped rd_we/mem/alu/fpu pc=%08x insn=%08x", ex_q.pc, ex_q.insn);
		if (ex_v & ((ex_q.is_mem & (ex_q.fpscr_we | ex_is_tlbie | ex_q.ctr_we | ex_q.lr_we)) |
		            (ex_q.fpscr_we & (ex_is_tlbie | ex_q.ctr_we | ex_q.lr_we)) |
		            (ex_is_tlbie & (ex_q.ctr_we | ex_q.lr_we))))
			$fatal(1, "ppc604_core: aux32 collision pc=%08x insn=%08x", ex_q.pc, ex_q.insn);
		if (wb_v & (wb_fold_insn_w != sim_wb_fold_insn_q))
			$fatal(1, "ppc604_core: wb_fold_insn_w %08x != expected %08x pc=%08x", wb_fold_insn_w, sim_wb_fold_insn_q, wb_q.pc);
		if (wb_v & wb_q.cf & (wb_q.br_kind == 2'(BR_IMM)) & (wb_cf_tgt_w != sim_wb_cf_tgt_q))
			$fatal(1, "ppc604_core: wb_cf_tgt_w %08x != expected %08x pc=%08x", {wb_cf_tgt_w, 2'b00}, {sim_wb_cf_tgt_q, 2'b00}, wb_q.pc);
		if (d1_v & d1_use_alu_cr_q & (d1_alu_cr_calc != sim_d1_alu_cr_q))
			$fatal(1, "ppc604_core: d1_alu_cr_calc (%h) != alu_cr_out (%h) pc=%08x insn=%08x",
			       d1_alu_cr_calc, sim_d1_alu_cr_q, d1_q.pc, d1_q.insn);
		if (d1_v & d1_use_mul_cr_q & (d1_mul_cr0 != sim_d1_mul_cr_q))
			$fatal(1, "ppc604_core: d1_mul_cr0 (%h) != mul_cr0 (%h) pc=%08x insn=%08x",
			       d1_mul_cr0, sim_d1_mul_cr_q, d1_q.pc, d1_q.insn);
		if ((wb_commit_fast | cq_spr_inj) != wb_spr_commit_ok)
			$fatal(1, "ppc604_core: wb_commit_fast|cq_spr_inj (%b|%b) != wb_spr_commit_ok (%b) pc=%08x insn=%08x",
			       wb_commit_fast, cq_spr_inj, wb_spr_commit_ok, wb_q.pc, wb_q.insn);
		if (wb_exc_fast != wb_spr_exc_taken)
			$fatal(1, "ppc604_core: wb_exc_fast (%b) != wb_spr_exc_taken (%b) pc=%08x insn=%08x",
			       wb_exc_fast, wb_spr_exc_taken, wb_q.pc, wb_q.insn);
		if (wb_redir_fast != wb_redir_now)
			$fatal(1, "ppc604_core: wb_redir_fast (%b) != wb_redir_now (%b) pc=%08x insn=%08x",
			       wb_redir_fast, wb_redir_now, wb_q.pc, wb_q.insn);
		if ((wb_redir_fast | (wb_commit_fast & wb_q.last)) & (wb_redir_pc_fast != wb_spr_redir_pc))
			$fatal(1, "ppc604_core: wb_redir_pc_fast (%08x) != wb_spr_redir_pc (%08x) pc=%08x insn=%08x",
			       wb_redir_pc_fast, wb_spr_redir_pc, wb_q.pc, wb_q.insn);
		if (sb_commit_fast != wb_spr_sb_commit)
			$fatal(1, "ppc604_core: sb_commit_fast (%b) != wb_spr_sb_commit (%b) pc=%08x insn=%08x",
			       sb_commit_fast, wb_spr_sb_commit, wb_q.pc, wb_q.insn);
		if ((wb_v_live_fast & (wb_any_abort_w | wb_spr_checkstop | mchk_seen_q)) != wb_spr_abort)
			$fatal(1, "ppc604_core: wb_abort_fast != wb_spr_abort pc=%08x insn=%08x", wb_q.pc, wb_q.insn);
		if (wb_valid_dc_q != wb_v)
			$fatal(1, "ppc604_core: wb_valid_dc_q mismatch");
		if ((d1_fwd_v & ~d1_v) | (d1b_fwd_v & ~d1b_v) | (d2_fwd_v & ~d2_v))
			$fatal(1, "ppc604_core: fwd_v set without stage valid");
		if (is_v & ~is_mux_en_g[0] & wr_q.gpr_we1 &
		    ((is_dec.ra_rd & ~(wb_fwd0_v & (wb_q.rd == is_dec.ra)) & ~(wb_fwd1_v & (wb_q.upd_ra == is_dec.ra)) &
		      ~(wr_q.gpr_we0 & (wr_q.gpr_rd0 == is_dec.ra)) & (wr_q.gpr_rd1 == is_dec.ra) & (is_fop_a_q[31:0] != wr_q.gpr_wdata1)) |
		     (is_use_b_q & ~(wb_fwd0_v & (wb_q.rd == is_dec.rb)) & ~(wb_fwd1_v & (wb_q.upd_ra == is_dec.rb)) &
		      ~(wr_q.gpr_we0 & (wr_q.gpr_rd0 == is_dec.rb)) & (wr_q.gpr_rd1 == is_dec.rb) & (is_fop_a_q[63:32] != wr_q.gpr_wdata1)) |
		     (is_dec.rc_rd & ~(wb_fwd0_v & (wb_q.rd == is_dec.rc)) & ~(wb_fwd1_v & (wb_q.upd_ra == is_dec.rc)) &
		      ~(wr_q.gpr_we0 & (wr_q.gpr_rd0 == is_dec.rc)) & (wr_q.gpr_rd1 == is_dec.rc) & (is_fop_b_q[31:0] != wr_q.gpr_wdata1))))
			$fatal(1, "ppc604_core: held IS missed wr_q.gpr_we1 snoop pc=%08x insn=%08x", is_pkt.pc, is_pkt.insn);
		if (div_ack != (ex_non_mem_leave & ex_q.is_div))
			$fatal(1, "ppc604_core: div_ack mismatch");
		if (fpu_resp_ready != (ex_non_mem_leave & ex_q.is_fpu & ~ex_fpu_cq_fire_raw))
			$fatal(1, "ppc604_core: fpu_resp_ready mismatch");
		if (ex_fpu_cq_fire & ex_fpu_dir_fire)
			$fatal(1, "ppc604_core: simultaneous ex_fpu_cq_fire and ex_fpu_dir_fire");
		if (fpu_direct_active_q & fpu_cq_has_ops)
			$fatal(1, "ppc604_core: direct FPU op overlapped committed CQ ops");
		if (fpu_wrap_flush & fpu_cq_has_ops & ~mchk_seen_q & ~flush_cq_q)
			$fatal(1, "ppc604_core: fpu_wrap_flush asserted while committed CQ ops in flight");
		if (flush_cq_q & ~flush_pipe_q)
			$fatal(1, "ppc604_core: flush_cq_q asserted without flush_pipe_q");
		if (wb_cq_hold_q & any_pre_cq)
			$fatal(1, "ppc604_core: wb_cq_hold_q overlapped any_pre_cq (deadlock risk)");
		if (wb_fpr_live_v & cq_fp_pop_v)
			$fatal(1, "ppc604_core: simultaneous wb_fpr_live_v and cq_fp_pop_v");
		if ((sim_cq_inflight != 3'd0) != fpu_cq_has_ops)
			$fatal(1, "ppc604_core: FPU CQ lockstep mismatch sim_cq=%0d has_ops=%0b", sim_cq_inflight, fpu_cq_has_ops);
		if (is_v & ~flush_pipe_q) begin
			if (ex_v & (raw_fpr_ex != (ex_q.rd_we & ex_q.rd_is_fp & fpr_match_any(is_dec, ex_q.rd[4:0]))))
				$fatal(1, "ppc604_core: raw_fpr_ex mismatch pc=%08x", is_pkt.pc);
			if (d1_v & (raw_fpr_d1 != (d1_q.rd_we & d1_q.rd_is_fp & fpr_match_any(is_dec, d1_q.rd[4:0]))))
				$fatal(1, "ppc604_core: raw_fpr_d1 mismatch pc=%08x", is_pkt.pc);
			if (d1b_v & (raw_fpr_d1b != (d1b_q.rd_we & d1b_q.rd_is_fp & fpr_match_any(is_dec, d1b_q.rd[4:0]))))
				$fatal(1, "ppc604_core: raw_fpr_d1b mismatch pc=%08x", is_pkt.pc);
		end
		if (ex_v & ex_cr_from_d1_q & ~ex_cr_lat_v_q & ~(d1_v & d1_q.cr_we & (d1_q.cr_fld == ex_br_bi_w[4:2])))
			$fatal(1, "ppc604_core: ex_cr_from_d1_q without matching D1A CR writer pc=%08x", ex_q.pc);
		if (dc_d1a_hit_ok & ~d1_gld_v)
			$fatal(1, "ppc604_core: dc_d1a_hit_ok asserted without matching core D1A integer load");
		if (d2_advance & d2_gld_v & d2_ld_fwd_v & ~dc_d2_exc_valid & (d2_q.rd_val[31:0] != dc_d2_rdata[31:0]))
			$fatal(1, "ppc604_core: D1A->D2 promoted integer load mismatch pc=%08x fast=%08x d2=%08x", d2_q.pc, d2_q.rd_val[31:0], dc_d2_rdata[31:0]);
		if (is_v & (is_br_fld_q != is_cr_bi_fast[4:2]))
			$fatal(1, "ppc604_core: is_br_fld_q mismatch pc=%08x", is_pkt.pc);
		if (d1_gld_v_q   != (d1_v  & d1_q.is_mem_rd  & d1_q.rd_we  & ~d1_q.rd_is_fp))
			$fatal(1, "ppc604_core: d1_gld_v_q mismatch");
		if (d1_fld_v_q   != (d1_v  & d1_q.is_mem_rd  & d1_q.rd_we  &  d1_q.rd_is_fp & ~d1_q.is_fsgl))
			$fatal(1, "ppc604_core: d1_fld_v_q mismatch");
		if (d1b_gld_v_q  != (d1b_v & d1b_q.is_mem_rd & d1b_q.rd_we & ~d1b_q.rd_is_fp))
			$fatal(1, "ppc604_core: d1b_gld_v_q mismatch");
		if (d1b_fld_v_q  != (d1b_v & d1b_q.is_mem_rd & d1b_q.rd_we &  d1b_q.rd_is_fp & ~d1b_q.is_fsgl))
			$fatal(1, "ppc604_core: d1b_fld_v_q mismatch");
		if (d2_gld_v_q   != (d2_v  & d2_q.is_mem_rd  & d2_q.rd_we  & ~d2_q.rd_is_fp))
			$fatal(1, "ppc604_core: d2_gld_v_q mismatch");
		if (d2_fld_v_q   != (d2_v  & d2_q.is_mem_rd  & d2_q.rd_we  &  d2_q.rd_is_fp & ~d2_q.is_fsgl))
			$fatal(1, "ppc604_core: d2_fld_v_q mismatch");
		if (d1_ras_op_q  != (d1_v  & (d1_br_lk_w  | (d1_q.br_kind  == 2'(BR_LR)))))
			$fatal(1, "ppc604_core: d1_ras_op_q mismatch");
		if (d1b_ras_op_q != (d1b_v & (d1b_br_lk_w | (d1b_q.br_kind == 2'(BR_LR)))))
			$fatal(1, "ppc604_core: d1b_ras_op_q mismatch");
		if (d2_ras_op_q  != (d2_v  & (d2_br_lk_w  | (d2_q.br_kind  == 2'(BR_LR)))))
			$fatal(1, "ppc604_core: d2_ras_op_q mismatch");
		if (d1b_unsafe_q != (d1b_v & (d1b_q.may_exc | (d1b_q.pc_miss & ~d1b_q.did_early_redir))))
			$fatal(1, "ppc604_core: d1b_unsafe_q mismatch");
		if (d2_unsafe_q  != (d2_v  & (d2_q.may_exc  | (d2_q.pc_miss  & ~d2_q.did_early_redir))))
			$fatal(1, "ppc604_core: d2_unsafe_q mismatch");
		if (ex_en_b[0] != is_ex_ready)
			$fatal(1, "ppc604_core: ex_en_b factored LUT6 mismatch");
		if (is_en_b[0] != (~is_v | is_fire))
			$fatal(1, "ppc604_core: is_en_b factored LUT6 mismatch");
		if (fpu_cq_has_ops & ~fpu_cq_has_ops_q)
			$fatal(1, "ppc604_core: fpu_cq_has_ops_q missed live CQ op");
		if (flush_cq_q & (cq_pop_fire | cq_spr_inj))
			$fatal(1, "ppc604_core: CQ popped during flush_cq_q");
		if (wb_gpr_stall)
			$fatal(1, "ppc604_core: unexpected wb_gpr_stall with AUTO_SCOREBOARD=0");
		if (ex_v & ((ex_q.is_mem & (ex_q.is_alu | ex_q.is_mul | ex_q.is_div | ex_q.is_fpu | ex_q.is_sys_raw)) |
		            ((ex_q.is_alu | ex_q.is_mul | ex_q.is_div) & (ex_q.is_fpu | ex_q.is_sys_raw)) |
		            (ex_q.is_fpu & ex_q.is_sys_raw)))
			$fatal(1, "ppc604_core: uctl unit overlap pc=%08x insn=%08x", ex_q.pc, ex_q.insn);
		if (wr_q.fpr_we & wb_gpr_stall)
			$fatal(1, "ppc604_core: wr_q.fpr_we overlapped wb_gpr_stall");
		if (ex_v & ~ex_fpu_cq_fire & (ex_q.has_gpr_fwd != ((ex_out_pkt.rd_we & ~ex_out_pkt.rd_is_fp & ~ex_out_pkt.is_mem_rd & ~ex_out_pkt.is_sys_rd) | ex_out_pkt.upd_we)))
			$fatal(1, "ppc604_core: has_gpr_fwd mismatch pc=%08x insn=%08x", ex_q.pc, ex_q.insn);
		if (sim_dc_inflight != ({1'b0, d1_v & d1_q.is_mem} + {1'b0, d1b_v & d1b_q.is_mem} + {1'b0, d2_v & d2_q.is_mem}))
			$fatal(1, "ppc604_core: D-cache lockstep mismatch: dc_inflight=%0d d1a_mem=%0b d1b_mem=%0b d2_mem=%0b",
			       sim_dc_inflight, d1_v & d1_q.is_mem, d1b_v & d1b_q.is_mem, d2_v & d2_q.is_mem);
		if (wr_q.valid & wr_phase2_q)
			$fatal(1, "ppc604_core: wr_q.valid overlapped with wr_phase2_q");
		if ((wr_rf_valid_q != (wr_phase2_q | wr_q.valid | wr_q.fpr_we)) | (wr_rf_gpr_we1_q != (wr_phase2_q | wr_q.gpr_we1)) |
		    (wr_rf_fpr_we_q != wr_q.fpr_we) | (wr_q.fpr_we & (wr_rf_fpr_rd_q != wr_q.fpr_rd)))
			$fatal(1, "ppc604_core: wr_rf_* shadow diverged from wr_q");
		if (ex_v & (|ex_d2_cap_q[2:0]) & ~d2_gld_v)
			$fatal(1, "ppc604_core: ex_d2_cap_q[2:0] without live D2 integer load pc=%08x", ex_q.pc);
		if (ex_v & (|ex_d2_cap_q[5:3]) & ~d2_fld_v)
			$fatal(1, "ppc604_core: ex_d2_cap_q[5:3] without live D2 lfd load pc=%08x", ex_q.pc);
		if (ex_v & (|ex_d1b_cap_q) & ~(d1b_v & d1b_q.is_mem_rd & d1b_q.rd_we & ~d1b_q.rd_is_fp))
			$fatal(1, "ppc604_core: ex_d1b_cap_q without live D1B integer load pc=%08x", ex_q.pc);
		if (ex_v & (|ex_d1a_cap_q) & ~d1_gld_v)
			$fatal(1, "ppc604_core: ex_d1a_cap_q without live D1A integer load pc=%08x", ex_q.pc);
		if (rf_ex_valid & (rf_ex_pkt.illegal | rf_ex_pkt.isi_fault) & (rf_ex_pkt.dec != '0))
			$fatal(1, "ppc604_core: non-zero rf_ex_pkt.dec on illegal/ISI pc=%08x", rf_ex_pkt.pc);
		if (rf_ex_valid & ~rf_held_q & ~rf_ex_pkt.illegal & ~rf_ex_pkt.isi_fault) begin
			logic sim_z_non_rb;
			sim_z_non_rb = (rf_ex_pkt.dec.unit == UNIT_SYS) &
			               ((rf_ex_pkt.dec.sys == SYS_STWCX_CR) |
			                ((rf_ex_pkt.dec.sys == SYS_NOP) & (rf_ex_pkt.insn[31:26] == 6'd31) &
			                 ((rf_ex_pkt.insn[10:1] == 10'd533) | (rf_ex_pkt.insn[10:1] == 10'd661))));
			if (sim_strip_imm_crtt(fill_is_dec(strip_is_dec(rf_ex_pkt.dec), rf_ex_pkt.insn), sim_z_non_rb) !=
			    sim_strip_imm_crtt(rf_ex_pkt.dec, sim_z_non_rb))
				$fatal(1, "ppc604_core: fill_is_dec mismatch pc=%08x insn=%08x", rf_ex_pkt.pc, rf_ex_pkt.insn);
		end
		if (wb_v & wb_q.is_sys & (wb_sys_op_q == 5'(SYS_MFSPR)) & ((wb_spr_idx_q == 10'd8) | (wb_spr_idx_q == 10'd9)) &
		    ~wb_q.iabr_hit & ~wb_q.isi & ~wb_q.ill & (wb_q.rd_val[31:0] != (wb_spr_idx_q[0] ? wb_ctr : wb_lr)))
			$fatal(1, "ppc604_core: fast-IS mflr/mfctr mismatch rd_val=%08x arch=%08x pc=%08x", wb_q.rd_val[31:0], (wb_spr_idx_q[0] ? wb_ctr : wb_lr), wb_q.pc);
		if (~wb_hold_q & d2_v & ~d2_q.is_mem_rd & d2_q.rd_we & d2_q.rd_is_fp & ~d2_is_mffs_w & (dir_fp_hi_q != sim_d2_fp_hi_q))
			$fatal(1, "ppc604_core: dir_fp_hi_q (%08x) != sim_d2_fp_hi_q (%08x) pc=%08x", dir_fp_hi_q, sim_d2_fp_hi_q, d2_q.pc);
		if (is_v & ex_v & ex_gbusy_q & (raw_gpr_ex != ((is_dec.ra_rd & (ex_q.rd == is_dec.ra)) | (is_use_b_q & (ex_q.rd == is_dec.rb)) | (is_dec.rc_rd & (ex_q.rd == is_dec.rc)))))
			$fatal(1, "ppc604_core: raw_gpr_ex pre-registered match mismatch pc=%08x", is_pkt.pc);
		if ((wb_fhit_a & (pipe_fhit_a | cq_fhit_a)) | (pipe_fhit_a & cq_fhit_a) |
		    (wb_fhit_b & (pipe_fhit_b | cq_fhit_b)) | (pipe_fhit_b & cq_fhit_b) |
		    (wb_fhit_c & (pipe_fhit_c | cq_fhit_c)) | (pipe_fhit_c & cq_fhit_c))
			$fatal(1, "ppc604_core: overlapping live FPR bypass sources");
		if (fpu_cq_pipe_byp_valid & ~fpu_result_we)
			$fatal(1, "ppc604_core: fpu_cq_pipe_byp_valid asserted without fpu_result_we");
		if (is_v & (is_wait_d1b_ld !=
		            (d1b_gld_miss_v & ((is_dec.ra_rd & (d1b_q.rd == is_dec.ra)) | (is_use_b_q & (d1b_q.rd == is_dec.rb)) | (is_dec.rc_rd & (d1b_q.rd == is_dec.rc))))))
			$fatal(1, "ppc604_core: is_wait_d1b_ld mismatch pc=%08x", is_pkt.pc);
		if (ex_can_leave & ~d1_slot_ready)
			$fatal(1, "ppc604_core: ex_can_leave asserted while d1_slot_ready=0");
		if (ex_v & ex_q.is_mem & ~ex_cap_busy & ~ex_unit_done)
			$fatal(1, "ppc604_core: memory op in EX with ex_unit_done=0");
		if (ex_v & ex_q.pre_exc & (ex_q.is_mul | ex_q.is_div | ex_q.is_fpu | ex_q.is_fsys))
			$fatal(1, "ppc604_core: pre_exc set alongside multi-cycle unit flag");
		if ((wb_spr_commit_ok & wb_v_live_fast & wb_q.last & ~wb_spr_redir_valid) & (wb_spr_redir_pc != wb_q.next_pc))
			$fatal(1, "ppc604_core: wb_spr_redir_pc != wb_q.next_pc on non-SPR commit");
		if (wb_spr_redir_valid & ~wb_spr_exc_taken & ~(wb_spr_commit_ok & wb_v_live_fast & wb_q.last))
			$fatal(1, "ppc604_core: wb_spr_redir_valid without exc_taken or commit_ok&last");
		if (~wr_q.valid & (wr_q.gpr_we0 | wr_q.gpr_we1))
			$fatal(1, "ppc604_core: wr_q GPR write enable without wr_q.valid");
		if ((wb_spr_v_q != (wb_v & ~wb_hold_q)) | (wb_spr_v_core_q != wb_spr_v_q))
			$fatal(1, "ppc604_core: wb_spr_v_q mismatch");
		if (wb_stall_fast_q != wb_hold_q)
			$fatal(1, "ppc604_core: wb_stall_fast_q mismatch");
		if ((wb_lfs_pend_q | wb_lfs_rd_q | wb_lfs_fpu_q) &
		    (wb_lfs_is_den_q != ((wb_q.rd_val[30:23] == 8'd0) & (wb_q.rd_val[22:0] != 23'd0))))
			$fatal(1, "ppc604_core: wb_lfs_is_den_q mismatch");
		if ((snoop_req_dc_q != (snoop_req_in_q & ~snp_dc_done_q)) |
		    (snoop_req_dc_out_q != (ic_snp_wait | (snoop_req_in_q & ~snp_dc_done_q & ~ic_snp_wait))))
			$fatal(1, "ppc604_core: snoop_req_dc_out_q mismatch");
		if (d2_is_mem_v_q != (d2_v & d2_q.is_mem))
			$fatal(1, "ppc604_core: d2_is_mem_v_q mismatch");
		if (d2_non_mem_v_q != (d2_v & ~d2_q.is_mem))
			$fatal(1, "ppc604_core: d2_non_mem_v_q mismatch");
		if (wb_spr_v_q & (wb_sys_op_q != wb_q.sys_op))
			$fatal(1, "ppc604_core: wb_sys_op_q mismatch");
		if (d2_v & d2_q.upd_we & d2_q.rd_we & ~d2_q.rd_is_fp & ~d2_q.is_mem_rd)
			$fatal(1, "ppc604_core: non-load dual GPR update in D2");
		if (wb_fpr_fwd_v != (wb_v & wb_q.rd_we & wb_q.rd_is_fp & ~wb_is_mffs_w & ~wb_hold_q))
			$fatal(1, "ppc604_core: wb_fpr_fwd_v mismatch");
		if (((ex_v & ex_q.is_sys_cr_wr) | (d1_v & d1_q.is_sys_cr_wr) | (d1b_v & d1b_q.is_sys_cr_wr) | (d2_v & d2_q.is_sys_cr_wr) | (wb_v & wb_q.is_sys_cr_wr)) & ~older_sys_cr_q)
			$fatal(1, "ppc604_core: older_sys_cr_q missed active writer");
		if (((ex_v & ex_q.is_xer_sys_wr) | (d1_v & d1_q.is_xer_sys_wr) | (d1b_v & d1b_q.is_xer_sys_wr) | (d2_v & d2_q.is_xer_sys_wr) | (wb_v & wb_q.is_xer_sys_wr)) & ~older_xer_sys_q)
			$fatal(1, "ppc604_core: older_xer_sys_q missed active writer");
		if (((ex_v & ex_q.fpscr_we) | (d1_v & d1_q.fpscr_we) | (d1b_v & d1b_q.fpscr_we) | (d2_v & d2_q.fpscr_we) | (wb_v & wb_q.fpscr_we)) & ~older_fpscr_q)
			$fatal(1, "ppc604_core: older_fpscr_q missed active writer");
		if (((ex_v & (ex_q.is_serial | ex_q.is_sys_rd)) | (d1_v & (d1_q.is_serial | d1_q.is_sys_rd)) | (d1b_v & (d1b_q.is_serial | d1b_q.is_sys_rd)) | (d2_v & (d2_q.is_serial | d2_q.is_sys_rd)) | (wb_v & (wb_q.is_serial | wb_q.is_sys_rd)) | sideband_pulse_now | (|sideband_pause_q)) & ~older_serial_q)
			$fatal(1, "ppc604_core: older_serial_q missed active serial");
		if ((ex_v | d1_v | d1b_v | d2_v | wb_v | wr_sp_pend_q | wr_def_v_q | sb_commit_q) & ~older_nonempty_q)
			$fatal(1, "ppc604_core: older_nonempty_q missed active stage");
	end
end
/* synthesis translate_on */

wire _unused_core_ok = &{
	1'b0,
	dc_d2_rdata_denorm,
	wb_spr_gpr_we, wb_spr_gpr_widx, wb_spr_gpr_wdata, wb_spr_gpr2_we, wb_spr_gpr2_widx, wb_spr_gpr2_wdata,
	wb_spr_fpr_we, wb_spr_fpr_widx, wb_spr_fpr_wdata, wb_spr_sb_commit, wb_spr_commit_ok, wb_spr_abort, wb_spr_exc_taken, wb_spr_redir_valid, wb_redir_now,
	pmu_l2_hit, pmu_ic_access, pmu_l1d_hit,
	wb_hid0, wb_ear, is_dec.valid, is_dec.imm, is_dec.crm, is_dec.crbt, is_dec.crba, is_dec.crbb, is_dec.crtt, is_dec.bi,
	rf_ex_pkt.srr1_info, rf_ex_pkt.cr_select, rf_ex_pkt.op_a, rf_ex_pkt.op_b, rf_ex_pkt.op_c, rf_ex_pkt.rot_mask,
	alu_agu_ea_unused, alu_agu_ea_raw_unused, alu_seq_pc, alu_so_out, alu_cr_out, mul_cr0,
	div_so_out,
	mmu_if2_miss,
	ic_mem_we, ic_mem_wdata,
	fpu_set_out, fpu_fr_out, fpu_fi_out, fpu_fprf_we_out, fpu_fprf_out,
	fpu_cq_pop_valid, fpu_cq_pop_pc, fpu_cq_pop_insn, fpu_cq_pop_frd, fpu_cq_pop_frd_we,
	fpu_cq_pop_fpscr_wr, fpu_cq_pop_cr_wr, fpu_cq_pop_cr_fld, fpu_cq_pop_result,
	fpu_cq_pop_fpscr_out, fpu_cq_pop_cr_out, fpu_cq_pop_fex, fpu_cq_fpr_busy, fpu_cq_fpr_raw_busy,
	fpu_cq_count, fpu_cq_full, fpu_cq_empty, cq_fp_pop_v,
	lfs_cls_o, lfs_is_den_o, stfs_valid_o, stfs_word_o,
	wb_spr_exc_vector, wb_spr_spr_illegal,
	wb_pvr, wb_srr0, wb_srr1, wb_dar, wb_dsisr, wb_hid1, wb_pir,
	wb_tbl, wb_tbu, wb_dec, wb_dec_pending, wb_pmu_irq_pending,
	wb_mmcr0, wb_mmcr1, wb_pmc1, wb_pmc2, wb_pmc3, wb_pmc4, wb_sia, wb_sda,
	d1_advance, ex_is_lwarx_w, ex_is_stwcx_w, ex_is_icbi_w, ex_is_mtmsr_w, ex_is_sc_w,
	wb_q.is_mem, wb_q.is_mem_rd, wb_q.is_fsgl, wb_q.sys_op,
	wb_q.is_sc_raw, wb_q.spr_ill, wb_q.sys_refetch_raw,
	wb_fold_bd, d1b_is_mffs_w, d1b_fld_miss_v, d2_fld_v, ex_is_mffs_w, is_en_b[9],
	wb_fpr_live_v, pipe_fpr_v, cq_pop_fpr_v, d2_eq_fra, d2_eq_frb, d2_eq_frc, cq_eq_fra, cq_eq_frb, cq_eq_frc,
	wb0_hit_a, wb1_hit_a, wb0_hit_b, wb1_hit_b,
	d2_en_b[15], d2_en_b[13:12], d1b_en_b[15], d1b_en_b[13:12], d1_en_b[14], d1_en_b[12]
};

endmodule

`default_nettype wire

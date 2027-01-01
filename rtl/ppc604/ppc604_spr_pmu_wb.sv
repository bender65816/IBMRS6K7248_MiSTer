`default_nettype none

// PowerPC 604 / 604e WB Precise Commit, Exception Vector, SPR, and Active PMU Unit
// (MPC604UM Ch. 2, Ch. 4, Ch. 9; MPC604EUM Ch. 2, Ch. 9).
//
// Vectors:
//   0x0100 System Reset
//   0x0200 Machine Check (when MSR[ME]=1; checkstop when MSR[ME]=0)
//   0x0300 DSI / DABR
//   0x0400 ISI
//   0x0500 External Interrupt
//   0x0600 Alignment
//   0x0700 Program (FP enabled / illegal / privileged / trap)
//   0x0800 FP Unavailable
//   0x0900 Decrementer
//   0x0C00 System Call (sc)
//   0x0D00 Trace (MSR[SE] or MSR[BE])
//   0x0F00 Performance Monitor Overflow
//   0x1300 IABR Instruction Address Breakpoint

module ppc604_spr_pmu_wb
#(
	parameter bit CORE_FAST_LR_CTR_MFFS = 1'b0
)
(
	input  logic        clk,
	input  logic        reset,
	input  logic [31:0] reset_pc,

	// Reset-latched processor identity strap (0 = MPC604, 1 = MPC604e)
	input  logic        mode_604e,
	// Live PLL ratio code from IBMRS6K7248_pll_ctrl (MPC604e HID1[0:3])
	input  logic [3:0]  hid1_pll_cfg,

	// External / system inputs
	input  logic        ext_irq,
	input  logic        tb_tick,
	input  logic        sreset_req,
	input  logic        mchk_req,
	input  logic [3:0]  mchk_cause,      // {MCHK_PIN, TEA, DPE, APE} -> SRR1[12:15]

	// WB stage instruction packet (from registered D2/WB pipeline latch)
	input  logic        wb_valid,
	input  logic        wb_first,
	input  logic        wb_last,
	input  logic [31:0] wb_pc,
	input  logic [31:0] wb_next_pc,
	input  logic [31:0] wb_ea_sample,    // Effective data address for PMU SDA
	input  logic        wb_is_branch,
	input  logic [4:0]  wb_sys_op,       // DSPPC604_pkg::sys_op_t
	input  logic        wb_is_sys,
	input  logic [9:0]  wb_spr,
	input  logic [7:0]  wb_crm,
	input  logic [4:0]  wb_crbt,
	input  logic [4:0]  wb_crba,
	input  logic [4:0]  wb_crbb,
	input  logic [3:0]  wb_crtt,
	input  logic [3:0]  wb_sr_idx,
	input  logic [5:0]  wb_ram_raddr,    // D2 pre-fetch addr for sync M10K (0..15 SR, 16..31 BAT, 32..35 SPRG)
	input  logic [31:0] wb_op_a,         // mtspr / mtmsr / mtcrf / mtsr value
	input  logic [31:0] wb_op_b,         // tlbie EA
	input  logic        wb_stwcx_ok,

	// Execution unit writeback payloads
	input  logic        wb_cr_we,
	input  logic [2:0]  wb_cr_fld,
	input  logic [3:0]  wb_cr_val,
	input  logic        wb_ca_we,
	input  logic        wb_ca_val,
	input  logic        wb_ov_we,
	input  logic        wb_ov_val,
	input  logic        wb_lr_we,
	input  logic [31:0] wb_lr_val,
	input  logic        wb_ctr_we,
	input  logic [31:0] wb_ctr_val,
	input  logic        wb_fpscr_we,
	input  logic [31:0] wb_fpscr_val,
	input  logic        wb_rd_we,
	input  logic [6:0]  wb_rd_idx,       // [6]=0 GPR (0..32), [6]=1 FPR (0..31)
	input  logic [63:0] wb_rd_val,
	input  logic        wb_upd_we,
	input  logic [5:0]  wb_upd_ra,
	input  logic [31:0] wb_upd_val,
	input  logic        wb_store_req,

	// Precise exception flags carried to WB
	input  logic        wb_iabr_hit,
	input  logic        wb_isi,
	input  logic [31:0] wb_isi_info,
	input  logic        wb_priv,
	input  logic        wb_ill,
	input  logic        wb_fp_unavail,
	input  logic        wb_trap,
	input  logic        wb_align,
	input  logic [31:0] wb_align_dar,
	input  logic [31:0] wb_align_dsisr,
	input  logic        wb_dsi,
	input  logic [31:0] wb_dsi_dar,
	input  logic [31:0] wb_dsi_dsisr,
	input  logic        wb_fpen,         // Retiring FP op raised enabled FEX

	// PMU event pulses (clk_cpu domain)
	input  logic [1:0]  pmu_ev_retired,
	input  logic        pmu_ev_dispatched,
	input  logic        pmu_ev_l1i_miss,
	input  logic        pmu_ev_l1d_miss,
	input  logic        pmu_ev_l2_miss,
	input  logic        pmu_ev_br_mispred,
	input  logic        pmu_ev_br_taken,
	input  logic        pmu_ev_itlb_miss,
	input  logic        pmu_ev_dtlb_miss,
	input  logic        pmu_ev_stall,
	input  logic        pmu_ev_fpu_comp,
	input  logic        pmu_ev_lwarx,

	// Commit / redirect / exception outputs
	output logic        wb_commit_ok,
	output logic        wb_abort,
	output logic        exc_taken,
	output logic [12:0] exc_vector,
	output logic        redir_valid,
	output logic [31:0] redir_pc,
	output logic        checkstop,

	// Gated register-file & store-buffer commit outputs
	output logic        gpr_we,
	output logic [5:0]  gpr_widx,
	output logic [31:0] gpr_wdata,
	output logic        gpr2_we,
	output logic [5:0]  gpr2_widx,
	output logic [31:0] gpr2_wdata,
	output logic        fpr_we,
	output logic [4:0]  fpr_widx,
	output logic [63:0] fpr_wdata,
	output logic        sb_commit_pulse,

	// System register readback (mfspr / mfmsr / mfcr / mfsr / mffs)
	output logic [31:0] sys_rdata,
	output logic        spr_illegal,

	// MMU / cache sideband update pulses
	output logic        bat_we,
	output logic [3:0]  bat_widx,
	output logic [31:0] bat_wdata,
	output logic        sr_we,
	output logic [3:0]  sr_widx,
	output logic [31:0] sr_wdata,
	output logic        tlbie_pulse,
	output logic [31:0] tlbie_ea,
	output logic        ic_flash_inval,
	output logic        dc_flash_inval,

	// Architectural & supervisor register outputs
	output logic        mode_604e_o,
	output logic [31:0] pvr_o,
	output logic [31:0] msr_o,
	output logic [31:0] cr_o,
	output logic [31:0] xer_o,
	output logic [31:0] lr_o,
	output logic [31:0] ctr_o,
	output logic [31:0] fpscr_o,
	output logic [31:0] srr0_o,
	output logic [31:0] srr1_o,
	output logic [31:0] dar_o,
	output logic [31:0] dsisr_o,
	output logic [31:0] sdr1_o,
	output logic [31:0] hid0_o,
	output logic [31:0] hid1_o,
	output logic [31:0] iabr_o,
	output logic [31:0] dabr_o,
	output logic [31:0] ear_o,
	output logic [31:0] pir_o,
	output logic [31:0] tbl_o,
	output logic [31:0] tbu_o,
	output logic [31:0] dec_o,
	output logic        dec_pending_o,
	output logic [31:0] mmcr0_o,
	output logic [31:0] mmcr1_o,
	output logic [31:0] pmc1_o,
	output logic [31:0] pmc2_o,
	output logic [31:0] pmc3_o,
	output logic [31:0] pmc4_o,
	output logic [31:0] sia_o,
	output logic [31:0] sda_o,
	output logic        pmu_irq_pending
);

import DSPPC604_pkg::*;

// PowerPC 604 / 604e constants (MPC604UM §2.1.2, MPC604EUM §2.1.2)
localparam logic [31:0] PVR_604   = 32'h00040303;
localparam logic [31:0] PVR_604E  = 32'h00090204;
localparam logic [31:0] XER_MASK  = 32'hE000FF7F;
localparam logic [31:0] MSR_MASK  = 32'h0005FF77;
localparam logic [31:0] SRR1_MASK = 32'h87C0FFFF;

localparam int MSR_ILE = 16;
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
localparam int MSR_PM  = 2;

// Architectural registers
logic        mode_604e_q;
logic [31:0] msr, cr, xer, lr, ctr, fpscr;
// Local internal-only MSR shadows for abort/commit (severs msr_o cross-chip fanout from tbu/sda!)
(* preserve, dont_merge *) logic msr_int_ee_q, msr_int_pr_q, msr_int_fpen_q;
logic [31:0] srr0, srr1, dar, dsisr, sdr1;
// Single reset-free 64x32 sync-read SDP M10K for SR[0..15] (0..15), BAT[0..15] (16..31), SPRG[0..3] (32..35).
// All writes to SR/BAT/SPRG are serializing in ppc604_core (zero same-edge RDW hazard).
(* ramstyle = "M10K, no_rw_check" *) logic [31:0] spr_ram [0:63];
logic [31:0] spr_ram_q;
logic [31:0] dec_r, tbl, tbu;
logic        dec_pending;
logic [31:0] hid0, ear, iabr, dabr;
logic [3:0]  pir;

// PMU registers (PMC3/PMC4/MMCR1 active in 604e mode)
logic [31:0] mmcr0, mmcr1;
logic [31:0] pmc1, pmc2, pmc3, pmc4;
logic [31:0] sia, sda;
logic        tb_sel_prev;
logic        tb_int_latched;

// Registered external/async interrupt inputs (isolates external timing cones)
logic        ext_irq_q;
logic        sreset_q;
logic        mchk_q;
logic [3:0]  mchk_cause_q;
logic        checkstop_q;

wire [31:0] pvr_val  = mode_604e_q ? PVR_604E : PVR_604;
wire [31:0] hid1_val = {hid1_pll_cfg, 28'd0};

// ---- Helper ----
function automatic logic [3:0] cr_extract(input logic [31:0] v, input logic [2:0] fld);
	logic [31:0] t;
	begin
		t = v >> {3'd7 - fld, 2'b00};
		cr_extract = t[3:0];
	end
endfunction

// Compact 2-level SPR legality decoder (5/6-input LUT factored, MPC604UM/604EUM Table 2-2)
function automatic logic spr_known_of(
	input logic [9:0] n,
	input logic       is_mf,
	input logic       is_604e
);
	logic lo_hi, lo_lo, mid_hi, mid_lo, ok_bat, pmu_hi, pmu_lo_a, pmu_lo_b, hi_hi, hi_lo;
	begin
		lo_hi  = (n[9:5] == 5'd0);
		lo_lo  = (n[4:0] == 5'd1)  | (n[4:0] == 5'd8)  | (n[4:0] == 5'd9)  |
		         (n[4:0] == 5'd18) | (n[4:0] == 5'd19) | (n[4:0] == 5'd22) |
		         (n[4:0] == 5'd25) | (n[4:0] == 5'd26) | (n[4:0] == 5'd27);
		mid_hi = (n[9:5] == 5'b01000);
		mid_lo = (n[4:2] == 3'b100) |                               // 272..275 SPRG0..3
		         (n[4:0] == 5'd26)  |                               // 282 EAR
		         (n[4:1] == 4'b1110) |                              // 284..285 TBL/TBU
		         (n[4:0] == 5'd31)  |                               // 287 PVR
		         (is_mf & (n[4:1] == 4'b0110));                     // 268..269 TB read
		ok_bat = (n[9:4] == 6'b100001);                             // 528..543 IBAT/DBAT
		pmu_hi   = (n[9:5] == 5'b11101);
		pmu_lo_a = is_604e & is_mf & (n[4:3] == 2'b01);             // 936..943 UPMU RO
		pmu_lo_b = (n[4:3] == 2'b11) & (~n[2] | (n[1:0] == 2'b11) | is_604e); // 952..959
		hi_hi  = (n[9:4] == 6'b111111);
		hi_lo  = (n[3:0] == 4'd0)  | (n[3:0] == 4'd2)  |
		         (n[3:0] == 4'd5)  | (n[3:0] == 4'd15) |
		         (is_604e & (n[3:0] == 4'd1));                      // 1009 HID1
		spr_known_of = (lo_hi & lo_lo) | (mid_hi & mid_lo) | ok_bat |
		               (pmu_hi & (pmu_lo_a | pmu_lo_b)) | (hi_hi & hi_lo);
	end
endfunction

wire sys_is_mfspr = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MFSPR);
wire sys_is_mtspr = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MTSPR);
wire sys_is_rfi   = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_RFI);
wire sys_is_sc    = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_SC);
wire sys_is_mtmsr = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MTMSR);
wire sys_is_mtsr  = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MTSR);
wire sys_is_tlbie = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_TLBIE);
wire sys_is_isync = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_ISYNC);

assign spr_illegal = (sys_is_mfspr | sys_is_mtspr) & ~spr_known_of(wb_spr, sys_is_mfspr, mode_604e_q);

// ---- Shallow 4-group SPR / system-register read mux ----
logic [31:0] spr_grp_a, spr_grp_b1, spr_grp_b2, spr_grp_pmu, spr_rdata;
wire  [31:0] bat_rd     = spr_ram_q;
wire  [31:0] sr_rd      = spr_ram_q;

always_comb begin
	spr_grp_a   = 32'd0;
	spr_grp_b1  = 32'd0;
	spr_grp_b2  = 32'd0;
	spr_grp_pmu = 32'd0;

	// 2-level factored group muxes (exact for all valid SPRs; cuts 1 LUT level off wb_spr -> wr_q.gpr_wdata0!)
	case (wb_spr[4:3])
		2'b00:   spr_grp_a = xer;
		2'b01:   spr_grp_a = CORE_FAST_LR_CTR_MFFS ? 32'd0 : (wb_spr[0] ? ctr : lr);
		2'b10:   spr_grp_a = wb_spr[2] ? dec_r : (wb_spr[0] ? dar : dsisr);
		default: spr_grp_a = wb_spr[1] ? (wb_spr[0] ? srr1 : srr0) : sdr1;
	endcase

	case (wb_spr[3:2])
		2'b00:   spr_grp_b1 = spr_ram_q;
		2'b10:   spr_grp_b1 = ear;
		2'b11:   spr_grp_b1 = wb_spr[1] ? pvr_val : (wb_spr[0] ? tbu : tbl);
		default: spr_grp_b1 = 32'd0;
	endcase

	case (wb_spr[2:1])
		2'b00:   spr_grp_b2 = wb_spr[0] ? hid1_val : hid0;
		2'b01:   spr_grp_b2 = iabr;
		2'b10:   spr_grp_b2 = dabr;
		default: spr_grp_b2 = {28'd0, pir};
	endcase

	case (wb_spr[2:0])
		3'd0: spr_grp_pmu = mmcr0;
		3'd1: spr_grp_pmu = pmc1;
		3'd2: spr_grp_pmu = pmc2;
		3'd3: spr_grp_pmu = sia;
		3'd4: spr_grp_pmu = mmcr1;
		3'd5: spr_grp_pmu = pmc3;
		3'd6: spr_grp_pmu = pmc4;
		3'd7: spr_grp_pmu = sda;
	endcase

	// 2-level select from top SPR bits only (no 10-bit equality checks per arm)
	case (wb_spr[9:8])
		2'b00:   spr_rdata = spr_grp_a;
		2'b01:   spr_rdata = spr_grp_b1;
		2'b10:   spr_rdata = bat_rd;
		default: spr_rdata = wb_spr[6] ? spr_grp_b2 : spr_grp_pmu;
	endcase

	case (sys_op_t'(wb_sys_op))
		SYS_MFCR:  sys_rdata = cr;
		SYS_MFMSR: sys_rdata = msr;
		SYS_MFSR:  sys_rdata = sr_rd;
		SYS_MFFS:  sys_rdata = CORE_FAST_LR_CTR_MFFS ? spr_rdata : fpscr;
		default:   sys_rdata = spr_rdata;
	endcase
end

// ---- Active PMU event selection, freeze qualification, and overflow ----
wire tb_sel_bit = (mmcr0[24:23] == 2'b00) ? tbl[0]  :
                  (mmcr0[24:23] == 2'b01) ? tbl[8]  :
                  (mmcr0[24:23] == 2'b10) ? tbl[12] : tbl[16];
wire tb_bit_trans = tb_sel_bit & ~tb_sel_prev;

wire pmc1_ovf = mmcr0[15] & pmc1[31];
wire pmc2_ovf = mmcr0[14] & pmc2[31];
wire pmc3_ovf = mode_604e_q & mmcr0[14] & pmc3[31];
wire pmc4_ovf = mode_604e_q & mmcr0[14] & pmc4[31];
wire tb_ovf   = mmcr0[22] & tb_int_latched;
wire pmu_int_cond = pmc1_ovf | pmc2_ovf | pmc3_ovf | pmc4_ovf | tb_ovf;

// MMCR0 freeze controls: DIS[31], DP[30], DU[29], DMS[28], DMR[27], DISCOUNT[25]
wire pmu_freeze = mmcr0[31] |
                  (mmcr0[30] & ~msr[MSR_PR]) |
                  (mmcr0[29] &  msr[MSR_PR]) |
                  (mmcr0[28] &  msr[MSR_PM]) |
                  (mmcr0[27] & ~msr[MSR_PM]) |
                  (mmcr0[25] &  pmu_int_cond);

wire pmc1_cnt_en   = ~pmu_freeze;
// PMCTRIGGER (mmcr0[13]) holds PMC2..4 until PMC1 becomes negative
wire pmc234_cnt_en = ~pmu_freeze & (~mmcr0[13] | pmc1[31] | pmu_int_cond);

logic [1:0] pmc1_inc, pmc2_inc, pmc3_inc, pmc4_inc;

always_comb begin
	case (mmcr0[12:6])
		7'd1:    pmc1_inc = 2'd1;
		7'd2:    pmc1_inc = pmu_ev_retired;
		7'd3:    pmc1_inc = {1'b0, tb_bit_trans};
		default: pmc1_inc = 2'd0;
	endcase

	case (mmcr0[5:0])
		6'd1:    pmc2_inc = 2'd1;
		6'd2:    pmc2_inc = pmu_ev_retired;
		6'd3:    pmc2_inc = {1'b0, tb_bit_trans};
		6'd5:    pmc2_inc = {1'b0, pmu_ev_l1d_miss};
		default: pmc2_inc = 2'd0;
	endcase

	case (mmcr1[31:27])
		5'd1:    pmc3_inc = 2'd1;
		5'd2:    pmc3_inc = pmu_ev_retired;
		5'd3:    pmc3_inc = {1'b0, tb_bit_trans};
		5'd7:    pmc3_inc = {1'b0, pmu_ev_l2_miss};
		default: pmc3_inc = 2'd0;
	endcase

	case (mmcr1[26:22])
		5'd1:    pmc4_inc = 2'd1;
		5'd2:    pmc4_inc = pmu_ev_retired;
		5'd3:    pmc4_inc = {1'b0, tb_bit_trans};
		5'd7:    pmc4_inc = {1'b0, pmu_ev_br_mispred};
		default: pmc4_inc = 2'd0;
	endcase
end

wire _unused_pmu_ev = &{1'b0,
	pmu_ev_dispatched, pmu_ev_l1i_miss, pmu_ev_br_taken,
	pmu_ev_itlb_miss, pmu_ev_dtlb_miss, pmu_ev_stall,
	pmu_ev_fpu_comp, pmu_ev_lwarx};

wire [31:0] pmc1_next = pmc1 + {30'd0, pmc1_cnt_en   ? pmc1_inc : 2'd0};
wire [31:0] pmc2_next = pmc2 + {30'd0, pmc234_cnt_en ? pmc2_inc : 2'd0};
wire [31:0] pmc3_next = pmc3 + {30'd0, (mode_604e_q & pmc234_cnt_en) ? pmc3_inc : 2'd0};
wire [31:0] pmc4_next = pmc4 + {30'd0, (mode_604e_q & pmc234_cnt_en) ? pmc4_inc : 2'd0};

// Carry-free 0->1 MSB transition detect (inc in {0, 1, 2}):
// transitions only when pmc[31:1] == 31'h3FFFFFFF and (pmc[0] & inc!=0 | inc==2).
wire [1:0] p1_eff = pmc1_cnt_en ? pmc1_inc : 2'd0;
wire [1:0] p2_eff = pmc234_cnt_en ? pmc2_inc : 2'd0;
wire [1:0] p3_eff = (mode_604e_q & pmc234_cnt_en) ? pmc3_inc : 2'd0;
wire [1:0] p4_eff = (mode_604e_q & pmc234_cnt_en) ? pmc4_inc : 2'd0;

wire pmc1_hi_ones   = &pmc1[30:1];
wire pmc2_hi_ones   = &pmc2[30:1];
wire pmc3_hi_ones   = &pmc3[30:1];
wire pmc4_hi_ones   = &pmc4[30:1];

wire pmc1_lo_ovf    = (pmc1[0] & (|p1_eff)) | p1_eff[1];
wire pmc2_lo_ovf    = (pmc2[0] & (|p2_eff)) | p2_eff[1];
wire pmc3_lo_ovf    = (pmc3[0] & (|p3_eff)) | p3_eff[1];
wire pmc4_lo_ovf    = (pmc4[0] & (|p4_eff)) | p4_eff[1];

wire pmc1_msb_flip  = pmc1_hi_ones & pmc1_lo_ovf;
wire pmc2_msb_flip  = pmc2_hi_ones & pmc2_lo_ovf;
wire pmc3_msb_flip  = pmc3_hi_ones & pmc3_lo_ovf;
wire pmc4_msb_flip  = pmc4_hi_ones & pmc4_lo_ovf;

wire pmc1_msb_edge  = ~pmc1[31] & pmc1_msb_flip;
wire pmc2_msb_edge  = ~pmc2[31] & pmc2_msb_flip;
wire pmc3_msb_edge  = ~pmc3[31] & pmc3_msb_flip;
wire pmc4_msb_edge  = ~pmc4[31] & pmc4_msb_flip;

wire pmu_msb_edge =
	(mmcr0[15] & pmc1_msb_edge) |
	(mmcr0[14] & pmc2_msb_edge) |
	(mode_604e_q & mmcr0[14] & pmc3_msb_edge) |
	(mode_604e_q & mmcr0[14] & pmc4_msb_edge) |
	(mmcr0[22] & ~pmu_freeze & tb_bit_trans);

// Registered PMU IRQ pending flag (breaks pmc1..4[31] -> WB commit enable cone)
logic pmu_irq_pend_q;
assign pmu_irq_pending = pmu_irq_pend_q;

// ---- Precise WB exception priority ----
wire fp_trap_on = msr_int_fpen_q;

wire x_sreset   = sreset_q;
wire x_mchk     = mchk_q & msr[MSR_ME];
wire x_chkstop  = mchk_q & ~msr[MSR_ME];

wire x_irq_ext  = wb_valid & wb_first & msr_int_ee_q & ext_irq_q;
wire x_irq_pmu  = wb_valid & wb_first & msr_int_ee_q & ~ext_irq_q & pmu_irq_pend_q;
wire x_irq_dec  = wb_valid & wb_first & msr_int_ee_q & ~ext_irq_q & ~pmu_irq_pend_q & dec_pending;
wire x_iabr     = wb_valid & wb_iabr_hit;
wire x_isi      = wb_valid & wb_isi;
wire x_fpe_pend = wb_valid & wb_first & fpscr[30] & fp_trap_on;
wire x_priv     = wb_valid & wb_priv & msr_int_pr_q & ~spr_illegal;
wire x_ill      = wb_valid & (wb_ill | spr_illegal);
wire x_fpu      = wb_valid & wb_fp_unavail;
wire x_sc       = wb_valid & sys_is_sc;
wire x_trap     = wb_valid & wb_trap;
wire x_align    = wb_valid & wb_align;
wire x_dsi      = wb_valid & wb_dsi;

// mchk_q always aborts (either 0x0200 or checkstop), removing MSR[ME] from abort cone
wire x_abort_no_spr = x_sreset | mchk_q | x_irq_ext | x_irq_pmu | x_irq_dec |
                      x_iabr | x_isi | x_fpe_pend | (wb_valid & wb_priv & msr_int_pr_q) |
                      (wb_valid & wb_ill) | x_fpu | x_sc | x_trap | x_align | x_dsi;

wire x_abort_any = x_abort_no_spr | (wb_valid & spr_illegal);

// Retiring FP op enabled trap and Trace (0x0D00) commit the instruction first.
// mtmsr setting (0->1) or clearing (1->0) MSR[SE] does not self-trace (PEM §6.4.12).
// Note: fpen and mtmsr never have spr_illegal==1 (distinct sys_op), severing spr_illegal from msr_pre_exc/srr1[15:0]!
wire x_fpen  = wb_valid & ~x_abort_no_spr & ~wb_is_sys & wb_fpen & fp_trap_on;
wire x_trace_no_spr = wb_valid & wb_last & ~x_abort_no_spr & ~x_fpen & ~sys_is_rfi &
                      ((msr[MSR_SE] & ~(sys_is_mtmsr & ~wb_op_a[MSR_SE])) | (msr[MSR_BE] & wb_is_branch));
wire x_trace = x_trace_no_spr & ~spr_illegal;

wire any_exc = (x_abort_any | x_fpen | x_trace_no_spr) & ~checkstop_q & ~(x_chkstop & ~x_sreset);

logic [12:0] exc_vec_w;
logic [31:0] exc_srr1_info;
logic [31:0] exc_srr0_val;
logic        exc_is_mchk;
logic        exc_is_dec;
logic        exc_is_pmu;
logic        exc_set_dar_align;
logic        exc_set_dar_dsi;

always_comb begin
	exc_vec_w         = 13'h0000;
	exc_srr1_info     = 32'd0;
	exc_srr0_val      = wb_pc;
	exc_is_mchk       = 1'b0;
	exc_is_dec        = 1'b0;
	exc_is_pmu        = 1'b0;
	exc_set_dar_align = 1'b0;
	exc_set_dar_dsi   = 1'b0;

	if (x_sreset)        begin exc_vec_w = 13'h0100; end
	else if (x_mchk)     begin exc_vec_w = 13'h0200; exc_srr1_info = {12'd0, mchk_cause_q, 16'd0}; exc_is_mchk = 1'b1; end
	else if (x_chkstop)  begin end // checkstop suppresses all lower-priority exceptions
	else if (x_irq_ext)  begin exc_vec_w = 13'h0500; end
	else if (x_irq_pmu)  begin exc_vec_w = 13'h0F00; exc_is_pmu = 1'b1; end
	else if (x_irq_dec)  begin exc_vec_w = 13'h0900; exc_is_dec = 1'b1; end
	else if (x_iabr)     begin exc_vec_w = 13'h1300; end
	else if (x_isi)      begin exc_vec_w = 13'h0400; exc_srr1_info = wb_isi_info; end
	else if (x_fpe_pend) begin exc_vec_w = 13'h0700; exc_srr1_info = 32'h00110000; end
	else if (x_priv)     begin exc_vec_w = 13'h0700; exc_srr1_info = 32'h00040000; end
	else if (x_ill)      begin exc_vec_w = 13'h0700; exc_srr1_info = 32'h00080000; end
	else if (x_fpu)      begin exc_vec_w = 13'h0800; end
	else if (x_sc)       begin exc_vec_w = 13'h0C00; exc_srr0_val = wb_pc + 32'd4; end
	else if (x_trap)     begin exc_vec_w = 13'h0700; exc_srr1_info = 32'h00020000; end
	else if (x_align)    begin exc_vec_w = 13'h0600; exc_set_dar_align = 1'b1; end
	else if (x_dsi)      begin exc_vec_w = 13'h0300; exc_set_dar_dsi = 1'b1; end
	else if (x_fpen)     begin exc_vec_w = 13'h0700; exc_srr1_info = 32'h00100000; end
	else if (x_trace)    begin exc_vec_w = 13'h0D00; exc_srr0_val = wb_next_pc; end
end

// If mtmsr commits while MSR[SE]=1 and keeps MSR[SE]=1, Trace (0x0D00) saves
// and vectors using the post-mtmsr MSR value. sys_is_mtmsr implies spr_illegal==0.
wire        trace_mtmsr = x_trace_no_spr & sys_is_mtmsr;
wire [31:0] msr_pre_exc = trace_mtmsr ? (wb_op_a & MSR_MASK) : msr;
wire [31:0] vec_base    = msr_pre_exc[MSR_IP] ? 32'hFFF00000 : 32'h00000000;
wire [31:0] exc_target  = vec_base | {19'd0, exc_vec_w};

// MSR on exception entry (LE <- ILE; ILE, IP kept; ME kept except Machine Check)
wire [31:0] msr_exc  = (msr_pre_exc & 32'h00011040) | {31'd0, msr_pre_exc[MSR_ILE]};
wire [31:0] msr_mchk = (msr & 32'h00010040) | {31'd0, msr[MSR_ILE]};

// ---- Next-state calculation for CR, XER, LR, CTR, FPSCR, MSR on commit ----
logic [31:0] cr_next, xer_next, lr_next, ctr_next, fpscr_next, msr_next;

// Parallel per-nibble CR update (zero variable shifts or cascaded cr_insert)
wire        cr_ba_bit = cr[5'd31 - wb_crba];
wire        cr_bb_bit = cr[5'd31 - wb_crbb];
wire        cr_log_v  = wb_crtt[{cr_ba_bit, cr_bb_bit}];
wire [3:0]  cr_mcrf_v = cr_extract(cr, wb_crba[4:2]);
wire        is_crlog  = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_CRLOG);
wire        is_mcrf   = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MCRF);
wire        is_mtcrf  = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MTCRF);
wire        is_mcrxr  = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_MCRXR);
wire        is_stwcx  = wb_is_sys & (sys_op_t'(wb_sys_op) == SYS_STWCX_CR);

always_comb begin
	cr_next    = cr;
	xer_next   = xer;
	lr_next    = lr;
	ctr_next   = ctr;
	fpscr_next = fpscr;
	msr_next   = msr;

	for (int f = 0; f < 8; f++) begin
		logic [3:0] nib;
		nib = cr[31 - 4*f -: 4];
		if (wb_cr_we & (wb_cr_fld == f[2:0]))
			nib = wb_cr_val;
		else if (is_mtcrf & wb_crm[7 - f])
			nib = wb_op_a[31 - 4*f -: 4];
		else if (is_mcrf & (wb_crbt[4:2] == f[2:0]))
			nib = cr_mcrf_v;
		else if (is_mcrxr & (wb_crbt[4:2] == f[2:0]))
			nib = xer[31:28];
		else if (is_stwcx & (f == 0))
			nib = {2'b00, wb_stwcx_ok, xer[31]};
		else if (is_crlog & (wb_crbt[4:2] == f[2:0]))
			nib[2'd3 - wb_crbt[1:0]] = cr_log_v;
		cr_next[31 - 4*f -: 4] = nib;
	end

	if (wb_ca_we) xer_next[29] = wb_ca_val;
	if (wb_ov_we) begin
		xer_next[30] = wb_ov_val;
		xer_next[31] = xer[31] | wb_ov_val;
	end
	if (wb_lr_we)    lr_next    = wb_lr_val;
	if (wb_ctr_we)   ctr_next   = wb_ctr_val;
	if (wb_fpscr_we) fpscr_next = wb_fpscr_val;

	if (wb_is_sys) begin
		case (sys_op_t'(wb_sys_op))
			SYS_MCRXR: xer_next[31:28] = 4'd0;
			SYS_MTSPR: begin
				case (wb_spr)
					10'd1:   xer_next = wb_op_a & XER_MASK;
					10'd8:   lr_next  = wb_op_a;
					10'd9:   ctr_next = wb_op_a;
					default: ;
				endcase
			end
			SYS_MTMSR: msr_next = wb_op_a & MSR_MASK;
			SYS_RFI:   msr_next = ((msr & ~SRR1_MASK) | (srr1 & SRR1_MASK)) & MSR_MASK;
			default: ;
		endcase
	end
end

// Commit & redirect outputs
assign wb_commit_ok = wb_valid & ~x_abort_any & ~checkstop_q;
assign wb_abort     = wb_valid & (x_abort_any | checkstop_q);
assign exc_taken    = any_exc;
assign exc_vector   = exc_vec_w;

wire sys_refetch_op = wb_commit_ok & wb_last & (
	sys_is_rfi | sys_is_mtmsr | sys_is_mtsr | sys_is_tlbie | sys_is_isync |
	(sys_is_mtspr & ((wb_spr == 10'd25) | (wb_spr[9:4] == 6'b100001) | (wb_spr == 10'd1008)))
);

assign redir_valid = any_exc | sys_refetch_op;
assign redir_pc    = any_exc ? exc_target :
                     sys_is_rfi ? {srr0[31:2], 2'b00} : wb_next_pc;

// Gated register-file and Store Buffer commit ports
assign gpr_we          = wb_commit_ok & wb_rd_we & ~wb_rd_idx[6];
assign gpr_widx        = wb_rd_idx[5:0];
assign gpr_wdata       = wb_rd_val[31:0];
assign gpr2_we         = wb_commit_ok & wb_upd_we;
assign gpr2_widx       = wb_upd_ra;
assign gpr2_wdata      = wb_upd_val;
assign fpr_we          = wb_commit_ok & wb_rd_we & wb_rd_idx[6];
assign fpr_widx        = wb_rd_idx[4:0];
assign fpr_wdata       = wb_rd_val;
assign sb_commit_pulse = wb_commit_ok & wb_store_req;

// Split 64-bit TB increment (32-bit + carry detect)
wire tbl_wrap = (tbl == 32'hFFFFFFFF);
wire dec_zero = (dec_r == 32'd0);

wire wb_commit_no_spr = wb_valid & ~x_abort_no_spr & ~checkstop_q;

// Every mtspr case arm below is an implemented writable SPR (with 604e gated),
// so mtspr_commit does not depend on spr_illegal, breaking the wb_spr->SPR-FF loop.
wire mtspr_commit = wb_commit_no_spr & sys_is_mtspr;

// DAR/DSISR, DEC-clear, and PMU-clear do not depend on spr_illegal.
wire exc_wr_align = wb_valid & ~checkstop_q & ~wb_is_sys & exc_set_dar_align;
wire exc_wr_dsi   = wb_valid & ~checkstop_q & ~wb_is_sys & exc_set_dar_dsi;
wire exc_clr_dec  = ~checkstop_q & exc_is_dec;
wire exc_clr_pmu  = ~checkstop_q & exc_is_pmu;

// Single reset-free 64x32 sync-read SDP M10K for SR[0..15], BAT[0..15], SPRG[0..3]
wire        spr_is_bat_w  = (wb_spr[9:4] == 6'b100001);
wire        spr_is_sprg_w = (wb_spr[9:2] == 8'b01000100);
wire        spr_ram_we    = (wb_commit_no_spr & sys_is_mtsr) |
                            (mtspr_commit & (spr_is_bat_w | spr_is_sprg_w));
wire [5:0]  spr_ram_waddr = sys_is_mtsr  ? {2'b00, wb_sr_idx} :
                            spr_is_bat_w ? {2'b01, wb_spr[3:0]} :
                                           {4'b1000, wb_spr[1:0]};
wire [31:0] spr_ram_wdata = (mtspr_commit & spr_is_bat_w)
                            ? (wb_op_a & (wb_spr[0] ? 32'hFFFE007B : 32'hFFFE1FFF))
                            : wb_op_a;

always_ff @(posedge clk) begin
	if (spr_ram_we) spr_ram[spr_ram_waddr] <= spr_ram_wdata;
	spr_ram_q <= spr_ram[wb_ram_raddr];
end

// Reset-free architectural data registers (MPC604UM Table 2-17: undefined at HRESET)
always_ff @(posedge clk) begin
	if (wb_commit_no_spr & sys_is_mtsr) begin
		sr_widx  <= wb_sr_idx;
		sr_wdata <= wb_op_a;
	end
	if (wb_commit_no_spr & sys_is_tlbie) begin
		tlbie_ea <= wb_op_b;
	end

	if (mtspr_commit) begin
		if (spr_is_bat_w) begin
			bat_wdata <= wb_op_a & (wb_spr[0] ? 32'hFFFE007B : 32'hFFFE1FFF);
			bat_widx  <= wb_spr[3:0];
		end else begin
			case (wb_spr)
				10'd18:   dsisr <= wb_op_a;
				10'd19:   dar   <= wb_op_a;
				10'd27:   srr1  <= wb_op_a;
				10'd955:  sia   <= wb_op_a;
				10'd959:  sda   <= wb_op_a;
				default: ;
			endcase
		end
	end

	if (mmcr0[26] & pmu_msb_edge) begin
		sia <= wb_pc;
		sda <= wb_ea_sample;
	end

	if (any_exc) begin
		srr1 <= (msr_pre_exc & SRR1_MASK) | exc_srr1_info;
	end

	if (exc_wr_align) begin
		dar   <= wb_align_dar;
		dsisr <= wb_align_dsisr;
	end else if (exc_wr_dsi) begin
		dar   <= wb_dsi_dar;
		dsisr <= wb_dsi_dsisr;
	end
end

always_ff @(posedge clk) begin
	ext_irq_q    <= ext_irq & ~reset;
	sreset_q     <= sreset_req & ~reset;
	mchk_q       <= mchk_req & ~reset;
	mchk_cause_q <= mchk_cause;

	// Default 1-cycle sideband pulses
	bat_we         <= 1'b0;
	sr_we          <= 1'b0;
	tlbie_pulse    <= 1'b0;
	ic_flash_inval <= 1'b0;
	dc_flash_inval <= 1'b0;

	if (x_chkstop & ~x_sreset)
		checkstop_q <= 1'b1;

	// Timebase and decrementer tick
	if (tb_tick) begin
		tbl   <= tbl + 32'd1;
		if (tbl_wrap) tbu <= tbu + 32'd1;
		dec_r <= dec_r - 32'd1;
		if (dec_zero) dec_pending <= 1'b1;
	end

	// Active PMU counters
	tb_sel_prev <= tb_sel_bit;
	if (~pmu_freeze & tb_bit_trans & mmcr0[22])
		tb_int_latched <= 1'b1;
	if (~mmcr0[22])
		tb_int_latched <= 1'b0;

	pmc1 <= pmc1_next;
	pmc2 <= pmc2_next;
	if (mode_604e_q) begin
		pmc3 <= pmc3_next;
		pmc4 <= pmc4_next;
	end

	// Commit architectural state (spr_illegal only arises on mfspr/mtspr to
	// unimplemented SPRs, which match none of the architectural write enables)
	if (wb_commit_no_spr) begin
		cr    <= cr_next;
		xer   <= xer_next;
		lr    <= lr_next;
		ctr   <= ctr_next;
		fpscr          <= fpscr_next;
		msr            <= msr_next;
		msr_int_ee_q   <= msr_next[MSR_EE];
		msr_int_pr_q   <= msr_next[MSR_PR];
		msr_int_fpen_q <= msr_next[MSR_FE0] | msr_next[MSR_FE1];

		if (sys_is_mtsr)  sr_we       <= 1'b1;
		if (sys_is_tlbie) tlbie_pulse <= 1'b1;
	end

	if (mtspr_commit) begin
		if (wb_spr[9:4] == 6'b100001) begin
			bat_we <= 1'b1;
		end else begin
			case (wb_spr)
				10'd22: begin
					dec_r <= wb_op_a;
					if (~dec_r[31] & wb_op_a[31]) dec_pending <= 1'b1;
				end
				10'd25:   sdr1  <= wb_op_a & 32'hFFFF01FF;
				10'd26:   srr0  <= wb_op_a & 32'hFFFFFFFC;
				10'd282:  ear   <= wb_op_a & 32'h8000003F;
				10'd284:  tbl   <= wb_op_a;
				10'd285:  tbu   <= wb_op_a;
				10'd952:  mmcr0 <= wb_op_a;
				10'd953:  pmc1  <= wb_op_a;
				10'd954:  pmc2  <= wb_op_a;
				10'd956:  if (mode_604e_q) mmcr1 <= wb_op_a & 32'hFFC00000;
				10'd957:  if (mode_604e_q) pmc3  <= wb_op_a;
				10'd958:  if (mode_604e_q) pmc4  <= wb_op_a;
				10'd1008: begin
					hid0           <= wb_op_a & ~32'h00000C00;
					ic_flash_inval <= wb_op_a[11];
					dc_flash_inval <= wb_op_a[10];
				end
				10'd1010: iabr  <= wb_op_a;
				10'd1013: dabr  <= wb_op_a;
				10'd1023: pir   <= wb_op_a[3:0];
				default: ;
			endcase
		end
	end

	// Exception entry (overrides normal MSR write, including x_fpen and x_trace)
	if (any_exc) begin
		srr0           <= exc_srr0_val & 32'hFFFFFFFC;
		msr            <= exc_is_mchk ? msr_mchk : msr_exc;
		msr_int_ee_q   <= 1'b0;
		msr_int_pr_q   <= 1'b0;
		msr_int_fpen_q <= 1'b0;
	end

	if (exc_clr_dec) dec_pending <= 1'b0;
	if (exc_clr_pmu) begin
		mmcr0[26]      <= 1'b0; // ENINT cleared by hardware on 0x0F00 entry
		tb_int_latched <= 1'b0;
	end

	// Registered PMU IRQ pending (updates on the same edge as PMC/MMCR0 writes)
	begin
		logic       enint_nx, p1_int_nx, p2_int_nx, tb_int_en_nx;
		logic       p1_msb_nx, p2_msb_nx, p3_msb_nx, p4_msb_nx, tb_lat_nx;
		enint_nx     = exc_clr_pmu ? 1'b0 :
		               (mtspr_commit & (wb_spr == 10'd952)) ? wb_op_a[26] : mmcr0[26];
		p1_int_nx    = (mtspr_commit & (wb_spr == 10'd952)) ? wb_op_a[15] : mmcr0[15];
		p2_int_nx    = (mtspr_commit & (wb_spr == 10'd952)) ? wb_op_a[14] : mmcr0[14];
		tb_int_en_nx = (mtspr_commit & (wb_spr == 10'd952)) ? wb_op_a[22] : mmcr0[22];
		p1_msb_nx    = (mtspr_commit & (wb_spr == 10'd953)) ? wb_op_a[31] : (pmc1[31] ^ pmc1_msb_flip);
		p2_msb_nx    = (mtspr_commit & (wb_spr == 10'd954)) ? wb_op_a[31] : (pmc2[31] ^ pmc2_msb_flip);
		p3_msb_nx    = (mtspr_commit & (wb_spr == 10'd957) & mode_604e_q) ? wb_op_a[31] : (pmc3[31] ^ pmc3_msb_flip);
		p4_msb_nx    = (mtspr_commit & (wb_spr == 10'd958) & mode_604e_q) ? wb_op_a[31] : (pmc4[31] ^ pmc4_msb_flip);
		tb_lat_nx    = exc_clr_pmu ? 1'b0 :
		               ~tb_int_en_nx ? 1'b0 :
		               (tb_int_latched | (~pmu_freeze & tb_bit_trans));
		pmu_irq_pend_q <= enint_nx & (
			(p1_int_nx & p1_msb_nx) |
			(p2_int_nx & (p2_msb_nx | (mode_604e_q & (p3_msb_nx | p4_msb_nx)))) |
			(tb_int_en_nx & tb_lat_nx)
		);
	end

	if (reset) begin
		pmu_irq_pend_q <= 1'b0;
		mode_604e_q    <= mode_604e;
		checkstop_q    <= 1'b0;
		cr             <= 32'd0;
		xer            <= 32'd0;
		lr             <= 32'd0;
		ctr            <= 32'd0;
		fpscr          <= 32'd0;
		msr            <= 32'h00000040; // IP = 1 (vectors at 0xFFF0_0nnn)
		msr_int_ee_q   <= 1'b0;
		msr_int_pr_q   <= 1'b0;
		msr_int_fpen_q <= 1'b0;
		srr0           <= reset_pc & 32'hFFFFFFFC;
		sdr1           <= 32'd0;
		dec_r          <= 32'hFFFFFFFF;
		dec_pending    <= 1'b0;
		tbl            <= 32'd0;
		tbu            <= 32'd0;
		hid0           <= 32'd0;
		ear            <= 32'd0;
		iabr           <= 32'd0;
		dabr           <= 32'd0;
		pir            <= 4'd0;
		mmcr0          <= 32'd0;
		mmcr1          <= 32'd0;
		pmc1           <= 32'd0;
		pmc2           <= 32'd0;
		pmc3           <= 32'd0;
		pmc4           <= 32'd0;
		tb_sel_prev    <= 1'b0;
		tb_int_latched <= 1'b0;
		bat_we         <= 1'b0;
		sr_we          <= 1'b0;
		tlbie_pulse    <= 1'b0;
		ic_flash_inval <= 1'b0;
		dc_flash_inval <= 1'b0;
	end
end

assign checkstop     = checkstop_q;
assign mode_604e_o   = mode_604e_q;
assign pvr_o         = pvr_val;
assign msr_o         = msr;
assign cr_o          = cr;
assign xer_o         = xer;
assign lr_o          = lr;
assign ctr_o         = ctr;
assign fpscr_o       = fpscr;
assign srr0_o        = srr0;
assign srr1_o        = srr1;
assign dar_o         = dar;
assign dsisr_o       = dsisr;
assign sdr1_o        = sdr1;
assign hid0_o        = hid0;
assign hid1_o        = hid1_val;
assign iabr_o        = iabr;
assign dabr_o        = dabr;
assign ear_o         = ear;
assign pir_o         = {28'd0, pir};
assign tbl_o         = tbl;
assign tbu_o         = tbu;
assign dec_o         = dec_r;
assign dec_pending_o = dec_pending;
assign mmcr0_o       = mmcr0;
assign mmcr1_o       = mmcr1;
assign pmc1_o        = pmc1;
assign pmc2_o        = pmc2;
assign pmc3_o        = pmc3;
assign pmc4_o        = pmc4;
assign sia_o         = sia;
assign sda_o         = sda;

endmodule

`default_nettype wire

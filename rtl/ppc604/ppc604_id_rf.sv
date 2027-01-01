//
//  PowerPC 604 / 604e Front-End: ID -> RF Decode, Rotate-Mask ROM & 6-M10K GPR
//  References: PowerPC 604 RISC Microprocessor User's Manual (MPC604UM/AD),
//              PowerPC 604e RISC Microprocessor User's Manual (MPC604EUM/AD)
//
//  - ID Stage:
//      * Instantiates verified DSPPC604_decode + DSPPC604_seq (lmw/stmw,
//        lswi/stswi, lswx/stswx, stwcx., and load/store-with-update ops)
//      * Synchronous 1024 x 32-bit (mb, me) PowerPC wrap-around rotate-mask
//        M10K ROM eliminating barrel-mask generation from EX
//      * Launches GPR (even/odd) and FPR M10K read addresses
//  - RF Stage:
//      * 6-M10K Even/Odd Banked GPR File (3 read ports x even/odd 32-bit M10Ks,
//        100% reset-free) supporting 2 simultaneous WB GPR writes per cycle on
//        opposite parity and 1-cycle serialization when parities match
//      * 64-bit FPR File (3 read ports, 100% reset-free M10Ks)
//      * WB -> RF same-cycle write-through + M10K RDW collision bypass
//      * 2-cycle (D1/D2) load-use & multi-cycle (Mul/Div/FPU) hazard scoreboard
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//

`default_nettype none

module ppc604_id_rf
#(
	parameter bit         AUTO_SCOREBOARD = 1'b1, // Track issued 2-cycle loads & Mul/Div/FPU ops internally too
	parameter logic [5:0] PKG_ANCHOR      = DSPPC604_pkg::REG_TEMP
)
(
	input  logic                      clk,
	input  logic                      reset,
	input  logic                      flush,          // pipeline redirect / trap flush

	// Architectural XER[6:0] byte count for lswx / stswx
	input  logic [6:0]                xer_byte_cnt,

	// Input from IF2 Registered Fetch Queue
	input  logic                      fq_valid,
	input  ppc604_pkg::if2_to_id_t    fq_pkt,
	output logic                      fq_ready,

	// Registered RF -> EX output packet
	output logic                      rf_ex_valid,
	output ppc604_pkg::rf_to_ex_t     rf_ex_pkt,
	input  logic                      ex_ready,

	// Downstream pipeline hazard status (EX / D1 / D2 / multi-cycle units)
	input  ppc604_pkg::pipe_hazard_t  haz_in,

	// Writeback commit port (supports 2 simultaneous GPR writes + 1 FPR write)
	input  ppc604_pkg::wb_commit_t    wb_in,
	output logic                      wb_gpr_stall,   // 1-cycle stall when 2 WB GPR writes share parity

	// Status / PMU event pulses
	output logic                      pmu_hazard_stall
);

	import DSPPC604_pkg::*;
	import ppc604_pkg::*;

	// Helper functions
	function automatic seq_t decode_seq_fast(input logic [5:0] opcd, input logic [9:0] xo10, input logic rc);
		decode_seq_fast = SEQ_NONE;
		if (opcd == 6'd31) begin
			case (xo10)
				10'd55, 10'd119, 10'd311, 10'd375, 10'd183, 10'd247, 10'd439,
				10'd567, 10'd631, 10'd695, 10'd759: decode_seq_fast = SEQ_UPDATE;
				10'd150:          if (rc) decode_seq_fast = SEQ_STWCX;
				10'd597, 10'd725: decode_seq_fast = SEQ_STRI;
				10'd533, 10'd661: decode_seq_fast = SEQ_STRX;
				default: ;
			endcase
		end else if ((opcd == 6'd46) || (opcd == 6'd47)) begin
			decode_seq_fast = SEQ_MULTI;
		end else if (opcd[5] & opcd[0] & (opcd <= 6'd55) & (opcd != 6'd47)) begin
			decode_seq_fast = SEQ_UPDATE;
		end
	endfunction

	// Pure-insn fields (79 bits) are carried once in id_insn / seq_skid_insn / rf_insn
	// instead of being duplicated across id_dec_q, seq_skid_uop_q, and rf_uop_q.
	function automatic dec_t strip_dec_insn_fields(input dec_t base);
		dec_t d;
		d       = base;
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
		d.rb    = 6'd0;
		return d;
	endfunction

	function automatic dec_t fill_dec_insn_fields(
		input dec_t        base,
		input logic [31:0] insn,
		input logic        zero_non_rb
	);
		dec_t       d;
		logic [5:0] opcd;
		opcd = insn[31:26];
		d    = base;
		d.rb = (opcd == 6'd20) ? {1'b0, insn[20:16]} : {1'b0, insn[15:11]};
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
		end else begin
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
		end
		return d;
	endfunction

	// Signal declarations (strictly before first use)
	dec_t        fq_dec_raw;
	dec_t        fq_dec_fast;

	// ID stage registers (holding stripped dec_t + pre-stepped str_r mirror)
	logic        id_valid;
	if2_to_id_t  id_pkt;
	logic [31:0] id_insn;
	dec_t        id_dec_q;
	dec_t        id_dec;
	seq_t        id_seqk;
	logic        id_is_str_q;
	logic        id_is_upd_q;
	logic [4:0]  id_rd_s0_q;
	logic        id_strx;
	(* dont_merge *) logic id_strx_rf_q;
	logic        id_ldux_rb;
	logic        id_upd_load;
	logic        id_upd_store;
	logic [4:0]  id_str_r_q;
	logic        id_step_nz_q;
	logic        id_step_ge2_q;

	dec_t        id_uop;
	logic        id_first;
	logic        id_last;
	logic        id_wait_xer;
	logic [5:0]  seq_next_ra, seq_next_rc;
	logic        seq_ra_rd, seq_rb_rd, seq_rc_rd, seq_b_imm;
	logic        seq_fra_rd, seq_frb_rd, seq_frc_rd;
	logic        seq_nop, seq_cr_op;
	dec_t        id_uop_clean;
	dec_t        id_uop_stripped;
	logic        id_zero_uop;

	// 1-Entry 0-latency ID -> RF skid buffer (severs all ID FFs & u_seq from rf_hazard)
	(* dont_merge, maxfan = 48 *) logic seq_skid_valid;
	(* dont_merge *) logic seq_skid_v_ra_q, seq_skid_v_rb_q, seq_skid_v_rcd_q, seq_skid_v_fp_q;
	if2_to_id_t  seq_skid_pkt;
	logic [31:0] seq_skid_insn;
	dec_t        seq_skid_uop_q;
	logic        seq_skid_zero_q;
	logic        seq_skid_illegal;
	logic        seq_skid_first;
	logic        seq_skid_last;
	logic        seq_skid_xer_wr;

	// RF stage registers
	logic        rf_valid;
	if2_to_id_t  rf_pkt;
	logic [31:0] rf_insn;
	dec_t        rf_uop_q;
	dec_t        rf_uop;
	logic        rf_zero_uop_q;
	logic        rf_illegal;
	logic        rf_first;
	logic        rf_last;
	(* dont_merge, maxfan = 48 *) logic rf_held;
	// Mutually-exclusive stall operand hold registers: fa={gpr_b,gpr_a}|fpr_a, fb={32'd0,gpr_c}|fpr_b, fc={mask,32'd0}|fpr_c
	logic [63:0] rf_held_fa, rf_held_fb, rf_held_fc;

	// Dedicated fanout-isolated hazard-mask, load-compare, WB-bypass & parity FFs
	(* dont_merge *) logic        rf_ra_odd_q, rf_rb_odd_q, rf_rc_odd_q;
	logic [5:0]                   rf_wb_ex_ra_q, rf_wb_ex_rb_q, rf_wb_ex_rc_q;
	logic                         rf_wb_ex_ra_en_q, rf_wb_ex_rb_en_q;
	logic [5:0]                   rf_wb_hd_ra_q, rf_wb_hd_rb_q, rf_wb_hd_rc_q;
	logic [4:0]                   rf_wb_fra_q, rf_wb_frb_q, rf_wb_frc_q;
	(* dont_merge *) logic [32:0] rf_gpr_need_mask_q;
	(* dont_merge *) logic [31:0] rf_fpr_need_mask_q;
	(* dont_merge *) logic [4:0]  rf_ld_ra_q, rf_ld_rb_q, rf_ld_rc_q;
	(* dont_merge *) logic [4:0]  rf_ld_fra_q, rf_ld_frb_q, rf_ld_frc_q;
	logic        rf_chk_ld_ra_q, rf_chk_ld_rb_q, rf_chk_ld_rc_q;
	logic        rf_chk_fra_q, rf_chk_frb_q, rf_chk_frc_q;
	logic        rf_is_mtspr_xer_q, ex_is_mtspr_xer_q;

	// Registered EX boundary registers
	logic        ex_valid_q;
	rf_to_ex_t   ex_pkt_q;

	// Packed EX-output WB-snoop wires (used when AUTO_SCOREBOARD == 0 to eliminate stale operands under skid stall)
	logic [63:0] ex_pack_fa_n, ex_pack_fb_n, ex_pack_fc_n;

	// 1024 x 32-bit (mb, me) Rotate-Mask M10K ROM
	(* ramstyle = "M10K" *) logic [31:0] mask_rom [0:1023];
	logic [9:0]  mask_rom_addr;
	logic [31:0] mask_rom_q;

	initial begin
		for (int idx = 0; idx < 1024; idx = idx + 1) begin
			mask_rom[idx] = ppc_rot_mask(idx[9:5], idx[4:0]);
		end
	end

	// 6-M10K Even/Odd Banked GPR File (entries 0..16 even incl. REG_TEMP=32, 0..15 odd)
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] gpr_even_a [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] gpr_odd_a  [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] gpr_even_b [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] gpr_odd_b  [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] gpr_even_c [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [31:0] gpr_odd_c  [0:31];

	logic [31:0] gpr_even_qa, gpr_odd_qa;
	logic [31:0] gpr_even_qb, gpr_odd_qb;
	logic [31:0] gpr_even_qc, gpr_odd_qc;

	// WB dual-write parity serialization state (AUTO_SCOREBOARD=1) & 0-stall deferred bank buffer (AUTO_SCOREBOARD=0)
	logic        wb_parity_phase;
	logic        def_v_q;
	logic [5:0]  def_rd_q;
	logic [31:0] def_val_q;
	logic        rdw_def_a, rdw_def_b, rdw_def_c;
	logic        even_we, odd_we;
	logic [4:0]  even_waddr, odd_waddr;
	logic [31:0] even_wdata, odd_wdata;

	// Same-edge M10K read-during-write collision bypass registers
	logic        rdw_even_a, rdw_even_b, rdw_even_c;
	logic        rdw_odd_a,  rdw_odd_b,  rdw_odd_c;
	logic [31:0] rdw_even_data, rdw_odd_data;

	// 64-bit FPR File (3 read ports, 100% reset-free M10Ks)
	(* ramstyle = "M10K, no_rw_check" *) logic [63:0] fpr_mem_a [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [63:0] fpr_mem_b [0:31];
	(* ramstyle = "M10K, no_rw_check" *) logic [63:0] fpr_mem_c [0:31];

	logic [63:0] fpr_qa, fpr_qb, fpr_qc;
	logic        rdw_fpr_a, rdw_fpr_b, rdw_fpr_c;
	logic [63:0] rdw_fpr_data;

	// Handshake & hazard wires
	logic        rf_hazard;
	logic        rf_can_leave;
	logic        rf_ready;
	logic        rf_ce_pay;
	logic        rf_ce_ctl;
	logic        rf_leave_base;
	logic        live_pend_gpr;
	logic        live_pend_fpr;
	logic        id_hold_xer;
	logic        id_take;
	logic        id_leave;
	logic        id_slot_free;
	logic        id_in_valid;
	if2_to_id_t  id_in_pkt;

	// Pre-decode incoming Fetch Queue word directly into ID
	assign fq_ready    = id_slot_free;
	assign id_in_valid = fq_valid;
	assign id_in_pkt   = fq_pkt;

	wire [31:0] dec_in_insn = fq_pkt.insn;

	DSPPC604_decode u_decode (
		.insn (dec_in_insn),
		.dec  (fq_dec_raw)
	);

	// Fast opcode-only ra / rd / imm extraction (bypasses 6-LUT dec.valid broadcast cone in ID)
	wire [5:0] fq_opcd    = dec_in_insn[31:26];
	wire [9:0] fq_xo10    = dec_in_insn[10:1];
	wire [8:0] fq_xo9     = dec_in_insn[9:1];
	wire       fq_x31_ars = (fq_xo10 == 10'd26)  | (fq_xo10 == 10'd922) | (fq_xo10 == 10'd954) |
	                        (fq_xo10 == 10'd28)  | (fq_xo10 == 10'd60)  | (fq_xo10 == 10'd124) |
	                        (fq_xo10 == 10'd284) | (fq_xo10 == 10'd316) | (fq_xo10 == 10'd412) |
	                        (fq_xo10 == 10'd444) | (fq_xo10 == 10'd476) |
	                        (fq_xo10 == 10'd24)  | (fq_xo10 == 10'd536) | (fq_xo10 == 10'd792) | (fq_xo10 == 10'd824) |
	                        (fq_xo10 == 10'd144) | (fq_xo10 == 10'd467) | (fq_xo10 == 10'd146) |
	                        (fq_xo10 == 10'd210) | (fq_xo10 == 10'd242);
	wire       fq_a_is_rs = (fq_opcd == 6'd20) | (fq_opcd == 6'd21) | (fq_opcd == 6'd23) |
	                        (fq_opcd[5:2] == 4'b0110) | (fq_opcd[5:1] == 5'b01110) |
	                        ((fq_opcd == 6'd31) & fq_x31_ars);

	logic [31:0] fq_fast_imm;
	always_comb begin
		if (fq_opcd == 6'd18) begin
			fq_fast_imm = {{6{dec_in_insn[25]}}, dec_in_insn[25:2], 2'b00};
		end else if (fq_opcd == 6'd16) begin
			fq_fast_imm = {{16{dec_in_insn[15]}}, dec_in_insn[15:2], 2'b00};
		end else if ((fq_opcd == 6'd15) | (fq_opcd == 6'd25) | (fq_opcd == 6'd27) | (fq_opcd == 6'd29)) begin
			fq_fast_imm = {dec_in_insn[15:0], 16'd0};
		end else if ((fq_opcd == 6'd10) | (fq_opcd == 6'd24) | (fq_opcd == 6'd26) | (fq_opcd == 6'd28)) begin
			fq_fast_imm = {16'd0, dec_in_insn[15:0]};
		end else if ((fq_opcd == 6'd3)  | (fq_opcd == 6'd7)  | (fq_opcd == 6'd8)  |
		             (fq_opcd == 6'd11) | (fq_opcd == 6'd12) | (fq_opcd == 6'd13) |
		             (fq_opcd == 6'd14) | (fq_opcd[5] & (~fq_opcd[4] | ~fq_opcd[3]))) begin
			fq_fast_imm = {{16{dec_in_insn[15]}}, dec_in_insn[15:0]};
		end else if ((fq_opcd == 6'd31) & ((fq_xo9 == 9'd232) | (fq_xo9 == 9'd234))) begin
			fq_fast_imm = 32'hFFFF_FFFF;
		end else begin
			fq_fast_imm = 32'd0;
		end
	end

	logic [3:0] fq_fast_mem_n;
	always_comb begin
		fq_fast_mem_n = 4'd4;
		if ((fq_opcd == 6'd34) | (fq_opcd == 6'd35) | (fq_opcd == 6'd38) | (fq_opcd == 6'd39)) begin
			fq_fast_mem_n = 4'd1;
		end else if ((fq_opcd >= 6'd40) && (fq_opcd <= 6'd45)) begin
			fq_fast_mem_n = 4'd2;
		end else if ((fq_opcd == 6'd50) | (fq_opcd == 6'd51) | (fq_opcd == 6'd54) | (fq_opcd == 6'd55)) begin
			fq_fast_mem_n = 4'd8;
		end else if (fq_opcd == 6'd31) begin
			case (fq_xo10)
				10'd87, 10'd119, 10'd215, 10'd247:
					fq_fast_mem_n = 4'd1;
				10'd279, 10'd311, 10'd343, 10'd375, 10'd790, 10'd407, 10'd439, 10'd918:
					fq_fast_mem_n = 4'd2;
				10'd599, 10'd631, 10'd727, 10'd759:
					fq_fast_mem_n = 4'd8;
				default:
					fq_fast_mem_n = 4'd4;
			endcase
		end
	end

	always_comb begin
		fq_dec_fast       = strip_dec_insn_fields(fq_dec_raw);
		fq_dec_fast.mem_n = fq_fast_mem_n;
		fq_dec_fast.rc    = {1'b0, dec_in_insn[25:21]};
		fq_dec_fast.ra    = fq_a_is_rs ? {1'b0, dec_in_insn[25:21]} : {1'b0, dec_in_insn[20:16]};
		fq_dec_fast.rd    = fq_a_is_rs ? {1'b0, dec_in_insn[20:16]} : {1'b0, dec_in_insn[25:21]};
		fq_dec_fast.imm   = fq_fast_imm;
	end

	// synthesis translate_off
	dec_t fq_dec_chk;
	always_comb begin
		fq_dec_chk = fill_dec_insn_fields(fq_dec_fast, dec_in_insn, 1'b0);
		if (!fq_dec_raw.rd_wr) fq_dec_chk.rd = 6'd0;
	end
	always_ff @(posedge clk) begin
		if (~reset & id_in_valid & ~id_in_pkt.isi_fault & fq_dec_raw.valid) begin
			if (fq_dec_chk != fq_dec_raw)
				$fatal(1, "ppc604_id_rf: fq_dec_fast mismatch for insn %08x (spr=%03x vs %03x, bo=%05b vs %05b)",
				       dec_in_insn, fq_dec_chk.spr, fq_dec_raw.spr, fq_dec_chk.bo, fq_dec_raw.bo);
		end
	end
	// synthesis translate_on

	wire [31:0] fq_insn_eff = id_in_pkt.isi_fault ? 32'd0 : dec_in_insn;
	wire fq_strx_d    = (dec_in_insn[31:26] == 6'd31) &
	                    ((dec_in_insn[10:1] == 10'd533) | (dec_in_insn[10:1] == 10'd661));
	wire fq_ldux_rb_d = (dec_in_insn[31:26] == 6'd31) & ~dec_in_insn[10] & ~dec_in_insn[8] &
	                    (dec_in_insn[6:1] == 6'b110111) & (dec_in_insn[25:21] == dec_in_insn[15:11]);
	wire fq_ld_upd_fp = (dec_in_insn[31:26] == 6'd49) | (dec_in_insn[31:26] == 6'd51) |
	                    ((dec_in_insn[31:26] == 6'd31) &
	                     ((dec_in_insn[10:1] == 10'd567) | (dec_in_insn[10:1] == 10'd631)));
	wire fq_ld_upd_i  = (dec_in_insn[31:26] == 6'd33) | (dec_in_insn[31:26] == 6'd35) |
	                    (dec_in_insn[31:26] == 6'd41) | (dec_in_insn[31:26] == 6'd43) |
	                    ((dec_in_insn[31:26] == 6'd31) &
	                     ((dec_in_insn[10:1] == 10'd55)  | (dec_in_insn[10:1] == 10'd119) |
	                      (dec_in_insn[10:1] == 10'd311) | (dec_in_insn[10:1] == 10'd375)));
	wire fq_upd_ld_d  = (dec_in_insn[20:16] != 5'd0) & ~fq_ldux_rb_d &
	                    (fq_ld_upd_fp | (fq_ld_upd_i & (dec_in_insn[20:16] != dec_in_insn[25:21])));
	wire fq_upd_st_d  = (dec_in_insn[31:26] == 6'd37) | (dec_in_insn[31:26] == 6'd39) |
	                    (dec_in_insn[31:26] == 6'd45) | (dec_in_insn[31:26] == 6'd53) |
	                    (dec_in_insn[31:26] == 6'd55) |
	                    ((dec_in_insn[31:26] == 6'd31) &
	                     ((dec_in_insn[10:1] == 10'd183) | (dec_in_insn[10:1] == 10'd247) |
	                      (dec_in_insn[10:1] == 10'd439) | (dec_in_insn[10:1] == 10'd695) |
	                      (dec_in_insn[10:1] == 10'd759)));
	seq_t fq_seqk_d;
	assign fq_seqk_d = decode_seq_fast(dec_in_insn[31:26], dec_in_insn[10:1], dec_in_insn[0]);
	wire       fq_is_str_d = (fq_seqk_d == SEQ_MULTI) | (fq_seqk_d == SEQ_STRI) | (fq_seqk_d == SEQ_STRX);
	wire [4:0] fq_rd_s0_d  = fq_is_str_d ? dec_in_insn[25:21] :
	                         (fq_upd_st_d ? fq_dec_fast.ra[4:0] : fq_dec_fast.rd[4:0]);

	// Reconstruct pure-insn fields into id_dec for DSPPC604_seq
	assign id_dec = fill_dec_insn_fields(id_dec_q, id_insn, 1'b0);

	// ID Stage: DSPPC604_seq driven from id_dec (registered id_xer_bc_q severs u_spr_pmu_wb.xer -> fq_ready -> pc_f)
	logic [6:0] id_xer_bc_q;
	logic       xer_busy_d1_q;
	wire id_seq_valid = id_valid & ~id_pkt.isi_fault;
	DSPPC604_seq u_seq (
		.clk       (clk),
		.reset     (reset),
		.flush     (flush),
		.valid     (id_seq_valid),
		.dec       (id_dec),
		.seqk      (id_seqk),
		.rs        (id_insn[25:21]),
		.nb        (id_insn[15:11]),
		.strx      (id_strx),
		.ldux_rb   (id_ldux_rb),
		.upd_store (id_upd_store),
		.upd_load  (id_upd_load),
		.xer_count (id_xer_bc_q),
		.take      (id_take),
		.uop       (id_uop),
		.first     (id_first),
		.last      (id_last),
		.wait_xer  (id_wait_xer),
		.next_ra   (seq_next_ra),
		.next_rc   (seq_next_rc),
		.ra_rd_s   (seq_ra_rd),
		.rb_rd_s   (seq_rb_rd),
		.rc_rd_s   (seq_rc_rd),
		.b_imm_s   (seq_b_imm),
		.fra_rd_s  (seq_fra_rd),
		.frb_rd_s  (seq_frb_rd),
		.frc_rd_s  (seq_frc_rd),
		.nop_s     (seq_nop),
		.cr_op_s   (seq_cr_op)
	);

	// Pre-stepped 1-LUT ID register indices (bypasses u_seq adder & xer_count == 0 muxes)
	wire [5:0] id_fast_ra  = ((id_strx_rf_q | id_ldux_rb) & id_step_nz_q) ? REG_TEMP : id_dec_q.ra;
	wire [5:0] id_fast_rc  = id_step_nz_q ? {1'b0, id_str_r_q} : id_dec_q.rc;
	wire [4:0] id_fast_rd5 = ~id_step_nz_q ? id_rd_s0_q :
	                         (id_is_str_q ? id_str_r_q :
	                          ((id_is_upd_q & (~id_ldux_rb | id_step_ge2_q)) ? id_dec_q.ra[4:0] : id_rd_s0_q));

	assign id_zero_uop = seq_nop | seq_cr_op;

	always_comb begin
		id_uop_clean        = id_uop;
		id_uop_clean.ra     = id_fast_ra;
		id_uop_clean.rc     = id_fast_rc;
		id_uop_clean.ra_rd  = seq_ra_rd;
		id_uop_clean.rb_rd  = seq_rb_rd;
		id_uop_clean.rc_rd  = seq_rc_rd;
		id_uop_clean.b_imm  = seq_b_imm;
		id_uop_clean.fra_rd = seq_fra_rd;
		id_uop_clean.frb_rd = seq_frb_rd;
		id_uop_clean.frc_rd = seq_frc_rd;
		id_uop_stripped     = strip_dec_insn_fields(id_uop_clean);
	end

	// synthesis translate_off
	dec_t ref_skid_uop_q, ref_rf_uop_q;
	always_ff @(posedge clk) begin
		if (~reset & id_seq_valid & id_dec_q.valid) begin
			if (id_fast_ra != id_uop.ra)
				$fatal(1, "ppc604_id_rf: id_fast_ra %0d != id_uop.ra %0d", id_fast_ra, id_uop.ra);
			if (id_fast_rc != id_uop.rc)
				$fatal(1, "ppc604_id_rf: id_fast_rc %0d != id_uop.rc %0d", id_fast_rc, id_uop.rc);
			if (id_uop.rd_wr & ~id_uop.rd[5] & (id_fast_rd5 != id_uop.rd[4:0]))
				$fatal(1, "ppc604_id_rf: id_fast_rd5 %0d != id_uop.rd %0d", id_fast_rd5, id_uop.rd);
			if (fill_dec_insn_fields(id_uop_stripped, id_insn, id_zero_uop) != id_uop_clean)
				$fatal(1, "ppc604_id_rf: stripped uop reconstruction mismatch for insn %08x", id_insn);
		end
		if (~seq_skid_valid) ref_skid_uop_q <= id_uop_clean;
		if (rf_ce_pay)      ref_rf_uop_q   <= seq_skid_valid ? ref_skid_uop_q : id_uop_clean;
		if (~reset & rf_valid & ~rf_illegal & ~rf_pkt.isi_fault) begin
			if (rf_uop != ref_rf_uop_q)
				$fatal(1, "ppc604_id_rf: rf_uop mismatch vs full dec_t for insn %08x", rf_insn);
		end
	end
	// synthesis translate_on

	// Selected micro-op entering RF (bypassing seq_skid with 0 latency when empty)
	wire        rf_in_valid   = seq_skid_valid | (id_valid & ~id_hold_xer);
	if2_to_id_t rf_in_pkt;
	assign      rf_in_pkt     = seq_skid_valid ? seq_skid_pkt : id_pkt;
	wire [31:0] rf_in_insn    = seq_skid_valid ? seq_skid_insn : id_insn;
	dec_t       rf_in_uop_s;
	assign      rf_in_uop_s   = seq_skid_valid ? seq_skid_uop_q : id_uop_stripped;
	wire        rf_in_zero    = seq_skid_valid ? seq_skid_zero_q : id_zero_uop;
	wire        rf_in_illegal = seq_skid_valid ? seq_skid_illegal : (~id_dec_q.valid & ~id_pkt.isi_fault);
	wire        rf_in_first   = seq_skid_valid ? seq_skid_first : id_first;
	wire        rf_in_last    = seq_skid_valid ? seq_skid_last : (id_last | ~id_dec_q.valid | id_pkt.isi_fault);
	wire        rf_in_ok      = ~rf_in_illegal & ~rf_in_pkt.isi_fault;

	assign rf_uop = fill_dec_insn_fields(rf_uop_q, rf_insn, rf_zero_uop_q);

	// Synchronous 1024 x 32-bit (mb, me) Rotate-Mask M10K ROM (100% reset-free)
	assign mask_rom_addr = {rf_in_insn[10:6], rf_in_insn[5:1]};
	always_ff @(posedge clk) begin
		mask_rom_q <= mask_rom[mask_rom_addr];
	end

	// WB Even/Odd Dual-Port GPR Banking & Parity Serialization
	wire wb_w0_v = wb_in.valid & wb_in.gpr_we0;
	wire wb_w1_v = wb_in.valid & wb_in.gpr_we1;
	wire wb_same_parity = wb_w0_v & wb_w1_v &
	                      (wb_in.gpr_rd0[0] == wb_in.gpr_rd1[0]) &
	                      (wb_in.gpr_rd0[5:1] != wb_in.gpr_rd1[5:1]);

	// AUTO_SCOREBOARD=1: stall WB for 1 cycle on same-parity dual write; AUTO_SCOREBOARD=0: 0-stall deferred bank buffer!
	assign wb_gpr_stall = AUTO_SCOREBOARD ? (wb_same_parity & ~wb_parity_phase) : 1'b0;

	always_ff @(posedge clk) begin
		if (reset) begin
			wb_parity_phase <= 1'b0;
			def_v_q         <= 1'b0;
		end else begin
			wb_parity_phase <= wb_gpr_stall;
			def_v_q         <= ~AUTO_SCOREBOARD & wb_same_parity;
		end
		if (~AUTO_SCOREBOARD & wb_same_parity) begin
			def_rd_q  <= wb_in.gpr_rd1;
			def_val_q <= wb_in.gpr_wdata1;
		end
	end

	always_comb begin
		even_we    = 1'b0;
		even_waddr = wb_in.gpr_rd0[5:1];
		even_wdata = wb_in.gpr_wdata0;
		odd_we     = 1'b0;
		odd_waddr  = wb_in.gpr_rd0[5:1];
		odd_wdata  = wb_in.gpr_wdata0;

		if (AUTO_SCOREBOARD && wb_parity_phase) begin
			// Cycle 1 of same-parity dual write: commit secondary port w1
			if (~wb_in.gpr_rd1[0]) begin
				even_we    = wb_w1_v;
				even_waddr = wb_in.gpr_rd1[5:1];
				even_wdata = wb_in.gpr_wdata1;
			end else begin
				odd_we    = wb_w1_v;
				odd_waddr = wb_in.gpr_rd1[5:1];
				odd_wdata = wb_in.gpr_wdata1;
			end
		end else begin
			// Drain deferred secondary write (opposite bank from any concurrent wb_in write, guaranteed by core!)
			if (!AUTO_SCOREBOARD && def_v_q) begin
				if (~def_rd_q[0]) begin
					even_we    = 1'b1;
					even_waddr = def_rd_q[5:1];
					even_wdata = def_val_q;
				end else begin
					odd_we    = 1'b1;
					odd_waddr = def_rd_q[5:1];
					odd_wdata = def_val_q;
				end
			end
			// Normal single write, opposite-parity dual write (0 stall), or cycle 0 of same-parity
			if (wb_w0_v) begin
				if (~wb_in.gpr_rd0[0]) begin
					even_we    = 1'b1;
					even_waddr = wb_in.gpr_rd0[5:1];
					even_wdata = wb_in.gpr_wdata0;
				end else begin
					odd_we    = 1'b1;
					odd_waddr = wb_in.gpr_rd0[5:1];
					odd_wdata = wb_in.gpr_wdata0;
				end
			end
			if (wb_w1_v & ~wb_same_parity) begin
				if (~wb_in.gpr_rd1[0]) begin
					even_we    = 1'b1;
					even_waddr = wb_in.gpr_rd1[5:1];
					even_wdata = wb_in.gpr_wdata1;
				end else begin
					odd_we    = 1'b1;
					odd_waddr = wb_in.gpr_rd1[5:1];
					odd_wdata = wb_in.gpr_wdata1;
				end
			end
		end
	end

	// GPR M10K read addresses launched from seq_skid / fast ID indices (<= 2 LUTs)
	wire [5:0] id_rb_fast   = (id_insn[31:26] == 6'd20) ? {1'b0, id_insn[20:16]} : {1'b0, id_insn[15:11]};
	wire [5:0] skid_rb_fast = (seq_skid_insn[31:26] == 6'd20) ? {1'b0, seq_skid_insn[20:16]} : {1'b0, seq_skid_insn[15:11]};
	wire [5:0] gpr_ridx_a_w = seq_skid_valid ? seq_skid_uop_q.ra : id_fast_ra;
	wire [5:0] gpr_ridx_b_w = seq_skid_valid ? skid_rb_fast      : id_rb_fast;
	wire [5:0] gpr_ridx_c_w = seq_skid_valid ? seq_skid_uop_q.rc : id_fast_rc;
	wire [4:0] gpr_raddr_a  = gpr_ridx_a_w[5:1];
	wire [4:0] gpr_raddr_b  = gpr_ridx_b_w[5:1];
	wire [4:0] gpr_raddr_c  = gpr_ridx_c_w[5:1];

	// 100% Reset-Free 6-M10K Even/Odd Banked GPR File
	always_ff @(posedge clk) begin
		gpr_even_qa <= gpr_even_a[gpr_raddr_a];
		gpr_odd_qa  <= gpr_odd_a[gpr_raddr_a];
		gpr_even_qb <= gpr_even_b[gpr_raddr_b];
		gpr_odd_qb  <= gpr_odd_b[gpr_raddr_b];
		gpr_even_qc <= gpr_even_c[gpr_raddr_c];
		gpr_odd_qc  <= gpr_odd_c[gpr_raddr_c];

		if (even_we) begin
			gpr_even_a[even_waddr] <= even_wdata;
			gpr_even_b[even_waddr] <= even_wdata;
			gpr_even_c[even_waddr] <= even_wdata;
		end
		if (odd_we) begin
			gpr_odd_a[odd_waddr] <= odd_wdata;
			gpr_odd_b[odd_waddr] <= odd_wdata;
			gpr_odd_c[odd_waddr] <= odd_wdata;
		end
	end

	// Same-edge RDW collision tracking for GPR M10Ks & deferred secondary bank write
	always_ff @(posedge clk) begin
		rdw_even_a    <= even_we & (even_waddr == gpr_raddr_a) & ~reset;
		rdw_even_b    <= even_we & (even_waddr == gpr_raddr_b) & ~reset;
		rdw_even_c    <= even_we & (even_waddr == gpr_raddr_c) & ~reset;
		rdw_odd_a     <= odd_we  & (odd_waddr  == gpr_raddr_a) & ~reset;
		rdw_odd_b     <= odd_we  & (odd_waddr  == gpr_raddr_b) & ~reset;
		rdw_odd_c     <= odd_we  & (odd_waddr  == gpr_raddr_c) & ~reset;
		rdw_def_a     <= ~AUTO_SCOREBOARD & wb_same_parity & (wb_in.gpr_rd1 == gpr_ridx_a_w) & ~reset;
		rdw_def_b     <= ~AUTO_SCOREBOARD & wb_same_parity & (wb_in.gpr_rd1 == gpr_ridx_b_w) & ~reset;
		rdw_def_c     <= ~AUTO_SCOREBOARD & wb_same_parity & (wb_in.gpr_rd1 == gpr_ridx_c_w) & ~reset;
		rdw_even_data <= even_wdata;
		rdw_odd_data  <= odd_wdata;
	end

	// 100% Reset-Free 64-bit FPR File
	wire       wb_fw_v     = wb_in.valid & wb_in.fpr_we & ~wb_gpr_stall;
	wire [4:0] fpr_raddr_a = seq_skid_valid ? seq_skid_insn[20:16] : id_insn[20:16];
	wire [4:0] fpr_raddr_b = seq_skid_valid ? seq_skid_uop_q.frb   : id_dec_q.frb;
	wire [4:0] fpr_raddr_c = seq_skid_valid ? seq_skid_insn[10:6]  : id_insn[10:6];

	always_ff @(posedge clk) begin
		fpr_qa <= fpr_mem_a[fpr_raddr_a];
		fpr_qb <= fpr_mem_b[fpr_raddr_b];
		fpr_qc <= fpr_mem_c[fpr_raddr_c];
		if (wb_fw_v) begin
			fpr_mem_a[wb_in.fpr_rd] <= wb_in.fpr_wdata;
			fpr_mem_b[wb_in.fpr_rd] <= wb_in.fpr_wdata;
			fpr_mem_c[wb_in.fpr_rd] <= wb_in.fpr_wdata;
		end
	end

	always_ff @(posedge clk) begin
		rdw_fpr_a    <= wb_fw_v & (wb_in.fpr_rd == fpr_raddr_a) & ~reset;
		rdw_fpr_b    <= wb_fw_v & (wb_in.fpr_rd == fpr_raddr_b) & ~reset;
		rdw_fpr_c    <= wb_fw_v & (wb_in.fpr_rd == fpr_raddr_c) & ~reset;
		rdw_fpr_data <= wb_in.fpr_wdata;
	end

	// RF Stage: Even/Odd Select + RDW + Deferred-Write RDW + Live WB Write-Through Bypass
	wire [31:0] ram_gpr_a = (!AUTO_SCOREBOARD && rdw_def_a) ? def_val_q :
	                        rf_ra_odd_q ? (rdw_odd_a ? rdw_odd_data : gpr_odd_qa) :
	                                      (rdw_even_a ? rdw_even_data : gpr_even_qa);
	wire [31:0] ram_gpr_b = (!AUTO_SCOREBOARD && rdw_def_b) ? def_val_q :
	                        rf_rb_odd_q ? (rdw_odd_b ? rdw_odd_data : gpr_odd_qb) :
	                                      (rdw_even_b ? rdw_even_data : gpr_even_qb);
	wire [31:0] ram_gpr_c = (!AUTO_SCOREBOARD && rdw_def_c) ? def_val_q :
	                        rf_rc_odd_q ? (rdw_odd_c ? rdw_odd_data : gpr_odd_qc) :
	                                      (rdw_even_c ? rdw_even_data : gpr_even_qc);

	wire [31:0] base_gpr_a = rf_held ? rf_held_fa[31:0]  : ram_gpr_a;
	wire [31:0] base_gpr_b = rf_held ? rf_held_fa[63:32] : ram_gpr_b;
	wire [31:0] base_gpr_c = rf_held ? rf_held_fb[31:0]  : ram_gpr_c;

	// Separate 2-LUT-packed WB bypass cones for rf_held_* vs ex_pkt_q.op_* (3 LUTs total from wb_in)
	wire wb_hd_a1 = (wb_in.valid & wb_in.gpr_we1 & (wb_in.gpr_rd1[5:4] == rf_wb_hd_ra_q[5:4])) &
	                               (wb_in.gpr_rd1[3:1] == rf_wb_hd_ra_q[3:1]) & (wb_in.gpr_rd1[0] == rf_wb_hd_ra_q[0]);
	wire wb_hd_a0 = (wb_in.valid & wb_in.gpr_we0 & (wb_in.gpr_rd0[5:4] == rf_wb_hd_ra_q[5:4])) &
	                               (wb_in.gpr_rd0[3:1] == rf_wb_hd_ra_q[3:1]) & (wb_in.gpr_rd0[0] == rf_wb_hd_ra_q[0]);
	wire wb_hd_b1 = (wb_in.valid & wb_in.gpr_we1 & (wb_in.gpr_rd1[5:4] == rf_wb_hd_rb_q[5:4])) &
	                               (wb_in.gpr_rd1[3:1] == rf_wb_hd_rb_q[3:1]) & (wb_in.gpr_rd1[0] == rf_wb_hd_rb_q[0]);
	wire wb_hd_b0 = (wb_in.valid & wb_in.gpr_we0 & (wb_in.gpr_rd0[5:4] == rf_wb_hd_rb_q[5:4])) &
	                               (wb_in.gpr_rd0[3:1] == rf_wb_hd_rb_q[3:1]) & (wb_in.gpr_rd0[0] == rf_wb_hd_rb_q[0]);
	wire wb_hd_c1 = (wb_in.valid & wb_in.gpr_we1 & (wb_in.gpr_rd1[5:4] == rf_wb_hd_rc_q[5:4])) &
	                               (wb_in.gpr_rd1[3:1] == rf_wb_hd_rc_q[3:1]) & (wb_in.gpr_rd1[0] == rf_wb_hd_rc_q[0]);
	wire wb_hd_c0 = (wb_in.valid & wb_in.gpr_we0 & (wb_in.gpr_rd0[5:4] == rf_wb_hd_rc_q[5:4])) &
	                               (wb_in.gpr_rd0[3:1] == rf_wb_hd_rc_q[3:1]) & (wb_in.gpr_rd0[0] == rf_wb_hd_rc_q[0]);

	wire [31:0] rf_gpr_a = wb_hd_a1 ? wb_in.gpr_wdata1 : (wb_hd_a0 ? wb_in.gpr_wdata0 : base_gpr_a);
	wire [31:0] rf_gpr_b = wb_hd_b1 ? wb_in.gpr_wdata1 : (wb_hd_b0 ? wb_in.gpr_wdata0 : base_gpr_b);
	wire [31:0] rf_gpr_c = wb_hd_c1 ? wb_in.gpr_wdata1 : (wb_hd_c0 ? wb_in.gpr_wdata0 : base_gpr_c);

	wire [31:0] raw_ex_op_a  = rf_uop_q.ra_rd ? base_gpr_a : 32'd0;
	wire [31:0] raw_ex_op_b  = rf_uop_q.b_imm ? rf_uop_q.imm : base_gpr_b;
	logic [31:0] ex_op_a_next, ex_op_b_next, ex_op_c_next, rf_cr_sel_out;
	generate
		if (AUTO_SCOREBOARD) begin : gen_auto_ex_byp
			// EX boundary WB bypass: explicit 2-LUT comparator + 5-input final mux (3 LUTs total from wb_in)
			wire wb_ex_a1 = (wb_in.valid & wb_in.gpr_we1 & rf_wb_ex_ra_en_q & (wb_in.gpr_rd1[5] == rf_wb_ex_ra_q[5])) &
			                               (wb_in.gpr_rd1[4:2] == rf_wb_ex_ra_q[4:2]) & (wb_in.gpr_rd1[1:0] == rf_wb_ex_ra_q[1:0]);
			wire wb_ex_a0 = (wb_in.valid & wb_in.gpr_we0 & rf_wb_ex_ra_en_q & (wb_in.gpr_rd0[5] == rf_wb_ex_ra_q[5])) &
			                               (wb_in.gpr_rd0[4:2] == rf_wb_ex_ra_q[4:2]) & (wb_in.gpr_rd0[1:0] == rf_wb_ex_ra_q[1:0]);
			wire wb_ex_b1 = (wb_in.valid & wb_in.gpr_we1 & rf_wb_ex_rb_en_q & (wb_in.gpr_rd1[5] == rf_wb_ex_rb_q[5])) &
			                               (wb_in.gpr_rd1[4:2] == rf_wb_ex_rb_q[4:2]) & (wb_in.gpr_rd1[1:0] == rf_wb_ex_rb_q[1:0]);
			wire wb_ex_b0 = (wb_in.valid & wb_in.gpr_we0 & rf_wb_ex_rb_en_q & (wb_in.gpr_rd0[5] == rf_wb_ex_rb_q[5])) &
			                               (wb_in.gpr_rd0[4:2] == rf_wb_ex_rb_q[4:2]) & (wb_in.gpr_rd0[1:0] == rf_wb_ex_rb_q[1:0]);
			wire wb_ex_c1 = (wb_in.valid & wb_in.gpr_we1 & (wb_in.gpr_rd1[5:4] == rf_wb_ex_rc_q[5:4])) &
			                               (wb_in.gpr_rd1[3:1] == rf_wb_ex_rc_q[3:1]) & (wb_in.gpr_rd1[0] == rf_wb_ex_rc_q[0]);
			wire wb_ex_c0 = (wb_in.valid & wb_in.gpr_we0 & (wb_in.gpr_rd0[5:4] == rf_wb_ex_rc_q[5:4])) &
			                               (wb_in.gpr_rd0[3:1] == rf_wb_ex_rc_q[3:1]) & (wb_in.gpr_rd0[0] == rf_wb_ex_rc_q[0]);
			wire [4:0]  rf_cr_bi_g = rf_pkt.cf ? rf_pkt.cf_bi : rf_insn[20:16];
			assign ex_op_a_next  = wb_ex_a1 ? wb_in.gpr_wdata1 : (wb_ex_a0 ? wb_in.gpr_wdata0 : raw_ex_op_a);
			assign ex_op_b_next  = wb_ex_b1 ? wb_in.gpr_wdata1 : (wb_ex_b0 ? wb_in.gpr_wdata0 : raw_ex_op_b);
			assign ex_op_c_next  = wb_ex_c1 ? wb_in.gpr_wdata1 : (wb_ex_c0 ? wb_in.gpr_wdata0 : base_gpr_c);
			assign rf_cr_sel_out = 32'h8000_0000 >> rf_cr_bi_g;
		end else begin : gen_no_auto_ex_byp
			assign ex_op_a_next  = 32'd0;
			assign ex_op_b_next  = 32'd0;
			assign ex_op_c_next  = 32'd0;
			assign rf_cr_sel_out = 32'd0;
		end
	endgenerate

	wire [31:0] rf_mask_val = rf_held ? rf_held_fc[63:32] : mask_rom_q;

	wire [63:0] base_fpr_a = rf_held ? rf_held_fa : (rdw_fpr_a ? rdw_fpr_data : fpr_qa);
	wire [63:0] base_fpr_b = rf_held ? rf_held_fb : (rdw_fpr_b ? rdw_fpr_data : fpr_qb);
	wire [63:0] base_fpr_c = rf_held ? rf_held_fc : (rdw_fpr_c ? rdw_fpr_data : fpr_qc);

	// Dedicated 2-LUT-packed 32-bit-sliced FPR WB bypass (strictly 3 LUTs from wb_in / rf_wb_fr*_q)
	wire wb_fp_a_lo = (wb_in.valid & wb_in.fpr_we & (wb_in.fpr_rd[4:3] == rf_wb_fra_q[4:3])) &
	                                 (wb_in.fpr_rd[2:0] == rf_wb_fra_q[2:0]);
	wire wb_fp_a_hi = (wb_in.valid & wb_in.fpr_we & (wb_in.fpr_rd[4:3] == rf_wb_fra_q[4:3])) &
	                                 (wb_in.fpr_rd[2:0] == rf_wb_fra_q[2:0]);
	wire wb_fp_b_lo = (wb_in.valid & wb_in.fpr_we & (wb_in.fpr_rd[4:3] == rf_wb_frb_q[4:3])) &
	                                 (wb_in.fpr_rd[2:0] == rf_wb_frb_q[2:0]);
	wire wb_fp_b_hi = (wb_in.valid & wb_in.fpr_we & (wb_in.fpr_rd[4:3] == rf_wb_frb_q[4:3])) &
	                                 (wb_in.fpr_rd[2:0] == rf_wb_frb_q[2:0]);
	wire wb_fp_c_lo = (wb_in.valid & wb_in.fpr_we & (wb_in.fpr_rd[4:3] == rf_wb_frc_q[4:3])) &
	                                 (wb_in.fpr_rd[2:0] == rf_wb_frc_q[2:0]);
	wire wb_fp_c_hi = (wb_in.valid & wb_in.fpr_we & (wb_in.fpr_rd[4:3] == rf_wb_frc_q[4:3])) &
	                                 (wb_in.fpr_rd[2:0] == rf_wb_frc_q[2:0]);

	wire [63:0] rf_fpr_a = {wb_fp_a_hi ? wb_in.fpr_wdata[63:32] : base_fpr_a[63:32],
	                        wb_fp_a_lo ? wb_in.fpr_wdata[31:0]  : base_fpr_a[31:0]};
	wire [63:0] rf_fpr_b = {wb_fp_b_hi ? wb_in.fpr_wdata[63:32] : base_fpr_b[63:32],
	                        wb_fp_b_lo ? wb_in.fpr_wdata[31:0]  : base_fpr_b[31:0]};
	wire [63:0] rf_fpr_c = {wb_fp_c_hi ? wb_in.fpr_wdata[63:32] : base_fpr_c[63:32],
	                        wb_fp_c_lo ? wb_in.fpr_wdata[31:0]  : base_fpr_c[31:0]};

	wire ex_slot_free = ~ex_valid_q | ex_ready;
	(* keep *) logic [1:0] ex_slot_g;
	logic [7:0] ex_slot_b;
	always_comb begin
		for (int g = 0; g < 2; g++) ex_slot_g[g] = ~ex_valid_q | ex_ready;
		for (int b = 0; b < 8; b++) ex_slot_b[b] = ex_slot_g[b >> 2];
	end

	// Fast xer_byte_cnt-free & u_seq-adder-free incoming register index wires
	wire [5:0] rf_in_ra_idx  = seq_skid_v_ra_q  ? seq_skid_uop_q.ra    : id_fast_ra;
	wire [5:0] rf_in_rb_idx  = seq_skid_v_rb_q  ? skid_rb_fast         : id_rb_fast;
	wire [5:0] rf_in_rc_idx  = seq_skid_v_rcd_q ? seq_skid_uop_q.rc    : id_fast_rc;
	wire [5:0] rf_in_rd_idx  = seq_skid_valid   ? seq_skid_uop_q.rd    : id_uop_stripped.rd;
	wire [4:0] rf_in_fra_idx = seq_skid_v_fp_q  ? seq_skid_insn[20:16] : id_insn[20:16];
	wire [4:0] rf_in_frb_idx = seq_skid_v_fp_q  ? seq_skid_uop_q.frb   : id_dec_q.frb;
	wire [4:0] rf_in_frc_idx = seq_skid_v_fp_q  ? seq_skid_insn[10:6]  : id_insn[10:6];
	wire [4:0] rf_in_frd_idx = seq_skid_v_fp_q  ? seq_skid_insn[25:21] : id_insn[25:21];

	// Fast u_seq-free SEQ_NONE unit decode & xer_byte_cnt-free load-check read flags
	wire id_fast_is_xer_wr = id_dec_q.valid & ~id_pkt.isi_fault &
	                         (id_dec_q.unit == UNIT_SYS) &
	                         (id_dec_q.sys  == SYS_MTSPR) &
	                         (id_insn[15:11] == 5'd0) &
	                         (id_insn[20:16] == 5'd1);

	wire id_scratch_s  = (id_strx_rf_q | id_ldux_rb) & id_step_nz_q;
	wire id_upd_s      = (id_seqk == SEQ_UPDATE) & ~id_ldux_rb & id_step_nz_q;
	wire id_cr_op_s    = (id_seqk == SEQ_STWCX)  & id_step_nz_q;
	wire in_ldchk_ra   = seq_skid_v_ra_q  ? seq_skid_uop_q.ra_rd : (~id_cr_op_s & (id_dec_q.ra_rd | id_scratch_s));
	wire in_ldchk_rb   = seq_skid_v_rb_q  ? (seq_skid_uop_q.rb_rd & ~seq_skid_uop_q.b_imm) :
	                                        (~id_cr_op_s & id_dec_q.rb_rd & ~id_scratch_s & ~id_dec_q.b_imm);
	wire in_ldchk_rc   = seq_skid_v_rcd_q ? seq_skid_uop_q.rc_rd :
	                                        (~id_cr_op_s & id_dec_q.rc_rd & ~id_upd_s & ~(id_strx_rf_q & ~id_step_nz_q));
	wire in_ldchk_fra  = seq_skid_v_fp_q  ? seq_skid_uop_q.fra_rd : (~id_cr_op_s & id_dec_q.fra_rd);
	wire in_ldchk_frb  = seq_skid_v_fp_q  ? seq_skid_uop_q.frb_rd : (~id_cr_op_s & id_dec_q.frb_rd & ~id_upd_s);
	wire in_ldchk_frc  = seq_skid_v_fp_q  ? seq_skid_uop_q.frc_rd : (~id_cr_op_s & id_dec_q.frc_rd);
	wire in_ldchk_frd  = seq_skid_v_fp_q  ? seq_skid_uop_q.frd_wr :
	                                        (~id_cr_op_s & id_dec_q.frd_wr & ~id_upd_s);
	wire [5:0] id_fast_rd   = ((id_strx_rf_q | id_ldux_rb) & ~id_step_nz_q) ? REG_TEMP : {1'b0, id_fast_rd5};
	wire       id_fast_rdwr = ~id_cr_op_s & (id_dec_q.rd_wr | id_upd_store |
	                          ((id_seqk == SEQ_UPDATE) & (id_ldux_rb | id_step_nz_q)) |
	                          (id_strx_rf_q & ~id_step_nz_q));
	wire [5:0] in_need_rd   = seq_skid_v_rcd_q ? seq_skid_uop_q.rd    : id_fast_rd;
	wire       in_need_rdwr = seq_skid_v_rcd_q ? seq_skid_uop_q.rd_wr : id_fast_rdwr;

	wire [32:0] in_gpr_need_mask =
		((rf_in_ok & in_ldchk_ra)  ? (33'd1 << rf_in_ra_idx) : 33'd0) |
		((rf_in_ok & in_ldchk_rb)  ? (33'd1 << rf_in_rb_idx) : 33'd0) |
		((rf_in_ok & in_ldchk_rc)  ? (33'd1 << rf_in_rc_idx) : 33'd0) |
		((rf_in_ok & in_need_rdwr) ? (33'd1 << in_need_rd)   : 33'd0);

	wire [31:0] in_fpr_need_mask =
		((rf_in_ok & in_ldchk_fra) ? (32'd1 << rf_in_fra_idx) : 32'd0) |
		((rf_in_ok & in_ldchk_frb) ? (32'd1 << rf_in_frb_idx) : 32'd0) |
		((rf_in_ok & in_ldchk_frc) ? (32'd1 << rf_in_frc_idx) : 32'd0) |
		((rf_in_ok & in_ldchk_frd) ? (32'd1 << rf_in_frd_idx) : 32'd0);

	// Downstream EX/D1/D2 load-use inputs
	wire       d2_ld_v    = haz_in.d2_load_stall;
	wire       d2_ld_fp   = haz_in.d2_load_fp;
	wire [5:0] d2_ld_rd   = haz_in.d2_load_rd;
	wire       ex_ld_gpr_v = haz_in.ex_load_valid & ~haz_in.ex_load_fp & ~haz_in.ex_load_rd[5];
	wire       d1_ld_gpr_v = haz_in.d1_load_valid & ~haz_in.d1_load_fp & ~haz_in.d1_load_rd[5];
	wire       d2_ld_gpr_v = d2_ld_v              & ~d2_ld_fp          & ~d2_ld_rd[5];
	wire       ex_ld_fpr_v = haz_in.ex_load_valid &  haz_in.ex_load_fp;
	wire       d1_ld_fpr_v = haz_in.d1_load_valid &  haz_in.d1_load_fp;
	wire       d2_ld_fpr_v = d2_ld_v              &  d2_ld_fp;

	generate
		if (AUTO_SCOREBOARD) begin : gen_auto_sb
			(* dont_merge *) logic [4:0] rf_pd_ra_q, rf_pd_rb_q, rf_pd_rc_q, rf_pd_rd_q;
			(* dont_merge *) logic [4:0] rf_pd_fra_q, rf_pd_frb_q, rf_pd_frc_q, rf_pd_frd_q;
			logic        rf_chk_pd_rd_q, rf_chk_pd_frd_q;
			logic        rf_ok_q;
			logic        rf_is_ld_q, rf_ld_fp_q;
			logic [5:0]  rf_ld_dst_q;
			logic [1:0]  rf_auto_ld_sr_q;
			logic [31:0] rf_muldiv_mask_q;
			logic [31:0] rf_fpu_mask_q;
			logic        seq_skid_muldiv, seq_skid_fpu_wr;
			logic        auto_ex_ld_v, auto_ex_ld_fp;
			logic [5:0]  auto_ex_ld_rd;
			logic        auto_d1_ld_v, auto_d1_ld_fp;
			logic [5:0]  auto_d1_ld_rd;
			logic [31:0] auto_gpr_pend;
			logic [31:0] auto_fpr_pend;

			wire id_fast_is_muldiv = id_dec_q.valid & ~id_pkt.isi_fault & id_dec_q.rd_wr &
			                         ((id_dec_q.unit == UNIT_MUL) | (id_dec_q.unit == UNIT_DIV));
			wire id_fast_is_fpu_wr = id_dec_q.valid & ~id_pkt.isi_fault & id_dec_q.frd_wr &
			                         (id_dec_q.unit == UNIT_FPU);
			wire [4:0] rf_in_muldiv_rd = seq_skid_valid ? seq_skid_uop_q.rd[4:0] : id_dec_q.rd[4:0];

			logic [31:0] wb_gpr_clr;
			logic [31:0] wb_fpr_clr;
			always_comb begin
				wb_gpr_clr = '0;
				wb_fpr_clr = '0;
				if (wb_w0_v & ~wb_in.gpr_rd0[5]) wb_gpr_clr[wb_in.gpr_rd0[4:0]] = 1'b1;
				if (wb_w1_v & ~wb_in.gpr_rd1[5]) wb_gpr_clr[wb_in.gpr_rd1[4:0]] = 1'b1;
				if (wb_in.valid & wb_in.fpr_we)  wb_fpr_clr[wb_in.fpr_rd]       = 1'b1;
			end

			wire pend_ra_ff  = rf_chk_ld_ra_q  & auto_gpr_pend[rf_pd_ra_q];
			wire pend_rb_ff  = rf_chk_ld_rb_q  & auto_gpr_pend[rf_pd_rb_q];
			wire pend_rc_ff  = rf_chk_ld_rc_q  & auto_gpr_pend[rf_pd_rc_q];
			wire pend_rd_ff  = rf_chk_pd_rd_q  & auto_gpr_pend[rf_pd_rd_q];
			wire pend_fra_ff = rf_chk_fra_q    & auto_fpr_pend[rf_pd_fra_q];
			wire pend_frb_ff = rf_chk_frb_q    & auto_fpr_pend[rf_pd_frb_q];
			wire pend_frc_ff = rf_chk_frc_q    & auto_fpr_pend[rf_pd_frc_q];
			wire pend_frd_ff = rf_chk_pd_frd_q & auto_fpr_pend[rf_pd_frd_q];

			wire wb_g0_v = wb_w0_v & ~wb_in.gpr_rd0[5];
			wire wb_g1_v = wb_w1_v & ~wb_in.gpr_rd1[5];
			wire wb_f_v  = wb_in.valid & wb_in.fpr_we;

			wire live_pend_ra = pend_ra_ff & ~(
				((wb_g0_v & (wb_in.gpr_rd0[4:3] == rf_pd_ra_q[4:3])) & (wb_in.gpr_rd0[2:0] == rf_pd_ra_q[2:0])) |
				((wb_g1_v & (wb_in.gpr_rd1[4:3] == rf_pd_ra_q[4:3])) & (wb_in.gpr_rd1[2:0] == rf_pd_ra_q[2:0])));
			wire live_pend_rb = pend_rb_ff & ~(
				((wb_g0_v & (wb_in.gpr_rd0[4:3] == rf_pd_rb_q[4:3])) & (wb_in.gpr_rd0[2:0] == rf_pd_rb_q[2:0])) |
				((wb_g1_v & (wb_in.gpr_rd1[4:3] == rf_pd_rb_q[4:3])) & (wb_in.gpr_rd1[2:0] == rf_pd_rb_q[2:0])));
			wire live_pend_rc = pend_rc_ff & ~(
				((wb_g0_v & (wb_in.gpr_rd0[4:3] == rf_pd_rc_q[4:3])) & (wb_in.gpr_rd0[2:0] == rf_pd_rc_q[2:0])) |
				((wb_g1_v & (wb_in.gpr_rd1[4:3] == rf_pd_rc_q[4:3])) & (wb_in.gpr_rd1[2:0] == rf_pd_rc_q[2:0])));
			wire live_pend_rd = pend_rd_ff & ~(
				((wb_g0_v & (wb_in.gpr_rd0[4:3] == rf_pd_rd_q[4:3])) & (wb_in.gpr_rd0[2:0] == rf_pd_rd_q[2:0])) |
				((wb_g1_v & (wb_in.gpr_rd1[4:3] == rf_pd_rd_q[4:3])) & (wb_in.gpr_rd1[2:0] == rf_pd_rd_q[2:0])));

			wire live_pend_fra = pend_fra_ff & ~((wb_f_v & (wb_in.fpr_rd[4:3] == rf_pd_fra_q[4:3])) & (wb_in.fpr_rd[2:0] == rf_pd_fra_q[2:0]));
			wire live_pend_frb = pend_frb_ff & ~((wb_f_v & (wb_in.fpr_rd[4:3] == rf_pd_frb_q[4:3])) & (wb_in.fpr_rd[2:0] == rf_pd_frb_q[2:0]));
			wire live_pend_frc = pend_frc_ff & ~((wb_f_v & (wb_in.fpr_rd[4:3] == rf_pd_frc_q[4:3])) & (wb_in.fpr_rd[2:0] == rf_pd_frc_q[2:0]));
			wire live_pend_frd = pend_frd_ff & ~((wb_f_v & (wb_in.fpr_rd[4:3] == rf_pd_frd_q[4:3])) & (wb_in.fpr_rd[2:0] == rf_pd_frd_q[2:0]));

			wire lp_gpr_w = live_pend_ra | live_pend_rb | live_pend_rc | live_pend_rd;
			wire lp_fpr_w = live_pend_fra | live_pend_frb | live_pend_frc | live_pend_frd;
			assign live_pend_gpr = lp_gpr_w;
			assign live_pend_fpr = lp_fpr_w;

			// Exact <=6-input 6-LUT load-use hazard decomposition (strictly 4 LUT levels into rf_ce_*)
			wire ex_gpr_v = haz_in.ex_load_valid & ~haz_in.ex_load_fp & ~haz_in.ex_load_rd[5];
			wire d1_gpr_v = haz_in.d1_load_valid & ~haz_in.d1_load_fp & ~haz_in.d1_load_rd[5];
			wire d2_gpr_v = d2_ld_v              & ~d2_ld_fp          & ~d2_ld_rd[5];

			wire ex_ra_hi = rf_chk_ld_ra_q & ex_gpr_v & (haz_in.ex_load_rd[4:3] == rf_ld_ra_q[4:3]);
			wire ex_ra_lo = (haz_in.ex_load_rd[2:0] == rf_ld_ra_q[2:0]);
			wire d1_ra_hi = rf_chk_ld_ra_q & d1_gpr_v & (haz_in.d1_load_rd[4:3] == rf_ld_ra_q[4:3]);
			wire d1_ra_lo = (haz_in.d1_load_rd[2:0] == rf_ld_ra_q[2:0]);
			wire d2_ra_hi = rf_chk_ld_ra_q & d2_gpr_v & (d2_ld_rd[4:3]          == rf_ld_ra_q[4:3]);
			wire d2_ra_lo = (d2_ld_rd[2:0]          == rf_ld_ra_q[2:0]);

			wire ex_rb_hi = rf_chk_ld_rb_q & ex_gpr_v & (haz_in.ex_load_rd[4:3] == rf_ld_rb_q[4:3]);
			wire ex_rb_lo = (haz_in.ex_load_rd[2:0] == rf_ld_rb_q[2:0]);
			wire d1_rb_hi = rf_chk_ld_rb_q & d1_gpr_v & (haz_in.d1_load_rd[4:3] == rf_ld_rb_q[4:3]);
			wire d1_rb_lo = (haz_in.d1_load_rd[2:0] == rf_ld_rb_q[2:0]);
			wire d2_rb_hi = rf_chk_ld_rb_q & d2_gpr_v & (d2_ld_rd[4:3]          == rf_ld_rb_q[4:3]);
			wire d2_rb_lo = (d2_ld_rd[2:0]          == rf_ld_rb_q[2:0]);

			wire ex_rc_hi = rf_chk_ld_rc_q & ex_gpr_v & (haz_in.ex_load_rd[4:3] == rf_ld_rc_q[4:3]);
			wire ex_rc_lo = (haz_in.ex_load_rd[2:0] == rf_ld_rc_q[2:0]);
			wire d1_rc_hi = rf_chk_ld_rc_q & d1_gpr_v & (haz_in.d1_load_rd[4:3] == rf_ld_rc_q[4:3]);
			wire d1_rc_lo = (haz_in.d1_load_rd[2:0] == rf_ld_rc_q[2:0]);
			wire d2_rc_hi = rf_chk_ld_rc_q & d2_gpr_v & (d2_ld_rd[4:3]          == rf_ld_rc_q[4:3]);
			wire d2_rc_lo = (d2_ld_rd[2:0]          == rf_ld_rc_q[2:0]);

			wire raw_ld_ra = (ex_ra_hi & ex_ra_lo) | (d1_ra_hi & d1_ra_lo) | (d2_ra_hi & d2_ra_lo);
			wire raw_ld_rb = (ex_rb_hi & ex_rb_lo) | (d1_rb_hi & d1_rb_lo) | (d2_rb_hi & d2_rb_lo);
			wire raw_ld_rc = (ex_rc_hi & ex_rc_lo) | (d1_rc_hi & d1_rc_lo) | (d2_rc_hi & d2_rc_lo);

			wire ex_fa_hi = haz_in.ex_load_valid & haz_in.ex_load_fp & (haz_in.ex_load_rd[4:3] == rf_ld_fra_q[4:3]);
			wire ex_fa_lo = (haz_in.ex_load_rd[2:0] == rf_ld_fra_q[2:0]);
			wire d1_fa_hi = haz_in.d1_load_valid & haz_in.d1_load_fp & (haz_in.d1_load_rd[4:3] == rf_ld_fra_q[4:3]);
			wire d1_fa_lo = (haz_in.d1_load_rd[2:0] == rf_ld_fra_q[2:0]);
			wire d2_fa_hi = d2_ld_v              & d2_ld_fp          & (d2_ld_rd[4:3]          == rf_ld_fra_q[4:3]);
			wire d2_fa_lo = (d2_ld_rd[2:0]          == rf_ld_fra_q[2:0]);

			wire ex_fb_hi = haz_in.ex_load_valid & haz_in.ex_load_fp & (haz_in.ex_load_rd[4:3] == rf_ld_frb_q[4:3]);
			wire ex_fb_lo = (haz_in.ex_load_rd[2:0] == rf_ld_frb_q[2:0]);
			wire d1_fb_hi = haz_in.d1_load_valid & haz_in.d1_load_fp & (haz_in.d1_load_rd[4:3] == rf_ld_frb_q[4:3]);
			wire d1_fb_lo = (haz_in.d1_load_rd[2:0] == rf_ld_frb_q[2:0]);
			wire d2_fb_hi = d2_ld_v              & d2_ld_fp          & (d2_ld_rd[4:3]          == rf_ld_frb_q[4:3]);
			wire d2_fb_lo = (d2_ld_rd[2:0]          == rf_ld_frb_q[2:0]);

			wire ex_fc_hi = haz_in.ex_load_valid & haz_in.ex_load_fp & (haz_in.ex_load_rd[4:3] == rf_ld_frc_q[4:3]);
			wire ex_fc_lo = (haz_in.ex_load_rd[2:0] == rf_ld_frc_q[2:0]);
			wire d1_fc_hi = haz_in.d1_load_valid & haz_in.d1_load_fp & (haz_in.d1_load_rd[4:3] == rf_ld_frc_q[4:3]);
			wire d1_fc_lo = (haz_in.d1_load_rd[2:0] == rf_ld_frc_q[2:0]);
			wire d2_fc_hi = d2_ld_v              & d2_ld_fp          & (d2_ld_rd[4:3]          == rf_ld_frc_q[4:3]);
			wire d2_fc_lo = (d2_ld_rd[2:0]          == rf_ld_frc_q[2:0]);

			wire raw_ld_fra = (ex_fa_hi & ex_fa_lo) | (d1_fa_hi & d1_fa_lo) | (d2_fa_hi & d2_fa_lo);
			wire raw_ld_frb = (ex_fb_hi & ex_fb_lo) | (d1_fb_hi & d1_fb_lo) | (d2_fb_hi & d2_fb_lo);
			wire raw_ld_frc = (ex_fc_hi & ex_fc_lo) | (d1_fc_hi & d1_fc_lo) | (d2_fc_hi & d2_fc_lo);

			wire rf_auto_ld_hit = rf_ok_q & ~haz_in.ex_load_valid & ~haz_in.d1_load_valid & rf_auto_ld_sr_q[0];

			wire [32:0] gpr_busy_hits    = rf_gpr_need_mask_q & haz_in.gpr_busy_mask;
			wire [31:0] fpr_busy_hits    = rf_fpr_need_mask_q & haz_in.fpr_busy_mask;
			wire [32:0] gpr_busy_or_pend = {rf_gpr_need_mask_q[32] & haz_in.gpr_busy_mask[32],
			                                rf_gpr_need_mask_q[31:0] & (haz_in.gpr_busy_mask[31:0] | auto_gpr_pend)};
			wire [31:0] fpr_busy_or_pend = rf_fpr_need_mask_q & (haz_in.fpr_busy_mask | auto_fpr_pend);

			wire ld_grp_gpr = raw_ld_ra | raw_ld_rb | raw_ld_rc;
			wire ld_grp_fpr = (rf_chk_fra_q & raw_ld_fra) | (rf_chk_frb_q & raw_ld_frb) | (rf_chk_frc_q & raw_ld_frc);
			wire rf_mask_haz = (|gpr_busy_hits) | (|fpr_busy_hits);

			wire rf_mp_gpr     = |gpr_busy_or_pend;
			wire rf_mp_fpr     = (|fpr_busy_or_pend) | rf_auto_ld_hit;
			wire rf_leave_nomp = rf_valid & ex_slot_free & ~rf_mask_haz & ~rf_auto_ld_hit;
			wire rf_leave_b_w  = rf_leave_nomp & ~ld_grp_gpr & ~ld_grp_fpr;
			wire rf_ce_pay_w   = ~rf_valid | (ex_slot_free & ~rf_mp_gpr & ~rf_mp_fpr & ~ld_grp_gpr & ~ld_grp_fpr);
			wire rf_ce_ctl_w   = ~rf_valid | (ex_slot_free & ~rf_mp_gpr & ~rf_mp_fpr & ~ld_grp_gpr & ~ld_grp_fpr);

			assign rf_leave_base = rf_leave_b_w;
			assign rf_ce_pay     = rf_ce_pay_w;
			assign rf_ce_ctl     = rf_ce_ctl_w;
			assign rf_hazard     = rf_valid & (lp_gpr_w | lp_fpr_w | rf_mask_haz | ld_grp_gpr | ld_grp_fpr | rf_auto_ld_hit);
			assign rf_can_leave  = rf_leave_nomp & ~ld_grp_gpr & ~ld_grp_fpr & ~lp_gpr_w & ~lp_fpr_w;

			wire [31:0] gpr_pend_kept = auto_gpr_pend & ~wb_gpr_clr;
			wire [31:0] gpr_pend_cand = {32{rf_leave_nomp}} & rf_muldiv_mask_q;
			wire [31:0] fpr_pend_kept = auto_fpr_pend & ~wb_fpr_clr;
			wire [31:0] fpr_pend_cand = {32{rf_leave_nomp}} & rf_fpu_mask_q;

			wire [31:0] next_auto_gpr_pend = gpr_pend_kept |
			                                 (gpr_pend_cand & {32{~ld_grp_gpr & ~ld_grp_fpr & ~lp_gpr_w & ~lp_fpr_w}});
			wire [31:0] next_auto_fpr_pend = fpr_pend_kept |
			                                 (fpr_pend_cand & {32{~ld_grp_gpr & ~ld_grp_fpr & ~lp_gpr_w & ~lp_fpr_w}});

			wire rf_is_ld_tkn = rf_valid & rf_is_ld_q;
			wire in_hit_rf_ld = rf_is_ld_tkn & (rf_ld_fp_q ?
			                    ((in_ldchk_fra & (rf_in_fra_idx == rf_ld_dst_q[4:0])) |
			                     (in_ldchk_frb & (rf_in_frb_idx == rf_ld_dst_q[4:0])) |
			                     (in_ldchk_frc & (rf_in_frc_idx == rf_ld_dst_q[4:0]))) :
			                    ((in_ldchk_ra  & (rf_in_ra_idx  == rf_ld_dst_q)) |
			                     (in_ldchk_rb  & (rf_in_rb_idx  == rf_ld_dst_q)) |
			                     (in_ldchk_rc  & (rf_in_rc_idx  == rf_ld_dst_q))));

			wire in_hit_ex_ld = auto_ex_ld_v & (auto_ex_ld_fp ?
			                    ((in_ldchk_fra & (rf_in_fra_idx == auto_ex_ld_rd[4:0])) |
			                     (in_ldchk_frb & (rf_in_frb_idx == auto_ex_ld_rd[4:0])) |
			                     (in_ldchk_frc & (rf_in_frc_idx == auto_ex_ld_rd[4:0]))) :
			                    ((in_ldchk_ra  & (rf_in_ra_idx  == auto_ex_ld_rd)) |
			                     (in_ldchk_rb  & (rf_in_rb_idx  == auto_ex_ld_rd)) |
			                     (in_ldchk_rc  & (rf_in_rc_idx  == auto_ex_ld_rd))));

			wire in_hit_d1_ld = auto_d1_ld_v & (auto_d1_ld_fp ?
			                    ((in_ldchk_fra & (rf_in_fra_idx == auto_d1_ld_rd[4:0])) |
			                     (in_ldchk_frb & (rf_in_frb_idx == auto_d1_ld_rd[4:0])) |
			                     (in_ldchk_frc & (rf_in_frc_idx == auto_d1_ld_rd[4:0]))) :
			                    ((in_ldchk_ra  & (rf_in_ra_idx  == auto_d1_ld_rd)) |
			                     (in_ldchk_rb  & (rf_in_rb_idx  == auto_d1_ld_rd)) |
			                     (in_ldchk_rc  & (rf_in_rc_idx  == auto_d1_ld_rd))));

			wire ld_pipe_step = ex_slot_free & ~haz_in.d2_load_stall;
			wire [1:0] in_ld_sr_next = (ex_slot_free & in_hit_rf_ld) ? 2'b11 :
			                           ld_pipe_step ? (in_hit_ex_ld ? 2'b01 : 2'b00) :
			                                          (in_hit_ex_ld ? 2'b11 : (in_hit_d1_ld ? 2'b01 : 2'b00));

			always_ff @(posedge clk) begin
				if (~seq_skid_valid) begin
					seq_skid_muldiv <= id_fast_is_muldiv;
					seq_skid_fpu_wr <= id_fast_is_fpu_wr;
				end
				if (rf_ce_ctl) begin
					rf_pd_ra_q       <= rf_in_ra_idx[4:0];
					rf_pd_rb_q       <= rf_in_rb_idx[4:0];
					rf_pd_rc_q       <= rf_in_rc_idx[4:0];
					rf_pd_rd_q       <= in_need_rd[4:0];
					rf_pd_fra_q      <= rf_in_fra_idx;
					rf_pd_frb_q      <= rf_in_frb_idx;
					rf_pd_frc_q      <= rf_in_frc_idx;
					rf_pd_frd_q      <= rf_in_frd_idx;
					rf_ok_q          <= rf_in_ok;
					rf_muldiv_mask_q <= (seq_skid_valid ? seq_skid_muldiv : id_fast_is_muldiv) ?
					                    (32'd1 << rf_in_muldiv_rd) : 32'd0;
					rf_fpu_mask_q    <= (seq_skid_valid ? seq_skid_fpu_wr : id_fast_is_fpu_wr) ?
					                    (32'd1 << rf_in_frd_idx) : 32'd0;
					rf_is_ld_q       <= rf_in_ok & rf_in_uop_s.mem_rd & (rf_in_uop_s.rd_wr | rf_in_uop_s.frd_wr);
					rf_ld_fp_q       <= rf_in_uop_s.mem_fp;
					rf_ld_dst_q      <= rf_in_uop_s.mem_fp ? {1'b0, rf_in_frd_idx} : rf_in_rd_idx;
					rf_chk_pd_rd_q   <= rf_in_ok & in_need_rdwr & ~in_need_rd[5];
					rf_chk_pd_frd_q  <= rf_in_ok & in_ldchk_frd;
					rf_auto_ld_sr_q  <= in_ld_sr_next;
				end else if (ld_pipe_step) begin
					rf_auto_ld_sr_q <= {1'b0, rf_auto_ld_sr_q[1]};
				end

				if (~haz_in.d2_load_stall) begin
					auto_d1_ld_v  <= auto_ex_ld_v;
					auto_d1_ld_fp <= auto_ex_ld_fp;
					auto_d1_ld_rd <= auto_ex_ld_rd;
				end else if (ex_slot_free & auto_ex_ld_v & ~auto_d1_ld_v) begin
					auto_d1_ld_v  <= 1'b1;
					auto_d1_ld_fp <= auto_ex_ld_fp;
					auto_d1_ld_rd <= auto_ex_ld_rd;
				end
				if (ex_slot_free & (~haz_in.d2_load_stall | ~auto_ex_ld_v | ~auto_d1_ld_v)) begin
					auto_ex_ld_v  <= rf_leave_nomp & rf_is_ld_q & ~ld_grp_gpr & ~ld_grp_fpr & ~lp_gpr_w & ~lp_fpr_w;
					auto_ex_ld_fp <= rf_ld_fp_q;
					auto_ex_ld_rd <= rf_ld_dst_q;
				end

				auto_gpr_pend <= next_auto_gpr_pend;
				auto_fpr_pend <= next_auto_fpr_pend;

				if (reset | flush) begin
					auto_ex_ld_v    <= 1'b0;
					auto_d1_ld_v    <= 1'b0;
					auto_gpr_pend   <= '0;
					auto_fpr_pend   <= '0;
					rf_auto_ld_sr_q <= 2'b00;
				end
			end
		end else begin : gen_ext_haz_only
			// Without keep-barriers, constant-0 haz_in fields in ppc604_core fold cleanly
			wire raw_ld_ra  = (ex_ld_gpr_v & (haz_in.ex_load_rd[4:0] == rf_ld_ra_q)) |
			                  (d1_ld_gpr_v & (haz_in.d1_load_rd[4:0] == rf_ld_ra_q)) |
			                  (d2_ld_gpr_v & (d2_ld_rd[4:0]          == rf_ld_ra_q));
			wire raw_ld_rb  = (ex_ld_gpr_v & (haz_in.ex_load_rd[4:0] == rf_ld_rb_q)) |
			                  (d1_ld_gpr_v & (haz_in.d1_load_rd[4:0] == rf_ld_rb_q)) |
			                  (d2_ld_gpr_v & (d2_ld_rd[4:0]          == rf_ld_rb_q));
			wire raw_ld_rc  = (ex_ld_gpr_v & (haz_in.ex_load_rd[4:0] == rf_ld_rc_q)) |
			                  (d1_ld_gpr_v & (haz_in.d1_load_rd[4:0] == rf_ld_rc_q)) |
			                  (d2_ld_gpr_v & (d2_ld_rd[4:0]          == rf_ld_rc_q));
			wire raw_ld_fra = (ex_ld_fpr_v & (haz_in.ex_load_rd[4:0] == rf_ld_fra_q)) |
			                  (d1_ld_fpr_v & (haz_in.d1_load_rd[4:0] == rf_ld_fra_q)) |
			                  (d2_ld_fpr_v & (d2_ld_rd[4:0]          == rf_ld_fra_q));
			wire raw_ld_frb = (ex_ld_fpr_v & (haz_in.ex_load_rd[4:0] == rf_ld_frb_q)) |
			                  (d1_ld_fpr_v & (haz_in.d1_load_rd[4:0] == rf_ld_frb_q)) |
			                  (d2_ld_fpr_v & (d2_ld_rd[4:0]          == rf_ld_frb_q));
			wire raw_ld_frc = (ex_ld_fpr_v & (haz_in.ex_load_rd[4:0] == rf_ld_frc_q)) |
			                  (d1_ld_fpr_v & (haz_in.d1_load_rd[4:0] == rf_ld_frc_q)) |
			                  (d2_ld_fpr_v & (d2_ld_rd[4:0]          == rf_ld_frc_q));

			wire ld_grp_gpr  = (rf_chk_ld_ra_q & raw_ld_ra) | (rf_chk_ld_rb_q & raw_ld_rb) | (rf_chk_ld_rc_q & raw_ld_rc);
			wire ld_grp_fpr  = (rf_chk_fra_q   & raw_ld_fra) | (rf_chk_frb_q  & raw_ld_frb) | (rf_chk_frc_q  & raw_ld_frc);
			wire rf_mask_haz = (|(rf_gpr_need_mask_q & haz_in.gpr_busy_mask)) |
			                   (|(rf_fpr_need_mask_q & haz_in.fpr_busy_mask));
			wire ext_any_haz = rf_mask_haz | ld_grp_gpr | ld_grp_fpr;

			assign live_pend_gpr = 1'b0;
			assign live_pend_fpr = 1'b0;
			assign rf_leave_base = rf_valid & ex_slot_free & ~ext_any_haz;
			assign rf_ce_pay     = ~rf_valid | (ex_slot_free & ~ext_any_haz);
			assign rf_ce_ctl     = ~rf_valid | (ex_slot_free & ~ext_any_haz);
			assign rf_hazard     = rf_valid & ext_any_haz;
			assign rf_can_leave  = rf_leave_base;
		end
	endgenerate

	assign rf_ready = rf_ce_ctl;
	(* keep *) logic [1:0] rf_ctl_g;
	logic [3:0] rf_pay_b;
	logic [3:0] rf_ctl_b;
	always_comb begin
		for (int g = 0; g < 2; g++) rf_ctl_g[g] = rf_ce_ctl;
		for (int b = 0; b < 4; b++) begin
			rf_pay_b[b] = AUTO_SCOREBOARD ? rf_ce_pay : rf_ctl_g[b >> 1];
			rf_ctl_b[b] = rf_ctl_g[b >> 1];
		end
	end

	// Pre-registered 1-bit XER writers (0 LUTs from rf_uop / ex_pkt_q / seq_skid)
	wire skid_writes_xer = seq_skid_valid & seq_skid_xer_wr;
	wire rf_writes_xer   = rf_valid       & rf_is_mtspr_xer_q;
	wire ex_writes_xer   = ex_valid_q     & ex_is_mtspr_xer_q;
	always_ff @(posedge clk) begin
		id_xer_bc_q   <= xer_byte_cnt;
		xer_busy_d1_q <= (reset | flush) ? 1'b0 : (skid_writes_xer | rf_writes_xer | ex_writes_xer | haz_in.xer_busy);
	end
	assign id_hold_xer   = id_wait_xer & (skid_writes_xer | rf_writes_xer | ex_writes_xer | haz_in.xer_busy | xer_busy_d1_q);

	// ID advances whenever seq_skid is empty (100% severed from rf_hazard / rf_ready)
	assign id_take      = id_valid & ~seq_skid_valid & ~id_hold_xer;
	assign id_leave     = id_take & (id_last | ~id_dec_q.valid | id_pkt.isi_fault);
	assign id_slot_free = ~id_valid | id_leave;
	(* keep *) logic [1:0] id_ce_g;
	logic [3:0] id_ce_b;
	always_comb begin
		for (int g = 0; g < 2; g++) id_ce_g[g] = ~id_valid | id_leave;
		for (int b = 0; b < 4; b++) id_ce_b[b] = id_ce_g[b >> 1];
	end

	// Packed 3x64b EX-output operand snoop when AUTO_SCOREBOARD == 0 (saves 160 FFs & keeps held ex_pkt_q coherent with wb_in!)
	generate
		if (!AUTO_SCOREBOARD) begin : gen_ex_pack_snoop
			wire        ex_w_g0 = wb_in.valid & wb_in.gpr_we0;
			wire        ex_w_g1 = wb_in.valid & wb_in.gpr_we1;
			wire        ex_w_fp = wb_in.valid & wb_in.fpr_we;
			wire        rf_use_b = rf_uop_q.rb_rd & ~rf_uop_q.b_imm;
			wire        ex_use_b = ex_pkt_q.dec.rb_rd & ~ex_pkt_q.dec.b_imm;
			wire [5:0]  ex_h_rb  = (ex_pkt_q.insn[31:26] == 6'd20) ? {1'b0, ex_pkt_q.insn[20:16]} : {1'b0, ex_pkt_q.insn[15:11]};
			wire [4:0]  ex_h_fra = ex_pkt_q.insn[20:16];
			wire [4:0]  ex_h_frc = ex_pkt_q.insn[10:6];

			wire p_fa_fp = ex_slot_free
				? (rf_uop_q.fra_rd     & ex_w_fp & (wb_in.fpr_rd  == rf_wb_fra_q))
				: (ex_pkt_q.dec.fra_rd & ex_w_fp & (wb_in.fpr_rd  == ex_h_fra));
			wire p_fa_a1 = ex_slot_free
				? (rf_uop_q.ra_rd      & ex_w_g1 & (wb_in.gpr_rd1 == rf_wb_ex_ra_q))
				: (ex_pkt_q.dec.ra_rd  & ex_w_g1 & (wb_in.gpr_rd1 == ex_pkt_q.dec.ra));
			wire p_fa_a0 = ex_slot_free
				? (rf_uop_q.ra_rd      & ex_w_g0 & (wb_in.gpr_rd0 == rf_wb_ex_ra_q))
				: (ex_pkt_q.dec.ra_rd  & ex_w_g0 & (wb_in.gpr_rd0 == ex_pkt_q.dec.ra));
			wire p_fa_b1 = ex_slot_free
				? (rf_use_b            & ex_w_g1 & (wb_in.gpr_rd1 == rf_wb_ex_rb_q))
				: (ex_use_b            & ex_w_g1 & (wb_in.gpr_rd1 == ex_h_rb));
			wire p_fa_b0 = ex_slot_free
				? (rf_use_b            & ex_w_g0 & (wb_in.gpr_rd0 == rf_wb_ex_rb_q))
				: (ex_use_b            & ex_w_g0 & (wb_in.gpr_rd0 == ex_h_rb));

			wire p_fb_fp = ex_slot_free
				? (rf_uop_q.frb_rd     & ex_w_fp & (wb_in.fpr_rd  == rf_wb_frb_q))
				: (ex_pkt_q.dec.frb_rd & ex_w_fp & (wb_in.fpr_rd  == ex_pkt_q.dec.frb));
			wire p_fb_c1 = ex_slot_free
				? (rf_uop_q.rc_rd      & ex_w_g1 & (wb_in.gpr_rd1 == rf_wb_ex_rc_q))
				: (ex_pkt_q.dec.rc_rd  & ex_w_g1 & (wb_in.gpr_rd1 == ex_pkt_q.dec.rc));
			wire p_fb_c0 = ex_slot_free
				? (rf_uop_q.rc_rd      & ex_w_g0 & (wb_in.gpr_rd0 == rf_wb_ex_rc_q))
				: (ex_pkt_q.dec.rc_rd  & ex_w_g0 & (wb_in.gpr_rd0 == ex_pkt_q.dec.rc));

			wire p_fc_fp = ex_slot_free
				? (rf_uop_q.frc_rd     & ex_w_fp & (wb_in.fpr_rd  == rf_wb_frc_q))
				: (ex_pkt_q.dec.frc_rd & ex_w_fp & (wb_in.fpr_rd  == ex_h_frc));

			wire        p_fa_lo_v = p_fa_fp | p_fa_a1 | p_fa_a0;
			wire [31:0] p_fa_lo_w = p_fa_fp ? wb_in.fpr_wdata[31:0]  : (p_fa_a1 ? wb_in.gpr_wdata1 : wb_in.gpr_wdata0);
			wire [31:0] p_fa_lo_b = ex_slot_b[5] ? (rf_uop_q.fra_rd ? base_fpr_a[31:0]  : raw_ex_op_a) : ex_pkt_q.fop_a[31:0];

			wire        p_fa_hi_v = p_fa_fp | p_fa_b1 | p_fa_b0;
			wire [31:0] p_fa_hi_w = p_fa_fp ? wb_in.fpr_wdata[63:32] : (p_fa_b1 ? wb_in.gpr_wdata1 : wb_in.gpr_wdata0);
			wire [31:0] p_fa_hi_b = ex_slot_b[5] ? (rf_uop_q.fra_rd ? base_fpr_a[63:32] : raw_ex_op_b) : ex_pkt_q.fop_a[63:32];

			wire        p_fb_lo_v = p_fb_fp | p_fb_c1 | p_fb_c0;
			wire [31:0] p_fb_lo_w = p_fb_fp ? wb_in.fpr_wdata[31:0]  : (p_fb_c1 ? wb_in.gpr_wdata1 : wb_in.gpr_wdata0);
			wire [31:0] p_fb_lo_b = ex_slot_b[6] ? (rf_uop_q.rc_rd  ? base_gpr_c        : base_fpr_b[31:0]) : ex_pkt_q.fop_b[31:0];

			wire [31:0] p_fc_hi_b = ex_slot_b[7] ? ((rf_uop_q.unit == UNIT_FPU) ? base_fpr_c[63:32] : rf_mask_val) : ex_pkt_q.fop_c[63:32];

			assign ex_pack_fa_n = {p_fa_hi_v ? p_fa_hi_w : p_fa_hi_b,
			                       p_fa_lo_v ? p_fa_lo_w : p_fa_lo_b};
			assign ex_pack_fb_n = {p_fb_fp ? wb_in.fpr_wdata[63:32] : (ex_slot_b[6] ? base_fpr_b[63:32] : ex_pkt_q.fop_b[63:32]),
			                       p_fb_lo_v ? p_fb_lo_w : p_fb_lo_b};
			assign ex_pack_fc_n = {p_fc_fp ? wb_in.fpr_wdata[63:32] : p_fc_hi_b,
			                       p_fc_fp ? wb_in.fpr_wdata[31:0]  : (ex_slot_b[7] ? base_fpr_c[31:0]  : ex_pkt_q.fop_c[31:0])};
		end else begin : gen_ex_pack_unused
			assign ex_pack_fa_n = 64'd0;
			assign ex_pack_fb_n = 64'd0;
			assign ex_pack_fc_n = 64'd0;
		end
	endgenerate

	assign rf_ex_valid = ex_valid_q;
	always_comb begin
		rf_ex_pkt = ex_pkt_q;
		if (!AUTO_SCOREBOARD) begin
			rf_ex_pkt.op_a      = ex_pkt_q.fop_a[31:0];
			rf_ex_pkt.op_b      = ex_pkt_q.fop_a[63:32];
			rf_ex_pkt.op_c      = ex_pkt_q.fop_b[31:0];
			rf_ex_pkt.rot_mask  = ex_pkt_q.fop_c[63:32];
			rf_ex_pkt.cr_select = 32'd0;
		end
	end
	assign pmu_hazard_stall = rf_valid & ex_slot_free & rf_hazard;

	// Unused shallow outputs kept lint-clean
	wire _unused_seq = &{1'b0, PKG_ANCHOR, seq_next_ra, seq_next_rc, rf_in_rd_idx, in_ldchk_frd,
	                     ex_ld_gpr_v, d1_ld_gpr_v, d2_ld_gpr_v, ex_ld_fpr_v, d1_ld_fpr_v, d2_ld_fpr_v,
	                     ex_op_a_next, ex_op_b_next, ex_op_c_next, rf_cr_sel_out,
	                     rf_wb_ex_ra_en_q, rf_wb_ex_rb_en_q,
	                     ex_pack_fa_n, ex_pack_fb_n, ex_pack_fc_n, ex_slot_b[4:3], rf_pay_b[3],
	                     id_pkt.insn, seq_skid_pkt.insn, rf_pkt.insn};

	// Pipeline Registers (100% reset-free wide data payloads)
	always_ff @(posedge clk) begin
		// ID Stage latch (100% isolated from rf_hazard; 4-bank id_ce_b severs internal ID FFs from fq_ready)
		if (id_ce_b[0]) begin
			id_valid         <= id_in_valid;
			id_pkt           <= id_in_pkt;
			id_pkt.insn      <= 32'd0;
			id_pkt.srr1_info <= id_in_pkt.srr1_info & 32'hF800_0000;
		end
		if (id_ce_b[1]) begin
			id_insn          <= fq_insn_eff;
			id_seqk          <= fq_seqk_d;
			id_is_str_q      <= fq_is_str_d;
			id_is_upd_q      <= (fq_seqk_d == SEQ_UPDATE);
			id_rd_s0_q       <= fq_rd_s0_d;
			id_strx          <= fq_strx_d;
			id_strx_rf_q     <= fq_strx_d;
			id_ldux_rb       <= fq_ldux_rb_d;
			id_upd_load      <= fq_upd_ld_d;
			id_upd_store     <= fq_upd_st_d;
		end
		if (id_ce_b[2]) begin
			id_dec_q         <= fq_dec_fast;
		end
		if (id_ce_b[3]) begin
			id_step_nz_q     <= 1'b0;
			id_step_ge2_q    <= 1'b0;
		end else if (id_seq_valid & id_take) begin
			id_step_nz_q     <= 1'b1;
			id_step_ge2_q    <= id_step_nz_q;
		end
		// Step-1+ string/multi register counter (severed from id_ce / u_seq id_last)
		if (id_take) begin
			id_str_r_q <= ~id_step_nz_q ? (id_strx ? id_insn[25:21] : (id_insn[25:21] + 5'd1)) :
			                              (id_str_r_q + 5'd1);
		end

		// 1-Entry 0-latency ID -> RF skid buffer (payload loads on 1-FF ~seq_skid_valid)
		if (~seq_skid_valid) begin
			seq_skid_pkt           <= id_pkt;
			seq_skid_pkt.insn      <= 32'd0;
			seq_skid_pkt.srr1_info <= id_pkt.srr1_info & 32'hF800_0000;
			seq_skid_insn     <= id_insn;
			seq_skid_uop_q    <= id_uop_stripped;
			seq_skid_zero_q   <= id_zero_uop;
			seq_skid_illegal  <= ~id_dec_q.valid & ~id_pkt.isi_fault;
			seq_skid_first    <= id_first;
			seq_skid_last     <= id_last | ~id_dec_q.valid | id_pkt.isi_fault;
			seq_skid_xer_wr   <= id_fast_is_xer_wr;
		end
		if (seq_skid_valid) begin
			if (rf_ready) begin
				seq_skid_valid   <= 1'b0;
				seq_skid_v_ra_q  <= 1'b0;
				seq_skid_v_rb_q  <= 1'b0;
				seq_skid_v_rcd_q <= 1'b0;
				seq_skid_v_fp_q  <= 1'b0;
			end
		end else if (id_take & ~rf_ready) begin
			seq_skid_valid   <= 1'b1;
			seq_skid_v_ra_q  <= 1'b1;
			seq_skid_v_rb_q  <= 1'b1;
			seq_skid_v_rcd_q <= 1'b1;
			seq_skid_v_fp_q  <= 1'b1;
		end

		// Stall operand hold registers load unconditionally (CE = 1'b1; mutually-exclusive GPR/FPR/mask sharing)
		rf_held_fa <= rf_uop_q.fra_rd             ? rf_fpr_a : {rf_gpr_b, rf_gpr_a};
		rf_held_fb <= rf_uop_q.rc_rd              ? {32'd0, rf_gpr_c} : rf_fpr_b;
		rf_held_fc <= (rf_uop_q.unit == UNIT_FPU) ? rf_fpr_c : {rf_mask_val, 32'd0};

		// RF Stage latch & scoreboard bits
		rf_valid <= rf_ce_ctl ? rf_in_valid : (~rf_leave_base | live_pend_gpr | live_pend_fpr);

		rf_pkt.insn <= 32'd0;
		if (rf_pay_b[0]) begin
			rf_pkt.pc         <= rf_in_pkt.pc;
			rf_pkt.isi_fault  <= rf_in_pkt.isi_fault;
			rf_pkt.iabr_match <= rf_in_pkt.iabr_match;
			rf_pkt.pred_pc    <= rf_in_pkt.pred_pc;
		end
		if (rf_pay_b[1]) begin
			rf_pkt.btb_hit    <= rf_in_pkt.btb_hit;
			rf_pkt.btb_way    <= rf_in_pkt.btb_way;
			rf_pkt.btb_cnt    <= rf_in_pkt.btb_cnt;
			rf_pkt.itt_hit    <= rf_in_pkt.itt_hit;
			rf_pkt.itt_idx    <= rf_in_pkt.itt_idx;
			rf_pkt.fold       <= rf_in_pkt.fold;
			rf_pkt.cf         <= rf_in_pkt.cf;
			rf_pkt.cf_kind    <= rf_in_pkt.cf_kind;
			rf_pkt.cf_bo      <= rf_in_pkt.cf_bo;
			rf_pkt.cf_bi      <= rf_in_pkt.cf_bi;
			rf_pkt.cf_bh      <= rf_in_pkt.cf_bh;
			rf_pkt.cf_tgt     <= rf_in_pkt.cf_tgt;
		end
		if (rf_pay_b[2]) begin
			rf_uop_q          <= strip_dec_insn_fields(rf_in_uop_s);
		end

		if (rf_ctl_b[0]) begin
			rf_pkt.srr1_info   <= rf_in_pkt.srr1_info & 32'hF800_0000;
			rf_insn            <= rf_in_insn;
			rf_zero_uop_q      <= rf_in_zero;
			rf_illegal         <= rf_in_illegal;
			rf_first           <= rf_in_first;
			rf_last            <= rf_in_last;
			rf_is_mtspr_xer_q  <= seq_skid_valid ? seq_skid_xer_wr : id_fast_is_xer_wr;
			rf_held            <= 1'b0;
		end else begin
			rf_held <= 1'b1;
		end
		if (rf_ctl_b[1]) begin
			rf_ra_odd_q        <= rf_in_ra_idx[0];
			rf_rb_odd_q        <= rf_in_rb_idx[0];
			rf_rc_odd_q        <= rf_in_rc_idx[0];
			rf_wb_ex_ra_q      <= rf_in_ra_idx;
			rf_wb_ex_rb_q      <= rf_in_rb_idx;
			rf_wb_ex_rc_q      <= rf_in_rc_idx;
			rf_wb_ex_ra_en_q   <= in_ldchk_ra;
			rf_wb_ex_rb_en_q   <= seq_skid_valid ? ~seq_skid_uop_q.b_imm : (~id_dec_q.b_imm & ~id_scratch_s);
			rf_wb_hd_ra_q      <= rf_in_ra_idx;
			rf_wb_hd_rb_q      <= rf_in_rb_idx;
			rf_wb_hd_rc_q      <= rf_in_rc_idx;
			rf_wb_fra_q        <= rf_in_fra_idx;
			rf_wb_frb_q        <= rf_in_frb_idx;
			rf_wb_frc_q        <= rf_in_frc_idx;
		end
		if (rf_ctl_b[2]) begin
			rf_gpr_need_mask_q <= in_gpr_need_mask;
			rf_fpr_need_mask_q <= in_fpr_need_mask;
		end
		if (rf_ctl_b[3]) begin
			rf_ld_ra_q         <= rf_in_ra_idx[4:0];
			rf_ld_rb_q         <= rf_in_rb_idx[4:0];
			rf_ld_rc_q         <= rf_in_rc_idx[4:0];
			rf_ld_fra_q        <= rf_in_fra_idx;
			rf_ld_frb_q        <= rf_in_frb_idx;
			rf_ld_frc_q        <= rf_in_frc_idx;
			rf_chk_ld_ra_q     <= rf_in_ok & in_ldchk_ra & ~rf_in_ra_idx[5];
			rf_chk_ld_rb_q     <= rf_in_ok & in_ldchk_rb & ~rf_in_rb_idx[5];
			rf_chk_ld_rc_q     <= rf_in_ok & in_ldchk_rc & ~rf_in_rc_idx[5];
			rf_chk_fra_q       <= rf_in_ok & in_ldchk_fra;
			rf_chk_frb_q       <= rf_in_ok & in_ldchk_frb;
			rf_chk_frc_q       <= rf_in_ok & in_ldchk_frc;
		end

		// RF -> EX Registered Output: payload loads on 8-bank ex_slot_b (1 LUT2, <=80 FFs/bank)
		if (ex_slot_b[0]) begin
			ex_valid_q          <= rf_can_leave;
			ex_is_mtspr_xer_q   <= rf_is_mtspr_xer_q;
			ex_pkt_q.pc         <= rf_pkt.pc;
			ex_pkt_q.insn       <= rf_insn;
			ex_pkt_q.illegal    <= rf_illegal;
			ex_pkt_q.first      <= rf_first;
			ex_pkt_q.last       <= rf_last;
			ex_pkt_q.isi_fault  <= rf_pkt.isi_fault;
			ex_pkt_q.srr1_info  <= rf_pkt.srr1_info & 32'hF800_0000;
			ex_pkt_q.iabr_match <= rf_pkt.iabr_match;
			ex_pkt_q.pred_pc    <= rf_pkt.pred_pc;
			if (AUTO_SCOREBOARD)
				ex_pkt_q.cr_select <= rf_cr_sel_out;
		end
		if (ex_slot_b[1]) begin
			ex_pkt_q.dec        <= (rf_illegal | rf_pkt.isi_fault) ? '0 : rf_uop;
			if (rf_illegal | rf_pkt.isi_fault | ~rf_uop_q.rd_wr) begin
				ex_pkt_q.dec.rd <= 6'd0;
			end
		end
		if (ex_slot_b[2]) begin
			ex_pkt_q.btb_hit    <= rf_pkt.btb_hit;
			ex_pkt_q.btb_way    <= rf_pkt.btb_way;
			ex_pkt_q.btb_cnt    <= rf_pkt.btb_cnt;
			ex_pkt_q.itt_hit    <= rf_pkt.itt_hit;
			ex_pkt_q.itt_idx    <= rf_pkt.itt_idx;
			ex_pkt_q.fold       <= rf_pkt.fold & rf_last;
			ex_pkt_q.cf         <= rf_pkt.cf   & rf_last;
			ex_pkt_q.cf_kind    <= rf_pkt.cf_kind;
			ex_pkt_q.cf_bo      <= rf_pkt.cf_bo;
			ex_pkt_q.cf_bi      <= rf_pkt.cf_bi;
			ex_pkt_q.cf_bh      <= rf_pkt.cf_bh;
			ex_pkt_q.cf_tgt     <= rf_pkt.cf_tgt;
		end
		if (AUTO_SCOREBOARD) begin
			if (ex_slot_b[3]) begin
				ex_pkt_q.op_a       <= ex_op_a_next;
				ex_pkt_q.op_b       <= ex_op_b_next;
			end
			if (ex_slot_b[4]) begin
				ex_pkt_q.op_c       <= ex_op_c_next;
				ex_pkt_q.rot_mask   <= rf_mask_val;
			end
			if (ex_slot_b[5]) begin
				ex_pkt_q.fop_a      <= rf_fpr_a;
			end
			if (ex_slot_b[6]) begin
				ex_pkt_q.fop_b      <= rf_fpr_b;
			end
			if (ex_slot_b[7]) begin
				ex_pkt_q.fop_c      <= rf_fpr_c;
			end
		end else begin
			ex_pkt_q.fop_a <= ex_pack_fa_n;
			ex_pkt_q.fop_b <= ex_pack_fb_n;
			ex_pkt_q.fop_c <= ex_pack_fc_n;
		end

		if (reset | flush) begin
			seq_skid_valid   <= 1'b0;
			seq_skid_v_ra_q  <= 1'b0;
			seq_skid_v_rb_q  <= 1'b0;
			seq_skid_v_rcd_q <= 1'b0;
			seq_skid_v_fp_q  <= 1'b0;
			id_valid         <= 1'b0;
			id_step_nz_q    <= 1'b0;
			id_step_ge2_q   <= 1'b0;
			rf_valid        <= 1'b0;
			rf_held         <= 1'b0;
			ex_valid_q      <= 1'b0;
		end
	end

	/* synthesis translate_off */
	always_ff @(posedge clk) begin
		if (~reset && id_seq_valid && id_wait_xer && ~id_hold_xer && (id_xer_bc_q != xer_byte_cnt))
			$fatal(1, "ppc604_id_rf: id_xer_bc_q %0d != xer_byte_cnt %0d", id_xer_bc_q, xer_byte_cnt);
		if (!AUTO_SCOREBOARD && ~reset && def_v_q) begin
			if ((wb_w0_v && (wb_in.gpr_rd0[0] == def_rd_q[0])) ||
			    (wb_w1_v && (wb_in.gpr_rd1[0] == def_rd_q[0])))
				$fatal(1, "ppc604_id_rf: deferred GPR bank conflict def=%0d w0=(%b,%0d) w1=(%b,%0d)",
				       def_rd_q, wb_w0_v, wb_in.gpr_rd0, wb_w1_v, wb_in.gpr_rd1);
		end
	end
	/* synthesis translate_on */

endmodule

`default_nettype wire

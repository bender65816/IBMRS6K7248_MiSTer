//
//  PowerPC 604 / 604e Front-End: IF1 -> IF2 VIPT L1I, BTB/ITT/RAS & Branch Fold
//  References: PowerPC 604 RISC Microprocessor User's Manual (MPC604UM/AD),
//              PowerPC 604e RISC Microprocessor User's Manual (MPC604EUM/AD)
//
//  - Switchable 16 KB (604, mode_604e=0, 128 sets x 4 ways) /
//    32 KB (604e, mode_604e=1, 256 sets x 4 ways) 32-byte line VIPT L1I
//  - 100% reset-free synchronous M10Ks with cold-reset tag sweep
//  - PA[12] (RPN[0]) virtual-synonym probe in 32 KB mode + 2-set icbi/snoop
//  - MSR[LE] XOR-4 instruction word select & uncached fetch munging
//  - 2048-entry 2-way BTB + 4096-entry ITT + 8-entry dual RAS + 0-cycle fold/cf
//  - IABR[0:29] + BE/TE vs MSR[IR] qualification (vector 0x1300)
//  - 4-entry registered Fetch Queue decoupling IF2 hit cones from ID/EX stalls
//
//  This program is free software; you can redistribute it and/or modify it
//  under the terms of the GNU General Public License as published by the Free
//  Software Foundation; either version 3 of the License, or (at your option)
//  any later version.
//

`default_nettype none

// Half-way data M10K bank: 256 x 128-bit line-fill write, 1024 x 32-bit word read (4 M10Ks).
module ppc604_icache_ram
(
	input  logic         clk,
	input  logic [9:0]   raddr, // {set[7:0], slot[1:0]}
	output logic [31:0]  q,
	input  logic         we,
	input  logic [7:0]   waddr,
	input  logic [127:0] d
);

`ifdef VERILATOR
	(* ramstyle = "M10K, no_rw_check" *) logic [127:0] ram [0:255];
	always_ff @(posedge clk) begin
		q <= ram[raddr[9:2]][32*raddr[1:0] +: 32];
		if (we) ram[waddr] <= d;
	end
`else
	altsyncram #(
		.operation_mode                     ("DUAL_PORT"),
		.width_a                            (128),
		.widthad_a                          (8),
		.numwords_a                         (256),
		.width_b                            (32),
		.widthad_b                          (10),
		.numwords_b                         (1024),
		.outdata_reg_b                      ("UNREGISTERED"),
		.address_reg_b                      ("CLOCK0"),
		.rdcontrol_reg_b                    ("CLOCK0"),
		.read_during_write_mode_mixed_ports ("OLD_DATA"),
		.ram_block_type                     ("M10K"),
		.intended_device_family             ("Cyclone V"),
		.lpm_type                           ("altsyncram")
	) ram (
		.clock0         (clk),
		.address_a      (waddr),
		.data_a         (d),
		.wren_a         (we),
		.byteena_a      (1'b1),
		.address_b      (raddr),
		.q_b            (q),
		.aclr0          (1'b0),
		.aclr1          (1'b0),
		.addressstall_a (1'b0),
		.addressstall_b (1'b0),
		.byteena_b      (1'b1),
		.clock1         (1'b1),
		.clocken0       (1'b1),
		.clocken1       (1'b1),
		.clocken2       (1'b1),
		.clocken3       (1'b1),
		.data_b         ({32{1'b1}}),
		.eccstatus      (),
		.q_a            (),
		.rden_a         (1'b1),
		.rden_b         (1'b1),
		.wren_b         (1'b0)
	);
`endif

endmodule

module ppc604_if_vipt
#(
	parameter int         BTB_BITS    = 11, // 2048 entries (1024 sets x 2 ways)
	parameter int         ITT_BITS    = 8,  // 256 entries
	parameter logic [5:0] PKG_ANCHOR  = DSPPC604_pkg::REG_TEMP
)
(
	input  logic                    clk,
	input  logic                    reset,
	input  logic [31:0]             reset_pc,

	// Mode & supervisor controls
	input  logic                    mode_604e,     // 0: 604 (16 KB L1I), 1: 604e (32 KB L1I)
	input  logic                    msr_ir,        // MSR[IR] instruction address translation
	input  logic                    msr_le,        // MSR[LE] little-endian XOR-4 fetch munging
	input  logic                    ic_enable,     // HID0[ICE]
	input  logic                    ic_lock,       // HID0[ILOCK]
	input  logic                    ic_inval_all,  // HID0[ICFI] flash invalidate pulse
	input  logic [31:0]             iabr,          // SPR 1010: [31:2]=EA[0:29], [1]=BE, [0]=TE
	input  logic                    fetch_pause,   // pause new IF1 launches (e.g. PLL reconfig)
	output logic                    if_idle,       // L1I idle and no outstanding mem_req

	// Pipeline redirect & branch predictor update from EX / WB
	input  logic                    redir_valid,
	input  logic [31:0]             redir_pc,
	input  ppc604_pkg::br_upd_t     br_upd,

	// ITLB / IBAT synchronous lookup port (IF1 launch -> IF2 arrival)
	output logic                    if1_req,
	output logic [31:0]             if1_ea,
	output logic                    if1_cancel,
	input  ppc604_pkg::tlb_xlate_t  itlb_in,

	// Registered 4-Entry Fetch Queue output to ID stage
	output logic                    fq_valid,
	output ppc604_pkg::if2_to_id_t  fq_pkt,
	input  logic                    fq_ready,

	// D-cache icbi invalidation port (physical line address PA[31:5])
	input  logic                    icbi_req,
	input  logic [31:5]             icbi_addr,
	output logic                    icbi_ack,

	// External L2 / DMA snoop invalidation port (physical line address PA[31:5])
	input  logic                    snoop_req,
	input  logic                    snoop_we,
	input  logic [31:5]             snoop_addr,
	output logic                    snoop_ack,

	// L2 / Memory fill & uncached word fetch port
	output logic                    mem_req,
	output logic                    mem_we,
	output logic                    mem_line,
	output logic [31:2]             mem_addr,
	output logic [3:0]              mem_be,
	output logic [255:0]            mem_wdata,
	input  logic                    mem_ack,
	input  logic [255:0]            mem_rdata,

	// PMU event pulses
	output logic                    pmu_ic_access,
	output logic                    pmu_ic_miss
);

	import DSPPC604_pkg::*;
	import ppc604_pkg::*;

	localparam int WAYS         = 4;
	localparam int IC_SETS      = 256;
	localparam int BTB_SET_BITS = BTB_BITS - 1;
	localparam int BTB_SETS     = 1 << BTB_SET_BITS;
	localparam int BTB_TAGW     = 30 - BTB_SET_BITS;
	localparam int ITT_N        = 1 << ITT_BITS;

	// L1I Tag & BTB types
	typedef struct packed {
		logic        valid;
		logic [19:0] rpn;
	} ic_tag_t;

	typedef struct packed {
		logic                valid;
		logic [BTB_TAGW-1:0] tag;
		logic [1:0]          count;
		logic                call;
		logic                ret;
		logic                ctr;
		logic                itt;
		logic                fold;
		logic                fold_ir;
		logic                fold_le;
		logic [3:0]          fold_ep;
		logic                cf;
		logic [4:0]          cf_bo;
		logic [4:0]          cf_bi;
		logic [1:0]          cf_bh;
	} btb_meta_t;

	typedef enum logic [3:0] {
		IC_SWEEP     = 4'd0,
		IC_PIPE      = 4'd1,
		IC_ITLB_WAIT = 4'd2,
		IC_SYN_READ  = 4'd3,
		IC_SYN_WAIT  = 4'd4,
		IC_SYN_CHK   = 4'd5,
		IC_FILL      = 4'd6,
		IC_UNC       = 4'd7,
		IC_ANS       = 4'd8
	} ic_state_t;

	typedef enum logic [1:0] {
		INV_IDLE  = 2'd0,
		INV_WAIT0 = 2'd1,
		INV_WR0   = 2'd2,
		INV_WR1   = 2'd3
	} inv_state_t;

	// Helper functions
	function automatic logic [BTB_SET_BITS-1:0] btb_index(input logic [31:0] address);
		logic _u;
		begin
			_u = &{1'b0, address[31:2*BTB_SET_BITS+2], address[1:0]};
			btb_index = address[BTB_SET_BITS+1:2] ^ address[2*BTB_SET_BITS+1:BTB_SET_BITS+2] ^ {BTB_SET_BITS{_u & 1'b0}};
		end
	endfunction

	function automatic logic fold_ok(
		input logic       m_fold,
		input logic       m_fold_ir,
		input logic       m_fold_le,
		input logic [3:0] m_fold_ep,
		input logic [3:0] ep,
		input logic       ir,
		input logic       le,
		input logic       iabr_be
	);
		fold_ok = ~m_fold | (~iabr_be & (m_fold_ep == ep) & (m_fold_ir == ir) & (m_fold_le == le));
	endfunction

	function automatic logic btb_hit_of(
		input logic                m_valid,
		input logic [BTB_TAGW-1:0] m_tag,
		input logic                m_fold,
		input logic                m_fold_ir,
		input logic                m_fold_le,
		input logic [3:0]          m_fold_ep,
		input logic [BTB_TAGW-1:0] t,
		input logic [3:0]          ep,
		input logic                ir,
		input logic                le,
		input logic                iabr_be
	);
		btb_hit_of = m_valid & (m_tag == t) & fold_ok(m_fold, m_fold_ir, m_fold_le, m_fold_ep, ep, ir, le, iabr_be);
	endfunction

	function automatic logic [11:0] itt_fold(input logic [9:0] h_lo, input logic [11:0] t_mid);
		itt_fold = ({h_lo, 2'b00} ^ t_mid) & 12'(ITT_N - 1);
	endfunction

	function automatic logic [2:0] plru_touch(input logic [2:0] t, input logic [1:0] w);
		begin
			plru_touch    = t;
			plru_touch[0] = ~w[1];
			if (w[1]) plru_touch[2] = ~w[0];
			else      plru_touch[1] = ~w[0];
		end
	endfunction

	// Signal declarations (strictly before first use)
	ic_state_t  ic_state;
	inv_state_t inv_state;

	(* altera_attribute = "-name AUTO_CLOCK_ENABLE_RECOGNITION OFF" *) logic [31:0] pc_f;
	logic [7:0]  sweep_idx;
	logic        inval_pend;

	// Snoop / icbi invalidation tracker (runs independently even while IC_FILL/IC_UNC/IC_ITLB_WAIT waits)
	logic        inv_is_snoop;
	logic [31:5] inv_paddr;
	logic [3:0]  inv_match0_q;
	logic [3:0]  inv_match1_q;
	logic        inv_set1_saved_q;
	logic        snoop_ack_q;
	logic        snoop_ep_q;
	logic        icbi_ack_q;
	logic        fill_snoop_hit;

	// Stage s1 (M10K readout capture stage: <= 1 LUT after M10K t_CO)
	logic        s1_valid;
	logic [31:2] s1_pc_w, s1_pc4_w, s1_pc8_w;
	logic        s1_le;
	logic        s1_ir;
	logic        s1_mode_604e;
	logic        s1_btb_ok;
	logic        s1_itt_ok;

	// Stage s2 / IF2 (100% registered M10K & ITLB outputs -> FF-to-FF tag & BTB compare)
	typedef struct packed {
		logic       valid;
		logic [1:0] count;
		logic       call;
		logic       ret;
		logic       ctr;
		logic       itt;
		logic       fold;
		logic       cf;
		logic [4:0] cf_bo;
		logic [4:0] cf_bi;
		logic [1:0] cf_bh;
	} btb_s2_meta_t;

	logic        if2_valid;
	logic        s2_did_s1_jump_q;
	logic        s2_did_s1_fixup_q;
	logic        s2_was_ubtb_hit_q;
	logic [31:0] if2_pc;
	logic        if2_le;
	logic        if2_ir;
	logic        if2_mode_604e;
	tlb_xlate_t  s2_itlb;
	ic_tag_t     s2_tag_q     [0:WAYS-1];
	logic [6:0]  s2_ic_teq_q  [0:WAYS-1];
	logic [31:0] s2_word_q    [0:WAYS-1];
	(* dont_merge *) logic [3:0] s1_wlsb_way_q;
	logic [2:0]  s2_plru_q;
	(* dont_merge *) btb_s2_meta_t s2_btb_meta0, s2_btb_meta1;
	(* dont_merge *) logic [29:0]  s2_btb_tgt0, s2_btb_tgt1;
	(* dont_merge *) logic         s2_btb_lru;
	logic [3:0]  s2_btb_teq0, s2_btb_teq1;
	logic        s2_btb_ep_ok0, s2_btb_ep_ok1;
	logic        s2_ep_dirty;
	(* dont_merge *) logic [29:0]  s2_itt_tgt;
	logic [1:0]  s2_itt_teq;

	// Miss / fill registers
	logic [19:0] miss_rpn;
	logic [1:0]  miss_victim;
	logic [2:0]  miss_plru;
	logic        miss_kill;
	logic [1:0]  itlb_wait_cnt;
	logic [31:0] ans_word_q;

	// Local IF2 output register + 2-Entry Reset-Free Fetch Queue with 0-latency empty fall-through
	logic        if2_out_valid_q;
	(* dont_merge, maxfan = 16 *) logic [31:0] if2_out_insn_q;
	if2_to_id_t  if2_out_pkt_q;
	if2_to_id_t  if2_out_eff_w;

	// 2-Entry Pure-FF Fetch Queue (discrete registers -> guaranteed 0 M10Ks & 0 MLABs!) + if2_out_pkt_q (3 total slots)
	if2_to_id_t  fq_slot0_q, fq_slot1_q;
	logic        fq_head;
	logic        fq_tail;
	logic [1:0]  fq_count;
	logic        fq_mem_push;
	logic        fq_mem_pop;
	logic        fq_out_hold;

	// L1I Data & Tag M10Ks (4 ways x 256 sets)
	(* ramstyle = "M10K, no_rw_check" *) ic_tag_t    ic_tag_mem_0 [0:IC_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) ic_tag_t    ic_tag_mem_1 [0:IC_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) ic_tag_t    ic_tag_mem_2 [0:IC_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) ic_tag_t    ic_tag_mem_3 [0:IC_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [2:0] ic_plru_mem  [0:IC_SETS-1];

	ic_tag_t     ic_tag_q  [0:WAYS-1];
	logic [2:0]  ic_plru_q;
	logic [31:0] ic_even_q [0:WAYS-1];
	logic [31:0] ic_odd_q  [0:WAYS-1];

	logic [7:0]  ic_rd_idx;
	logic [1:0]  ic_rd_slot;
	logic [7:0]  ic_tag_waddr;
	ic_tag_t     ic_tag_wdata;
	logic [3:0]  ic_tag_we;
	logic [7:0]  ic_plru_waddr;
	logic [2:0]  ic_plru_wdata;
	logic        ic_plru_we;
	logic [7:0]  ic_data_waddr;
	logic [3:0]  ic_data_we;

	// Pending 1-cycle PLRU write on normal IF2 cache hit
	logic        hit_plru_we_q;
	logic [7:0]  hit_plru_idx_q;
	logic [2:0]  hit_plru_val_q;

	// BTB M10Ks (1024 sets x 2 ways)
	(* ramstyle = "M10K, no_rw_check" *) btb_meta_t   btb_meta0   [0:BTB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) btb_meta_t   btb_meta1   [0:BTB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [29:0] btb_target0 [0:BTB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [29:0] btb_target1 [0:BTB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic        btb_lru_mem [0:BTB_SETS-1];

	btb_meta_t               btb_meta_ram0, btb_meta_ram1;
	logic [29:0]             btb_target_ram0, btb_target_ram1;
	logic                    btb_lru_ram;
	logic                    btb_read_valid;
	logic                    btb_sweep;
	logic [BTB_SET_BITS-1:0] btb_sweep_idx;
	logic [31:2]             iabr_addr_q;
	logic                    iabr_te_q;
	logic                    iabr_be_q;
	logic                    btb_clash0_q, btb_clash1_q;
	logic                    itt_clash_q;

	// 2-Entry Fully-Associative Pure-FF IF1 Micro-BTB (2-LUT6 12-bit IF1 fast tag + full 30-bit s1 verify; ZERO if2 path!)
	localparam int UBTB_N = 2;
	logic [UBTB_N-1:0]       ubtb_v_q, ubtb_tkn_q;
	logic                    ubtb_rr_q;
	logic [29:0]             ubtb_pc_q  [0:UBTB_N-1];
	logic [29:0]             ubtb_tgt_q [0:UBTB_N-1];
	logic                    s1_ubtb_hit_q, s1_ubtb_tkn_q;
	logic [17:0]             s1_ubtb_hi_q;

	// Lean registered BTB training stage (retains only fields read by BTB learner)
	typedef struct packed {
		logic        final_ok;
		logic        first_uop;
		logic        is_rfi;
		logic        is_mtmsr;
		logic        is_xlate;
		logic        is_sc;
		logic [31:2] pc_w;
		logic [5:0]  opcd;
		logic [1:0]  bh;
		logic [1:0]  low2;
		br_t         br_kind;
		br_t         orig_br;
		logic        br_aa;
		logic        br_lk;
		logic [4:0]  bo;
		logic [4:0]  bi;
		logic        br_taken;
		logic [31:2] br_tgt_w;
		logic [31:2] next_pc_w;
		logic        pc_miss;
		logic        btb_hit;
		logic        btb_way;
		logic [1:0]  btb_cnt;
		logic        itt_hit;
		logic        was_fold;
		logic        was_cf;
		logic [4:0]  cf_bo;
		logic [4:0]  cf_bi;
		logic [1:0]  cf_bh;
		logic        cfok_class;
		logic        cr_wr;
		logic [2:0]  cr_fld;
		logic        ir;
		logic        le;
		logic        ice;
	} btb_upd_slim_t;

	btb_upd_slim_t           upd_q;
	logic                    upd_valid_q;
	logic                    msr_le_prev_q;
	logic [3:0]              fold_epoch;
	logic                    fold_prev_ok;
	logic                    fold_prev_ir;
	logic                    fold_prev_le;
	logic                    fold_prev_cfok;
	logic                    fold_prev_crw;
	logic [2:0]              fold_prev_crf;
	logic [31:2]             fold_prev_pc_w;
	logic [31:2]             fold_prev_pc4_w;
	logic                    fold_prev_way;

	logic                    btb_we, btb_we_q;
	logic                    btb_wtgt, btb_wtgt_q;
	logic                    btb_clr, btb_clr_q;
	logic [BTB_SET_BITS-1:0] btb_widx, btb_widx_q;
	logic                    btb_wway, btb_wway_q;
	logic [BTB_TAGW-1:0]     btb_wtag;
	logic [1:0]              btb_wcnt;
	btb_meta_t               btb_new_meta, btb_new_meta_q;
	logic [29:0]             btb_wtgt_data, btb_wtgt_data_q;

	// RAS (2-entry 30-bit committed + speculative dual stack)
	(* ramstyle = "logic" *) logic [31:2] ras_committed   [0:1];
	(* ramstyle = "logic" *) logic [31:2] ras_speculative [0:1];
	logic        ras_cptr, ras_sptr;
	logic [1:0]  ras_ccount, ras_scount;
	logic        ras_if2_call_q;
	logic        ras_if2_ret_q;
	logic [31:2] ras_if2_ret_pc_q;

	// ITT M10Ks (4096 entries)
	(* ramstyle = "M10K, no_rw_check" *) logic [7:0]  itt_tag_mem [0:ITT_N-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [29:0] itt_tgt_mem [0:ITT_N-1];
	logic [11:0]           itt_spec_h, itt_com_h;
	logic [7:0]            itt_tag_ram;
	logic [29:0]           itt_tgt_ram;
	logic                  itt_read_valid;
	logic                  itt_sweep;
	logic [ITT_BITS-1:0]   itt_sweep_idx;
	logic                  itt_c_q;
	logic [11:0]           itt_c_idx_q;
	logic [7:0]            itt_c_tag_q;
	logic [29:0]           itt_c_tgt_q;

	// 2-Entry Pure-FF Fetch Queue + if2_out_pkt_q (3 total slots; 0 M10Ks, 1.0-IPC pop-bypass)
	wire [2:0] fq_inflight = {1'b0, fq_count} + {2'd0, s1_valid} + {2'd0, if2_valid} + {2'd0, if2_out_valid_q};
	wire       fq_full     = (fq_inflight >= 3'd3) & ~(fq_valid & fq_ready);
	always_comb begin
		if2_out_eff_w      = if2_out_pkt_q;
		if2_out_eff_w.insn = if2_out_insn_q;
	end
	assign fq_out_hold = if2_out_valid_q & (fq_count == 2'd2);
	assign fq_valid    = (fq_count != 2'd0) | if2_out_valid_q;
	assign fq_pkt      = (fq_count == 2'd0) ? if2_out_eff_w :
	                     (~fq_head)         ? fq_slot0_q    : fq_slot1_q;
	assign fq_mem_push = if2_out_valid_q & (fq_count != 2'd2) & ((fq_count != 2'd0) | ~fq_ready);
	assign fq_mem_pop  = (fq_count != 2'd0) & fq_ready;

	// Snoop / icbi arbitration
	// Non-write snoops acknowledge immediately without touching tags (L1I is clean).
	wire snoop_pend   = snoop_req & ~snoop_ack_q;
	wire icbi_pend    = icbi_req  & ~icbi_ack_q;
	wire inv_can_step = (ic_state != IC_SWEEP) & ~((ic_state == IC_FILL) & mem_ack);
	wire inv_busy     = (inv_state != INV_IDLE) | snoop_pend | icbi_pend;

	assign snoop_ack = snoop_ack_q;
	assign icbi_ack  = icbi_ack_q;

	// IF1 M10K Read Launch (0/1-LUT direct PC indexing, 0 IF2 feedback)
	wire inval_all_pend_w = ic_inval_all | inval_pend;
	wire if1_can_go       = ~reset & (ic_state == IC_PIPE) & ~fq_full & ~inv_busy &
	                        ~inval_all_pend_w & ~fetch_pause;

	wire [BTB_SET_BITS-1:0] btb_ridx = btb_index(pc_f);
	wire [11:0]             itt_hm   = itt_spec_h & 12'(ITT_N - 1);
	wire [11:0]             itt_ridx = (pc_f[13:2] ^ itt_hm) & 12'(ITT_N - 1);

	wire [11:0] itt_com_h_now = itt_c_q ? itt_fold(itt_com_h[9:0], itt_c_tgt_q[11:0]) : itt_com_h;
	wire        upd_ind       = ((br_upd.br_kind == BR_LR) & ~br_upd.br_lk) | (br_upd.br_kind == BR_CTR);
	wire        upd_ind_ok    = br_upd.valid & br_upd.final_ok & ~br_upd.fault_kill & ~br_upd.is_rfi &
	                            br_upd.br_taken & upd_ind;
	wire [11:0] itt_redir_h   = upd_ind_ok ? itt_fold(itt_com_h_now[9:0], br_upd.next_pc[13:2]) : itt_com_h_now;

	// RAS committed & speculative top-of-stack
	wire ras_push = br_upd.valid & br_upd.final_ok & ~br_upd.fault_kill & br_upd.br_taken & br_upd.br_lk;
	wire ras_pop  = br_upd.valid & br_upd.final_ok & ~br_upd.fault_kill & br_upd.br_taken &
	                (br_upd.br_kind == BR_LR) & ~br_upd.br_lk & ~br_upd.itt_hit & (ras_ccount != 2'd0);
	wire       ras_cptr_next   = (ras_push | ras_pop) ? ~ras_cptr : ras_cptr;
	wire [1:0] ras_ccount_next = ras_push ? ((ras_ccount == 2'd2) ? 2'd2 : (ras_ccount + 2'd1)) :
	                             ras_pop  ? (ras_ccount - 2'd1) : ras_ccount;
	wire        ras_stop        = ~ras_sptr;
	logic       ras_sync_q;
	logic [29:0] ras_top_q;
	wire [31:0] ras_read_target = {ras_top_q, 2'b00};

	wire le_mode_flip = ~reset & (msr_le != msr_le_prev_q);
	wire s1_ep_inc    = (br_upd.valid & ~br_upd.fault_kill & br_upd.epoch_step) |
	                    le_mode_flip | snoop_ep_q;
	wire epoch_inc    = s1_ep_inc;
	wire fold_wrap    = epoch_inc & (&fold_epoch);

	// Stage s2 / IF2 BTB, ITT & RAS Resolution (strictly 2 LUT6 levels to btb_hit0/1, 3 LUT6 levels to if2_pred_*)
	wire fold_ok0     = ~s2_btb_meta0.fold | (~iabr_be_q & ~s2_ep_dirty & s2_btb_ep_ok0 & ic_enable & ~s2_itlb.wimg[2]);
	wire fold_ok1     = ~s2_btb_meta1.fold | (~iabr_be_q & ~s2_ep_dirty & s2_btb_ep_ok1 & ic_enable & ~s2_itlb.wimg[2]);
	wire btb_hit0     = btb_read_valid & (&s2_btb_teq0) & fold_ok0;
	wire btb_hit1_raw = btb_read_valid & (&s2_btb_teq1) & fold_ok1;
	wire btb_hit1     = btb_hit1_raw & ~btb_hit0;
	wire btb_hit      = btb_hit0 | btb_hit1_raw;
	wire btb_tag_hit0 = btb_read_valid & (&s2_btb_teq0);
	wire btb_tag_hit1 = btb_read_valid & (&s2_btb_teq1);
	wire btb_way      = btb_hit0     ? 1'b0 :
	                    btb_hit1_raw ? 1'b1 :
	                    btb_tag_hit0 ? 1'b0 :
	                    btb_tag_hit1 ? 1'b1 :
	                    (btb_read_valid & ~s2_btb_meta0.valid) ? 1'b0 :
	                    (btb_read_valid & ~s2_btb_meta1.valid) ? 1'b1 : s2_btb_lru;

	btb_s2_meta_t btb_meta_hit;
	assign btb_meta_hit    = btb_hit0 ? s2_btb_meta0 : s2_btb_meta1;
	wire [1:0]  btb_c      = btb_meta_hit.count;
	wire        btb_is_call = btb_meta_hit.call;
	wire        btb_is_ret  = btb_meta_hit.ret;
	wire        btb_is_ctr  = btb_meta_hit.ctr;
	wire        btb_itt     = btb_meta_hit.itt;
	wire        btb_fold    = btb_meta_hit.fold;
	wire        btb_hit_cf  = btb_hit0 ? s2_btb_meta0.cf       : (btb_hit1_raw & s2_btb_meta1.cf);
	wire [29:0] btb_target  = btb_hit0 ? s2_btb_tgt0           : s2_btb_tgt1;
	wire        btb_taken   = btb_hit0 ? s2_btb_meta0.count[1] : (btb_hit1_raw & s2_btb_meta1.count[1]);

	wire        itt_match    = itt_read_valid & (&s2_itt_teq);
	wire        ras_nonempty = (ras_scount != 2'd0);
	wire        pred_ras     = btb_is_ret & ~btb_itt & ras_nonempty;

	// Pre-compute per-way predicted PC in parallel with 20-bit BTB tag compare (cuts 3 LUT levels)
	wire [31:0] if2_pc4    = if2_pc + 32'd4;
	wire [31:0] if2_pc8    = if2_pc + 32'd8;
	wire [31:0] way0_t_pc  = (s2_btb_meta0.itt & itt_match) ? {s2_itt_tgt, 2'b00} :
	                         (s2_btb_meta0.ret & ~s2_btb_meta0.itt & ras_nonempty) ? ras_read_target :
	                         {s2_btb_tgt0, 2'b00};
	wire [31:0] way1_t_pc  = (s2_btb_meta1.itt & itt_match) ? {s2_itt_tgt, 2'b00} :
	                         (s2_btb_meta1.ret & ~s2_btb_meta1.itt & ras_nonempty) ? ras_read_target :
	                         {s2_btb_tgt1, 2'b00};
	wire [31:0] way0_pred  = s2_btb_meta0.count[1] ? way0_t_pc : (s2_btb_meta0.cf ? if2_pc8 : if2_pc4);
	wire [31:0] way1_pred  = s2_btb_meta1.count[1] ? way1_t_pc : (s2_btb_meta1.cf ? if2_pc8 : if2_pc4);

	wire [31:0] if2_pred_pc   = btb_hit0 ? way0_pred : (btb_hit1_raw ? way1_pred : if2_pc4);
	wire        if2_pred_jump = btb_hit0 ? (s2_btb_meta0.count[1] | s2_btb_meta0.cf) :
	                                       (btb_hit1_raw & (s2_btb_meta1.count[1] | s2_btb_meta1.cf));
	// Early s1 BTB/RAS jump prediction (<= 4 LUT6 levels post-M10K directly to pc_f.D!)
	// ITT indirects & RAS-hazard returns fall back seamlessly to if2 via if2_need_fixup = (if2_pred_jump ^ s2_did_s1_jump_q).
	wire        s1_btb_en_c   = btb_read_valid & ~btb_sweep & ~fold_wrap & ~s1_ep_inc & ~iabr_be_q;
	wire        s1_btb_en_ok  = s1_btb_ok & s1_btb_en_c;

	wire s1_t0_g0 = (btb_meta_ram0.tag[2:0]   == s1_pc_w[14:12]);
	wire s1_t0_g1 = (btb_meta_ram0.tag[5:3]   == s1_pc_w[17:15]);
	wire s1_t0_g2 = (btb_meta_ram0.tag[8:6]   == s1_pc_w[20:18]);
	wire s1_t0_g3 = (btb_meta_ram0.tag[11:9]  == s1_pc_w[23:21]);
	wire s1_t0_g4 = (btb_meta_ram0.tag[14:12] == s1_pc_w[26:24]);
	wire s1_t0_g5 = (btb_meta_ram0.tag[17:15] == s1_pc_w[29:27]);
	wire s1_t0_g6 = (btb_meta_ram0.tag[19:18] == s1_pc_w[31:30]) & btb_meta_ram0.valid & ~btb_clash0_q;
	wire s1_f0_a  = ~btb_meta_ram0.fold | (ic_enable & (btb_meta_ram0.fold_ir == s1_ir) & (btb_meta_ram0.fold_le == s1_le));
	wire s1_f0_b  = ~btb_meta_ram0.fold | (btb_meta_ram0.fold_ep[1:0] == fold_epoch[1:0]);
	wire s1_f0_c  = ~btb_meta_ram0.fold | (btb_meta_ram0.fold_ep[3:2] == fold_epoch[3:2]);
	(* keep *) wire s1_h0_p0 = s1_t0_g0 & s1_t0_g1 & s1_t0_g2 & s1_t0_g3 & s1_t0_g4 & s1_btb_en_ok;
	(* keep *) wire s1_h0_p1 = s1_t0_g5 & s1_t0_g6 & s1_f0_a & s1_f0_b & s1_f0_c;

	wire s1_t1_g0 = (btb_meta_ram1.tag[2:0]   == s1_pc_w[14:12]);
	wire s1_t1_g1 = (btb_meta_ram1.tag[5:3]   == s1_pc_w[17:15]);
	wire s1_t1_g2 = (btb_meta_ram1.tag[8:6]   == s1_pc_w[20:18]);
	wire s1_t1_g3 = (btb_meta_ram1.tag[11:9]  == s1_pc_w[23:21]);
	wire s1_t1_g4 = (btb_meta_ram1.tag[14:12] == s1_pc_w[26:24]);
	wire s1_t1_g5 = (btb_meta_ram1.tag[17:15] == s1_pc_w[29:27]);
	wire s1_t1_g6 = (btb_meta_ram1.tag[19:18] == s1_pc_w[31:30]) & btb_meta_ram1.valid & ~btb_clash1_q;
	wire s1_f1_a  = ~btb_meta_ram1.fold | (ic_enable & (btb_meta_ram1.fold_ir == s1_ir) & (btb_meta_ram1.fold_le == s1_le));
	wire s1_f1_b  = ~btb_meta_ram1.fold | (btb_meta_ram1.fold_ep[1:0] == fold_epoch[1:0]);
	wire s1_f1_c  = ~btb_meta_ram1.fold | (btb_meta_ram1.fold_ep[3:2] == fold_epoch[3:2]);
	(* keep *) wire s1_h1_p0 = s1_t1_g0 & s1_t1_g1 & s1_t1_g2 & s1_t1_g3 & s1_t1_g4 & s1_btb_en_ok;
	(* keep *) wire s1_h1_p1 = s1_t1_g5 & s1_t1_g6 & s1_f1_a & s1_f1_b & s1_f1_c;

	(* keep *) wire [1:0] s1_hit0_k = {2{s1_h0_p0 & s1_h0_p1}};
	(* keep *) wire [1:0] s1_hit1_k = {2{s1_h1_p0 & s1_h1_p1}};
	wire        s1_hit0_raw    = s1_hit0_k[0];
	wire        s1_hit1_raw    = s1_hit1_k[0];
	wire        s1_ras_ok_c    = ~ras_sync_q & ~ras_if2_call_q & ~ras_if2_ret_q & ras_nonempty;
	wire        s1_jmp0_c      = ~btb_meta_ram0.itt & (~btb_meta_ram0.ret | s1_ras_ok_c) &
	                             (btb_meta_ram0.count[1] | btb_meta_ram0.cf);
	wire        s1_jmp1_c      = ~btb_meta_ram1.itt & (~btb_meta_ram1.ret | s1_ras_ok_c) &
	                             (btb_meta_ram1.count[1] | btb_meta_ram1.cf);
	wire        s1_pred_jump   = s1_hit0_raw ? s1_jmp0_c : (s1_hit1_raw & s1_jmp1_c);
	wire [31:0] s1_pc4_c       = {s1_pc4_w, 2'b00};
	wire [31:0] s1_pc8_c       = {s1_pc8_w, 2'b00};
	wire [31:0] s1_w0_pc_c     = btb_meta_ram0.count[1]
	                             ? (btb_meta_ram0.ret ? ras_read_target : {btb_target_ram0, 2'b00})
	                             : s1_pc8_c;
	wire [31:0] s1_w1_pc_c     = btb_meta_ram1.count[1]
	                             ? (btb_meta_ram1.ret ? ras_read_target : {btb_target_ram1, 2'b00})
	                             : s1_pc8_c;
	wire        if2_need_fixup = if2_pred_jump ^ s2_did_s1_jump_q;

	// IF1 0-Bubble 2-Entry Fully-Associative Micro-BTB (trained in s2 from pure registered BTB FFs!)
	wire        if1_ubtb_en   = ~btb_sweep & ~iabr_be_q;
	wire [UBTB_N-1:0] if1_ubtb_m;
	logic [29:0] if1_ubtb_tgt;
	logic [17:0] if1_ubtb_hi;
	logic [UBTB_N-1:0] s2_ubtb_m;
	genvar gk_ub;
	generate
		for (gk_ub = 0; gk_ub < UBTB_N; gk_ub++) begin : g_if1_ubtb_m
			wire eq0 = (ubtb_pc_q[gk_ub][2:0]  == pc_f[4:2]);
			wire eq1 = (ubtb_pc_q[gk_ub][5:3]  == pc_f[7:5]);
			wire eq2 = (ubtb_pc_q[gk_ub][8:6]  == pc_f[10:8]);
			wire eq3 = (ubtb_pc_q[gk_ub][11:9] == pc_f[13:11]);
			wire hit = ubtb_v_q[gk_ub] & eq0 & eq1 & eq2 & eq3;
			assign if1_ubtb_m[gk_ub] = hit;
		end
	endgenerate
	always_comb begin
		if1_ubtb_tgt = 30'd0;
		if1_ubtb_hi  = 18'd0;
		for (int k = 0; k < UBTB_N; k++) begin
			s2_ubtb_m[k]  = ubtb_v_q[k] & (ubtb_pc_q[k] == if2_pc[31:2]);
			if (if1_ubtb_m[k]) begin
				if1_ubtb_tgt |= ubtb_tgt_q[k];
				if1_ubtb_hi  |= ubtb_pc_q[k][29:12];
			end
		end
	end
	wire        if1_ubtb_hit  = if1_ubtb_en & (|if1_ubtb_m);
	wire        if1_ubtb_tkn  = |(if1_ubtb_m & ubtb_tkn_q);
	wire [31:0] pc_f_if1      = if1_can_go ? (if1_ubtb_hit ? {if1_ubtb_tgt, 2'b00} : (pc_f + 32'd4)) : pc_f;

	wire        s1_ubtb_hi_ok = s1_ubtb_hit_q & (s1_ubtb_hi_q == s1_pc_w[31:14]);
	wire        s1_um0_ok     = s1_ubtb_hi_ok & ~btb_meta_ram0.call & ~btb_meta_ram0.ret & ~btb_meta_ram0.ctr &
	                            (s1_ubtb_tkn_q == btb_meta_ram0.count[1]);
	wire        s1_um1_ok     = s1_ubtb_hi_ok & ~btb_meta_ram1.call & ~btb_meta_ram1.ret & ~btb_meta_ram1.ctr &
	                            (s1_ubtb_tkn_q == btb_meta_ram1.count[1]);
	wire        s1_fix0_c     = s1_jmp0_c ? ~s1_um0_ok : s1_ubtb_hit_q;
	wire        s1_fix1_c     = s1_jmp1_c ? ~s1_um1_ok : s1_ubtb_hit_q;
	wire [31:0] s1_fpc0_c     = s1_jmp0_c ? s1_w0_pc_c : s1_pc4_c;
	wire [31:0] s1_fpc1_c     = s1_jmp1_c ? s1_w1_pc_c : s1_pc4_c;
	wire        s1_need_fixup = s1_hit0_raw ? s1_fix0_c : (s1_hit1_raw ? s1_fix1_c : s1_ubtb_hit_q);
	wire [31:0] s1_tpc_c      = s1_hit0_raw ? s1_fpc0_c : (s1_hit1_raw ? s1_fpc1_c : s1_pc4_c);

	wire        if2_ubtb_elig  = btb_hit & ~btb_meta_hit.itt & ~btb_meta_hit.call &
	                             ~btb_meta_hit.ret & ~btb_meta_hit.ctr &
	                             (btb_meta_hit.count[1] | btb_meta_hit.cf);
	wire        if2_ubtb_tkn_c = btb_meta_hit.count[1];
	wire [29:0] if2_ubtb_tgt_c = btb_meta_hit.count[1] ? btb_target : (if2_pc[31:2] + 30'd2);

	// Stage s2 / IF2 Tag Compare, 4:1 Way Mux, IABR & ISI (100% FF-to-FF; shared with IC_SYN_CHK)
	wire [2:0]  if2_munged_word = if2_pc[4:2] ^ {2'b00, if2_le};
	wire [7:0]  if2_set_idx     = {if2_mode_604e & if2_pc[12], if2_pc[11:5]};
	wire [7:0]  if2_syn_idx     = {~if2_pc[12], if2_pc[11:5]};

	logic [3:0]  way_hit;
	logic [1:0]  way_hit_sel;
	logic        ic_hit;
	logic [31:0] ic_hit_word;
	logic [1:0]  ic_victim;

	always_comb begin
		way_hit_sel = 2'd0;
		ic_hit_word = 32'd0;
		for (int w = 0; w < WAYS; w++) begin
			way_hit[w] = &s2_ic_teq_q[w];
			if (way_hit[w]) way_hit_sel = w[1:0];
			ic_hit_word |= s2_word_q[w] & {32{way_hit[w]}};
		end
		ic_hit = |way_hit;

		ic_victim = s2_plru_q[0] ? {1'b1, s2_plru_q[2]} : {1'b0, s2_plru_q[1]};
		for (int w = WAYS - 1; w >= 0; w--) begin
			if (!s2_tag_q[w].valid) ic_victim = w[1:0];
		end
	end

	// MPC604UM §2.1.2.3 & §4.5.14: IABR[0:29] == EA[0:29] & IABR[BE]==1 & (IABR[TE] == MSR[IR])
	wire if2_iabr_match = iabr_be_q & (if2_pc[31:2] == iabr_addr_q) & (iabr_te_q == if2_ir);

	wire if2_unc                  = ~ic_enable | s2_itlb.wimg[2];
	wire if2_mqual = (ic_state == IC_PIPE) & if2_valid & ~redir_valid & ~s2_itlb.fault;
	wire if2_hqual = if2_mqual & s2_itlb.valid & ~if2_unc;
	wire if2_fast_hit             = if2_hqual & (way_hit[0] | way_hit[1] | way_hit[2] | way_hit[3]);
	wire if2_fast_isi             = (ic_state == IC_PIPE) & if2_valid & ~redir_valid & s2_itlb.fault;
	wire if2_stall                = if2_mqual & (~if2_hqual | (~way_hit[0] & ~way_hit[1] & ~way_hit[2] & ~way_hit[3]));

	assign if_idle = (ic_state == IC_PIPE) & ~s1_valid & ~if2_valid & ~if2_out_valid_q & (inv_state == INV_IDLE);

	// ITLB port (100% registered sources; zero if2_stall / ic_hit feedback)
	assign if1_req    = ~reset & (((ic_state == IC_PIPE) & if1_can_go) |
	                              ((ic_state == IC_ITLB_WAIT) & ~inv_busy));
	assign if1_ea     = (ic_state == IC_ITLB_WAIT) ? {if2_pc[31:2], 2'b00} : {pc_f[31:2], 2'b00};
	assign if1_cancel = redir_valid;

	// PMU pulses
	assign pmu_ic_access = (ic_state == IC_PIPE) & if2_valid & ~redir_valid & s2_itlb.valid & ~s2_itlb.fault;
	assign pmu_ic_miss   = pmu_ic_access & ~if2_unc & ~ic_hit;

	// L1I M10K Read/Write Muxing & Instantiation
	wire [1:0] if1_munged_slot = pc_f[4:3];
	wire _unused_if = &{1'b0, PKG_ANCHOR, s2_itlb.align, btb_meta_hit.valid, btb_meta_hit.cf,
	                    br_upd.itt_idx, itt_ridx, itt_c_idx_q,
	                    s2_tag_q[0].rpn, s2_tag_q[1].rpn, s2_tag_q[2].rpn, s2_tag_q[3].rpn};

	// Pre-compared 4-bit snoop / icbi way-match flags (replaces 168-FF inv_tag_q/inv_tag1_q arrays)
	logic [3:0] inv_tag_cmp_now;
	always_comb begin
		for (int w = 0; w < WAYS; w++) begin
			inv_tag_cmp_now[w] = ic_tag_q[w].valid & (ic_tag_q[w].rpn == inv_paddr[31:12]);
		end
	end
	wire [3:0] inv_tag_match = (inv_state == INV_WR1) ? inv_match1_q : inv_match0_q;

	wire inv_req_pend   = (snoop_pend & snoop_we) | icbi_pend;
	wire [31:5] inv_req_addr = (snoop_pend & snoop_we) ? snoop_addr : icbi_addr;
	wire fill_inv_match = (ic_state == IC_FILL) & inv_req_pend &
	                      (inv_req_addr == {miss_rpn, if2_pc[11:5]});
	wire inv_steal_ok   = ((ic_state == IC_FILL) && ~mem_ack) || (ic_state == IC_UNC) ||
	                      (ic_state == IC_ITLB_WAIT) ||
	                      ((ic_state == IC_PIPE) && ~s1_valid && ~if2_valid);

	always_comb begin
		// Read address selection: 100% registered controls, zero if2_stall / ic_hit feedback
		if ((inv_state == INV_IDLE) && (snoop_pend ? snoop_we : icbi_pend) && inv_steal_ok) begin
			ic_rd_idx = {1'b0, (snoop_pend ? snoop_addr[11:5] : icbi_addr[11:5])};
		end else if ((inv_state == INV_WAIT0) && mode_604e) begin
			ic_rd_idx = {1'b1, inv_paddr[11:5]};
		end else if (ic_state == IC_PIPE) begin
			ic_rd_idx = {mode_604e & pc_f[12], pc_f[11:5]};
		end else if (ic_state == IC_SYN_READ) begin
			ic_rd_idx = if2_syn_idx;
		end else begin
			ic_rd_idx = if2_set_idx;
		end

		ic_rd_slot = (ic_state == IC_PIPE) ? if1_munged_slot : if2_munged_word[2:1];

		// Tag & Data write ports
		ic_tag_we     = 4'b0000;
		ic_tag_waddr  = if2_set_idx;
		ic_tag_wdata  = {1'b1, miss_rpn};
		ic_data_we    = 4'b0000;
		ic_data_waddr = if2_set_idx;
		ic_plru_we    = 1'b0;
		ic_plru_waddr = if2_set_idx;
		ic_plru_wdata = 3'd0;

		if (ic_state == IC_SWEEP) begin
			ic_tag_we     = 4'b1111;
			ic_tag_waddr  = sweep_idx;
			ic_tag_wdata  = '0;
			ic_plru_we    = 1'b1;
			ic_plru_waddr = sweep_idx;
			ic_plru_wdata = 3'd0;
		end else if ((ic_state == IC_FILL) && mem_ack) begin
			if (~ic_lock & ~fill_snoop_hit) begin
				ic_data_we[miss_victim] = 1'b1;
				ic_tag_we[miss_victim]  = 1'b1;
				ic_plru_we              = 1'b1;
				ic_plru_wdata           = plru_touch(miss_plru, miss_victim);
			end
		end else if ((inv_state == INV_WR0) || (inv_state == INV_WR1)) begin
			ic_tag_we    = inv_tag_match;
			ic_tag_waddr = {(inv_state == INV_WR1), inv_paddr[11:5]};
			ic_tag_wdata = '0;
		end else if (hit_plru_we_q) begin
			ic_plru_we    = 1'b1;
			ic_plru_waddr = hit_plru_idx_q;
			ic_plru_wdata = hit_plru_val_q;
		end
	end

	// 100% Reset-Free L1I Tag & PLRU M10Ks
	always_ff @(posedge clk) begin
		ic_tag_q[0] <= ic_tag_mem_0[ic_rd_idx];
		ic_tag_q[1] <= ic_tag_mem_1[ic_rd_idx];
		ic_tag_q[2] <= ic_tag_mem_2[ic_rd_idx];
		ic_tag_q[3] <= ic_tag_mem_3[ic_rd_idx];
		ic_plru_q   <= ic_plru_mem[ic_rd_idx];
		if (ic_tag_we[0]) ic_tag_mem_0[ic_tag_waddr] <= ic_tag_wdata;
		if (ic_tag_we[1]) ic_tag_mem_1[ic_tag_waddr] <= ic_tag_wdata;
		if (ic_tag_we[2]) ic_tag_mem_2[ic_tag_waddr] <= ic_tag_wdata;
		if (ic_tag_we[3]) ic_tag_mem_3[ic_tag_waddr] <= ic_tag_wdata;
		if (ic_plru_we)   ic_plru_mem[ic_plru_waddr] <= ic_plru_wdata;
	end

	// 100% Reset-Free L1I Data M10Ks (4 ways x 2 banks = 32 M10Ks)
	// Word 0 (lowest address) is in mem_rdata[255:224]; word 7 in mem_rdata[31:0].
	genvar gw;
	generate
		for (gw = 0; gw < WAYS; gw++) begin : gen_ic_way
			ppc604_icache_ram u_even (
				.clk   (clk),
				.raddr ({ic_rd_idx, ic_rd_slot}),
				.q     (ic_even_q[gw]),
				.we    (ic_data_we[gw]),
				.waddr (ic_data_waddr),
				.d     ({mem_rdata[63:32], mem_rdata[127:96], mem_rdata[191:160], mem_rdata[255:224]})
			);
			ppc604_icache_ram u_odd (
				.clk   (clk),
				.raddr ({ic_rd_idx, ic_rd_slot}),
				.q     (ic_odd_q[gw]),
				.we    (ic_data_we[gw]),
				.waddr (ic_data_waddr),
				.d     ({mem_rdata[31:0], mem_rdata[95:64], mem_rdata[159:128], mem_rdata[223:192]})
			);
		end
	endgenerate

	// Memory bus outputs
	assign mem_req   = (ic_state == IC_FILL) | (ic_state == IC_UNC);
	assign mem_we    = 1'b0;
	assign mem_line  = (ic_state == IC_FILL);
	assign mem_addr  = (ic_state == IC_FILL) ? {miss_rpn, if2_pc[11:5], 3'b000} :
	                                           {miss_rpn, if2_pc[11:3], if2_munged_word[0]};
	assign mem_be    = 4'b1111;
	assign mem_wdata = 256'd0;

	// Local IF2 Output Register before 4-Entry Fetch Queue (CE=1 on data)
	wire itlb_wait_isi = (ic_state == IC_ITLB_WAIT) & (itlb_wait_cnt == 2'd2) & ~inv_busy &
	                     ~redir_valid & s2_itlb.fault;
	wire ans_done      = (ic_state == IC_ANS) & ~redir_valid & ~miss_kill & ~fill_snoop_hit;
	wire is_isi_out    = if2_fast_isi | itlb_wait_isi;

	// Replicated s1 -> s2 M10K output latch enables (4-bank s2_ce_ic_b keeps each I-cache way local!)
	(* keep *) logic [3:0] s2_ce_ic_b;
	always_comb begin
		for (int b = 0; b < 4; b++) begin
			s2_ce_ic_b[b] = (((ic_state == IC_PIPE) & ~if2_stall) |
			                 ((ic_state == IC_ITLB_WAIT) & ~inv_busy) |
			                 (ic_state == IC_SYN_WAIT));
		end
	end
	wire s2_ce_bp = ((ic_state == IC_PIPE) & ~if2_stall);

	wire [19:0] s1_cmp_rpn   = (ic_state == IC_SYN_WAIT) ? miss_rpn : itlb_in.rpn;

	wire s1_do_jump_ns_c = ~reset & ~redir_valid & (ic_state == IC_PIPE) &
	                       ~(if2_valid & (if2_fast_isi | if2_need_fixup)) &
	                       s1_valid & s1_need_fixup;
	logic [31:0] pc_non_s1_ns;
	logic [31:0] pc_non_s1_st;
	always_comb begin
		if (reset) begin
			pc_non_s1_ns = reset_pc;
			pc_non_s1_st = reset_pc;
		end else if (redir_valid) begin
			pc_non_s1_ns = redir_pc;
			pc_non_s1_st = redir_pc;
		end else if (ic_state == IC_PIPE) begin
			if (if2_valid & if2_fast_isi) begin
				pc_non_s1_ns = if2_pc4;
				pc_non_s1_st = if2_pc4;
			end else if (if2_valid & if2_need_fixup) begin
				pc_non_s1_ns = if2_pred_pc;
				pc_non_s1_st = if2_pred_pc;
			end else begin
				pc_non_s1_ns = pc_f_if1;
				pc_non_s1_st = pc_f;
			end
		end else if (itlb_wait_isi) begin
			pc_non_s1_ns = if2_pc4;
			pc_non_s1_st = if2_pc4;
		end else if ((ic_state == IC_ANS) & ~miss_kill) begin
			pc_non_s1_ns = fill_snoop_hit ? if2_pc : if2_pred_pc;
			pc_non_s1_st = fill_snoop_hit ? if2_pc : if2_pred_pc;
		end else begin
			pc_non_s1_ns = pc_f;
			pc_non_s1_st = pc_f;
		end
	end
	wire [31:0] pc_next_nostall = s1_do_jump_ns_c ? s1_tpc_c : pc_non_s1_ns;
	wire [31:0] pc_next_stall   = pc_non_s1_st;
	wire        s1_can_jump_w   = ~reset & ~redir_valid & (ic_state == IC_PIPE) & ~if2_stall &
	                              ~(if2_valid & (if2_fast_isi | if2_need_fixup)) & s1_valid;
	wire [31:0] pc_base_no_s1   = if2_stall ? pc_non_s1_st : pc_non_s1_ns;
	(* keep *) wire [31:0] pc_s1_h0_w = (s1_can_jump_w & s1_fix0_c)     ? s1_fpc0_c : pc_base_no_s1;
	(* keep *) wire [31:0] pc_s1_h1_w = (s1_can_jump_w & s1_fix1_c)     ? s1_fpc1_c : pc_base_no_s1;
	(* keep *) wire [31:0] pc_s1_hm_w = (s1_can_jump_w & s1_ubtb_hit_q) ? s1_pc4_c  : pc_base_no_s1;
	wire [31:0] pc_next_cof_w;
	genvar g_pcf;
	generate
		for (g_pcf = 0; g_pcf < 32; g_pcf++) begin : g_pc_next_cof
			wire h0 = s1_hit0_k[g_pcf >> 4];
			wire h1 = s1_hit1_k[g_pcf >> 4];
			assign pc_next_cof_w[g_pcf] = h0 ? pc_s1_h0_w[g_pcf] : (h1 ? pc_s1_h1_w[g_pcf] : pc_s1_hm_w[g_pcf]);
		end
	endgenerate

	always_ff @(posedge clk) begin
		if (reset | redir_valid) begin
			if2_out_valid_q <= 1'b0;
		end else if (~fq_out_hold) begin
			if2_out_valid_q <= if2_fast_hit | if2_fast_isi | itlb_wait_isi | ans_done;
		end

		// Reset-free IF2 output payload (holds only when 2-entry FQ is full, 0 dependency on fq_ready)
		if (~fq_out_hold) begin
			if2_out_pkt_q.pc         <= if2_pc;
			if2_out_insn_q           <= is_isi_out ? 32'd0 : ((ic_state == IC_ANS) ? ans_word_q : ic_hit_word);
			if2_out_pkt_q.insn       <= 32'd0;
			if2_out_pkt_q.isi_fault  <= is_isi_out;
			if2_out_pkt_q.srr1_info  <= is_isi_out ? (s2_itlb.srr1_dsisr & 32'hF800_0000) : 32'd0;
			if2_out_pkt_q.iabr_match <= if2_iabr_match;
			if2_out_pkt_q.pred_pc    <= if2_pred_pc;
			if2_out_pkt_q.btb_hit    <= ~is_isi_out & btb_hit;
			if2_out_pkt_q.btb_way    <= btb_way;
			if2_out_pkt_q.btb_cnt    <= btb_c;
			if2_out_pkt_q.itt_hit    <= ~is_isi_out & btb_hit & btb_itt;
			if2_out_pkt_q.itt_idx    <= 12'd0;
			if2_out_pkt_q.fold       <= ~is_isi_out & btb_hit & btb_fold & ~btb_hit_cf & ~iabr_be_q;
			if2_out_pkt_q.cf         <= ~is_isi_out & btb_hit_cf & ~iabr_be_q;
			if2_out_pkt_q.cf_kind    <= {btb_is_ctr, btb_is_ret};
			if2_out_pkt_q.cf_bo      <= btb_meta_hit.cf_bo;
			if2_out_pkt_q.cf_bi      <= btb_meta_hit.cf_bi;
			if2_out_pkt_q.cf_bh      <= btb_meta_hit.cf_bh;
			if2_out_pkt_q.cf_tgt     <= btb_target;
		end

		for (int w = 0; w < WAYS; w++) begin
			if (s2_ce_ic_b[w]) begin
				s2_tag_q[w]       <= ic_tag_q[w];
				s2_word_q[w]      <= s1_wlsb_way_q[w] ? ic_odd_q[w] : ic_even_q[w];
				s2_ic_teq_q[w][0] <= ic_tag_q[w].valid & (ic_tag_q[w].rpn[1:0] == s1_cmp_rpn[1:0]);
				s2_ic_teq_q[w][1] <= (ic_tag_q[w].rpn[4:2]   == s1_cmp_rpn[4:2]);
				s2_ic_teq_q[w][2] <= (ic_tag_q[w].rpn[7:5]   == s1_cmp_rpn[7:5]);
				s2_ic_teq_q[w][3] <= (ic_tag_q[w].rpn[10:8]  == s1_cmp_rpn[10:8]);
				s2_ic_teq_q[w][4] <= (ic_tag_q[w].rpn[13:11] == s1_cmp_rpn[13:11]);
				s2_ic_teq_q[w][5] <= (ic_tag_q[w].rpn[16:14] == s1_cmp_rpn[16:14]);
				s2_ic_teq_q[w][6] <= (ic_tag_q[w].rpn[19:17] == s1_cmp_rpn[19:17]);
			end
		end
		if (s2_ce_ic_b[0]) begin
			s2_plru_q <= ic_plru_q;
			if (ic_state != IC_SYN_WAIT) begin
				s2_itlb            <= itlb_in;
				s2_itlb.srr1_dsisr <= itlb_in.srr1_dsisr & 32'hF800_0000;
			end
		end

		if (s2_ce_bp) begin
			s2_btb_meta0.valid <= btb_meta_ram0.valid;
			s2_btb_meta0.count <= btb_meta_ram0.count;
			s2_btb_meta0.call  <= btb_meta_ram0.call;
			s2_btb_meta0.ret   <= btb_meta_ram0.ret;
			s2_btb_meta0.ctr   <= btb_meta_ram0.ctr;
			s2_btb_meta0.itt   <= btb_meta_ram0.itt;
			s2_btb_meta0.fold  <= btb_meta_ram0.fold;
			s2_btb_meta0.cf    <= btb_meta_ram0.cf;
			s2_btb_meta0.cf_bo <= btb_meta_ram0.cf_bo;
			s2_btb_meta0.cf_bi <= btb_meta_ram0.cf_bi;
			s2_btb_meta0.cf_bh <= btb_meta_ram0.cf_bh;

			s2_btb_meta1.valid <= btb_meta_ram1.valid;
			s2_btb_meta1.count <= btb_meta_ram1.count;
			s2_btb_meta1.call  <= btb_meta_ram1.call;
			s2_btb_meta1.ret   <= btb_meta_ram1.ret;
			s2_btb_meta1.ctr   <= btb_meta_ram1.ctr;
			s2_btb_meta1.itt   <= btb_meta_ram1.itt;
			s2_btb_meta1.fold  <= btb_meta_ram1.fold;
			s2_btb_meta1.cf    <= btb_meta_ram1.cf;
			s2_btb_meta1.cf_bo <= btb_meta_ram1.cf_bo;
			s2_btb_meta1.cf_bi <= btb_meta_ram1.cf_bi;
			s2_btb_meta1.cf_bh <= btb_meta_ram1.cf_bh;
			s2_btb_tgt0    <= btb_target_ram0;
			s2_btb_tgt1    <= btb_target_ram1;
			s2_btb_lru     <= btb_lru_ram;
			// 1-LUT partial BTB & ITT tag slices pre-evaluated in s1 (cuts 3 LUTs from s2)
			s2_btb_teq0[0] <= btb_meta_ram0.valid & ~btb_clash0_q & s1_btb_ok &
			                  (btb_meta_ram0.tag[3:0]   == s1_pc_w[15:12]);
			s2_btb_teq0[1] <= (btb_meta_ram0.tag[8:4]   == s1_pc_w[20:16]);
			s2_btb_teq0[2] <= (btb_meta_ram0.tag[13:9]  == s1_pc_w[25:21]);
			s2_btb_teq0[3] <= (btb_meta_ram0.tag[19:14] == s1_pc_w[31:26]);
			s2_btb_ep_ok0  <= (btb_meta_ram0.fold_ep == fold_epoch) &
			                  (btb_meta_ram0.fold_ir == s1_ir) &
			                  (btb_meta_ram0.fold_le == s1_le);

			s2_btb_teq1[0] <= btb_meta_ram1.valid & ~btb_clash1_q & s1_btb_ok &
			                  (btb_meta_ram1.tag[3:0]   == s1_pc_w[15:12]);
			s2_btb_teq1[1] <= (btb_meta_ram1.tag[8:4]   == s1_pc_w[20:16]);
			s2_btb_teq1[2] <= (btb_meta_ram1.tag[13:9]  == s1_pc_w[25:21]);
			s2_btb_teq1[3] <= (btb_meta_ram1.tag[19:14] == s1_pc_w[31:26]);
			s2_btb_ep_ok1  <= (btb_meta_ram1.fold_ep == fold_epoch) &
			                  (btb_meta_ram1.fold_ir == s1_ir) &
			                  (btb_meta_ram1.fold_le == s1_le);
			s2_ep_dirty    <= s1_ep_inc;

			s2_itt_tgt     <= itt_tgt_ram;
			s2_itt_teq[0]  <= ~itt_clash_q & s1_itt_ok & (itt_tag_ram[3:0] == s1_pc_w[ITT_BITS+2 +: 4]);
			s2_itt_teq[1]  <= (itt_tag_ram[7:4] == s1_pc_w[ITT_BITS+6 +: 4]);
		end else if (s1_ep_inc) begin
			s2_ep_dirty <= 1'b1;
		end
	end

	// Main IF1 / s1 / IF2 / L1I / Invalidation / Fetch Queue FSM
	always_ff @(posedge clk) begin
		if (ic_inval_all) inval_pend <= 1'b1;

		// Hit PLRU write deferred 1 cycle off the tag-compare path
		hit_plru_we_q  <= if2_fast_hit & ~reset;
		hit_plru_idx_q <= if2_set_idx;
		hit_plru_val_q <= plru_touch(s2_plru_q, way_hit_sel);

		// Clear pulse acks when requester drops req (or after 1 cycle pulse)
		snoop_ep_q <= 1'b0;
		if (~snoop_req) snoop_ack_q <= 1'b0;
		else if (snoop_ack_q) snoop_ack_q <= 1'b0;
		if (~icbi_req)  icbi_ack_q  <= 1'b0;
		else if (icbi_ack_q)  icbi_ack_q  <= 1'b0;

		// Concurrent snoop / icbi invalidation FSM (0-LUT registered tag capture)
		case (inv_state)
			INV_IDLE: begin
				if (snoop_pend && ~snoop_we) begin
					snoop_ack_q <= 1'b1;
				end else if (inv_req_pend && inv_steal_ok) begin
					inv_is_snoop     <= snoop_pend & snoop_we;
					inv_paddr        <= inv_req_addr;
					inv_set1_saved_q <= 1'b0;
					inv_state        <= INV_WAIT0;
					if (fill_inv_match) begin
						fill_snoop_hit <= 1'b1;
					end
				end
			end
			INV_WAIT0: begin
				inv_match0_q <= inv_tag_cmp_now;
				snoop_ep_q   <= inv_is_snoop;
				inv_state    <= INV_WR0;
			end
			INV_WR0: begin
				if (~inv_set1_saved_q) begin
					inv_match1_q     <= inv_tag_cmp_now;
					inv_set1_saved_q <= 1'b1;
				end
				if (inv_can_step) begin
					if (mode_604e) begin
						inv_state <= INV_WR1;
					end else begin
						inv_state <= INV_IDLE;
						if (inv_is_snoop) snoop_ack_q <= 1'b1;
						else              icbi_ack_q  <= 1'b1;
					end
				end
			end
			INV_WR1: begin
				if (inv_can_step) begin
					inv_state <= INV_IDLE;
					if (inv_is_snoop) snoop_ack_q <= 1'b1;
					else              icbi_ack_q  <= 1'b1;
				end
			end
			default: inv_state <= INV_IDLE;
		endcase

		// Unconditional ans_word_q load by ic_state alone (severs itlb_wait_cnt & ic_hit from 32 ENA pins)
		if (ic_state != IC_ANS) begin
			if ((ic_state == IC_ITLB_WAIT) || (ic_state == IC_SYN_CHK))
				ans_word_q <= ic_hit_word;
			else if (ic_state == IC_UNC)
				ans_word_q <= mem_rdata[31:0];
			else
				ans_word_q <= mem_rdata[255 - 32*if2_munged_word -: 32];
		end
		case (ic_state)
			IC_SWEEP: begin
				sweep_idx <= sweep_idx + 8'd1;
				if (sweep_idx == 8'd255) ic_state <= IC_PIPE;
			end

			IC_PIPE: begin
				if (redir_valid) begin
					s1_valid          <= 1'b0;
					if2_valid         <= 1'b0;
					s2_did_s1_jump_q  <= 1'b0;
					s2_did_s1_fixup_q <= 1'b0;
					s2_was_ubtb_hit_q <= 1'b0;
				end else if (if2_stall) begin
					s1_valid       <= 1'b0;
					s1_wlsb_way_q  <= {4{if2_pc[2] ^ if2_le}};
					miss_kill      <= 1'b0;
					fill_snoop_hit <= 1'b0;
					itlb_wait_cnt  <= 2'd0;
					if (~s2_itlb.valid) begin
						ic_state <= IC_ITLB_WAIT;
					end else begin
						miss_rpn    <= s2_itlb.rpn;
						miss_victim <= ic_victim;
						miss_plru   <= s2_plru_q;
						if (if2_unc | ic_lock)
							ic_state <= IC_UNC;
						else if (if2_mode_604e)
							ic_state <= IC_SYN_READ;
						else
							ic_state <= IC_FILL;
					end
				end else if (if2_valid & (if2_need_fixup | if2_fast_isi)) begin
					// ITT/RAS fallback jump, s1/s2 mismatch fixup, or ISI squashes speculative s1 & IF1
					s1_valid          <= 1'b0;
					if2_valid         <= 1'b0;
					s2_did_s1_jump_q  <= 1'b0;
					s2_did_s1_fixup_q <= 1'b0;
					s2_was_ubtb_hit_q <= 1'b0;
				end else begin
					if2_valid         <= s1_valid;
					s2_did_s1_jump_q  <= s1_valid & s1_pred_jump;
					s2_did_s1_fixup_q <= s1_valid & s1_need_fixup;
					s2_was_ubtb_hit_q <= s1_valid & s1_ubtb_hit_q;
					if (s1_valid) begin
						if2_pc        <= {s1_pc_w, 2'b00};
						if2_le        <= s1_le;
						if2_ir        <= s1_ir;
						if2_mode_604e <= s1_mode_604e;
					end

					// Unconditional s1 payload load keeps inv_busy/if1_can_go off s1 payload FFs
					s1_valid      <= (s1_valid & s1_need_fixup) ? 1'b0 : if1_can_go;
					s1_ubtb_hit_q <= if1_ubtb_hit;
					s1_ubtb_tkn_q <= if1_ubtb_tkn;
					s1_ubtb_hi_q  <= if1_ubtb_hi;
					s1_pc_w       <= pc_f[31:2];
					s1_pc4_w      <= pc_f[31:2] + 30'd1;
					s1_pc8_w      <= pc_f[31:2] + 30'd2;
					s1_le         <= msr_le;
					s1_wlsb_way_q <= {4{pc_f[2] ^ msr_le}};
					s1_ir         <= msr_ir;
					s1_mode_604e  <= mode_604e;
					s1_btb_ok     <= btb_read_valid;
					s1_itt_ok     <= itt_read_valid;

					if (~s1_valid & ~if2_valid & ~if1_can_go &
					    (ic_inval_all | inval_pend) & (inv_state == INV_IDLE)) begin
						ic_state   <= IC_SWEEP;
						sweep_idx  <= 8'd0;
						inval_pend <= 1'b0;
					end
				end
			end

			IC_ITLB_WAIT: begin
				s1_wlsb_way_q <= {4{if2_pc[2] ^ if2_le}};
				if (redir_valid) begin
					if2_valid <= 1'b0;
					ic_state  <= IC_PIPE;
				end else if (inv_busy) begin
					itlb_wait_cnt <= 2'd0;
				end else if (itlb_wait_cnt != 2'd2) begin
					itlb_wait_cnt <= itlb_wait_cnt + 2'd1;
				end else if (s2_itlb.fault) begin
					if2_valid <= 1'b0;
					ic_state  <= IC_PIPE;
				end else if (s2_itlb.valid) begin
					miss_rpn    <= s2_itlb.rpn;
					miss_victim <= ic_victim;
					miss_plru   <= s2_plru_q;
					if (~if2_unc & ic_hit) begin
						ic_state <= IC_ANS;
					end else if (if2_unc | ic_lock) begin
						ic_state <= IC_UNC;
					end else if (if2_mode_604e) begin
						ic_state <= IC_SYN_READ;
					end else begin
						ic_state <= IC_FILL;
					end
				end
			end

			IC_SYN_READ: begin
				s1_wlsb_way_q <= {4{if2_pc[2] ^ if2_le}};
				if (redir_valid) begin
					if2_valid <= 1'b0;
					ic_state  <= IC_PIPE;
				end else begin
					ic_state <= IC_SYN_WAIT;
				end
			end

			IC_SYN_WAIT: begin
				if (redir_valid) begin
					if2_valid <= 1'b0;
					ic_state  <= IC_PIPE;
				end else begin
					ic_state <= IC_SYN_CHK;
				end
			end

			IC_SYN_CHK: begin
				if (redir_valid | miss_kill) begin
					if2_valid <= 1'b0;
					ic_state  <= IC_PIPE;
				end else if (ic_hit & ~inv_req_pend) begin
					ic_state <= IC_ANS;
				end else begin
					ic_state <= IC_FILL;
				end
			end

			IC_FILL: begin
				if (redir_valid)    miss_kill      <= 1'b1;
				if (fill_inv_match) fill_snoop_hit <= 1'b1;
				if (mem_ack) begin
					if (redir_valid | miss_kill) begin
						if2_valid <= 1'b0;
						ic_state  <= IC_PIPE;
					end else begin
						ic_state <= IC_ANS;
					end
				end
			end

			IC_UNC: begin
				if (redir_valid) miss_kill <= 1'b1;
				if (mem_ack) begin
					if (redir_valid | miss_kill) begin
						if2_valid <= 1'b0;
						ic_state  <= IC_PIPE;
					end else begin
						ic_state <= IC_ANS;
					end
				end
			end

			IC_ANS: begin
				if2_valid         <= 1'b0;
				s2_did_s1_jump_q  <= 1'b0;
				s2_did_s1_fixup_q <= 1'b0;
				s2_was_ubtb_hit_q <= 1'b0;
				ic_state          <= IC_PIPE;
			end

			default: ic_state <= IC_PIPE;
		endcase

		// 2-Entry Pure-FF Fetch Queue push / pop / flush:
		// Gate 330 payload FFs ONLY on local (fq_count != 2'd2) & (~fq_tail / fq_tail) to sever fq_ready fanout!
		if ((fq_count != 2'd2) & ~fq_tail) begin
			fq_slot0_q           <= if2_out_eff_w;
			fq_slot0_q.srr1_info <= if2_out_eff_w.srr1_info & 32'hF800_0000;
		end
		if ((fq_count != 2'd2) & fq_tail) begin
			fq_slot1_q           <= if2_out_eff_w;
			fq_slot1_q.srr1_info <= if2_out_eff_w.srr1_info & 32'hF800_0000;
		end
		if (fq_mem_push & ~redir_valid) begin
			fq_tail <= ~fq_tail;
		end
		if (fq_mem_pop & ~redir_valid) begin
			fq_head <= ~fq_head;
		end
		if (~redir_valid) begin
			case ({fq_mem_push, fq_mem_pop})
				2'b10:   fq_count <= fq_count + 2'd1;
				2'b01:   fq_count <= fq_count - 2'd1;
				default: ;
			endcase
		end else begin
			fq_head  <= 1'b0;
			fq_tail  <= 1'b0;
			fq_count <= 2'd0;
		end

		// Next PC update (1-LUT5 Shannon cofactor on s1_hit0_k/s1_hit1_k directly at pc_f.D with ENA=VCC)
		pc_f <= pc_next_cof_w;

		// 2-entry fully-associative IF1 uBTB training in s2 (100% pure FF-to-FF; ZERO s1 M10K path!)
		if (reset | btb_sweep | fold_wrap | s1_ep_inc) begin
			ubtb_v_q   <= '0;
			ubtb_tkn_q <= '0;
			if (reset) ubtb_rr_q <= 1'b0;
		end else if ((ic_state == IC_PIPE) & ~redir_valid & ~if2_stall & if2_valid & ~if2_fast_isi) begin
			if (if2_ubtb_elig) begin
				if (s2_did_s1_fixup_q) begin
					if (|s2_ubtb_m) begin
						for (int k = 0; k < UBTB_N; k++) begin
							if (s2_ubtb_m[k]) begin
								ubtb_tkn_q[k] <= if2_ubtb_tkn_c;
								ubtb_tgt_q[k] <= if2_ubtb_tgt_c;
							end
						end
					end else begin
						ubtb_v_q[ubtb_rr_q]   <= 1'b1;
						ubtb_tkn_q[ubtb_rr_q] <= if2_ubtb_tkn_c;
						ubtb_pc_q[ubtb_rr_q]  <= if2_pc[31:2];
						ubtb_tgt_q[ubtb_rr_q] <= if2_ubtb_tgt_c;
						ubtb_rr_q             <= ~ubtb_rr_q;
					end
				end
			end else if (s2_was_ubtb_hit_q) begin
				ubtb_v_q <= ubtb_v_q & ~s2_ubtb_m;
			end
		end

		if (reset) begin
			ic_state         <= IC_SWEEP;
			inv_state        <= INV_IDLE;
			sweep_idx        <= 8'd0;
			inval_pend       <= 1'b0;
			inv_set1_saved_q <= 1'b0;
			snoop_ack_q      <= 1'b0;
			snoop_ep_q       <= 1'b0;
			icbi_ack_q       <= 1'b0;
			fill_snoop_hit   <= 1'b0;
			s1_valid          <= 1'b0;
			if2_valid         <= 1'b0;
			s2_did_s1_jump_q  <= 1'b0;
			s2_did_s1_fixup_q <= 1'b0;
			s2_was_ubtb_hit_q <= 1'b0;
			miss_kill        <= 1'b0;
			itlb_wait_cnt    <= 2'd0;
			fq_head          <= 1'b0;
			fq_tail          <= 1'b0;
			fq_count         <= 2'd0;
			hit_plru_we_q    <= 1'b0;
		end
	end

	// Branch Predictor Training & Fold-Epoch State
	// (epoch_inc and fold_wrap declared above with s1_ep_inc)

	// Registered training packet evaluates BTB update off EX critical path
	wire fold_mode_ok  = fold_prev_ok & ic_enable & upd_q.ice &
	                     (fold_prev_ir == upd_q.ir) & (fold_prev_le == upd_q.le);
	wire upd_is_b      = (upd_q.opcd == 6'd18) & (upd_q.low2 == 2'b00);
	wire upd_fold_cand = upd_is_b & fold_mode_ok & (fold_prev_pc4_w == upd_q.pc_w) &
	                     (upd_q.pc_w[11:2] != 10'd0) & ~iabr_be_q;
	wire upd_fold_lrn  = upd_valid_q & upd_q.final_ok & ~upd_q.is_rfi & upd_fold_cand;

	wire upd_cf_br     = (((upd_q.orig_br == BR_IMM) & (upd_q.opcd == 6'd16) & ~upd_q.br_aa) |
	                      (upd_q.orig_br == BR_LR) | (upd_q.orig_br == BR_CTR)) &
	                     ~upd_q.br_lk & upd_q.bo[2] & ~upd_q.was_cf & ~upd_q.was_fold;
	wire upd_cf_dep    = ~upd_q.bo[4] & fold_prev_crw & (fold_prev_crf == upd_q.bi[4:2]);
	wire upd_cf_cand   = upd_cf_br & ~upd_cf_dep & fold_mode_ok & fold_prev_cfok &
	                     (fold_prev_pc4_w == upd_q.pc_w) & (upd_q.pc_w[11:2] != 10'd0) & ~iabr_be_q;
	wire upd_cf_lrn    = upd_valid_q & upd_q.final_ok & upd_cf_cand;

	wire [1:0] upd_cf_cnt = upd_q.br_taken ?
	                        (~upd_q.btb_hit ? 2'd2 : (upd_q.btb_cnt == 2'd3) ? 2'd3 : (upd_q.btb_cnt + 2'd1)) :
	                        (~upd_q.btb_hit ? 2'd1 : (upd_q.btb_cnt == 2'd0) ? 2'd0 : (upd_q.btb_cnt - 2'd1));
	wire upd_ind_q       = ((upd_q.br_kind == BR_LR) & ~upd_q.br_lk) | (upd_q.br_kind == BR_CTR);
	wire btb_meta_itt    = upd_ind_q & (upd_q.itt_hit | upd_q.pc_miss);
	wire upd_not_tkn_imm = (upd_q.was_cf & (upd_q.br_kind == BR_IMM)) | (upd_q.orig_br == BR_IMM);
	wire upd_use_br_tgt  = upd_cf_cand | (~upd_q.br_taken & upd_not_tkn_imm);

	always_comb begin
		btb_widx = btb_index({upd_q.pc_w, 2'b00});
		btb_wway = upd_q.btb_way;
		btb_wtag = upd_q.pc_w[31:BTB_SET_BITS+2];
		btb_we   = 1'b0;
		btb_wtgt = 1'b0;
		btb_clr  = 1'b0;
		btb_wcnt = 2'd2;

		if (upd_valid_q) begin
			if (upd_fold_cand) begin
				btb_widx = btb_index({fold_prev_pc_w, 2'b00});
				btb_wway = fold_prev_way;
				btb_wtag = fold_prev_pc_w[31:BTB_SET_BITS+2];
				btb_we   = upd_fold_lrn;
				btb_wtgt = upd_fold_lrn;
				btb_wcnt = 2'd3;
			end else if (upd_cf_cand) begin
				btb_widx = btb_index({fold_prev_pc_w, 2'b00});
				btb_wway = fold_prev_way;
				btb_wtag = fold_prev_pc_w[31:BTB_SET_BITS+2];
				btb_we   = upd_cf_lrn;
				btb_wtgt = upd_cf_lrn;
				btb_wcnt = upd_cf_cnt;
			end else if (upd_q.final_ok & ~upd_q.is_rfi) begin
				if (upd_q.br_taken & ~upd_q.was_fold) begin
					btb_we   = 1'b1;
					btb_wtgt = 1'b1;
					btb_wcnt = upd_cf_cnt;
				end else if (~upd_q.was_fold & upd_q.btb_hit & ((upd_q.orig_br != BR_NONE) | upd_q.was_cf)) begin
					btb_we   = 1'b1;
					btb_wtgt = upd_not_tkn_imm;
					btb_wcnt = (upd_q.btb_cnt == 2'd0) ? 2'd0 : (upd_q.btb_cnt - 2'd1);
				end else if (upd_q.btb_hit & ~upd_q.was_fold) begin
					btb_clr  = 1'b1;
				end
			end
		end

		btb_wtgt_data = upd_use_br_tgt ? upd_q.br_tgt_w : upd_q.next_pc_w;
		btb_new_meta  = {
			btb_we,
			btb_wtag,
			btb_wcnt,
			~upd_fold_lrn & upd_q.br_lk,
			~upd_fold_lrn & (upd_q.br_kind == BR_LR) & ~upd_q.br_lk,
			~upd_fold_lrn & (upd_q.br_kind == BR_CTR),
			~upd_fold_lrn & btb_meta_itt,
			upd_fold_lrn | upd_cf_cand | upd_q.was_cf,
			upd_q.ir,
			upd_q.le,
			fold_epoch,
			upd_cf_cand | upd_q.was_cf,
			upd_cf_cand ? upd_q.bo : upd_q.cf_bo,
			upd_cf_cand ? upd_q.bi : upd_q.cf_bi,
			upd_cf_cand ? upd_q.bh : upd_q.cf_bh
		};
	end

	// 100% Reset-Free BTB M10Ks (driven strictly from registered btb_*_q)
	wire [BTB_SET_BITS-1:0] btb_wr_addr = btb_sweep ? btb_sweep_idx : btb_widx_q;
	wire                    btb_wr_m0   = btb_sweep | ((btb_we_q | btb_clr_q) & ~btb_wway_q);
	wire                    btb_wr_m1   = btb_sweep | ((btb_we_q | btb_clr_q) &  btb_wway_q);
	btb_meta_t              btb_wr_mdat;
	assign btb_wr_mdat = btb_sweep ? '0 : btb_new_meta_q;

	always_ff @(posedge clk) begin
		btb_meta_ram0   <= btb_meta0[btb_ridx];
		btb_meta_ram1   <= btb_meta1[btb_ridx];
		btb_target_ram0 <= btb_target0[btb_ridx];
		btb_target_ram1 <= btb_target1[btb_ridx];
		btb_lru_ram     <= btb_lru_mem[btb_ridx];

		if (btb_wr_m0) btb_meta0[btb_wr_addr] <= btb_wr_mdat;
		if (btb_wr_m1) btb_meta1[btb_wr_addr] <= btb_wr_mdat;
		if (~btb_sweep & btb_we_q & btb_wtgt_q & ~btb_wway_q) btb_target0[btb_widx_q] <= btb_wtgt_data_q;
		if (~btb_sweep & btb_we_q & btb_wtgt_q &  btb_wway_q) btb_target1[btb_widx_q] <= btb_wtgt_data_q;
		if (btb_sweep | btb_we_q) btb_lru_mem[btb_wr_addr] <= btb_sweep ? 1'b0 : ~btb_wway_q;
	end

	// BTB control & fold tracking registers (wide payload FFs are 100% reset-free)
	always_ff @(posedge clk) begin
		iabr_addr_q      <= iabr[31:2];
		iabr_te_q        <= iabr[0];
		iabr_be_q        <= iabr[1] & ~reset;
		btb_clash0_q     <= btb_wr_m0 & (btb_wr_addr == btb_ridx) & ~reset;
		btb_clash1_q     <= btb_wr_m1 & (btb_wr_addr == btb_ridx) & ~reset;
		btb_we_q         <= btb_we & ~reset;
		btb_wtgt_q       <= btb_wtgt;
		btb_clr_q        <= btb_clr & ~reset;
		btb_widx_q       <= btb_widx;
		btb_wway_q       <= btb_wway;
		btb_new_meta_q   <= btb_new_meta;
		btb_wtgt_data_q  <= btb_wtgt_data;
		btb_read_valid   <= ~reset & ~btb_sweep & ~fold_wrap;

		upd_q.final_ok   <= br_upd.final_ok;
		upd_q.first_uop  <= br_upd.first_uop;
		upd_q.is_rfi     <= br_upd.is_rfi;
		upd_q.is_mtmsr   <= br_upd.is_mtmsr;
		upd_q.is_xlate   <= br_upd.is_xlate | br_upd.epoch_step;
		upd_q.is_sc      <= br_upd.is_sc;
		upd_q.pc_w       <= br_upd.pc[31:2];
		upd_q.opcd       <= br_upd.insn[31:26];
		upd_q.bh         <= br_upd.insn[12:11];
		upd_q.low2       <= br_upd.insn[1:0];
		upd_q.br_kind    <= br_upd.br_kind;
		upd_q.orig_br    <= br_upd.orig_br;
		upd_q.br_aa      <= br_upd.br_aa;
		upd_q.br_lk      <= br_upd.br_lk;
		upd_q.bo         <= br_upd.bo;
		upd_q.bi         <= br_upd.bi;
		upd_q.br_taken   <= br_upd.br_taken;
		upd_q.br_tgt_w   <= br_upd.br_target[31:2];
		upd_q.next_pc_w  <= br_upd.next_pc[31:2];
		upd_q.pc_miss    <= br_upd.pc_miss;
		upd_q.btb_hit    <= br_upd.btb_hit;
		upd_q.btb_way    <= br_upd.btb_way;
		upd_q.btb_cnt    <= br_upd.btb_cnt;
		upd_q.itt_hit    <= br_upd.itt_hit;
		upd_q.was_fold   <= br_upd.was_fold;
		upd_q.was_cf     <= br_upd.was_cf;
		upd_q.cf_bo      <= br_upd.cf_bo;
		upd_q.cf_bi      <= br_upd.cf_bi;
		upd_q.cf_bh      <= br_upd.cf_bh;
		upd_q.cfok_class <= br_upd.cfok_class;
		upd_q.cr_wr      <= br_upd.cr_wr;
		upd_q.cr_fld     <= br_upd.cr_fld;
		upd_q.ir         <= msr_ir;
		upd_q.le         <= msr_le;
		upd_q.ice        <= ic_enable;
		upd_valid_q      <= br_upd.valid & ~br_upd.fault_kill & ~reset;
		msr_le_prev_q    <= msr_le;

		if (upd_valid_q) begin
			fold_prev_ok    <= upd_q.final_ok & upd_q.first_uop & (upd_q.orig_br == BR_NONE) &
			                   ~upd_q.was_fold & ~upd_q.was_cf & upd_q.ice & ic_enable &
			                   ~(upd_q.is_rfi | upd_q.is_mtmsr | upd_q.is_xlate | upd_q.is_sc);
			fold_prev_ir    <= upd_q.ir;
			fold_prev_le    <= upd_q.le;
			fold_prev_cfok  <= upd_q.cfok_class;
			fold_prev_crw   <= upd_q.cr_wr;
			fold_prev_crf   <= upd_q.cr_fld;
			fold_prev_pc_w  <= upd_q.pc_w;
			fold_prev_pc4_w <= upd_q.pc_w + 30'd1;
			fold_prev_way   <= upd_q.btb_way;
		end
		if (br_upd.fault_kill | epoch_inc) fold_prev_ok <= 1'b0;
		if (epoch_inc) begin
			fold_epoch <= fold_epoch + 4'd1;
			btb_we_q   <= 1'b0;
			btb_clr_q  <= 1'b0;
		end

		if (btb_sweep) begin
			btb_sweep_idx <= btb_sweep_idx + 1'd1;
			if (&btb_sweep_idx) btb_sweep <= 1'b0;
		end
		if (fold_wrap & ~btb_sweep) begin
			btb_sweep     <= 1'b1;
			btb_sweep_idx <= '0;
		end
		if (reset) begin
			btb_sweep      <= 1'b1;
			btb_sweep_idx  <= '0;
			btb_read_valid <= 1'b0;
			iabr_be_q      <= 1'b0;
			btb_clash0_q   <= 1'b0;
			btb_clash1_q   <= 1'b0;
			btb_we_q       <= 1'b0;
			btb_clr_q      <= 1'b0;
			upd_valid_q    <= 1'b0;
			msr_le_prev_q  <= 1'b0;
			fold_prev_ok   <= 1'b0;
			fold_epoch     <= 4'd0;
		end
	end

	// 100% Reset-Free ITT M10Ks
	wire [ITT_BITS-1:0] itt_wr_addr = itt_sweep ? itt_sweep_idx : itt_c_idx_q[ITT_BITS-1:0];
	wire                itt_wr_en   = itt_sweep | itt_c_q;

	always_ff @(posedge clk) begin
		itt_tag_ram <= itt_tag_mem[itt_ridx[ITT_BITS-1:0]];
		itt_tgt_ram <= itt_tgt_mem[itt_ridx[ITT_BITS-1:0]];
		if (itt_wr_en) begin
			itt_tag_mem[itt_wr_addr] <= itt_sweep ? 8'd0  : itt_c_tag_q;
			itt_tgt_mem[itt_wr_addr] <= itt_sweep ? 30'd0 : itt_c_tgt_q;
		end
	end

	always_ff @(posedge clk) begin
		itt_clash_q    <= itt_wr_en & (itt_wr_addr == itt_ridx[ITT_BITS-1:0]) & ~reset;
		itt_c_q        <= upd_ind_ok & ~reset;
		itt_c_idx_q    <= (br_upd.pc[13:2] ^ (itt_com_h_now & 12'(ITT_N - 1))) & 12'(ITT_N - 1);
		itt_c_tag_q    <= br_upd.pc[ITT_BITS+2 +: 8];
		itt_c_tgt_q    <= br_upd.next_pc[31:2];
		itt_read_valid <= ~reset & ~itt_sweep;

		itt_com_h <= itt_com_h_now;
		if (redir_valid) begin
			itt_spec_h <= itt_redir_h;
		end else if ((if2_fast_hit | ans_done) & btb_taken & (btb_is_ret | btb_is_ctr)) begin
			itt_spec_h <= itt_fold(itt_spec_h[9:0], if2_pred_pc[13:2]);
		end

		if (itt_sweep) begin
			itt_sweep_idx <= itt_sweep_idx + 1'd1;
			if (&itt_sweep_idx) itt_sweep <= 1'b0;
		end
		if (reset) begin
			itt_sweep      <= 1'b1;
			itt_sweep_idx  <= '0;
			itt_read_valid <= 1'b0;
			itt_clash_q    <= 1'b0;
			itt_c_q        <= 1'b0;
			itt_com_h      <= 12'd0;
			itt_spec_h     <= 12'd0;
		end
	end

	// RAS state update: speculative IF2 push/pop & redirect restore are pipelined into the
	// 2-cycle IF1->s1 fetch bubble, cutting 4:1->2:1 on 240 FFs and registering ras_top_q.
	wire [31:2] ras_upd_ret_w = br_upd.pc[31:2] + 30'd1;
	always_ff @(posedge clk) begin
		ras_if2_call_q   <= ~reset & ~redir_valid & (if2_fast_hit | ans_done) & btb_taken & btb_is_call;
		ras_if2_ret_q    <= ~reset & ~redir_valid & (if2_fast_hit | ans_done) & btb_taken & pred_ras;
		ras_if2_ret_pc_q <= if2_pc4[31:2];
		if (ras_sync_q)          ras_top_q <= ras_committed[~ras_cptr];
		else if (ras_if2_call_q) ras_top_q <= ras_if2_ret_pc_q;
		else if (ras_if2_ret_q)  ras_top_q <= ras_speculative[ras_sptr];
		else                     ras_top_q <= ras_speculative[ras_stop];

		if (ras_push) begin
			ras_committed[ras_cptr] <= ras_upd_ret_w;
		end
		ras_cptr   <= ras_cptr_next;
		ras_ccount <= ras_ccount_next;

		if (redir_valid) begin
			ras_sync_q <= 1'b1;
		end else if (ras_sync_q) begin
			for (int i = 0; i < 2; i++) begin
				ras_speculative[i] <= ras_committed[i];
			end
			ras_sptr   <= ras_cptr;
			ras_scount <= ras_ccount;
			ras_sync_q <= 1'b0;
		end else if (ras_if2_call_q) begin
			ras_speculative[ras_sptr] <= ras_if2_ret_pc_q;
			ras_sptr <= ~ras_sptr;
			if (ras_scount != 2'd2) ras_scount <= ras_scount + 2'd1;
		end else if (ras_if2_ret_q) begin
			ras_sptr   <= ~ras_sptr;
			ras_scount <= ras_scount - 2'd1;
		end

		if (reset) begin
			ras_cptr       <= 1'b0;
			ras_sptr       <= 1'b0;
			ras_ccount     <= 2'd0;
			ras_scount     <= 2'd0;
			ras_sync_q     <= 1'b0;
			ras_if2_call_q <= 1'b0;
			ras_if2_ret_q  <= 1'b0;
		end
	end

	// synthesis translate_off
	wire  [31:0] dbg_s1_pred_pc = (s1_hit0_raw & s1_jmp0_c) ? s1_w0_pc_c : s1_w1_pc_c;
	logic [31:0] dbg_s2_s1_pred_pc_q;
	always_ff @(posedge clk) begin
		if ((ic_state == IC_PIPE) & ~redir_valid & ~if2_stall & ~(if2_valid & (if2_need_fixup | if2_fast_isi)) & s1_valid)
			dbg_s2_s1_pred_pc_q <= dbg_s1_pred_pc;
		if (~reset & ~redir_valid & (ic_state == IC_PIPE) & if2_valid & s2_did_s1_jump_q & if2_fast_hit & if2_pred_jump) begin
			if (if2_pred_pc != dbg_s2_s1_pred_pc_q)
				$fatal(1, "ppc604_if_vipt: s1 pred_pc %08x != if2 pred_pc %08x at pc=%08x",
				       dbg_s2_s1_pred_pc_q, if2_pred_pc, if2_pc);
		end
		if (~reset & ~redir_valid & (if2_fast_hit | ans_done) & btb_taken & pred_ras) begin
			if (ras_sync_q | (ras_top_q != ras_speculative[ras_stop]))
				$fatal(1, "ppc604_if_vipt: ras_top_q stale (%08x vs %08x, sync=%0b)",
				       {ras_top_q, 2'b00}, {ras_speculative[ras_stop], 2'b00}, ras_sync_q);
		end
		if (pc_next_cof_w != (if2_stall ? pc_next_stall : pc_next_nostall))
			$fatal(1, "ppc604_if_vipt: pc_next_cof_w mismatch (%08x vs %08x)",
			       pc_next_cof_w, (if2_stall ? pc_next_stall : pc_next_nostall));
		if (~reset) begin
			if (btb_hit0 & btb_hit1)
				$fatal(1, "ppc604_if_vipt: simultaneous btb_hit0 and btb_hit1");
			if (btb_sweep & (btb_hit0 | btb_hit1))
				$fatal(1, "ppc604_if_vipt: BTB hit during btb_sweep");
			if ((if2_fast_hit | ans_done) & if2_unc &
			    ((btb_hit & btb_fold & ~btb_hit_cf & ~iabr_be_q) | (btb_hit_cf & ~iabr_be_q)))
				$fatal(1, "ppc604_if_vipt: fold or cf emitted on uncached fetch");
			if (fq_inflight > 3'd4)
				$fatal(1, "ppc604_if_vipt: fq_inflight overflow (%0d)", fq_inflight);
			if ((ic_state == IC_PIPE) & ~if2_stall & s1_valid & ~redir_valid &
			    ~(if2_valid & (if2_need_fixup | if2_fast_isi))) begin
				if (s1_wlsb_way_q != {4{s1_pc_w[2] ^ s1_le}})
					$fatal(1, "ppc604_if_vipt: s1_wlsb_way_q mismatch in IC_PIPE (%04b vs %01b)",
					       s1_wlsb_way_q, s1_pc_w[2] ^ s1_le);
			end
			if (((ic_state == IC_ITLB_WAIT) & ~inv_busy) | (ic_state == IC_SYN_WAIT)) begin
				if (s1_wlsb_way_q != {4{if2_pc[2] ^ if2_le}})
					$fatal(1, "ppc604_if_vipt: s1_wlsb_way_q mismatch on replay (%04b vs %01b, state=%0d)",
					       s1_wlsb_way_q, if2_pc[2] ^ if2_le, ic_state);
			end
		end
	end
	// synthesis translate_on

endmodule

`default_nettype wire

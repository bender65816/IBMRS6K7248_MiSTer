// PowerPC 604 / 604e Memory Management Unit (MPC604UM / MPC604EUM Ch. 5)
// - 128-entry 2-way set-associative ITLB and DTLB (64 sets x 2 ways in reset-free M10Ks)
// - 64-cycle cold-reset valid clear sweep + 64-bit deferred-update LRU vector per side
// - 4 IBATs + 4 DBATs (BAT priority over Segment Registers and TLBs)
// - 16 Segment Registers: T=0 paged virtual translation and T=1 direct-store
//   (BUID 0x07F memory-forced physical {SR[28:31], EA[4:31]} WIMG=1111; DSI rules per Table 4-6)
// - Hardware hashed page-table walker (primary + secondary PTEGs, R and C byte updates)
// - Synchronous VIPT timing: IF1->IF2 ITLB lookup, EX->D1 DTLB lookup

`default_nettype none

module ppc604_mmu #(
	parameter bit USE_PORT_SR_BAT = 1'b1
) (
	input  wire         clk,
	input  wire         reset,
	output logic        mmu_ready,
	output logic        ptw_busy,

	// Architectural control & SPRs
	input  wire         msr_ir,
	input  wire         msr_dr,
	input  wire         msr_pr,
	input  wire  [15:0][31:0] bat,        // [7:0] IBAT0U..3L, [15:8] DBAT0U..3L (when USE_PORT_SR_BAT=1)
	input  wire  [15:0][31:0] sr,         // (when USE_PORT_SR_BAT=1)
	input  wire         bat_we_i,
	input  wire         sr_we_i,
	input  wire  [3:0]  sb_widx_i,
	input  wire  [31:0] sb_wdata_i,
	input  wire  [31:0] sdr1,
	input  wire         tlbie_req,
	input  wire  [31:0] tlbie_ea,
	input  wire         tlbsync_req,
	output logic        tlbsync_done,

	// VIPT Instruction Translation (launch at IF1->IF2 edge, deliver in IF2)
	input  wire         if1_req,
	input  wire  [31:0] if1_ea,
	input  wire         if_flush,
	output logic        if2_valid,
	output logic        if2_hit,
	output logic        if2_miss,
	output logic [19:0] if2_rpn,
	output logic [3:0]  if2_wimg,
	output logic        if2_fault,
	output logic [31:0] if2_srr1,

	// VIPT Data Translation (launch at EX->D1 edge, deliver in D1)
	input  wire         ex_d1_req,
	input  wire  [31:0] ex_d1_ea,
	input  wire         ex_d1_store,
	input  wire         ex_d1_is_dcbz,
	input  wire         ex_d1_is_hint,    // dcbt / dcbtst: non-faulting, no table walk
	input  wire         ex_d1_is_resv,    // lwarx / stwcx.
	input  wire         ex_d1_is_ext,     // eciwx / ecowx
	input  wire         ear_enable,       // EAR[E]
	input  wire         d_flush,
	output logic        d1_valid,
	output logic        d1_hit,
	output logic        d1_miss,
	output logic [19:0] d1_rpn,
	output logic [3:0]  d1_wimg,
	output logic        d1_dsi_fault,
	output logic        d1_align_fault,
	output logic [31:0] d1_dsisr,

	// Hardware Page-Table Walker physical memory port
	output logic        ptw_req,
	output logic        ptw_we,
	output logic [31:2] ptw_addr,
	output logic [3:0]  ptw_be,
	output logic [31:0] ptw_wdata,
	input  wire         ptw_ack,
	input  wire  [31:0] ptw_rdata,

	// PMU event pulses
	output logic        pmu_itlb_miss,
	output logic        pmu_dtlb_miss
);

	localparam int TLB_IDXW = 6;
	localparam int TLB_SETS = 1 << TLB_IDXW;   // 64 sets x 2 ways = 128 entries
	localparam int TLB_TAGW = 16 - TLB_IDXW;   // 10 bits: EA[27:18]
	localparam int TLBE_W   = 62;              // {valid, vsid[23:0], tag[9:0], rpn[19:0], c, wimg[3:0], pp[1:0]}

	// PowerPC OEA / MPC604UM SRR1 (ISI) and DSISR (DSI) cause bits
	localparam logic [31:0] X_DIRECT = 32'h8000_0000; // DSISR[0]: T=1 direct-store error
	localparam logic [31:0] X_NOPAGE = 32'h4000_0000; // SRR1[1] / DSISR[1]: PTE not found
	localparam logic [31:0] X_NOEXEC = 32'h1000_0000; // SRR1[3]: N=1, G=1, or T=1 instruction fetch
	localparam logic [31:0] X_PROT   = 32'h0800_0000; // SRR1[4] / DSISR[4]: protection violation
	localparam logic [31:0] X_T1_OP  = 32'h0400_0000; // DSISR[5]: lwarx/stwcx./eciwx/ecowx to T=1
	localparam logic [31:0] X_STORE  = 32'h0200_0000; // DSISR[6]: store access
	localparam logic [31:0] X_ECX    = 32'h0010_0000; // DSISR[11]: eciwx/ecowx with EAR[E]=0

	typedef struct packed {
		logic                valid;
		logic [23:0]         vsid;
		logic [TLB_TAGW-1:0] tag;
		logic [19:0]         rpn;
		logic                c;
		logic [3:0]          wimg;
		logic [1:0]          pp;
	} tlbe_t;

	function automatic logic prot_fault(
		input logic       key,
		input logic [1:0] pp,
		input logic       is_store
	);
		begin
			prot_fault = key ? ((pp == 2'b00) | (is_store & (pp != 2'b10)))
			                 : (is_store & (pp == 2'b11));
		end
	endfunction

	// Cold-reset hardware sweep clearing valid bits in all 4 TLB M10Ks
	logic                  sweep_active;
	logic [TLB_IDXW-1:0]   sweep_idx;

	// M10K arrays (64 x 62 bits each, 100% reset-free synchronous read/write)
	(* ramstyle = "M10K, no_rw_check" *) logic [TLBE_W-1:0] itlb_mem_w0 [0:TLB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [TLBE_W-1:0] itlb_mem_w1 [0:TLB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [TLBE_W-1:0] dtlb_mem_w0 [0:TLB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic [TLBE_W-1:0] dtlb_mem_w1 [0:TLB_SETS-1];

	logic [TLBE_W-1:0]     itlb_raw_q0, itlb_raw_q1;
	logic [TLBE_W-1:0]     dtlb_raw_q0, dtlb_raw_q1;

	logic                  itlb_we0, itlb_we1;
	logic [TLB_IDXW-1:0]   itlb_waddr;
	logic [TLBE_W-1:0]     itlb_wdata;
	logic [TLB_IDXW-1:0]   itlb_raddr;

	logic                  dtlb_we0, dtlb_we1;
	logic [TLB_IDXW-1:0]   dtlb_waddr;
	logic [TLBE_W-1:0]     dtlb_wdata;
	logic [TLB_IDXW-1:0]   dtlb_raddr;

	assign itlb_raddr = if1_ea[17:12];
	assign dtlb_raddr = ex_d1_ea[17:12];

	always_ff @(posedge clk) begin
		if (itlb_we0) itlb_mem_w0[itlb_waddr] <= itlb_wdata;
		if (itlb_we1) itlb_mem_w1[itlb_waddr] <= itlb_wdata;
		itlb_raw_q0 <= itlb_mem_w0[itlb_raddr];
		itlb_raw_q1 <= itlb_mem_w1[itlb_raddr];
	end

	always_ff @(posedge clk) begin
		if (dtlb_we0) dtlb_mem_w0[dtlb_waddr] <= dtlb_wdata;
		if (dtlb_we1) dtlb_mem_w1[dtlb_waddr] <= dtlb_wdata;
		dtlb_raw_q0 <= dtlb_mem_w0[dtlb_raddr];
		dtlb_raw_q1 <= dtlb_mem_w1[dtlb_raddr];
	end

	tlbe_t itlb_q0, itlb_q1;
	tlbe_t dtlb_q0, dtlb_q1;
	assign itlb_q0 = tlbe_t'(itlb_raw_q0);
	assign itlb_q1 = tlbe_t'(itlb_raw_q1);
	assign dtlb_q0 = tlbe_t'(dtlb_raw_q0);
	assign dtlb_q1 = tlbe_t'(dtlb_raw_q1);

	// 64-entry x 1-bit reset-free SDP M10Ks for per-set ITLB/DTLB LRU hints (replaces 128 FFs + two 64:1 muxes)
	(* ramstyle = "M10K, no_rw_check" *) logic itlb_lru_ram [0:TLB_SETS-1];
	(* ramstyle = "M10K, no_rw_check" *) logic dtlb_lru_ram [0:TLB_SETS-1];
	logic                  itlb_lru_q, dtlb_lru_q;
	logic                  i_lru_coll_q, i_lru_coll_val_q;
	logic                  d_lru_coll_q, d_lru_coll_val_q;
	logic                  i_lru_we_q;
	logic [TLB_IDXW-1:0]   i_lru_idx_q;
	logic                  i_lru_val_q;
	logic                  d_lru_we_q;
	logic [TLB_IDXW-1:0]   d_lru_idx_q;
	logic                  d_lru_val_q;

	// Registered IF1->IF2 and EX->D1 lookup context (including pre-selected Segment Register)
	logic                  if2_req_q;
	logic [19:0]           if2_vpn_q;
	logic [31:0]           if2_sr_q;
	logic                  if2_coll_q;

	logic                  d1_req_q;
	logic [19:0]           d1_vpn_q;
	logic [31:0]           d1_sr_q;
	logic                  d1_store_q;
	logic                  d1_dcbz_q;
	logic                  d1_hint_q;
	logic                  d1_resv_q;
	logic                  d1_ext_q;
	logic                  d1_coll_q;

	// Registered BAT, SR & MSR copies
	logic [7:0][31:0]      ibat_q;
	logic [7:0][31:0]      dbat_q;
	logic                  msr_ir_q, msr_dr_q, msr_pr_q, ear_en_q;
	logic                  unused_sb_cfg;

	always_ff @(posedge clk) begin
		msr_ir_q <= msr_ir;
		msr_dr_q <= msr_dr;
		msr_pr_q <= msr_pr;
		ear_en_q <= ear_enable;
	end

	generate
		if (USE_PORT_SR_BAT) begin : g_port_sr_bat
			assign unused_sb_cfg = &{1'b0, bat_we_i, sr_we_i, sb_widx_i, sb_wdata_i};
			always_ff @(posedge clk) begin
				ibat_q <= bat[7:0];
				dbat_q <= bat[15:8];
				if (~if_flush) if2_sr_q <= sr[if1_ea[31:28]];
				if (~d_flush)  d1_sr_q  <= sr[ex_d1_ea[31:28]];
			end
		end else begin : g_sb_sr_bat
			logic [7:0][25:0] bat_u_q; // {BEPI[31:17], BL[12:2]} (reset-free)
			logic [7:0][1:0]  bat_v_q; // {Vs[1], Vp[0]} (reset to 0)
			logic [7:0][20:0] bat_l_q; // {BRPN[31:17], WIMG[6:3], PP[1:0]} (reset-free)
			(* ramstyle = "M10K, no_rw_check" *) logic [31:0] sr_if_ram [0:15];
			(* ramstyle = "M10K, no_rw_check" *) logic [31:0] sr_d1_ram [0:15];
			logic [3:0]       sr_if_idx_q, sr_d1_idx_q;
			wire  [3:0]       sr_if_raddr = if_flush ? sr_if_idx_q : if1_ea[31:28];
			wire  [3:0]       sr_d1_raddr = d_flush  ? sr_d1_idx_q : ex_d1_ea[31:28];

			assign unused_sb_cfg = &{1'b0, bat, sr, sb_wdata_i[16:13], sb_wdata_i[2]};

			always_comb begin
				for (int i = 0; i < 4; i++) begin
					ibat_q[2*i]     = {bat_u_q[i][25:11], 4'd0, bat_u_q[i][10:0], bat_v_q[i]};
					ibat_q[2*i + 1] = {bat_l_q[i][20:6], 10'd0, bat_l_q[i][5:2], 1'b0, bat_l_q[i][1:0]};
					dbat_q[2*i]     = {bat_u_q[i + 4][25:11], 4'd0, bat_u_q[i + 4][10:0], bat_v_q[i + 4]};
					dbat_q[2*i + 1] = {bat_l_q[i + 4][20:6], 10'd0, bat_l_q[i + 4][5:2], 1'b0, bat_l_q[i + 4][1:0]};
				end
			end

			always_ff @(posedge clk) begin
				if (bat_we_i) begin
					if (sb_widx_i[0])
						bat_l_q[sb_widx_i[3:1]] <= {sb_wdata_i[31:17], sb_wdata_i[6:3], sb_wdata_i[1:0]};
					else
						bat_u_q[sb_widx_i[3:1]] <= {sb_wdata_i[31:17], sb_wdata_i[12:2]};
				end
				if (~if_flush) sr_if_idx_q <= if1_ea[31:28];
				if (~d_flush)  sr_d1_idx_q <= ex_d1_ea[31:28];
				if (sr_we_i) begin
					sr_if_ram[sb_widx_i] <= sb_wdata_i;
					sr_d1_ram[sb_widx_i] <= sb_wdata_i;
				end
				if2_sr_q <= sr_if_ram[sr_if_raddr];
				d1_sr_q  <= sr_d1_ram[sr_d1_raddr];
			end

			always_ff @(posedge clk) begin
				if (reset) begin
					bat_v_q <= '0;
				end else if (bat_we_i & ~sb_widx_i[0]) begin
					bat_v_q[sb_widx_i[3:1]] <= sb_wdata_i[1:0];
				end
			end
		end
	endgenerate

	// Walker state declarations
	typedef enum logic [2:0] {
		W_IDLE  = 3'd0,
		W_RD0   = 3'd1,
		W_RD1   = 3'd2,
		W_WR_RC = 3'd3,
		W_DONE  = 3'd4
	} wstate_t;

	wstate_t               w_state;
	logic                  w_is_iside;
	logic [19:0]           w_vpn;
	logic [23:0]           w_vsid;
	logic                  w_key;
	logic                  w_store;
	logic                  w_dcbz;
	logic                  w_way;
	logic                  w_h;
	logic [25:0]           w_pteg_q;
	logic [2:0]            w_pte_idx;
	logic [31:0]           w_pte_w1;
	logic                  w_found;
	logic                  w_pfault;
	logic                  w_abort;
	logic                  w_need_r;
	logic                  w_need_c;
	logic                  w_c_set;
	logic                  w_tlbie_seen;
	logic                  w_req_active;

	// Completed walk fault latch (only NOPAGE vs PROT cause bit needed!)
	logic                  i_wfault_v;
	logic [19:0]           i_wfault_vpn;
	logic                  i_wfault_prot_q;

	logic                  d_wfault_v;
	logic [19:0]           d_wfault_vpn;
	logic                  d_wfault_store;
	logic                  d_wfault_prot_q;

	// Pending walk request registers
	logic                  iw_pend_v;
	logic [19:0]           iw_pend_vpn;
	logic [23:0]           iw_pend_vsid;
	logic                  iw_pend_key;
	logic                  iw_pend_way;

	logic                  dw_pend_v;
	logic [19:0]           dw_pend_vpn;
	logic [23:0]           dw_pend_vsid;
	logic                  dw_pend_key;
	logic                  dw_pend_store;
	logic                  dw_pend_dcbz;
	logic                  dw_pend_way;

	// =========================================================================
	// IF2 Instruction Translation: Parallel Per-Way Eval (<= 4 LUT levels post-M10K)
	// =========================================================================
	logic                  if2_key;
	logic                  if2_ibat_hit;
	logic [19:0]           if2_ibat_rpn;
	logic [3:0]            if2_ibat_wimg;
	logic [1:0]            if2_ibat_pp;
	logic [10:0]           if2_bl_tmp;
	logic                  if2_vsvp_tmp;
	logic                  if2_tlb_hit0, if2_tlb_hit1;
	logic                  if2_w0_pf,    if2_w1_pf;
	logic                  if2_w0_nx,    if2_w1_nx;
	logic                  if2_w0_fault, if2_w1_fault;
	logic                  if2_lru_bit;
	logic                  if2_victim_way;
	logic                  if2_need_walk;
	logic                  if2_wfault_match;
	logic                  if2_use_tlb;
	logic                  if2_act_c, if2_ibat_prot_c, if2_ibat_nx_c;
	logic                  if2_pre_rpn_sel_c;
	logic [19:0]           if2_pre_rpn_c;
	logic [3:0]            if2_pre_wimg_c;
	logic                  if2_pre_hit_c, if2_pre_miss_c, if2_pre_fault_c;
	logic                  if2_pre_prot_c, if2_pre_nx_c, if2_pre_nopage_c;
	logic   if2_srr1_prot_c, if2_srr1_nx_c;

	always_comb begin
		if2_key      = msr_pr_q ? if2_sr_q[29] : if2_sr_q[30];
		if2_bl_tmp   = 11'd0;
		if2_vsvp_tmp = 1'b0;

		if2_ibat_hit  = 1'b0;
		if2_ibat_rpn  = 20'd0;
		if2_ibat_wimg = 4'd0;
		if2_ibat_pp   = 2'd0;
		for (int i = 3; i >= 0; i--) begin
			if2_bl_tmp   = ibat_q[2*i][12:2];
			if2_vsvp_tmp = msr_pr_q ? ibat_q[2*i][0] : ibat_q[2*i][1];
			if (if2_vsvp_tmp && (if2_vpn_q[19:16] == ibat_q[2*i][31:28]) &&
			    ((if2_vpn_q[15:5] & ~if2_bl_tmp) == (ibat_q[2*i][27:17] & ~if2_bl_tmp))) begin
				if2_ibat_hit  = 1'b1;
				if2_ibat_rpn  = {ibat_q[2*i+1][31:28],
				                 (ibat_q[2*i+1][27:17] & ~if2_bl_tmp) | (if2_vpn_q[15:5] & if2_bl_tmp),
				                 if2_vpn_q[4:0]};
				if2_ibat_wimg = ibat_q[2*i+1][6:3];
				if2_ibat_pp   = ibat_q[2*i+1][1:0];
			end
		end

		// Per-way permissions evaluated in parallel with 35-bit tag compare!
		if2_w0_pf    = prot_fault(if2_key, itlb_q0.pp, 1'b0);
		if2_w0_nx    = ~if2_w0_pf & itlb_q0.wimg[0];
		if2_w0_fault = if2_w0_pf | itlb_q0.wimg[0];

		if2_w1_pf    = prot_fault(if2_key, itlb_q1.pp, 1'b0);
		if2_w1_nx    = ~if2_w1_pf & itlb_q1.wimg[0];
		if2_w1_fault = if2_w1_pf | itlb_q1.wimg[0];

		if2_tlb_hit0 = ~if2_coll_q & itlb_q0.valid &
		               (itlb_q0.vsid == if2_sr_q[23:0]) &
		               (itlb_q0.tag  == if2_vpn_q[15:6]);
		if2_tlb_hit1 = ~if2_coll_q & itlb_q1.valid &
		               (itlb_q1.vsid == if2_sr_q[23:0]) &
		               (itlb_q1.tag  == if2_vpn_q[15:6]);

		if2_lru_bit = (i_lru_we_q & (i_lru_idx_q == if2_vpn_q[5:0]))
		              ? i_lru_val_q : (i_lru_coll_q ? i_lru_coll_val_q : itlb_lru_q);
		if (~itlb_q0.valid)      if2_victim_way = 1'b0;
		else if (~itlb_q1.valid) if2_victim_way = 1'b1;
		else                     if2_victim_way = if2_lru_bit;

		// Pre-TLB FF-only decode (resolves before M10K readout arrives, leaving 1 LUT6 post-hit!)
		if2_act_c         = if2_req_q & ~sweep_active;
		if2_wfault_match  = i_wfault_v & (i_wfault_vpn == if2_vpn_q);
		if2_use_tlb       = if2_act_c & msr_ir_q & ~if2_ibat_hit &
		                    ~if2_sr_q[31] & ~if2_sr_q[28] & ~if2_wfault_match & ~if2_coll_q;
		if2_ibat_prot_c   = (if2_ibat_pp == 2'b00);
		if2_ibat_nx_c     = ~if2_ibat_prot_c & if2_ibat_wimg[0];
		if2_pre_rpn_sel_c = ~msr_ir_q | if2_ibat_hit;
		if2_pre_rpn_c     = ~msr_ir_q ? if2_vpn_q : if2_ibat_rpn;
		if2_pre_wimg_c    = ~msr_ir_q ? 4'b0011   : if2_ibat_wimg;

		if2_pre_hit_c    = if2_act_c & (~msr_ir_q | (if2_ibat_hit & ~if2_ibat_prot_c & ~if2_ibat_wimg[0]));
		if2_pre_miss_c   = if2_act_c & msr_ir_q & ~if2_ibat_hit & ~if2_sr_q[31] & ~if2_sr_q[28] &
		                   ~if2_wfault_match & if2_coll_q;
		if2_pre_prot_c   = if2_act_c & msr_ir_q &
		                   (if2_ibat_hit ? if2_ibat_prot_c
		                                 : (~(if2_sr_q[31] | if2_sr_q[28]) & if2_wfault_match & i_wfault_prot_q));
		if2_pre_nx_c     = if2_act_c & msr_ir_q &
		                   (if2_ibat_hit ? if2_ibat_nx_c : (if2_sr_q[31] | if2_sr_q[28]));
		if2_pre_nopage_c = if2_act_c & msr_ir_q & ~if2_ibat_hit & ~if2_sr_q[31] & ~if2_sr_q[28] &
		                   if2_wfault_match & ~i_wfault_prot_q;
		if2_pre_fault_c  = if2_pre_prot_c | if2_pre_nx_c | if2_pre_nopage_c;

		if2_rpn       = if2_pre_rpn_sel_c ? if2_pre_rpn_c  : (if2_tlb_hit1 ? itlb_q1.rpn  : itlb_q0.rpn);
		if2_wimg      = if2_pre_rpn_sel_c ? if2_pre_wimg_c : (if2_tlb_hit1 ? itlb_q1.wimg : itlb_q0.wimg);
		if2_valid     = if2_act_c &
		                (~msr_ir_q | if2_ibat_hit | if2_sr_q[31] | if2_sr_q[28] | if2_wfault_match | ~if2_coll_q);
		if2_hit       = if2_pre_hit_c   | (if2_use_tlb & (if2_tlb_hit0 ? ~if2_w0_fault : (if2_tlb_hit1 & ~if2_w1_fault)));
		if2_fault     = if2_pre_fault_c | (if2_use_tlb & (if2_tlb_hit0 ?  if2_w0_fault : (if2_tlb_hit1 &  if2_w1_fault)));
		if2_miss      = if2_pre_miss_c  | (if2_use_tlb & ~if2_tlb_hit0 & ~if2_tlb_hit1);
		if2_need_walk = if2_use_tlb & ~if2_tlb_hit0 & ~if2_tlb_hit1;

		if2_srr1_prot_c = if2_pre_prot_c | (if2_use_tlb & (if2_tlb_hit0 ? if2_w0_pf : (if2_tlb_hit1 & if2_w1_pf)));
		if2_srr1_nx_c   = if2_pre_nx_c   | (if2_use_tlb & (if2_tlb_hit0 ? if2_w0_nx : (if2_tlb_hit1 & if2_w1_nx)));
		if2_srr1        = (if2_pre_nopage_c ? X_NOPAGE : 32'd0) |
		                  (if2_srr1_nx_c    ? X_NOEXEC : 32'd0) |
		                  (if2_srr1_prot_c  ? X_PROT   : 32'd0);
	end

	// =========================================================================
	// D1 Data Translation: Parallel Per-Way Eval (<= 4 LUT levels post-M10K)
	// =========================================================================
	logic                  d1_key;
	logic                  d1_dbat_hit;
	logic [19:0]           d1_dbat_rpn;
	logic [3:0]            d1_dbat_wimg;
	logic [1:0]            d1_dbat_pp;
	logic [10:0]           d1_bl_tmp;
	logic                  d1_vsvp_tmp;
	logic                  d1_tlb_hit0, d1_tlb_hit1;
	logic                  d1_w0_pf,    d1_w1_pf;
	logic                  d1_w0_align, d1_w1_align;
	logic                  d1_w0_cwalk, d1_w1_cwalk;
	logic                  d1_w0_hit_ok, d1_w1_hit_ok;
	logic                  d1_lru_bit;
	logic                  d1_miss_way_c;
	logic                  d1_target_way;
	logic                  d1_need_walk;
	logic                  d1_wfault_match;
	logic                  d1_use_tlb;
	logic                  d1_act_c, d1_ext_err_c, d1_dbat_pf_c, d1_dbat_al_c;
	logic                  d1_pre_rpn_sel_c;
	logic [19:0]           d1_pre_rpn_c;
	logic [3:0]            d1_pre_wimg_c;
	logic                  d1_tlb_nohint_c, d1_tlb_st_gate_c;
	logic                  d1_pre_hit_c, d1_pre_miss_c, d1_pre_dsi_c, d1_pre_dsi_st_c, d1_pre_align_c;
	logic                  d1_pre_prot_c, d1_pre_nopage_c, d1_pre_direct_c, d1_pre_t1op_c, d1_pre_ecx_c;
	logic   d1_dsisr_prot_c, d1_dsisr_store_c;

	always_comb begin
		d1_key        = msr_pr_q ? d1_sr_q[29] : d1_sr_q[30];
		d1_bl_tmp     = 11'd0;
		d1_vsvp_tmp   = 1'b0;

		d1_dbat_hit  = 1'b0;
		d1_dbat_rpn  = 20'd0;
		d1_dbat_wimg = 4'd0;
		d1_dbat_pp   = 2'd0;
		for (int i = 3; i >= 0; i--) begin
			d1_bl_tmp   = dbat_q[2*i][12:2];
			d1_vsvp_tmp = msr_pr_q ? dbat_q[2*i][0] : dbat_q[2*i][1];
			if (d1_vsvp_tmp && (d1_vpn_q[19:16] == dbat_q[2*i][31:28]) &&
			    ((d1_vpn_q[15:5] & ~d1_bl_tmp) == (dbat_q[2*i][27:17] & ~d1_bl_tmp))) begin
				d1_dbat_hit  = 1'b1;
				d1_dbat_rpn  = {dbat_q[2*i+1][31:28],
				                (dbat_q[2*i+1][27:17] & ~d1_bl_tmp) | (d1_vpn_q[15:5] & d1_bl_tmp),
				                d1_vpn_q[4:0]};
				d1_dbat_wimg = dbat_q[2*i+1][6:3];
				d1_dbat_pp   = dbat_q[2*i+1][1:0];
			end
		end

		// Per-way permissions & C-bit evaluated in parallel with 35-bit tag compare!
		d1_w0_pf     = prot_fault(d1_key, dtlb_q0.pp, d1_store_q);
		d1_w0_align  = ~d1_w0_pf & d1_dcbz_q & (dtlb_q0.wimg[3] | dtlb_q0.wimg[2]);
		d1_w0_cwalk  = ~d1_w0_pf & ~d1_w0_align & d1_store_q & ~dtlb_q0.c;
		d1_w0_hit_ok = ~d1_w0_pf & ~d1_w0_align & ~(d1_store_q & ~dtlb_q0.c);

		d1_w1_pf     = prot_fault(d1_key, dtlb_q1.pp, d1_store_q);
		d1_w1_align  = ~d1_w1_pf & d1_dcbz_q & (dtlb_q1.wimg[3] | dtlb_q1.wimg[2]);
		d1_w1_cwalk  = ~d1_w1_pf & ~d1_w1_align & d1_store_q & ~dtlb_q1.c;
		d1_w1_hit_ok = ~d1_w1_pf & ~d1_w1_align & ~(d1_store_q & ~dtlb_q1.c);

		d1_tlb_hit0 = ~d1_coll_q & dtlb_q0.valid &
		              (dtlb_q0.vsid == d1_sr_q[23:0]) &
		              (dtlb_q0.tag  == d1_vpn_q[15:6]);
		d1_tlb_hit1 = ~d1_coll_q & dtlb_q1.valid &
		              (dtlb_q1.vsid == d1_sr_q[23:0]) &
		              (dtlb_q1.tag  == d1_vpn_q[15:6]);

		d1_lru_bit    = (d_lru_we_q & (d_lru_idx_q == d1_vpn_q[5:0]))
		                ? d_lru_val_q : (d_lru_coll_q ? d_lru_coll_val_q : dtlb_lru_q);
		d1_miss_way_c = ~dtlb_q0.valid ? 1'b0 : (~dtlb_q1.valid ? 1'b1 : d1_lru_bit);
		d1_target_way = ~d1_tlb_hit0 & (d1_tlb_hit1 | d1_miss_way_c);

		// Pre-TLB FF-only decode (resolves before M10K readout arrives, leaving 1 LUT6 post-hit!)
		d1_act_c          = d1_req_q & ~sweep_active;
		d1_ext_err_c      = d1_ext_q & ~ear_en_q;
		d1_wfault_match   = d_wfault_v & (d_wfault_vpn == d1_vpn_q) &
		                    (d_wfault_store == d1_store_q);
		d1_use_tlb        = d1_act_c & ~d1_ext_err_c &
		                    msr_dr_q & ~d1_dbat_hit & ~d1_sr_q[31] & ~d1_wfault_match & ~d1_coll_q;
		d1_tlb_nohint_c   = d1_use_tlb & ~d1_hint_q;
		d1_tlb_st_gate_c  = d1_tlb_nohint_c & d1_store_q;
		d1_dbat_pf_c      = (d1_dbat_pp == 2'b00) | (d1_store_q & (d1_dbat_pp != 2'b10));
		d1_dbat_al_c      = ~d1_dbat_pf_c & d1_dcbz_q & (d1_dbat_wimg[3] | d1_dbat_wimg[2]);

		d1_pre_rpn_sel_c  = ~msr_dr_q | d1_dbat_hit | d1_sr_q[31];
		d1_pre_rpn_c      = ~msr_dr_q    ? d1_vpn_q :
		                    d1_dbat_hit  ? d1_dbat_rpn :
		                                   {d1_sr_q[3:0], d1_vpn_q[15:0]};
		d1_pre_wimg_c     = ~msr_dr_q    ? 4'b0011 :
		                    d1_dbat_hit  ? d1_dbat_wimg :
		                                   4'b1111;

		d1_pre_hit_c      = 1'b0;
		d1_pre_miss_c     = 1'b0;
		d1_pre_dsi_c      = 1'b0;
		d1_pre_align_c    = 1'b0;
		d1_pre_prot_c     = 1'b0;
		d1_pre_nopage_c   = 1'b0;
		d1_pre_direct_c   = 1'b0;
		d1_pre_t1op_c     = 1'b0;
		d1_pre_ecx_c      = 1'b0;

		if (d1_act_c) begin
			if (d1_ext_err_c) begin
				d1_pre_dsi_c = 1'b1;
				if (msr_dr_q & ~d1_dbat_hit & d1_sr_q[31])
					d1_pre_t1op_c = 1'b1;
				else
					d1_pre_ecx_c  = 1'b1;
			end else if (~msr_dr_q) begin
				d1_pre_hit_c = 1'b1;
			end else if (d1_dbat_hit) begin
				if (d1_dbat_pf_c) begin
					if (~d1_hint_q) begin
						d1_pre_dsi_c  = 1'b1;
						d1_pre_prot_c = 1'b1;
					end
				end else if (d1_dbat_al_c) begin
					d1_pre_align_c = 1'b1;
				end else begin
					d1_pre_hit_c = 1'b1;
				end
			end else if (d1_sr_q[31]) begin
				if (d1_resv_q | d1_ext_q) begin
					d1_pre_dsi_c  = 1'b1;
					d1_pre_t1op_c = 1'b1;
				end else if (d1_sr_q[28:20] == 9'h07F) begin
					if (d1_dcbz_q)
						d1_pre_align_c = 1'b1;
					else if (~d1_hint_q)
						d1_pre_hit_c = 1'b1;
				end else if (~d1_hint_q) begin
					d1_pre_dsi_c    = 1'b1;
					d1_pre_direct_c = 1'b1;
				end
			end else if (d1_wfault_match) begin
				if (~d1_hint_q) begin
					d1_pre_dsi_c    = 1'b1;
					d1_pre_prot_c   =  d_wfault_prot_q;
					d1_pre_nopage_c = ~d_wfault_prot_q;
				end
			end else if (d1_coll_q) begin
				d1_pre_miss_c = ~d1_hint_q;
			end
		end
		d1_pre_dsi_st_c = d1_pre_dsi_c & d1_store_q;

		d1_rpn         = d1_pre_rpn_sel_c ? d1_pre_rpn_c  : (d1_tlb_hit1 ? dtlb_q1.rpn  : dtlb_q0.rpn);
		d1_wimg        = d1_pre_rpn_sel_c ? d1_pre_wimg_c : (d1_tlb_hit1 ? dtlb_q1.wimg : dtlb_q0.wimg);
		d1_valid       = d1_act_c &
		                 (d1_ext_err_c | ~msr_dr_q | d1_dbat_hit | d1_sr_q[31] | d1_wfault_match | ~d1_coll_q);
		d1_hit         = d1_pre_hit_c   | (d1_use_tlb      & (d1_tlb_hit0 ? d1_w0_hit_ok : (d1_tlb_hit1 & d1_w1_hit_ok)));
		d1_dsi_fault   = d1_pre_dsi_c   | (d1_tlb_nohint_c & (d1_tlb_hit0 ? d1_w0_pf     : (d1_tlb_hit1 & d1_w1_pf)));
		d1_align_fault = d1_pre_align_c | (d1_use_tlb      & (d1_tlb_hit0 ? d1_w0_align  : (d1_tlb_hit1 & d1_w1_align)));
		d1_need_walk   = d1_tlb_nohint_c & (d1_tlb_hit0 ? d1_w0_cwalk : (d1_tlb_hit1 ? d1_w1_cwalk : 1'b1));
		d1_miss        = d1_pre_miss_c | d1_need_walk;

		d1_dsisr_prot_c  = d1_pre_prot_c   | (d1_tlb_nohint_c  & (d1_tlb_hit0 ? d1_w0_pf : (d1_tlb_hit1 & d1_w1_pf)));
		d1_dsisr_store_c = d1_pre_dsi_st_c | (d1_tlb_st_gate_c & (d1_tlb_hit0 ? d1_w0_pf : (d1_tlb_hit1 & d1_w1_pf)));
		d1_dsisr         = (d1_pre_direct_c ? X_DIRECT : 32'd0) |
		                   (d1_pre_nopage_c ? X_NOPAGE : 32'd0) |
		                   (d1_dsisr_prot_c ? X_PROT   : 32'd0) |
		                   (d1_pre_t1op_c   ? X_T1_OP  : 32'd0) |
		                   (d1_dsisr_store_c? X_STORE  : 32'd0) |
		                   (d1_pre_ecx_c    ? X_ECX    : 32'd0);
	end

	// =========================================================================
	// Hardware Hashed Page-Table Walker (Primary + Secondary PTEGs, R/C updates)
	// =========================================================================
	function automatic logic [25:0] calc_pteg(
		input logic [31:0] sdr1_v,
		input logic [19:0] vpn_v,
		input logic [23:0] vsid_v,
		input logic        h_v
	);
		logic [18:0] h1, h;
		begin
			h1        = {3'b000, vpn_v[15:0]} ^ vsid_v[18:0];
			h         = h_v ? ~h1 : h1;
			calc_pteg = {sdr1_v[31:25], sdr1_v[24:16] | (h[18:10] & sdr1_v[8:0]), h[9:0]};
		end
	endfunction

	wire [31:0] w_match  = {1'b1, w_vsid, w_h, w_vpn[15:10]};

	wire        w_install_ok = (w_state == W_DONE) & w_found & ~w_pfault & ~w_abort &
	                           ~w_tlbie_seen & ~tlbie_req;
	tlbe_t      w_new_entry;
	assign w_new_entry.valid = 1'b1;
	assign w_new_entry.vsid  = w_vsid;
	assign w_new_entry.tag   = w_vpn[15:6];
	assign w_new_entry.rpn   = w_pte_w1[31:12];
	assign w_new_entry.c     = w_pte_w1[7] | w_c_set;
	assign w_new_entry.wimg  = w_pte_w1[6:3];
	assign w_new_entry.pp    = w_pte_w1[1:0];

	// M10K write port arbitration: cold-reset sweep > tlbie > walker install
	always_comb begin
		itlb_we0   = 1'b0;
		itlb_we1   = 1'b0;
		itlb_waddr = w_vpn[5:0];
		itlb_wdata = TLBE_W'(w_new_entry);

		dtlb_we0   = 1'b0;
		dtlb_we1   = 1'b0;
		dtlb_waddr = w_vpn[5:0];
		dtlb_wdata = TLBE_W'(w_new_entry);

		if (sweep_active) begin
			itlb_we0   = 1'b1;
			itlb_we1   = 1'b1;
			itlb_waddr = sweep_idx;
			itlb_wdata = '0;
			dtlb_we0   = 1'b1;
			dtlb_we1   = 1'b1;
			dtlb_waddr = sweep_idx;
			dtlb_wdata = '0;
		end else if (tlbie_req) begin
			itlb_we0   = 1'b1;
			itlb_we1   = 1'b1;
			itlb_waddr = tlbie_ea[17:12];
			itlb_wdata = '0;
			dtlb_we0   = 1'b1;
			dtlb_we1   = 1'b1;
			dtlb_waddr = tlbie_ea[17:12];
			dtlb_wdata = '0;
		end else if (w_install_ok) begin
			if (w_is_iside) begin
				itlb_we0 = ~w_way;
				itlb_we1 =  w_way;
			end else begin
				dtlb_we0 = ~w_way;
				dtlb_we1 =  w_way;
			end
		end
	end

	wire w_mem_phase = (w_state == W_RD0) | (w_state == W_RD1) | (w_state == W_WR_RC);
	assign ptw_req   = w_mem_phase & w_req_active;
	assign ptw_we    = (w_state == W_WR_RC);
	assign ptw_addr  = {w_pteg_q, w_pte_idx, (w_state != W_RD0)};
	assign ptw_be    = (w_state == W_WR_RC) ? {2'b00, w_need_r, w_need_c} : 4'b1111;
	assign ptw_wdata = {16'd0, w_pte_w1[15:8] | 8'h01, w_pte_w1[7:0] | 8'h80};

	assign mmu_ready    = ~sweep_active;
	assign ptw_busy     = (w_state != W_IDLE) | dw_pend_v | iw_pend_v;
	assign tlbsync_done = ~sweep_active & (w_state == W_IDLE) & (~tlbsync_req | ~tlbie_req);

	wire start_d_walk = (w_state == W_IDLE) & ~sweep_active & ~tlbie_req & dw_pend_v & ~d_flush;
	wire start_i_walk = (w_state == W_IDLE) & ~sweep_active & ~tlbie_req & ~dw_pend_v & iw_pend_v & ~if_flush;

	assign pmu_dtlb_miss = start_d_walk;
	assign pmu_itlb_miss = start_i_walk;

	wire                 i_lru_w_inst    = w_install_ok &  w_is_iside;
	wire                 d_lru_w_inst    = w_install_ok & ~w_is_iside;
	wire                 i_lru_ram_we    = i_lru_w_inst | i_lru_we_q;
	wire [TLB_IDXW-1:0]  i_lru_ram_waddr = i_lru_w_inst ? w_vpn[5:0] : i_lru_idx_q;
	wire                 i_lru_ram_wdata = i_lru_w_inst ? ~w_way     : i_lru_val_q;
	wire                 d_lru_ram_we    = d_lru_w_inst | d_lru_we_q;
	wire [TLB_IDXW-1:0]  d_lru_ram_waddr = d_lru_w_inst ? w_vpn[5:0] : d_lru_idx_q;
	wire                 d_lru_ram_wdata = d_lru_w_inst ? ~w_way     : d_lru_val_q;

	// Reset-free datapath, LRU M10K, pending-walk payload & walker working registers
	always_ff @(posedge clk) begin
		if (~if_flush) begin
			if2_vpn_q <= if1_ea[31:12];
		end
		if (~d_flush) begin
			d1_vpn_q   <= ex_d1_ea[31:12];
			d1_store_q <= ex_d1_store;
			d1_dcbz_q  <= ex_d1_is_dcbz;
			d1_hint_q  <= ex_d1_is_hint;
			d1_resv_q  <= ex_d1_is_resv;
			d1_ext_q   <= ex_d1_is_ext;
		end

		i_lru_idx_q <= if2_vpn_q[5:0];
		i_lru_val_q <= if2_tlb_hit0;
		d_lru_idx_q <= d1_vpn_q[5:0];
		d_lru_val_q <= d1_tlb_hit0;

		if (i_lru_ram_we)
			itlb_lru_ram[i_lru_ram_waddr] <= i_lru_ram_wdata;
		itlb_lru_q       <= itlb_lru_ram[itlb_raddr];
		i_lru_coll_q     <= i_lru_ram_we & (i_lru_ram_waddr == itlb_raddr);
		i_lru_coll_val_q <= i_lru_ram_wdata;

		if (d_lru_ram_we)
			dtlb_lru_ram[d_lru_ram_waddr] <= d_lru_ram_wdata;
		dtlb_lru_q       <= dtlb_lru_ram[dtlb_raddr];
		d_lru_coll_q     <= d_lru_ram_we & (d_lru_ram_waddr == dtlb_raddr);
		d_lru_coll_val_q <= d_lru_ram_wdata;

		// Unconditional capture while pending latch is free severs M10K->need_walk from 90 payload FFs!
		if (~iw_pend_v) begin
			iw_pend_vpn  <= if2_vpn_q;
			iw_pend_vsid <= if2_sr_q[23:0];
			iw_pend_key  <= if2_key;
			iw_pend_way  <= if2_victim_way;
		end

		if (~dw_pend_v) begin
			dw_pend_vpn   <= d1_vpn_q;
			dw_pend_vsid  <= d1_sr_q[23:0];
			dw_pend_key   <= d1_key;
			dw_pend_store <= d1_store_q;
			dw_pend_dcbz  <= d1_dcbz_q;
			dw_pend_way   <= d1_target_way;
		end

		if (tlbie_req)
			w_tlbie_seen <= 1'b1;
		if ((w_state != W_IDLE) & ((w_is_iside & if_flush) | (~w_is_iside & d_flush)))
			w_abort <= 1'b1;

		case (w_state)
			W_IDLE: begin
				if (start_d_walk) begin
					w_is_iside   <= 1'b0;
					w_vpn        <= dw_pend_vpn;
					w_vsid       <= dw_pend_vsid;
					w_key        <= dw_pend_key;
					w_store      <= dw_pend_store;
					w_dcbz       <= dw_pend_dcbz;
					w_way        <= dw_pend_way;
					w_h          <= 1'b0;
					w_pteg_q     <= calc_pteg(sdr1, dw_pend_vpn, dw_pend_vsid, 1'b0);
					w_pte_idx    <= 3'd0;
					w_found      <= 1'b0;
					w_pfault     <= 1'b0;
					w_abort      <= 1'b0;
					w_need_r     <= 1'b0;
					w_need_c     <= 1'b0;
					w_c_set      <= 1'b0;
					w_tlbie_seen <= 1'b0;
				end else if (start_i_walk) begin
					w_is_iside   <= 1'b1;
					w_vpn        <= iw_pend_vpn;
					w_vsid       <= iw_pend_vsid;
					w_key        <= iw_pend_key;
					w_store      <= 1'b0;
					w_dcbz       <= 1'b0;
					w_way        <= iw_pend_way;
					w_h          <= 1'b0;
					w_pteg_q     <= calc_pteg(sdr1, iw_pend_vpn, iw_pend_vsid, 1'b0);
					w_pte_idx    <= 3'd0;
					w_found      <= 1'b0;
					w_pfault     <= 1'b0;
					w_abort      <= 1'b0;
					w_need_r     <= 1'b0;
					w_need_c     <= 1'b0;
					w_c_set      <= 1'b0;
					w_tlbie_seen <= 1'b0;
				end
			end

			W_RD0: begin
				if (ptw_ack) begin
					if (w_abort | (w_is_iside & if_flush) | (~w_is_iside & d_flush)) begin
						w_abort <= 1'b1;
					end else if (ptw_rdata != w_match) begin
						if (w_pte_idx != 3'd7) begin
							w_pte_idx <= w_pte_idx + 3'd1;
						end else if (~w_h) begin
							w_h       <= 1'b1;
							w_pteg_q  <= calc_pteg(sdr1, w_vpn, w_vsid, 1'b1);
							w_pte_idx <= 3'd0;
						end
					end
				end
			end

			W_RD1: begin
				if (ptw_ack) begin
					w_pte_w1 <= ptw_rdata;
					w_found  <= 1'b1;
					if (w_abort | (w_is_iside & if_flush) | (~w_is_iside & d_flush)) begin
						w_abort <= 1'b1;
					end else if (prot_fault(w_key, ptw_rdata[1:0], w_store)) begin
						w_pfault <= 1'b1;
					end else begin
						w_c_set  <= w_store & ~(w_dcbz & (ptw_rdata[6] | ptw_rdata[5]));
						w_need_r <= ~ptw_rdata[8];
						w_need_c <= w_store & ~(w_dcbz & (ptw_rdata[6] | ptw_rdata[5])) & ~ptw_rdata[7];
					end
				end
			end

			W_DONE: begin
				if (~w_abort & ~w_tlbie_seen & ~tlbie_req) begin
					if (w_is_iside & ~if_flush & (~w_found | w_pfault)) begin
						i_wfault_vpn    <= w_vpn;
						i_wfault_prot_q <= w_found;
					end else if (~w_is_iside & ~d_flush & (~w_found | w_pfault)) begin
						d_wfault_vpn    <= w_vpn;
						d_wfault_store  <= w_store;
						d_wfault_prot_q <= w_found;
					end
				end
			end

			default: ;
		endcase
	end

	// Minimal reset-gated control registers (valid/state/enable bits only)
	always_ff @(posedge clk) begin
		if (reset) begin
			sweep_active <= 1'b1;
			sweep_idx    <= '0;
			if2_req_q    <= 1'b0;
			if2_coll_q   <= 1'b0;
			d1_req_q     <= 1'b0;
			d1_coll_q    <= 1'b0;
			i_lru_we_q   <= 1'b0;
			d_lru_we_q   <= 1'b0;
			w_state      <= W_IDLE;
			w_req_active <= 1'b0;
			iw_pend_v    <= 1'b0;
			dw_pend_v    <= 1'b0;
			i_wfault_v   <= 1'b0;
			d_wfault_v   <= 1'b0;
		end else begin
			if (sweep_active) begin
				if (sweep_idx == TLB_IDXW'(TLB_SETS - 1))
					sweep_active <= 1'b0;
				else
					sweep_idx <= sweep_idx + 1'd1;
			end

			if (if_flush) begin
				if2_req_q  <= 1'b0;
				if2_coll_q <= 1'b0;
			end else begin
				if2_req_q  <= if1_req;
				if2_coll_q <= (itlb_we0 | itlb_we1) & (itlb_waddr == itlb_raddr);
			end

			if (d_flush) begin
				d1_req_q  <= 1'b0;
				d1_coll_q <= 1'b0;
			end else begin
				d1_req_q  <= ex_d1_req;
				d1_coll_q <= (dtlb_we0 | dtlb_we1) & (dtlb_waddr == dtlb_raddr);
			end

			i_lru_we_q <= if2_use_tlb & ((if2_tlb_hit0 & ~if2_w0_fault) | (if2_tlb_hit1 & ~if2_w1_fault));
			d_lru_we_q <= d1_use_tlb & ((d1_tlb_hit0 & ~d1_w0_pf & ~d1_w0_align & ~d1_w0_cwalk) |
			                            (d1_tlb_hit1 & ~d1_w1_pf & ~d1_w1_align & ~d1_w1_cwalk));

			if (if_flush | tlbie_req | (if2_req_q & if2_wfault_match))
				i_wfault_v <= 1'b0;
			if (d_flush | tlbie_req | (d1_req_q & d1_wfault_match))
				d_wfault_v <= 1'b0;

			if (if_flush | tlbie_req | start_i_walk) begin
				iw_pend_v <= 1'b0;
			end else if (if2_need_walk & ~iw_pend_v &
			             ~((w_state != W_IDLE) & w_is_iside & (w_vpn == if2_vpn_q))) begin
				iw_pend_v <= 1'b1;
			end

			if (d_flush | tlbie_req | start_d_walk) begin
				dw_pend_v <= 1'b0;
			end else if (d1_need_walk & ~dw_pend_v &
			             ~((w_state != W_IDLE) & ~w_is_iside & (w_vpn == d1_vpn_q))) begin
				dw_pend_v <= 1'b1;
			end

			case (w_state)
				W_IDLE: begin
					w_req_active <= 1'b0;
					if (start_d_walk | start_i_walk) begin
						w_state      <= W_RD0;
						w_req_active <= 1'b1;
					end
				end

				W_RD0: begin
					if (ptw_ack) begin
						if (w_abort | (w_is_iside & if_flush) | (~w_is_iside & d_flush)) begin
							w_req_active <= 1'b0;
							w_state      <= W_DONE;
						end else if (ptw_rdata == w_match) begin
							w_state      <= W_RD1;
							w_req_active <= 1'b1;
						end else if ((w_pte_idx != 3'd7) | ~w_h) begin
							w_req_active <= 1'b1;
						end else begin
							w_req_active <= 1'b0;
							w_state      <= W_DONE;
						end
					end
				end

				W_RD1: begin
					if (ptw_ack) begin
						if (w_abort | (w_is_iside & if_flush) | (~w_is_iside & d_flush) |
						    prot_fault(w_key, ptw_rdata[1:0], w_store)) begin
							w_req_active <= 1'b0;
							w_state      <= W_DONE;
						end else if (~ptw_rdata[8] |
						             (w_store & ~(w_dcbz & (ptw_rdata[6] | ptw_rdata[5])) & ~ptw_rdata[7])) begin
							w_state      <= W_WR_RC;
							w_req_active <= 1'b1;
						end else begin
							w_req_active <= 1'b0;
							w_state      <= W_DONE;
						end
					end
				end

				W_WR_RC: begin
					if (ptw_ack) begin
						w_req_active <= 1'b0;
						w_state      <= W_DONE;
					end
				end

				W_DONE: begin
					w_state <= W_IDLE;
					if (~w_abort & ~w_tlbie_seen & ~tlbie_req) begin
						if (w_is_iside & ~if_flush & (~w_found | w_pfault))
							i_wfault_v <= 1'b1;
						else if (~w_is_iside & ~d_flush & (~w_found | w_pfault))
							d_wfault_v <= 1'b1;
					end
				end

				default: w_state <= W_IDLE;
			endcase
		end
	end

	/* synthesis translate_off */
	wire [25:0] w_pteg_w = calc_pteg(sdr1, w_vpn, w_vsid, w_h);
	wire [29:0] w_pte_w  = {w_pteg_w, w_pte_idx, 1'b0};
	always_ff @(posedge clk) begin
		if (~reset & ptw_req & (ptw_addr != ((w_state == W_RD0) ? w_pte_w : (w_pte_w + 30'd1))))
			$fatal(1, "ppc604_mmu: ptw_addr mismatch got=%08x exp=%08x",
			       {ptw_addr, 2'b00}, {((w_state == W_RD0) ? w_pte_w : (w_pte_w + 30'd1)), 2'b00});
	end
	/* synthesis translate_on */

	wire _unused_mmu_ok = &{1'b0,
		unused_sb_cfg,
		sdr1[15:9],
		tlbie_ea[31:18], tlbie_ea[11:0],
		if1_ea[11:0],
		ex_d1_ea[11:0],
		if2_sr_q[27:24],
		d1_sr_q[28],
		itlb_q0.c, itlb_q1.c,
		ibat_q[0][26:13], ibat_q[1][26:7],
		ibat_q[2][26:13], ibat_q[3][26:7],
		ibat_q[4][26:13], ibat_q[5][26:7],
		ibat_q[6][26:13], ibat_q[7][26:7],
		dbat_q[0][26:13], dbat_q[1][26:7],
		dbat_q[2][26:13], dbat_q[3][26:7],
		dbat_q[4][26:13], dbat_q[5][26:7],
		dbat_q[6][26:13], dbat_q[7][26:7]
	};

endmodule

`default_nettype wire

// Combined Verilator testbench wrapper for ppc604_mmu + ppc604_dcache_vipt

`default_nettype none

module ppc_mem_tb (
	input  wire         clk,
	input  wire         reset,

	// Mode & supervisor SPRs
	input  wire         mode_604e,
	input  wire         msr_ir,
	input  wire         msr_dr,
	input  wire         msr_pr,
	input  wire         msr_le,
	input  wire         hid0_dce,
	input  wire         hid0_dlock,
	input  wire         hid0_dcfi,
	input  wire  [31:0] dabr,
	input  wire         ear_enable,
	input  wire  [15:0][31:0] bat,
	input  wire  [15:0][31:0] sr,
	input  wire  [31:0] sdr1,
	input  wire         tlbie_req,
	input  wire  [31:0] tlbie_ea,
	input  wire         tlbsync_req,
	output wire         tlbsync_done,

	output wire         mmu_ready,
	output wire         ptw_busy,
	output wire         dcache_ready,
	output wire         sb_drain_empty,

	// Instruction translation port (IF1 -> IF2)
	input  wire         if1_req,
	input  wire  [31:0] if1_ea,
	input  wire         if_flush,
	output wire         if2_valid,
	output wire         if2_hit,
	output wire         if2_miss,
	output wire  [19:0] if2_rpn,
	output wire  [3:0]  if2_wimg,
	output wire         if2_fault,
	output wire  [31:0] if2_srr1,

	// EX -> D1 -> D2 -> WB data pipeline port
	input  wire         ex_valid,
	output wire         ex_ready,
	input  wire  [31:0] ex_ea,
	input  wire  [31:0] ex_insn,
	input  wire         ex_we,
	input  wire         ex_rd,
	input  wire  [2:0]  ex_cop,
	input  wire  [3:0]  ex_size,
	input  wire         ex_sext,
	input  wire         ex_brev,
	input  wire         ex_ljust,
	input  wire  [6:0]  ex_str_bytes,
	input  wire         ex_is_fp,
	input  wire         ex_is_fsgl,
	input  wire         ex_wconv_pre,
	input  wire         ex_is_multi,
	input  wire         ex_is_ext,
	input  wire  [1:0]  ex_resv,
	input  wire  [63:0] ex_wdata,

	output wire         d2_resp_valid,
	input  wire         wb_ready,
	input  wire         wb_older_busy,
	output wire  [63:0] d2_rdata,
	output wire         d2_rdata_denorm,
	output wire         d2_stwcx_ok,
	output wire         d2_store_alloc,
	output wire         d2_exc_valid,
	output wire         d2_exc_is_align,
	output wire  [31:0] d2_dsisr,
	output wire  [31:0] d2_dar,
	input  wire         wb_store_commit,
	input  wire         wb_flush,

	// icbi forward port
	output wire         icbi_req,
	output wire  [31:5] icbi_addr,
	input  wire         icbi_ack,

	// External DMA / L2 snoop port
	input  wire         snoop_req,
	input  wire         snoop_we,
	input  wire  [31:5] snoop_addr,
	output wire         snoop_ack,

	// Downstream L2 / RAM port
	output wire         mem_req,
	output wire         mem_we,
	output wire         mem_line,
	output wire         mem_dcbz,
	output wire  [31:2] mem_addr,
	output wire  [3:0]  mem_be,
	output wire  [255:0] mem_wdata,
	input  wire         mem_ack,
	input  wire  [255:0] mem_rdata,

	// PMU counters
	output wire         pmu_itlb_miss,
	output wire         pmu_dtlb_miss,
	output wire         pmu_l1d_hit,
	output wire         pmu_l1d_miss,
	output wire         pmu_dcache_stall
);

	wire        mmu_d_req;
	wire [31:0] mmu_d_ea;
	wire        mmu_d_store;
	wire        mmu_d_is_dcbz;
	wire        mmu_d_is_hint;
	wire        mmu_d_is_resv;
	wire        mmu_d_is_ext;
	wire        mmu_d1_valid;
	wire        mmu_d1_hit;
	wire        mmu_d1_miss;
	wire [19:0] mmu_d1_rpn;
	wire [3:0]  mmu_d1_wimg;
	wire        mmu_d1_dsi_fault;
	wire        mmu_d1_align_fault;
	wire [31:0] mmu_d1_dsisr;

	wire        ptw_req;
	wire        ptw_we;
	wire [31:2] ptw_addr;
	wire [3:0]  ptw_be;
	wire [31:0] ptw_wdata;
	wire        ptw_ack;
	wire [31:0] ptw_rdata;
	wire        d1a_fast_ld_valid_unused;
	wire [31:0] d1a_fast_ld_rdata_unused;
	wire [31:0] d2_rdata_fp_lo_unused;
	wire        ex_ready_noblk_unused;
	wire        ex_d2_idle_unused;

	ppc604_mmu u_mmu (
		.clk            (clk),
		.reset          (reset),
		.mmu_ready      (mmu_ready),
		.ptw_busy       (ptw_busy),
		.msr_ir         (msr_ir),
		.msr_dr         (msr_dr),
		.msr_pr         (msr_pr),
		.bat            (bat),
		.sr             (sr),
		.bat_we_i       (1'b0),
		.sr_we_i        (1'b0),
		.sb_widx_i      (4'd0),
		.sb_wdata_i     (32'd0),
		.sdr1           (sdr1),
		.tlbie_req      (tlbie_req),
		.tlbie_ea       (tlbie_ea),
		.tlbsync_req    (tlbsync_req),
		.tlbsync_done   (tlbsync_done),
		.if1_req        (if1_req),
		.if1_ea         (if1_ea),
		.if_flush       (if_flush),
		.if2_valid      (if2_valid),
		.if2_hit        (if2_hit),
		.if2_miss       (if2_miss),
		.if2_rpn        (if2_rpn),
		.if2_wimg       (if2_wimg),
		.if2_fault      (if2_fault),
		.if2_srr1       (if2_srr1),
		.ex_d1_req      (mmu_d_req),
		.ex_d1_ea       (mmu_d_ea),
		.ex_d1_store    (mmu_d_store),
		.ex_d1_is_dcbz  (mmu_d_is_dcbz),
		.ex_d1_is_hint  (mmu_d_is_hint),
		.ex_d1_is_resv  (mmu_d_is_resv),
		.ex_d1_is_ext   (mmu_d_is_ext),
		.ear_enable     (ear_enable),
		.d_flush        (wb_flush),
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

	ppc604_dcache_vipt #(
		.UTLB_EXACT_ASSERT (1'b0)
	) u_dcache (
		.clk               (clk),
		.reset             (reset),
		.mode_604e         (mode_604e),
		.msr_le            (msr_le),
		.msr_dr            (msr_dr),
		.hid0_dce          (hid0_dce),
		.hid0_dlock        (hid0_dlock),
		.hid0_dcfi         (hid0_dcfi),
		.dabr              (dabr),
		.dcache_ready      (dcache_ready),
		.sb_drain_empty    (sb_drain_empty),
		.ex_valid          (ex_valid),
		.ex_is_mem_ff      (ex_valid),
		.ex_rdw_set2       (ex_ea[6:5]),
		.ex_rdw_force      (1'b0),
		.ex_ready          (ex_ready),
		.ex_ready_noblk    (ex_ready_noblk_unused),
		.ex_d2_idle        (ex_d2_idle_unused),
		.ex_ea             (ex_ea),
		.ex_insn           (ex_insn),
		.ex_we             (ex_we),
		.ex_rd             (ex_rd),
		.ex_cop            (ex_cop),
		.ex_size           (ex_size),
		.ex_sext           (ex_sext),
		.ex_brev           (ex_brev),
		.ex_ljust          (ex_ljust),
		.ex_str_bytes      (ex_str_bytes),
		.ex_is_fp          (ex_is_fp),
		.ex_is_fsgl        (ex_is_fsgl),
		.ex_wconv_pre      (ex_wconv_pre),
		.ex_is_multi       (ex_is_multi),
		.ex_is_ext         (ex_is_ext),
		.ex_resv           (ex_resv),
		.ex_wdata          (ex_wdata),
		.mmu_d_req         (mmu_d_req),
		.mmu_d_ea          (mmu_d_ea),
		.mmu_d_store       (mmu_d_store),
		.mmu_d_is_dcbz     (mmu_d_is_dcbz),
		.mmu_d_is_hint     (mmu_d_is_hint),
		.mmu_d_is_resv     (mmu_d_is_resv),
		.mmu_d_is_ext      (mmu_d_is_ext),
		.mmu_d1_valid      (mmu_d1_valid),
		.mmu_d1_hit        (mmu_d1_hit),
		.mmu_d1_miss       (mmu_d1_miss),
		.mmu_d1_rpn        (mmu_d1_rpn),
		.mmu_d1_wimg       (mmu_d1_wimg),
		.mmu_d1_dsi_fault  (mmu_d1_dsi_fault),
		.mmu_d1_align_fault(mmu_d1_align_fault),
		.mmu_d1_dsisr      (mmu_d1_dsisr),
		.mmu_ptw_busy      (ptw_busy),
		.ptw_req           (ptw_req),
		.ptw_we            (ptw_we),
		.ptw_addr          (ptw_addr),
		.ptw_be            (ptw_be),
		.ptw_wdata         (ptw_wdata),
		.ptw_ack           (ptw_ack),
		.ptw_rdata         (ptw_rdata),
		.d1a_fast_ld_valid (d1a_fast_ld_valid_unused),
		.d1a_fast_ld_rdata (d1a_fast_ld_rdata_unused),
		.d2_resp_valid     (d2_resp_valid),
		.wb_ready          (wb_ready),
		.wb_older_busy     (wb_older_busy),
		.d2_rdata          (d2_rdata),
		.d2_rdata_fp_lo    (d2_rdata_fp_lo_unused),
		.d2_rdata_denorm   (d2_rdata_denorm),
		.d2_stwcx_ok       (d2_stwcx_ok),
		.d2_store_alloc    (d2_store_alloc),
		.d2_exc_valid      (d2_exc_valid),
		.d2_exc_is_align   (d2_exc_is_align),
		.d2_dsisr          (d2_dsisr),
		.d2_dar            (d2_dar),
		.wb_store_commit   (wb_store_commit),
		.wb_flush          (wb_flush),
		.icbi_req          (icbi_req),
		.icbi_addr         (icbi_addr),
		.icbi_ack          (icbi_ack),
		.snoop_req         (snoop_req),
		.snoop_we          (snoop_we),
		.snoop_addr        (snoop_addr),
		.snoop_ack         (snoop_ack),
		.mem_req           (mem_req),
		.mem_we            (mem_we),
		.mem_line          (mem_line),
		.mem_dcbz          (mem_dcbz),
		.mem_addr          (mem_addr),
		.mem_be            (mem_be),
		.mem_wdata         (mem_wdata),
		.mem_ack           (mem_ack),
		.mem_rdata         (mem_rdata),
		.pmu_l1d_hit       (pmu_l1d_hit),
		.pmu_l1d_miss      (pmu_l1d_miss),
		.pmu_dcache_stall  (pmu_dcache_stall)
	);

	wire _unused_tb = &{1'b0, d1a_fast_ld_valid_unused, d1a_fast_ld_rdata_unused, d2_rdata_fp_lo_unused, ex_ready_noblk_unused, ex_d2_idle_unused};

endmodule

`default_nettype wire

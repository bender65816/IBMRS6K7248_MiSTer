//============================================================================
//
//  IBMRS6K7248 - 4-Way Set-Associative Write-Back Snooping L2 Cache
//
//  Organization (clk_cpu domain, 109-133+ MHz):
//    - Parameterized SETS_LOG2:
//        * SETS_LOG2 = 10: 1,024 sets x 4 ways x 32B = 128 KB (137 M10Ks)
//        * SETS_LOG2 = 11: 2,048 sets x 4 ways x 32B = 256 KB (269 M10Ks)
//    - 100% reset-free synchronous M10K arrays with hardware output registers
//      and registered M10K write ports (0 dropped M10Ks, 0 fabric registers
//      inside RAM wrappers).
//    - Cold-reset tag sweep clears valid/dirty/PLRU before asserting l2_ready.
//
//  Address translation & routing (MPC105 8-bank RAM + System ROM):
//    - Populated RAM (0x0000_0000..0x3FFF_FFFF via MPC105 bank registers ->
//      0..256 MB DDR3 offset at 29'h0600_0000 = byte 0x3000_0000) and read-only
//      System ROM (0xFFF0_0000..0xFFFF_FFFF -> DDR3 29'h0488_0000 = byte
//      0x2440_0000) hit on-chip in 3-4 clk_cpu cycles without crossing into
//      clk_bus.
//    - PCI/ISA MMIO (0x8000_0000..0xFEFF_FFFF), ROM writes, empty upper 512 KB
//      ROM socket (when rom_512k=1), and unpopulated RAM holes route out of
//      io_* to IBMRS6K7248_bus_cdc -> IBMRS6K7248_machine.
//
//  Coherency, prefetch & DDR3 burst CDC:
//    - Upstream l1_snoop_* port flushes dirty L1D (via c_req writeback) and
//      invalidates L1I/L1D on planar DMA snoops (snoop_* or 64-bit dma_*),
//      writing back dirty L2 lines to DDR3 before DMA reads/writes and
//      invalidating L2 on DMA writes, deadlock-free alongside io_* MMIO.
//    - Single-handshake dcbz zero-allocate, zero-buffer-overhead 1-line
//      next-line stream prefetcher, flush_all_req / inval_all_req sweeps,
//      async 4x64-bit DDR3 burst CDC (clk_cpu <-> clk_mem 100 MHz), and
//      ioctl ROM byte uploader.
//
//============================================================================

`default_nettype none

`ifndef QNEXT_RDW_READ
  `ifdef SIM_RDW_HOSTILE
    `define QNEXT_RDW_READ(MEM, RADDR, WE, WADDR) \
      (((WE) && ((WADDR) == (RADDR))) ? ~(MEM[(RADDR)]) : (MEM[(RADDR)]))
  `elsif QNEXT_RDW_HOSTILE
    `define QNEXT_RDW_READ(MEM, RADDR, WE, WADDR) \
      (((WE) && ((WADDR) == (RADDR))) ? ~(MEM[(RADDR)]) : (MEM[(RADDR)]))
  `else
    `define QNEXT_RDW_READ(MEM, RADDR, WE, WADDR) (MEM[(RADDR)])
  `endif
`endif

/* verilator lint_off DECLFILENAME */
module IBMRS6K7248_l2_data_byte
#(
	parameter int ADDRW = 11
)
(
	input  logic             clk,
	input  logic [ADDRW-1:0] raddr,
	output logic [7:0]       q,
	input  logic             we,
	input  logic [ADDRW-1:0] waddr,
	input  logic [7:0]       d
);

localparam int DEPTH = 1 << ADDRW;

(* ramstyle = "M10K, no_rw_check" *) logic [7:0] mem [0:DEPTH-1];
logic [7:0] q_raw;

always_ff @(posedge clk) begin
	if (we) mem[waddr] <= d;
	q_raw <= `QNEXT_RDW_READ(mem, raddr, we, waddr);
	q     <= q_raw;
end

endmodule

module IBMRS6K7248_l2_tag_ram
#(
	parameter int ADDRW = 10,
	parameter int WIDTH = 16
)
(
	input  logic             clk,
	input  logic [ADDRW-1:0] raddr,
	output logic [WIDTH-1:0] q,
	input  logic             we,
	input  logic [ADDRW-1:0] waddr,
	input  logic [WIDTH-1:0] d
);

localparam int DEPTH = 1 << ADDRW;

(* ramstyle = "M10K, no_rw_check" *) logic [WIDTH-1:0] mem [0:DEPTH-1];
logic [WIDTH-1:0] q_raw;

always_ff @(posedge clk) begin
	if (we) mem[waddr] <= d;
	q_raw <= `QNEXT_RDW_READ(mem, raddr, we, waddr);
	q     <= q_raw;
end

endmodule

module IBMRS6K7248_l2_bhit
(
	input  logic [7:0]   bank_en,
	input  logic [7:0]   bk_dram,
	input  logic [79:0]  bank_start,
	input  logic [79:0]  bank_end,
	input  logic [31:20] snp_addr_hi,
	input  logic [30:20] dma_addr_hi,
	input  logic [31:20] c_addr_hi,
	input  logic         snp_l2_ready,
	input  logic         can_take_dma,
	output logic [7:0]   s0_bhit
);

wire [31:20] non_cpu_hi = snp_l2_ready ? snp_addr_hi : {1'b0, dma_addr_hi};
logic [7:0]  nc_bhit_w, cpu_bhit_w, _unused_bhit_w;

always_comb begin
	for (int n = 0; n < 8; n++) begin
		logic [9:0]  st_n;
		logic [9:0]  ed_n;
		logic        en_n;
		logic [10:0] nc_ge, nc_le, c_ge, c_le;
		st_n              = bank_start[10 * n +: 10];
		ed_n              = bank_end[10 * n +: 10];
		en_n              = bank_en[n] && bk_dram[n];
		nc_ge             = {1'b0, non_cpu_hi[29:20]} - {1'b0, st_n};
		nc_le             = {1'b0, ed_n}              - {1'b0, non_cpu_hi[29:20]};
		c_ge              = {1'b0, c_addr_hi[29:20]}  - {1'b0, st_n};
		c_le              = {1'b0, ed_n}              - {1'b0, c_addr_hi[29:20]};
		nc_bhit_w[n]      = en_n && (non_cpu_hi[31:30] == 2'b00) && !nc_ge[10] && !nc_le[10];
		cpu_bhit_w[n]     = en_n && (c_addr_hi[31:30]  == 2'b00) && !c_ge[10]  && !c_le[10];
		_unused_bhit_w[n] = &{1'b0, nc_ge[9:0], nc_le[9:0], c_ge[9:0], c_le[9:0]};
	end
end

wire _unused_bhit_ok = &_unused_bhit_w;
(* keep *) wire [7:0] nc_bhit_k  = nc_bhit_w;
(* keep *) wire [7:0] cpu_bhit_k = cpu_bhit_w;
assign s0_bhit = (snp_l2_ready || can_take_dma) ? nc_bhit_k : cpu_bhit_k;

endmodule
/* verilator lint_on DECLFILENAME */

module IBMRS6K7248_l2cache
#(
	parameter int          SETS_LOG2      = 10,           // 10: 128 KB (137 M10Ks), 11: 256 KB (269 M10Ks)
	parameter logic [28:0] RAM_DDR_BASE   = 29'h0600_0000, // byte 0x3000_0000 (256 MB)
	parameter logic [28:0] ROM_DDR_BASE   = 29'h0488_0000, // byte 0x2440_0000 (1 MB)
	parameter bit          DMA_PCI_WINDOW = 1'b1           // 1: PCI inbound RAM at 0x8000_0000+
)
(
	// CPU / L2 clock domain (66.7..133.3+ MHz)
	input  logic             clk,
	input  logic             reset,
	output logic             l2_ready,
	input  logic             l2_enable,
	input  logic             flush_all_req,
	input  logic             inval_all_req,
	output logic             flush_all_ack,
	output logic             pmu_l2_hit,
	output logic             pmu_l2_miss,

	// Decoded MPC105 memory bank configuration & ROM socket strap
	// (packed [7:0][9:0] -> [79:0] and [7:0][7:0] -> [63:0] are 1:1 IEEE-1800 compatible)
	input  logic [7:0]       bank_en,
	input  logic [79:0]      bank_start,
	input  logic [79:0]      bank_end,
	input  logic [7:0]       bk_dram,
	input  logic [7:0]       bk_big,
	input  logic [7:0]       bk_huge,
	input  logic [63:0]      bk_base,
	input  logic             rom_512k,
	output logic             fb_bus_we,
	output logic [31:0]      fb_bus_wdata,

	// Upstream CPU / L1 memory port (clk_cpu)
	input  logic             c_req,
	input  logic             c_we,
	input  logic             c_line,
	input  logic             c_dcbz,
	input  logic [31:2]      c_addr,
	input  logic [3:0]       c_be,
	input  logic [255:0]     c_wdata,
	output logic             c_ack,
	output logic [255:0]     c_rdata,

	// Upstream L1I / L1D snoop port (clk_cpu)
	output logic             l1_snoop_req,
	output logic             l1_snoop_we,
	output logic [31:5]      l1_snoop_addr,
	input  logic             l1_snoop_ack,

	// Downstream MMIO / non-RAM bypass port (clk_cpu -> IBMRS6K7248_bus_cdc)
	output logic             io_req,
	output logic             io_we,
	output logic             io_line,
	output logic [31:2]      io_addr,
	output logic [3:0]       io_be,
	output logic [255:0]     io_wdata,
	input  logic             io_ack,
	input  logic [255:0]     io_rdata,

	// Planar DMA snoop slave port (clk_cpu <- IBMRS6K7248_bus_cdc)
	input  logic             snoop_req,
	input  logic             snoop_we,
	input  logic [31:5]      snoop_addr,
	output logic             snoop_ack,

	// Planar 64-bit DMA port (clk_cpu; dma_nosnoop=0 runs full pre/post snoop,
	// dma_nosnoop=1 accesses RAM offset dma_addr[27:3] directly after snoop_*)
	input  logic             dma_req,
	input  logic             dma_we,
	input  logic             dma_le,
	input  logic             dma_nosnoop,
	input  logic [31:3]      dma_addr,
	input  logic [7:0]       dma_be,
	input  logic [63:0]      dma_wdata,
	output logic             dma_ack,
	output logic [63:0]      dma_rdata,
	output logic             dma_err,

	// Memory clock domain (100 MHz clk_mem)
	input  logic             clk_mem,
	input  logic             reset_mem,

	// ioctl ROM byte uploader (clk_mem, maps 0..1 MB to ROM_DDR_BASE)
	input  logic             mem_up_wr,
	input  logic [26:0]      mem_up_addr,
	input  logic [7:0]       mem_up_data,
	output logic             mem_up_busy,

	// Avalon-MM DDRAM master port (clk_mem -> IBMRS6K7248_ddrarb Port C)
	input  logic             mem_ddr_busy,
	output logic [7:0]       mem_ddr_burstcnt,
	output logic [28:0]      mem_ddr_addr,
	input  logic [63:0]      mem_ddr_dout,
	input  logic             mem_ddr_dout_ready,
	output logic             mem_ddr_rd,
	output logic [63:0]      mem_ddr_din,
	output logic [7:0]       mem_ddr_be,
	output logic             mem_ddr_we
);

localparam int WAYS     = 4;
localparam int DADDRW   = SETS_LOG2 + 1;
localparam int LO_TAGW  = 15 - SETS_LOG2;    // bits inside 1 MB [19 : 5 + SETS_LOG2]
localparam int TAGW     = 9 + LO_TAGW;       // {is_rom, mb[7:0], addr[19 : 5 + SETS_LOG2]}
localparam int TAG_MEMW = 2 + TAGW;

typedef struct packed {
	logic            valid;
	logic            dirty;
	logic [TAGW-1:0] tag;
} l2_tag_t;

// ---- Byte-lane & PLRU helpers -----------------------------------------------

function automatic logic [63:0] rev64(input logic [63:0] x);
	for (int i = 0; i < 8; i++) rev64[8 * i +: 8] = x[56 - 8 * i +: 8];
endfunction

function automatic logic [7:0] rev8(input logic [7:0] x);
	for (int i = 0; i < 8; i++) rev8[i] = x[7 - i];
endfunction

function automatic logic [2:0] touch_plru(input logic [2:0] t, input logic [1:0] w);
	touch_plru    = t;
	touch_plru[0] = ~w[1];
	if (w[1]) touch_plru[2] = ~w[0];
	else      touch_plru[1] = ~w[0];
endfunction

function automatic logic [15:0] word_bwe16(input logic [1:0] wsel, input logic [3:0] be);
	case (wsel)
		2'd0:    word_bwe16 = {be, 12'h000};
		2'd1:    word_bwe16 = {4'h0, be, 8'h00};
		2'd2:    word_bwe16 = {8'h00, be, 4'h0};
		default: word_bwe16 = {12'h000, be};
	endcase
endfunction

function automatic logic [28:0] line_ddr_addr(input logic [TAGW-1:0] tg, input logic [SETS_LOG2-1:0] idx);
	logic [23:0] full_ln;
	full_ln = {tg, idx};
	if (full_ln[23]) line_ddr_addr = ROM_DDR_BASE + {12'd0, full_ln[14:0], 2'b00};
	else             line_ddr_addr = RAM_DDR_BASE + {4'd0, full_ln[22:0], 2'b00};
endfunction

function automatic logic [28:0] dw_ddr_addr(input logic [TAGW-1:0] tg, input logic [SETS_LOG2-1:0] idx, input logic [1:0] dw);
	logic [23:0] full_ln;
	full_ln = {tg, idx};
	if (full_ln[23]) dw_ddr_addr = ROM_DDR_BASE + {12'd0, full_ln[14:0], dw};
	else             dw_ddr_addr = RAM_DDR_BASE + {4'd0, full_ln[22:0], dw};
endfunction

// ---- Reset-free M10K arrays (100% registered M10K write ports) --------------

logic [SETS_LOG2-1:0] tag_raddr;
logic [SETS_LOG2-1:0] tag_waddr_q;
logic [WAYS-1:0]      tag_we_q;
l2_tag_t              tag_wd_q;
l2_tag_t              tag_q [WAYS];

logic                 plru_we_q;
logic [2:0]           plru_wd_q;
logic [2:0]           plru_q;

logic [DADDRW-1:0] data_raddr_q;
logic [DADDRW-1:0] data_waddr_q;
(* preserve, dont_merge *) logic [DADDRW-1:0] data_raddr_m10k_q [WAYS][2];
(* preserve, dont_merge *) logic [DADDRW-1:0] data_waddr_m10k_q [WAYS][2];
logic [WAYS-1:0]      data_way_we_q;
logic [15:0]          data_bwe_q;
(* preserve, dont_merge *) logic [127:0] data_wd_w01_q;
(* preserve, dont_merge *) logic [127:0] data_wd_w23_q;
logic [127:0]         data_q [WAYS];

genvar gw, gb;
generate
	for (gw = 0; gw < WAYS; gw++) begin : gen_way
		IBMRS6K7248_l2_tag_ram #(.ADDRW(SETS_LOG2), .WIDTH(TAG_MEMW)) u_tag (
			.clk   (clk),
			.raddr (tag_raddr),
			.q     (tag_q[gw]),
			.we    (tag_we_q[gw]),
			.waddr (tag_waddr_q),
			.d     (tag_wd_q)
		);
		for (gb = 0; gb < 16; gb++) begin : gen_byte
			IBMRS6K7248_l2_data_byte #(.ADDRW(DADDRW)) u_data (
				.clk   (clk),
				.raddr (data_raddr_m10k_q[gw][gb >> 3]),
				.q     (data_q[gw][8 * gb +: 8]),
				.we    (data_way_we_q[gw] && data_bwe_q[gb]),
				.waddr (data_waddr_m10k_q[gw][gb >> 3]),
				.d     ((gw < 2) ? data_wd_w01_q[8 * gb +: 8] : data_wd_w23_q[8 * gb +: 8])
			);
		end
	end
endgenerate

IBMRS6K7248_l2_tag_ram #(.ADDRW(SETS_LOG2), .WIDTH(3)) u_plru (
	.clk   (clk),
	.raddr (tag_raddr),
	.q     (plru_q),
	.we    (plru_we_q),
	.waddr (tag_waddr_q),
	.d     (plru_wd_q)
);

// ---- Async burst CDC signals (clk_cpu <-> clk_mem) -------------------------

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic c_req_tog;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic c_ack_sync1, c_ack_sync2;
logic c_ack_seen;

logic         cdc_busy;
logic         cdc_we;
logic         cdc_burst4;
logic         cdc_zero;
logic [28:0]  cdc_addr;
logic [7:0]   cdc_be;
logic [255:0] cdc_wdata;

(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic m_ack_tog;
(* altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS; -name DONT_MERGE_REGISTER ON; -name PRESERVE_REGISTER ON" *)
logic m_req_sync1, m_req_sync2;
logic m_req_seen;
logic [255:0] m_cdc_rdata;

wire cdc_done = cdc_busy && (c_ack_sync2 ^ c_ack_seen);

// ---- Main L2 FSM & state registers (clk_cpu) -------------------------------

typedef enum logic [4:0] {
	S_INIT        = 5'd0,
	S_IDLE        = 5'd1,
	S_DEC         = 5'd2,
	S_TAG         = 5'd3,
	S_HIT_H0      = 5'd4,
	S_WR_H0       = 5'd5,
	S_WR_H1       = 5'd6,
	S_WB_RD0      = 5'd7,
	S_WB_RD1      = 5'd8,
	S_WB_CAP0     = 5'd9,
	S_WB_CAP1     = 5'd10,
	S_WB_MEM      = 5'd11,
	S_FILL_START  = 5'd12,
	S_FILL_WAIT   = 5'd13,
	S_FILL_WR0    = 5'd14,
	S_FILL_WR1    = 5'd15,
	S_UNC_START   = 5'd16,
	S_UNC_WAIT    = 5'd17,
	S_DMA_DEC     = 5'd18,
	S_DMA_MEM     = 5'd19,
	S_DMA_WAIT    = 5'd20,
	S_PF_DEC      = 5'd21,
	S_PF_TAG      = 5'd22,
	S_FLUSH_RD0   = 5'd23,
	S_FLUSH_RD1   = 5'd24,
	S_FLUSH_WAY   = 5'd25,
	S_INVAL_SWEEP = 5'd26
} l2_state_t;

typedef enum logic [1:0] {
	WB_EVICT = 2'd0,
	WB_SNOOP = 2'd1,
	WB_FLUSH = 2'd2,
	WB_UNC   = 2'd3
} wb_reason_t;

typedef enum logic [1:0] {
	RSRC_IO  = 2'd0,
	RSRC_HIT = 2'd1,
	RSRC_CDC = 2'd2
} c_rsrc_t;

(* syn_encoding = "user" *) l2_state_t state;
wb_reason_t  wb_reason;
c_rsrc_t     c_rsrc_q;
(* preserve, dont_merge *) c_rsrc_t c_rsrc_hw_q [16];
logic [2:0]  c_rwidx_q;

logic [SETS_LOG2-1:0] init_idx;
logic                 flush_pend;
logic                 inval_pend;
logic [1:0]           fl_way;

// Active request registers (reuses 256-bit cdc_wdata for full-line writes)
logic                 r_is_snoop;
logic                 r_we;
logic                 r_line;
logic                 r_dcbz;
logic [31:2]          r_addr;
logic [3:0]           r_be;
logic [31:0]          r_word_q;
logic                 r_is_ram;
logic                 r_is_rom;
logic                 r_to_mem;
logic [TAGW-1:0]      r_tag;

// 2-stage pipelined MPC105 8-bank decode registers (single winning adder in Stage 1)
logic [7:0]           dec_bhit_q;
logic                 dec_win_ok_q;
logic                 dec_rom_q;

logic [1:0]           act_way;
logic [2:0]           act_plru;
logic [SETS_LOG2-1:0] wb_set;
logic [TAGW-1:0]      wb_tag;
logic                 wr_single_word;

// Decoupled MMIO bypass tracker
logic                 io_busy;
logic [31:0]          io_word_q;

// Snoop & planar 64-bit DMA controller
logic                 snp_active;
logic                 snp_from_dma;
logic                 snp_phase2;
logic                 snp_we;
logic [31:5]          snp_phys_line;
logic                 l1_snp_done;
assign l1_snoop_addr = snp_phys_line;

logic                 dma_we_q;
logic                 dma_le_q;
logic                 dma_nosnoop_q;
logic [19:3]          dma_off_q;
logic [7:0]           dma_be_q;
logic [63:0]          dma_wdata_q;
logic [7:0]           dma_mb_q;

// Zero-buffer-overhead 1-line next-line stream prefetcher (reuses m_cdc_rdata)
logic                 pf_valid;
logic                 pf_pend;
logic                 pf_inflight;
logic                 pf_aborted;
logic [23:0]          pf_line;          // {tag[TAGW-1:0], set[SETS_LOG2-1:0]}

wire [SETS_LOG2-1:0] r_set      = r_addr[SETS_LOG2 + 4 : 5];
wire                 tag_busy_w = (|tag_we_q) || plru_we_q;

logic                 c_ack_int_q;
(* preserve, dont_merge *) logic c_ack_cpu_q;
assign c_ack = c_ack_cpu_q;

// Idle arbitration priorities
wire snp_l2_ready = snp_active && l1_snp_done;
wire can_take_cpu = l2_ready && !io_busy && !c_ack_int_q && !snp_l2_ready && c_req;
wire can_take_dma = l2_ready && !snp_active && !snoop_req && !snoop_ack && !dma_ack && dma_req;
wire can_take_fl  = l2_ready && !snp_active && !snoop_req && !dma_req && !io_busy && (flush_pend || inval_pend);
wire can_take_pf  = l2_ready && l2_enable && !snp_active && !snoop_req && !dma_req &&
                    !flush_pend && !inval_pend && !flush_all_req && !inval_all_req &&
                    !c_req && !io_busy && pf_pend && !pf_inflight && !cdc_busy;

// Stage-0 parallel bank range check isolated in SPEED-optimized IBMRS6K7248_l2_bhit
logic [7:0] s0_bhit;

IBMRS6K7248_l2_bhit u_l2_bhit (
	.bank_en      (bank_en),
	.bk_dram      (bk_dram),
	.bank_start   (bank_start),
	.bank_end     (bank_end),
	.snp_addr_hi  (snp_phys_line[31:20]),
	.dma_addr_hi  (dma_addr[30:20]),
	.c_addr_hi    (c_addr[31:20]),
	.snp_l2_ready (snp_l2_ready),
	.can_take_dma (can_take_dma),
	.s0_bhit      (s0_bhit)
);

// Stage-1 parallel per-bank MB calculation selected after arithmetic by win[0..7]
logic       s1_ram_hit;
logic [7:0] s1_ram_mb;

always_comb begin
	logic [7:0] win;
	win[0] = dec_bhit_q[0];
	win[1] = dec_bhit_q[1] & ~dec_bhit_q[0];
	win[2] = dec_bhit_q[2] & ~(|dec_bhit_q[1:0]);
	win[3] = dec_bhit_q[3] & ~(|dec_bhit_q[2:0]);
	win[4] = dec_bhit_q[4] & ~(|dec_bhit_q[3:0]);
	win[5] = dec_bhit_q[5] & ~(|dec_bhit_q[4:0]);
	win[6] = dec_bhit_q[6] & ~(|dec_bhit_q[5:0]);
	win[7] = dec_bhit_q[7] & ~(|dec_bhit_q[6:0]);

	s1_ram_hit = |dec_bhit_q;
	s1_ram_mb  = '0;
	for (int n = 0; n < 8; n++) begin
		logic [5:0] mn;
		logic [7:0] mb_n;
		mn         = bk_huge[n] ? 6'h3F : (bk_big[n] ? 6'h1F : 6'h07);
		mb_n       = bk_base[8 * n +: 8] + {2'd0, (r_addr[25:20] - bank_start[10 * n +: 6]) & mn};
		s1_ram_mb |= {8{win[n]}} & mb_n;
	end
end

// Shallow tag compare & victim way select in S_TAG (<= 4 LUT levels; victim dirty checked in S_WB_RD0)
logic [WAYS-1:0] hit_vec;
logic [WAYS-1:0] dirty_hit_vec;
logic            tag_hit;
logic            dirty_hit;
logic [1:0]      hit_way;
logic [1:0]      victim_way;

always_comb begin
	hit_way = 2'd0;
	for (int w = 0; w < WAYS; w++) begin
		hit_vec[w]       = tag_q[w].valid && (tag_q[w].tag == r_tag);
		dirty_hit_vec[w] = hit_vec[w] && tag_q[w].dirty;
		if (hit_vec[w]) hit_way = w[1:0];
	end
	tag_hit   = |hit_vec;
	dirty_hit = |dirty_hit_vec;

	victim_way = plru_q[0] ? {1'b1, plru_q[2]} : {1'b0, plru_q[1]};
	for (int w = WAYS - 1; w >= 0; w--) begin
		if (!tag_q[w].valid) victim_way = w[1:0];
	end
end

// Single 128-bit 4:1 way mux driven ONLY by registered act_way (<= 2 LUT levels)
wire [127:0] act_half_data = data_q[act_way];
wire [15:0]  req_word_bwe  = word_bwe16(r_addr[3:2], r_be);
wire         evict_swap_wr = (wb_reason == WB_EVICT) && r_we && r_line && !r_dcbz;

// Direct 3-source c_rdata & dma_rdata output muxes (16-way replicated c_rsrc_hw_q -> <=16 local loads/FF!)
wire [31:0] hit_w0_data = act_half_data[127 - 32 * c_rwidx_q[1:0] -: 32];
wire [31:0] cdc_w0_data = m_cdc_rdata[255 - 32 * c_rwidx_q[2:0] -: 32];

always_comb begin
	for (int h = 0; h < 2; h++) begin
		case (c_rsrc_hw_q[h])
			RSRC_IO:  c_rdata[16 * h +: 16] = io_rdata[16 * h +: 16];
			RSRC_HIT: c_rdata[16 * h +: 16] = hit_w0_data[16 * h +: 16];
			default:  c_rdata[16 * h +: 16] = cdc_w0_data[16 * h +: 16];
		endcase
	end
	for (int h = 2; h < 8; h++) begin
		case (c_rsrc_hw_q[h])
			RSRC_IO:  c_rdata[16 * h +: 16] = io_rdata[16 * h +: 16];
			RSRC_HIT: c_rdata[16 * h +: 16] = act_half_data[16 * h +: 16];
			default:  c_rdata[16 * h +: 16] = m_cdc_rdata[16 * h +: 16];
		endcase
	end
	for (int h = 8; h < 16; h++) begin
		case (c_rsrc_hw_q[h])
			RSRC_IO:  c_rdata[16 * h +: 16] = io_rdata[16 * h +: 16];
			RSRC_HIT: c_rdata[16 * h +: 16] = cdc_wdata[16 * h +: 16];
			default:  c_rdata[16 * h +: 16] = m_cdc_rdata[16 * h +: 16];
		endcase
	end
end

/* synthesis translate_off */
always_ff @(posedge clk) begin
	if (!reset) begin
		for (int h = 0; h < 16; h++) begin
			if (c_rsrc_hw_q[h] != c_rsrc_q)
				$fatal(1, "IBMRS6K7248_l2cache: c_rsrc_hw_q replica mismatch");
		end
	end
end
/* synthesis translate_on */

assign dma_rdata = dma_err ? 64'hFFFF_FFFF_FFFF_FFFF
                           : (dma_le_q ? rev64(m_cdc_rdata[63:0]) : m_cdc_rdata[63:0]);

assign io_wdata     = {c_wdata[255:32], io_word_q};
assign fb_bus_wdata = r_dcbz ? 32'd0 : r_word_q;

// Unconditional clock-enable-free 4:1 M10K data write registers split per 2-way half (0 logic levels to M10K)
wire [1:0] data_wd_sel = (state == S_FILL_WR0) ? 2'd2 :
                         (state == S_FILL_WR1) ? 2'd3 :
                         (((state == S_WR_H1) && !r_dcbz) || (state == S_WB_CAP1)) ? 2'd1 : 2'd0;

logic [127:0] data_wd_mux_w01_c, data_wd_mux_w23_c;
always_comb begin
	case (data_wd_sel)
		2'd0: begin
			data_wd_mux_w01_c = cdc_wdata[255:128];
			data_wd_mux_w23_c = cdc_wdata[255:128];
		end
		2'd1: begin
			data_wd_mux_w01_c = cdc_wdata[127:0];
			data_wd_mux_w23_c = cdc_wdata[127:0];
		end
		2'd2: begin
			data_wd_mux_w01_c = m_cdc_rdata[255:128];
			data_wd_mux_w23_c = m_cdc_rdata[255:128];
		end
		default: begin
			data_wd_mux_w01_c = m_cdc_rdata[127:0];
			data_wd_mux_w23_c = m_cdc_rdata[127:0];
		end
	endcase
end
(* keep *) wire [127:0] data_wd_w01_d = data_wd_mux_w01_c;
(* keep *) wire [127:0] data_wd_w23_d = data_wd_mux_w23_c;

wire tag_waddr_use_init = (state == S_INIT) || (state == S_INVAL_SWEEP) ||
                          (state == S_WB_MEM) || (state == S_FLUSH_WAY);
wire tag_waddr_use_wb   = (state == S_WB_CAP1);

always_ff @(posedge clk) begin
	tag_waddr_q   <= tag_waddr_use_init ? init_idx :
	                 tag_waddr_use_wb   ? wb_set   : r_set;
	data_wd_w01_q <= data_wd_w01_d;
	data_wd_w23_q <= data_wd_w23_d;
end

// RDW-safe M10K tag read-address steering (<= 3 LUT levels, zero paths from u_tag.q or cdc_busy)
always_comb begin
	if (tag_busy_w) begin
		tag_raddr = ~tag_waddr_q;
	end else begin
		case (state)
			S_IDLE: begin
				if (snp_l2_ready)      tag_raddr = snp_phys_line[SETS_LOG2 + 4 : 5];
				else if (can_take_dma) tag_raddr = dma_addr[SETS_LOG2 + 4 : 5];
				else if (can_take_cpu) tag_raddr = c_addr[SETS_LOG2 + 4 : 5];
				else                   tag_raddr = pf_line[SETS_LOG2 - 1 : 0];
			end
			S_WB_RD0, S_WB_RD1, S_WB_CAP0, S_WB_CAP1, S_WB_MEM: begin
				tag_raddr = wb_set;
			end
			S_FLUSH_RD0, S_FLUSH_RD1, S_FLUSH_WAY: begin
				tag_raddr = init_idx;
			end
			default: begin
				tag_raddr = r_set;
			end
		endcase
	end
end

// Helper for next-line prefetch boundary check (never cross 1 MB bank or 512 KB ROM)
wire [23:0] cur_full_line  = {r_tag, r_set};
wire        pf_line_match  = (pf_line == cur_full_line);
wire        pf_can_advance = r_is_rom ? (rom_512k ? (cur_full_line[13:0] != 14'h3FFF)
                                                  : (cur_full_line[14:0] != 15'h7FFF))
                                      : (cur_full_line[14:0] != 15'h7FFF);
wire [14:0] pf_next_low    = cur_full_line[14:0] + 15'd1;
wire [23:0] pf_next_line   = {cur_full_line[23:15], pf_next_low};

always_ff @(posedge clk) begin
	c_ack_int_q   <= 1'b0;
	c_ack_cpu_q   <= 1'b0;
	snoop_ack     <= 1'b0;
	dma_ack       <= 1'b0;
	flush_all_ack <= 1'b0;
	pmu_l2_hit    <= 1'b0;
	pmu_l2_miss   <= 1'b0;
	fb_bus_we     <= 1'b0;
	tag_we_q      <= '0;
	plru_we_q     <= 1'b0;
	data_way_we_q <= '0;

	// 2-FF CDC ack synchronizer
	c_ack_sync1 <= m_ack_tog;
	c_ack_sync2 <= c_ack_sync1;

	if (flush_all_req) flush_pend <= 1'b1;
	if (inval_all_req) inval_pend <= 1'b1;

	// Background prefetch completion (data stays in m_cdc_rdata with zero copy!)
	if (pf_inflight && cdc_done) begin
		cdc_busy    <= 1'b0;
		pf_inflight <= 1'b0;
		c_ack_seen  <= c_ack_sync2;
		if (!pf_aborted) begin
			pf_valid <= 1'b1;
		end
	end

	// Decoupled MMIO bypass completion
	if (io_busy && io_ack) begin
		io_req      <= 1'b0;
		io_busy     <= 1'b0;
		c_rsrc_q    <= RSRC_IO;
		for (int h = 0; h < 16; h++) c_rsrc_hw_q[h] <= RSRC_IO;
		c_ack_int_q <= 1'b1;
		c_ack_cpu_q <= 1'b1;
	end

	// Capture external snoop_req immediately and launch upstream L1 snoop
	if (l2_ready && snoop_req && !snoop_ack && !snp_active) begin
		snp_active    <= 1'b1;
		snp_from_dma  <= 1'b0;
		snp_phase2    <= 1'b0;
		snp_we        <= snoop_we;
		snp_phys_line <= snoop_addr;
		l1_snoop_req  <= 1'b1;
		l1_snoop_we   <= snoop_we;
		l1_snp_done   <= 1'b0;
		if (snoop_we) begin
			pf_valid   <= 1'b0;
			pf_pend    <= 1'b0;
			pf_aborted <= 1'b1;
		end
	end

	// Independent upstream L1 snoop handshake monitor
	if (l1_snoop_req && l1_snoop_ack) begin
		l1_snoop_req <= 1'b0;
		l1_snp_done  <= 1'b1;
	end

	case (state)
		S_INIT: begin
			c_ack_seen  <= c_ack_sync2;
			tag_we_q    <= 4'b1111;
			tag_wd_q    <= '0;
			plru_we_q   <= 1'b1;
			plru_wd_q   <= 3'd0;
			init_idx    <= init_idx + {{(SETS_LOG2-1){1'b0}}, 1'b1};
			if (init_idx == {SETS_LOG2{1'b1}}) begin
				l2_ready <= 1'b1;
				state    <= S_IDLE;
			end
		end

		S_INVAL_SWEEP: begin
			tag_we_q    <= 4'b1111;
			tag_wd_q    <= '0;
			plru_we_q   <= 1'b1;
			plru_wd_q   <= 3'd0;
			init_idx    <= init_idx + {{(SETS_LOG2-1){1'b0}}, 1'b1};
			if (init_idx == {SETS_LOG2{1'b1}}) begin
				inval_pend    <= 1'b0;
				flush_all_ack <= 1'b1;
				state         <= S_IDLE;
			end
		end

		S_IDLE: if (!tag_busy_w) begin
			dec_bhit_q <= s0_bhit;
			dec_rom_q  <= !snp_l2_ready && (c_addr[31:20] == 12'hFFF) && !(rom_512k && c_addr[19]);
			if (snp_l2_ready) begin
				r_is_snoop   <= 1'b1;
				r_we         <= snp_we;
				r_line       <= 1'b1;
				r_dcbz       <= 1'b0;
				r_addr       <= {snp_phys_line, 3'b000};
				data_raddr_q <= {snp_phys_line[SETS_LOG2 + 4 : 5], 1'b0};
				for (int w = 0; w < WAYS; w++)
					for (int h = 0; h < 2; h++)
						data_raddr_m10k_q[w][h] <= {snp_phys_line[SETS_LOG2 + 4 : 5], 1'b0};
				state        <= S_DEC;
			end else if (can_take_fl) begin
				pf_valid   <= 1'b0;
				pf_pend    <= 1'b0;
				pf_aborted <= 1'b1;
				init_idx   <= '0;
				if (flush_pend) state <= S_FLUSH_RD0;
				else            state <= S_INVAL_SWEEP;
			end else if (can_take_dma) begin
				dma_we_q      <= dma_we;
				dma_le_q      <= dma_le;
				dma_nosnoop_q <= dma_nosnoop;
				dma_off_q     <= dma_addr[19:3];
				dma_be_q      <= dma_le ? rev8(dma_be) : dma_be;
				dma_wdata_q   <= dma_le ? rev64(dma_wdata) : dma_wdata;
				r_addr        <= {1'b0, dma_addr[30:3], 1'b0};
				dec_win_ok_q  <= DMA_PCI_WINDOW ? dma_addr[31] : (dma_addr[31:30] == 2'b00);
				if (dma_nosnoop) begin
					dma_mb_q   <= dma_addr[27:20];
					snp_active <= 1'b1;
					state      <= S_DMA_MEM;
				end else begin
					state <= S_DMA_DEC;
				end
			end else if (can_take_cpu) begin
				r_is_snoop   <= 1'b0;
				r_we         <= c_we;
				r_line       <= c_line || c_dcbz;
				r_dcbz       <= c_dcbz;
				r_addr       <= (c_line || c_dcbz) ? {c_addr[31:5], 3'b000} : c_addr;
				data_raddr_q <= {c_addr[SETS_LOG2 + 4 : 5], (!c_line && !c_dcbz) ? c_addr[4] : 1'b0};
				for (int w = 0; w < WAYS; w++)
					for (int h = 0; h < 2; h++)
						data_raddr_m10k_q[w][h] <= {c_addr[SETS_LOG2 + 4 : 5], (!c_line && !c_dcbz) ? c_addr[4] : 1'b0};
				r_be         <= c_be;
				r_word_q     <= c_wdata[31:0];
				if (c_we && c_line && !c_dcbz) begin
					cdc_wdata <= c_wdata;
				end
				state      <= S_DEC;
			end else if (can_take_pf) begin
				pf_pend <= 1'b0;
				r_tag   <= pf_line[23 : SETS_LOG2];
				r_addr  <= {12'd0, pf_line[14:0], 3'b000};
				state   <= S_PF_DEC;
			end
		end

		S_DMA_DEC: begin
			if (!dec_win_ok_q || !s1_ram_hit) begin
				dma_err <= 1'b1;
				dma_ack <= 1'b1;
				state   <= S_IDLE;
			end else begin
				dma_mb_q      <= s1_ram_mb;
				snp_active    <= 1'b1;
				snp_from_dma  <= 1'b1;
				snp_phase2    <= 1'b0;
				snp_we        <= dma_we_q;
				snp_phys_line <= r_addr[31:5];
				l1_snoop_req  <= 1'b1;
				l1_snoop_we   <= dma_we_q;
				l1_snp_done   <= 1'b0;
				if (dma_we_q) begin
					pf_valid   <= 1'b0;
					pf_pend    <= 1'b0;
					pf_aborted <= 1'b1;
				end
				state <= S_IDLE;
			end
		end

		S_DEC: begin
			r_is_ram     <= s1_ram_hit;
			r_is_rom     <= dec_rom_q;
			r_to_mem     <= s1_ram_hit || (dec_rom_q && !r_we && !r_dcbz);
			r_tag        <= dec_rom_q ? {1'b1, 8'h00, r_addr[19 : 5 + SETS_LOG2]}
			                          : {1'b0, s1_ram_mb, r_addr[19 : 5 + SETS_LOG2]};
			if (!r_is_snoop && (r_dcbz || (r_we && !r_line)))
				cdc_wdata[255:128] <= r_dcbz ? 128'd0 : {4{r_word_q}};
			data_raddr_q <= {r_set, 1'b1};
			for (int w = 0; w < WAYS; w++)
				for (int h = 0; h < 2; h++)
					data_raddr_m10k_q[w][h] <= {r_set, 1'b1};
			state        <= S_TAG;
		end

		S_TAG: begin
			act_plru     <= plru_q;
			wb_set       <= r_set;
			data_raddr_q <= {r_set, 1'b0};
			for (int w = 0; w < WAYS; w++)
				for (int h = 0; h < 2; h++)
					data_raddr_m10k_q[w][h] <= {r_set, 1'b0};
			if (r_is_snoop) begin
				if (r_we) begin
					pf_valid   <= 1'b0;
					pf_pend    <= 1'b0;
					pf_aborted <= 1'b1;
				end
				if (r_is_ram && tag_hit && (r_we || dirty_hit)) begin
					tag_we_q[hit_way] <= 1'b1;
					tag_wd_q          <= {~r_we, 1'b0, r_tag};
				end
				if (r_is_ram && dirty_hit) begin
					act_way   <= hit_way;
					wb_tag    <= r_tag;
					wb_reason <= WB_SNOOP;
					state     <= S_WB_RD0;
				end else begin
					if (!snp_from_dma) begin
						snoop_ack  <= 1'b1;
						snp_active <= 1'b0;
						state      <= S_IDLE;
					end else if (snp_phase2) begin
						dma_err    <= 1'b0;
						dma_ack    <= 1'b1;
						snp_active <= 1'b0;
						state      <= S_IDLE;
					end else begin
						state <= S_DMA_MEM;
					end
				end
			end else if (!r_to_mem) begin
				io_word_q <= r_word_q;
				io_req    <= 1'b1;
				io_we     <= r_we;
				io_line   <= r_line;
				io_addr   <= r_addr;
				io_be     <= r_be;
				io_busy   <= 1'b1;
				state     <= S_IDLE;
			end else begin
				if (r_is_ram && (r_we || r_dcbz)) begin
					fb_bus_we <= 1'b1;
					if (pf_line_match) begin
						pf_valid   <= 1'b0;
						pf_pend    <= 1'b0;
						pf_aborted <= 1'b1;
					end
				end

				if (!l2_enable) begin
					if (r_we && tag_hit) begin
						tag_we_q[hit_way] <= 1'b1;
						tag_wd_q          <= '0;
					end
					if (r_we && !r_line && !r_dcbz && dirty_hit) begin
						act_way   <= hit_way;
						wb_tag    <= r_tag;
						wb_reason <= WB_UNC;
						state     <= S_WB_RD0;
					end else begin
						state <= S_UNC_START;
					end
				end else if (tag_hit) begin
					pmu_l2_hit <= 1'b1;
					act_way    <= hit_way;
					if (!r_we && !r_dcbz) begin
						plru_we_q   <= 1'b1;
						plru_wd_q   <= touch_plru(plru_q, hit_way);
						c_rsrc_q    <= RSRC_HIT;
						for (int h = 0; h < 16; h++) c_rsrc_hw_q[h] <= RSRC_HIT;
						if (!r_line) begin
							c_rwidx_q   <= {1'b0, r_addr[3:2]};
							c_ack_int_q <= 1'b1;
							c_ack_cpu_q <= 1'b1;
							state       <= S_IDLE;
						end else begin
							c_rwidx_q <= 3'd3;
							state     <= S_HIT_H0;
						end
					end else begin
						wr_single_word <= (!r_line && !r_dcbz);
						state          <= S_WR_H0;
					end
				end else begin
					pmu_l2_miss <= 1'b1;
					act_way     <= victim_way;
					wb_reason   <= WB_EVICT;
					state       <= S_WB_RD0;
				end
			end
		end

		// Line read hit Half 0 capture -> c_ack on cycle 4 with {cdc_wdata[255:128], act_half_data}
		S_HIT_H0: begin
			cdc_wdata[255:128] <= act_half_data;
			c_ack_int_q        <= 1'b1;
			c_ack_cpu_q        <= 1'b1;
			state              <= S_IDLE;
		end

		S_WR_H0: begin
			tag_we_q[act_way]      <= 1'b1;
			tag_wd_q               <= {1'b1, 1'b1, r_tag};
			plru_we_q              <= 1'b1;
			plru_wd_q              <= touch_plru(act_plru, act_way);
			data_way_we_q[act_way] <= 1'b1;
			data_waddr_q           <= {r_set, wr_single_word ? r_addr[4] : 1'b0};
			data_raddr_q           <= ~{r_set, wr_single_word ? r_addr[4] : 1'b0};
			for (int w = 0; w < WAYS; w++) begin
				for (int h = 0; h < 2; h++) begin
					data_waddr_m10k_q[w][h] <= {r_set, wr_single_word ? r_addr[4] : 1'b0};
					data_raddr_m10k_q[w][h] <= ~{r_set, wr_single_word ? r_addr[4] : 1'b0};
				end
			end
			data_bwe_q             <= wr_single_word ? req_word_bwe : 16'hFFFF;
			if (wr_single_word) begin
				c_ack_int_q <= 1'b1;
				c_ack_cpu_q <= 1'b1;
				state       <= S_IDLE;
			end else begin
				state <= S_WR_H1;
			end
		end

		S_WR_H1: begin
			data_way_we_q[act_way] <= 1'b1;
			data_waddr_q           <= {r_set, 1'b1};
			data_raddr_q           <= ~{r_set, 1'b1};
			for (int w = 0; w < WAYS; w++) begin
				for (int h = 0; h < 2; h++) begin
					data_waddr_m10k_q[w][h] <= {r_set, 1'b1};
					data_raddr_m10k_q[w][h] <= ~{r_set, 1'b1};
				end
			end
			data_bwe_q             <= 16'hFFFF;
			c_ack_int_q            <= 1'b1;
			c_ack_cpu_q            <= 1'b1;
			state                  <= S_IDLE;
		end

		// Dirty check & dirty line read-out for eviction / snoop / flush
		S_WB_RD0: begin
			if (wb_reason == WB_EVICT && !(tag_q[act_way].valid && tag_q[act_way].dirty)) begin
				if (r_dcbz || (r_we && r_line)) begin
					if (r_dcbz) cdc_wdata[255:128] <= 128'd0;
					wr_single_word <= 1'b0;
					state          <= S_WR_H0;
				end else begin
					state <= S_FILL_START;
				end
			end else begin
				if (wb_reason == WB_EVICT || wb_reason == WB_FLUSH) begin
					wb_tag <= tag_q[act_way].tag;
				end
				if (!cdc_busy) begin
					data_raddr_q <= {wb_set, 1'b1};
					for (int w = 0; w < WAYS; w++)
						for (int h = 0; h < 2; h++)
							data_raddr_m10k_q[w][h] <= {wb_set, 1'b1};
					state        <= S_WB_RD1;
				end
			end
		end

		S_WB_RD1: begin
			state <= S_WB_CAP0;
		end

		S_WB_CAP0: begin
			cdc_wdata[255:128] <= act_half_data;
			if (evict_swap_wr) begin
				data_way_we_q[act_way] <= 1'b1;
				data_waddr_q           <= {wb_set, 1'b0};
				data_raddr_q           <= ~{wb_set, 1'b0};
				for (int w = 0; w < WAYS; w++) begin
					for (int h = 0; h < 2; h++) begin
						data_waddr_m10k_q[w][h] <= {wb_set, 1'b0};
						data_raddr_m10k_q[w][h] <= ~{wb_set, 1'b0};
					end
				end
				data_bwe_q             <= 16'hFFFF;
			end
			state <= S_WB_CAP1;
		end

		S_WB_CAP1: begin
			cdc_wdata[127:0] <= act_half_data;
			if (wb_reason == WB_EVICT) begin
				tag_we_q[act_way] <= 1'b1;
				if (evict_swap_wr) begin
					tag_wd_q               <= {1'b1, 1'b1, r_tag};
					plru_we_q              <= 1'b1;
					plru_wd_q              <= touch_plru(act_plru, act_way);
					data_way_we_q[act_way] <= 1'b1;
					data_waddr_q           <= {wb_set, 1'b1};
					data_raddr_q           <= ~{wb_set, 1'b1};
					for (int w = 0; w < WAYS; w++) begin
						for (int h = 0; h < 2; h++) begin
							data_waddr_m10k_q[w][h] <= {wb_set, 1'b1};
							data_raddr_m10k_q[w][h] <= ~{wb_set, 1'b1};
						end
					end
					data_bwe_q             <= 16'hFFFF;
				end else begin
					tag_wd_q <= '0;
				end
			end
			cdc_we     <= 1'b1;
			cdc_burst4 <= 1'b1;
			cdc_zero   <= 1'b0;
			cdc_addr   <= line_ddr_addr(wb_tag, wb_set);
			cdc_be     <= 8'hFF;
			c_req_tog  <= ~c_req_tog;
			cdc_busy   <= 1'b1;
			state      <= S_WB_MEM;
		end

		S_WB_MEM: begin
			if (cdc_done && !pf_inflight) begin
				cdc_busy   <= 1'b0;
				c_ack_seen <= c_ack_sync2;
				case (wb_reason)
					WB_EVICT: begin
						if (evict_swap_wr) begin
							c_ack_int_q <= 1'b1;
							c_ack_cpu_q <= 1'b1;
							state       <= S_IDLE;
						end else if (r_dcbz) begin
							cdc_wdata[255:128] <= 128'd0;
							wr_single_word     <= 1'b0;
							state              <= S_WR_H0;
						end else begin
							state <= S_FILL_START;
						end
					end
					WB_SNOOP: begin
						if (!snp_from_dma) begin
							snoop_ack  <= 1'b1;
							snp_active <= 1'b0;
							state      <= S_IDLE;
						end else if (snp_phase2) begin
							dma_err    <= 1'b0;
							dma_ack    <= 1'b1;
							snp_active <= 1'b0;
							state      <= S_IDLE;
						end else begin
							state <= S_DMA_MEM;
						end
					end
					WB_FLUSH: begin
						if (fl_way == 2'd3) begin
							tag_we_q    <= 4'b1111;
							tag_wd_q    <= '0;
							if (init_idx == {SETS_LOG2{1'b1}}) begin
								flush_pend    <= 1'b0;
								inval_pend    <= 1'b0;
								flush_all_ack <= 1'b1;
								state         <= S_IDLE;
							end else begin
								init_idx <= init_idx + {{(SETS_LOG2-1){1'b0}}, 1'b1};
								state    <= S_FLUSH_RD0;
							end
						end else begin
							fl_way <= fl_way + 2'd1;
							state  <= S_FLUSH_WAY;
						end
					end
					default: begin
						state <= S_UNC_START;
					end
				endcase
			end
		end

		// Cache line fill (checks stream buffer in m_cdc_rdata first, else 4x64-bit DDR3 read)
		S_FILL_START: begin
			if (!cdc_busy) begin
				pf_valid <= 1'b0;
				if (pf_valid && pf_line_match) begin
					if (r_line && !r_we && pf_can_advance) begin
						pf_pend <= 1'b1;
						pf_line <= pf_next_line;
					end
					state <= S_FILL_WR0;
				end else begin
					cdc_we     <= 1'b0;
					cdc_burst4 <= 1'b1;
					cdc_zero   <= 1'b0;
					cdc_addr   <= line_ddr_addr(r_tag, r_set);
					cdc_be     <= 8'hFF;
					c_req_tog  <= ~c_req_tog;
					cdc_busy   <= 1'b1;
					state      <= S_FILL_WAIT;
				end
			end
		end

		S_FILL_WAIT: begin
			if (cdc_done && !pf_inflight) begin
				cdc_busy   <= 1'b0;
				c_ack_seen <= c_ack_sync2;
				if (r_line && !r_we && pf_can_advance) begin
					pf_pend <= 1'b1;
					pf_line <= pf_next_line;
				end
				state <= S_FILL_WR0;
			end
		end

		S_FILL_WR0: begin
			tag_we_q[act_way]      <= 1'b1;
			tag_wd_q               <= {1'b1, 1'b0, r_tag};
			plru_we_q              <= 1'b1;
			plru_wd_q              <= touch_plru(act_plru, act_way);
			data_way_we_q[act_way] <= 1'b1;
			data_waddr_q           <= {r_set, 1'b0};
			data_raddr_q           <= ~{r_set, 1'b0};
			for (int w = 0; w < WAYS; w++) begin
				for (int h = 0; h < 2; h++) begin
					data_waddr_m10k_q[w][h] <= {r_set, 1'b0};
					data_raddr_m10k_q[w][h] <= ~{r_set, 1'b0};
				end
			end
			data_bwe_q             <= 16'hFFFF;
			state                  <= S_FILL_WR1;
		end

		S_FILL_WR1: begin
			data_way_we_q[act_way] <= 1'b1;
			data_waddr_q           <= {r_set, 1'b1};
			data_raddr_q           <= ~{r_set, 1'b1};
			for (int w = 0; w < WAYS; w++) begin
				for (int h = 0; h < 2; h++) begin
					data_waddr_m10k_q[w][h] <= {r_set, 1'b1};
					data_raddr_m10k_q[w][h] <= ~{r_set, 1'b1};
				end
			end
			data_bwe_q             <= 16'hFFFF;
			if (r_we && !r_line && !r_dcbz) begin
				cdc_wdata[255:128] <= {4{r_word_q}};
				wr_single_word     <= 1'b1;
				state              <= S_WR_H0;
			end else begin
				c_rsrc_q    <= RSRC_CDC;
				for (int h = 0; h < 16; h++) c_rsrc_hw_q[h] <= RSRC_CDC;
				c_rwidx_q   <= r_line ? 3'd7 : r_addr[4:2];
				c_ack_int_q <= 1'b1;
				c_ack_cpu_q <= 1'b1;
				state       <= S_IDLE;
			end
		end

		// Uncached RAM/ROM access when l2_enable == 0
		S_UNC_START: begin
			if (!cdc_busy) begin
				if (!r_we && !r_dcbz) pf_valid <= 1'b0;
				cdc_we     <= r_we || r_dcbz;
				cdc_burst4 <= r_line || r_dcbz;
				cdc_zero   <= r_dcbz;
				cdc_addr   <= (r_line || r_dcbz) ? line_ddr_addr(r_tag, r_set)
				                                 : dw_ddr_addr(r_tag, r_set, r_addr[4:3]);
				if (r_dcbz || r_line) begin
					cdc_be <= 8'hFF;
				end else begin
					cdc_wdata[255:192] <= r_addr[2] ? {32'd0, r_word_q} : {r_word_q, 32'd0};
					cdc_be             <= r_addr[2] ? {4'h0, r_be} : {r_be, 4'h0};
				end
				c_req_tog <= ~c_req_tog;
				cdc_busy  <= 1'b1;
				state     <= S_UNC_WAIT;
			end
		end

		S_UNC_WAIT: begin
			if (cdc_done && !pf_inflight) begin
				cdc_busy    <= 1'b0;
				c_ack_seen  <= c_ack_sync2;
				c_rsrc_q    <= RSRC_CDC;
				for (int h = 0; h < 16; h++) c_rsrc_hw_q[h] <= RSRC_CDC;
				c_rwidx_q   <= r_line ? 3'd7 : {2'b11, r_addr[2]};
				c_ack_int_q <= 1'b1;
				c_ack_cpu_q <= 1'b1;
				state       <= S_IDLE;
			end
		end

		// Planar 64-bit DMA DDR3 phase (Beat 0 placed in cdc_wdata[255:192])
		S_DMA_MEM: begin
			if (!cdc_busy) begin
				if (!dma_we_q) pf_valid <= 1'b0;
				cdc_we             <= dma_we_q;
				cdc_burst4         <= 1'b0;
				cdc_zero           <= 1'b0;
				cdc_addr           <= RAM_DDR_BASE + {4'd0, dma_mb_q, dma_off_q};
				cdc_be             <= dma_be_q;
				cdc_wdata[255:192] <= dma_wdata_q;
				c_req_tog          <= ~c_req_tog;
				cdc_busy           <= 1'b1;
				state              <= S_DMA_WAIT;
			end
		end

		S_DMA_WAIT: begin
			if (cdc_done && !pf_inflight) begin
				cdc_busy   <= 1'b0;
				c_ack_seen <= c_ack_sync2;
				if (!dma_we_q || dma_nosnoop_q) begin
					dma_err    <= 1'b0;
					dma_ack    <= 1'b1;
					snp_active <= 1'b0;
					state      <= S_IDLE;
				end else begin
					// Post-write snoop (DQ_SNOOP2) drops any line speculatively refilled during pre-snoop
					snp_phase2   <= 1'b1;
					snp_we       <= 1'b1;
					l1_snoop_req <= 1'b1;
					l1_snoop_we  <= 1'b1;
					l1_snp_done  <= 1'b0;
					pf_valid     <= 1'b0;
					pf_pend      <= 1'b0;
					pf_aborted   <= 1'b1;
					state        <= S_IDLE;
				end
			end
		end

		// Background next-line stream prefetcher tag lookup
		S_PF_DEC: begin
			state <= S_PF_TAG;
		end

		S_PF_TAG: begin
			if (!tag_hit && !cdc_busy && !snp_active && !snoop_req && !dma_req) begin
				pf_valid    <= 1'b0;
				cdc_we      <= 1'b0;
				cdc_burst4  <= 1'b1;
				cdc_zero    <= 1'b0;
				cdc_addr    <= line_ddr_addr(r_tag, r_set);
				cdc_be      <= 8'hFF;
				c_req_tog   <= ~c_req_tog;
				cdc_busy    <= 1'b1;
				pf_inflight <= 1'b1;
				pf_aborted  <= 1'b0;
			end
			state <= S_IDLE;
		end

		// Hardware flush_all dirty-writeback + invalidate sweep (waits for tag_busy_w before RD0->RD1)
		S_FLUSH_RD0: begin
			if (!tag_busy_w) state <= S_FLUSH_RD1;
		end

		S_FLUSH_RD1: begin
			fl_way <= 2'd0;
			state  <= S_FLUSH_WAY;
		end

		S_FLUSH_WAY: begin
			if (tag_q[fl_way].valid && tag_q[fl_way].dirty) begin
				act_way      <= fl_way;
				wb_set       <= init_idx;
				data_raddr_q <= {init_idx, 1'b0};
				for (int w = 0; w < WAYS; w++)
					for (int h = 0; h < 2; h++)
						data_raddr_m10k_q[w][h] <= {init_idx, 1'b0};
				wb_reason    <= WB_FLUSH;
				state        <= S_WB_RD0;
			end else if (fl_way == 2'd3) begin
				tag_we_q    <= 4'b1111;
				tag_wd_q    <= '0;
				if (init_idx == {SETS_LOG2{1'b1}}) begin
					flush_pend    <= 1'b0;
					inval_pend    <= 1'b0;
					flush_all_ack <= 1'b1;
					state         <= S_IDLE;
				end else begin
					init_idx <= init_idx + {{(SETS_LOG2-1){1'b0}}, 1'b1};
					state    <= S_FLUSH_RD0;
				end
			end else begin
				fl_way <= fl_way + 2'd1;
			end
		end

		default: state <= S_IDLE;
	endcase

	if (reset) begin
		state         <= S_INIT;
		init_idx      <= '0;
		l2_ready      <= 1'b0;
		flush_pend    <= 1'b0;
		inval_pend    <= 1'b0;
		flush_all_ack <= 1'b0;
		c_ack_int_q   <= 1'b0;
		c_ack_cpu_q   <= 1'b0;
		c_rsrc_q      <= RSRC_CDC;
		for (int h = 0; h < 16; h++) c_rsrc_hw_q[h] <= RSRC_CDC;
		c_rwidx_q     <= 3'd0;
		snoop_ack     <= 1'b0;
		dma_ack       <= 1'b0;
		dma_err       <= 1'b0;
		pmu_l2_hit    <= 1'b0;
		pmu_l2_miss   <= 1'b0;
		fb_bus_we     <= 1'b0;
		tag_we_q      <= '0;
		plru_we_q     <= 1'b0;
		data_way_we_q <= '0;
		io_req        <= 1'b0;
		io_busy       <= 1'b0;
		l1_snoop_req  <= 1'b0;
		snp_active    <= 1'b0;
		l1_snp_done   <= 1'b0;
		pf_valid      <= 1'b0;
		pf_pend       <= 1'b0;
		pf_inflight   <= 1'b0;
		pf_aborted    <= 1'b0;
		c_req_tog     <= 1'b0;
		c_ack_sync1   <= 1'b0;
		c_ack_sync2   <= 1'b0;
		c_ack_seen    <= 1'b0;
		cdc_busy      <= 1'b0;
	end
end

// ============================================================================
//  clk_mem (100 MHz) DDRAM Avalon-MM Master (CDC + ioctl ROM Upload)
// ============================================================================

localparam logic [15:0] MEM_WARM_TOKEN = 16'hD35A;

typedef enum logic [2:0] {
	M_IDLE    = 3'd0,
	M_WR_CMD  = 3'd1,
	M_WR_BST  = 3'd2,
	M_RD_CMD  = 3'd3,
	M_RD_WAIT = 3'd4
} m_state_t;

m_state_t    m_state;
logic        m_is_up;
logic [1:0]  m_beat;
logic        m_burst4;
logic        m_zero;
logic        m_flushing;
logic [15:0] m_warm_arm;

// Compact 1-stage ioctl ROM byte uploader (replicates byte across 64-bit lanes)
logic        up_pend;
logic [19:0] up_addr_q;
logic [7:0]  up_data_q;
assign mem_up_busy = up_pend;

wire m_cdc_req = (m_req_sync2 ^ m_req_seen);

wire [63:0] cdc_beat0_din = rev64(cdc_wdata[255:192]);
wire [63:0] cdc_beat1_din = rev64(cdc_wdata[191:128]);
wire [63:0] cdc_beat2_din = rev64(cdc_wdata[127:64]);
wire [63:0] cdc_beat3_din = rev64(cdc_wdata[63:0]);

// Dedicated hardware-ena/sclr-packed mem_ddr_din register (holds steady while mem_ddr_busy)
wire din_load = (m_state == M_IDLE) || !mem_ddr_busy;
wire din_zero = (m_state == M_IDLE) ? (m_cdc_req && cdc_zero) : m_zero;

always_ff @(posedge clk_mem) begin
	if (din_load) begin
		if (din_zero) begin
			mem_ddr_din <= 64'd0;
		end else if (m_state == M_IDLE) begin
			mem_ddr_din <= m_cdc_req ? cdc_beat0_din : {8{up_data_q}};
		end else if (m_state == M_WR_CMD) begin
			mem_ddr_din <= cdc_beat1_din;
		end else if (m_beat == 2'd1) begin
			mem_ddr_din <= cdc_beat2_din;
		end else begin
			mem_ddr_din <= cdc_beat3_din;
		end
	end
end

always_ff @(posedge clk_mem) begin
	m_req_sync1 <= c_req_tog;
	m_req_sync2 <= m_req_sync1;

	if (!reset_mem) begin
		m_warm_arm <= MEM_WARM_TOKEN;
		if (mem_up_wr && !up_pend) begin
			up_pend   <= 1'b1;
			up_addr_q <= mem_up_addr[19:0];
			up_data_q <= mem_up_data;
		end
	end

	case (m_state)
		M_IDLE: begin
			m_flushing <= 1'b0;
			mem_ddr_rd <= 1'b0;
			mem_ddr_we <= 1'b0;
			if (!reset_mem) begin
				if (m_cdc_req) begin
					// L2 fill / writeback / uncached / planar DMA
					m_req_seen       <= m_req_sync2;
					m_is_up          <= 1'b0;
					m_burst4         <= cdc_burst4;
					m_zero           <= cdc_zero;
					m_beat           <= 2'd0;
					mem_ddr_addr     <= cdc_addr;
					mem_ddr_burstcnt <= cdc_burst4 ? 8'd4 : 8'd1;
					if (cdc_we) begin
						mem_ddr_we <= 1'b1;
						mem_ddr_be <= cdc_burst4 ? 8'hFF : rev8(cdc_be);
						m_state    <= M_WR_CMD;
					end else begin
						mem_ddr_rd <= 1'b1;
						m_state    <= M_RD_CMD;
					end
				end else if (up_pend) begin
					// ioctl ROM byte upload (29'h0488_0000 + dw_offset)
					m_is_up          <= 1'b1;
					m_burst4         <= 1'b0;
					m_zero           <= 1'b0;
					m_beat           <= 2'd0;
					mem_ddr_addr     <= ROM_DDR_BASE + {12'd0, up_addr_q[19:3]};
					mem_ddr_burstcnt <= 8'd1;
					mem_ddr_be       <= 8'h01 << up_addr_q[2:0];
					mem_ddr_we       <= 1'b1;
					m_state          <= M_WR_CMD;
				end
			end
		end

		M_WR_CMD: if (!mem_ddr_busy) begin
			if (m_burst4) begin
				m_beat     <= 2'd1;
				mem_ddr_be <= m_flushing ? 8'h00 : 8'hFF;
				m_state    <= M_WR_BST;
			end else begin
				mem_ddr_we <= 1'b0;
				if (!m_flushing && !reset_mem && !m_is_up) begin
					m_ack_tog <= ~m_ack_tog;
				end
				if (m_is_up) begin
					up_pend <= 1'b0;
				end
				m_flushing <= 1'b0;
				m_state    <= M_IDLE;
			end
		end

		M_WR_BST: if (!mem_ddr_busy) begin
			if (m_beat == 2'd3) begin
				mem_ddr_we <= 1'b0;
				if (!m_flushing && !reset_mem) begin
					m_ack_tog <= ~m_ack_tog;
				end
				m_flushing <= 1'b0;
				m_state    <= M_IDLE;
			end else begin
				m_beat     <= m_beat + 2'd1;
				mem_ddr_be <= m_flushing ? 8'h00 : 8'hFF;
			end
		end

		M_RD_CMD: if (!mem_ddr_busy) begin
			mem_ddr_rd <= 1'b0;
			m_beat     <= 2'd0;
			m_state    <= M_RD_WAIT;
		end

		M_RD_WAIT: if (mem_ddr_dout_ready) begin
			if (!m_flushing) begin
				m_cdc_rdata <= {m_cdc_rdata[191:0], rev64(mem_ddr_dout)};
			end
			if (!m_burst4 || (m_beat == 2'd3)) begin
				if (!m_flushing && !reset_mem) begin
					m_ack_tog <= ~m_ack_tog;
				end
				m_flushing <= 1'b0;
				m_state    <= M_IDLE;
			end else begin
				m_beat <= m_beat + 2'd1;
			end
		end

		default: m_state <= M_IDLE;
	endcase

	if (reset_mem) begin
		up_pend    <= 1'b0;
		m_req_seen <= m_req_sync2;
		if (m_warm_arm != MEM_WARM_TOKEN) begin
			m_state          <= M_IDLE;
			m_is_up          <= 1'b0;
			m_flushing       <= 1'b0;
			m_beat           <= 2'd0;
			m_burst4         <= 1'b0;
			m_zero           <= 1'b0;
			m_req_sync1      <= 1'b0;
			m_req_sync2      <= 1'b0;
			m_req_seen       <= 1'b0;
			m_ack_tog        <= 1'b0;
			mem_ddr_rd       <= 1'b0;
			mem_ddr_we       <= 1'b0;
			mem_ddr_burstcnt <= 8'd1;
			mem_ddr_addr     <= 29'd0;
			mem_ddr_be       <= 8'h00;
		end else if (m_state != M_IDLE) begin
			m_flushing <= 1'b1;
		end else begin
			m_ack_tog <= 1'b0;
		end
	end
end

/* synthesis translate_off */
always_ff @(posedge clk) begin
	if (!reset) begin
		automatic logic [11:0] sim_s0_mb_in;
		automatic logic [7:0]  sim_s0_bhit, sim_win, sim_win_base, sim_s1_mb;
		automatic logic [5:0]  sim_win_start, sim_win_mn, sim_win_boff;
		sim_s0_mb_in = snp_l2_ready ? snp_phys_line[31:20]
		                            : (can_take_dma ? {1'b0, dma_addr[30:20]} : c_addr[31:20]);
		for (int n = 0; n < 8; n++) begin
			sim_s0_bhit[n] = bank_en[n] && bk_dram[n] && (sim_s0_mb_in[11:10] == 2'b00) &&
			                 (sim_s0_mb_in[9:0] >= bank_start[10 * n +: 10]) &&
			                 (sim_s0_mb_in[9:0] <= bank_end[10 * n +: 10]);
		end
		if ((state == S_IDLE) && (s0_bhit != sim_s0_bhit))
			$fatal(1, "IBMRS6K7248_l2cache: s0_bhit mismatch got=%02x exp=%02x", s0_bhit, sim_s0_bhit);

		sim_win[0]    = dec_bhit_q[0];
		sim_win[1]    = dec_bhit_q[1] & ~dec_bhit_q[0];
		sim_win[2]    = dec_bhit_q[2] & ~(|dec_bhit_q[1:0]);
		sim_win[3]    = dec_bhit_q[3] & ~(|dec_bhit_q[2:0]);
		sim_win[4]    = dec_bhit_q[4] & ~(|dec_bhit_q[3:0]);
		sim_win[5]    = dec_bhit_q[5] & ~(|dec_bhit_q[4:0]);
		sim_win[6]    = dec_bhit_q[6] & ~(|dec_bhit_q[5:0]);
		sim_win[7]    = dec_bhit_q[7] & ~(|dec_bhit_q[6:0]);
		sim_win_start = '0;
		sim_win_mn    = '0;
		sim_win_base  = '0;
		for (int n = 0; n < 8; n++) begin
			automatic logic [5:0] mn;
			mn             = bk_huge[n] ? 6'h3F : (bk_big[n] ? 6'h1F : 6'h07);
			sim_win_start |= {6{sim_win[n]}} & bank_start[10 * n +: 6];
			sim_win_mn    |= {6{sim_win[n]}} & mn;
			sim_win_base  |= {8{sim_win[n]}} & bk_base[8 * n +: 8];
		end
		sim_win_boff = (r_addr[25:20] - sim_win_start) & sim_win_mn;
		sim_s1_mb    = (|dec_bhit_q) ? (sim_win_base + {2'd0, sim_win_boff}) : 8'd0;
		if ((state == S_DEC) && (s1_ram_mb != sim_s1_mb))
			$fatal(1, "IBMRS6K7248_l2cache: s1_ram_mb mismatch got=%02x exp=%02x", s1_ram_mb, sim_s1_mb);
		if (c_ack_cpu_q != c_ack_int_q)
			$fatal(1, "IBMRS6K7248_l2cache: c_ack_cpu_q != c_ack_int_q");
		if (data_wd_w01_q != data_wd_w23_q)
			$fatal(1, "IBMRS6K7248_l2cache: data_wd_w01_q != data_wd_w23_q");
		for (int w = 0; w < WAYS; w++) begin
			for (int h = 0; h < 2; h++) begin
				if (data_raddr_m10k_q[w][h] != data_raddr_q)
					$fatal(1, "IBMRS6K7248_l2cache: data_raddr_m10k_q[%0d][%0d] != data_raddr_q", w, h);
				if (data_waddr_m10k_q[w][h] != data_waddr_q)
					$fatal(1, "IBMRS6K7248_l2cache: data_waddr_m10k_q[%0d][%0d] != data_waddr_q", w, h);
			end
		end
	end
end
/* synthesis translate_on */

wire unused_ok = &{1'b0, mem_up_addr[26:20]};

endmodule

`default_nettype wire

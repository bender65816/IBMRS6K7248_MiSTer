`default_nettype none

// PowerPC 604/604e pipelined IEEE-754 FPU wrapper.
// - Registered input and output boundaries.
// - 2-cycle fast path for fmr, fabs, fneg, fnabs, fsel, fcmpu, and fcmpo.
// - Split Front/Back arithmetic pipeline (5-cycle fmul/fadd/frsp, 5-6 cycle fsub,
//   6-7 cycle fmadd, 2-3 cycle initiation interval) with 4 dedicated Cyclone V
//   27x27 DSP blocks, fine-first radix-4 barrel aligner, 1-2 stage 162-bit
//   carry-select add/complement, radix-4 barrel normalizer, and pre-biased
//   exponent round/pack stage.
// - Radix-4 restoring divider (2 bits/cycle) for fdiv/fdivs/fres and LUT frsqrte.
// - 3-entry in-flight metadata FIFO + 4-entry completed CQ (3 FIFO + 1 registered
//   commit stage) in pure registers (0 M10Ks, 0 MLABs) with 0-extra-cycle empty-CQ
//   direct commit load and 1-cycle FPSCR sticky merge forwarding.
// - 2-stage pipelined FPSCR manipulation unit, lfs converter, and stfs converter.

module ppc604_fpu_pipe
(
	input  logic        clk,
	input  logic        reset,
	input  logic        flush,

	input  logic        req_valid,
	output logic        req_ready,
	input  logic [4:0]  ctl_op,
	input  logic        ctl_single,
	input  logic        ctl_rc,
	input  logic [63:0] a,
	input  logic [63:0] b,
	input  logic [63:0] c,
	input  logic [31:0] fpscr_in,

	output logic        resp_valid,
	input  logic        resp_ready,
	output logic [63:0] result,
	output logic        result_we,
	output logic [31:0] fpscr_out,
	output logic [3:0]  cr_out,
	output logic        fex,
	output logic [31:0] set_out,
	output logic        fr_out,
	output logic        fi_out,
	output logic        fprf_we_out,
	output logic [4:0]  fprf_out,
	output logic        cmp_out,
	output logic        early_rnd_done_o
);

import DSPPC604_pkg::*;

localparam int B_OX = 28, B_UX = 27, B_ZX = 26, B_XX = 25;
localparam int B_VXSNAN = 24, B_VXISI = 23, B_VXIDI = 22, B_VXZDZ = 21;
localparam int B_VXIMZ = 20, B_VXVC = 19, B_VXSQRT = 9, B_VXCVI = 8;
localparam int B_VE = 7, B_OE = 6, B_UE = 5, B_ZE = 4;

localparam logic [63:0] QNAN = 64'h7FF8000000000000;

wire _unused_ctl_rc = ctl_rc;

typedef enum logic [2:0] {
	FCLS_NORM = 3'd0,
	FCLS_DEN  = 3'd1,
	FCLS_ZERO = 3'd2,
	FCLS_INF  = 3'd3,
	FCLS_NAN  = 3'd4
} fcls_t;

function automatic logic [11:0] p_pack_set12(input logic [31:0] s);
	p_pack_set12 = {s[28:19], s[9:8]};
endfunction

function automatic logic [31:0] p_unpack_set12(input logic [11:0] p);
	p_unpack_set12 = {3'd0, p[11:2], 9'd0, p[1:0], 8'd0};
endfunction

function automatic logic [31:0] fast_fpscr_update(
	input logic [31:0] old_f,
	input logic        old_vx,
	input logic        old_fex_nove,
	input logic [11:0] set12,
	input logic        clr_frfi,
	input logic        fr,
	input logic        fi,
	input logic        set_fprf,
	input logic [4:0]  fprf
);
	logic [11:0] old12;
	logic        vx, fex_b, fx_b;
	logic [31:0] m;
	begin
		old12 = {old_f[28:19], old_f[9:8]};
		vx    = old_vx | (|set12[7:0]);
		fex_b = old_fex_nove | (vx & old_f[7]) |
		        (set12[11] & old_f[6]) | (set12[10] & old_f[5]) |
		        (set12[9]  & old_f[4]) | (set12[8]  & old_f[3]);
		fx_b  = old_f[31] | (|(set12 & ~old12));
		m     = old_f | p_unpack_set12(set12);
		m[31] = fx_b;
		m[30] = fex_b;
		m[29] = vx;
		if (clr_frfi) begin
			m[18] = fr;
			m[17] = fi;
		end
		if (set_fprf)
			m[16:12] = fprf;
		fast_fpscr_update = m;
	end
endfunction

function automatic logic [59:0] shr_mz_fine7(input logic [52:0] m, input logic [2:0] sh);
	begin
		case (sh)
			3'd0:    shr_mz_fine7 = {m, 7'd0};
			3'd1:    shr_mz_fine7 = {1'd0, m, 6'd0};
			3'd2:    shr_mz_fine7 = {2'd0, m, 5'd0};
			3'd3:    shr_mz_fine7 = {3'd0, m, 4'd0};
			3'd4:    shr_mz_fine7 = {4'd0, m, 3'd0};
			3'd5:    shr_mz_fine7 = {5'd0, m, 2'd0};
			3'd6:    shr_mz_fine7 = {6'd0, m, 1'd0};
			default: shr_mz_fine7 = {7'd0, m};
		endcase
	end
endfunction

// Fast 3-LUT6 IEEE-754 classifier using 2-LUT6 kept fraction-nonzero halves
function automatic fp_cls_t fast_cls_from_fn(
	input logic [63:0] x,
	input logic        fn_lo,
	input logic        fn_hi
);
	logic ef_hi, ef_lo, en_hi, en_lo;
	begin
		ef_hi = &x[62:57];
		ef_lo = &x[56:52];
		en_hi = |x[62:57];
		en_lo = |x[56:52];
		fast_cls_from_fn.s    = x[63];
		fast_cls_from_fn.ez   = ~en_hi & ~en_lo;
		fast_cls_from_fn.zero = ~en_hi & ~en_lo & ~fn_lo & ~fn_hi;
		fast_cls_from_fn.den  = ~en_hi & ~en_lo & (fn_lo | fn_hi);
		fast_cls_from_fn.inf  =  ef_hi &  ef_lo & ~fn_lo & ~fn_hi;
		fast_cls_from_fn.nan  =  ef_hi &  ef_lo & (fn_lo | fn_hi);
		fast_cls_from_fn.snan =  ef_hi &  ef_lo & ~x[51] & (fn_lo | fn_hi);
	end
endfunction

function automatic logic [4:0] fprf_from_fcls(input fcls_t cls, input logic s);
	begin
		case (cls)
			FCLS_NAN:  fprf_from_fcls = 5'b10001;
			FCLS_INF:  fprf_from_fcls = s ? 5'b01001 : 5'b00101;
			FCLS_ZERO: fprf_from_fcls = s ? 5'b10010 : 5'b00010;
			FCLS_DEN:  fprf_from_fcls = s ? 5'b11000 : 5'b10100;
			default:   fprf_from_fcls = s ? 5'b01000 : 5'b00100;
		endcase
	end
endfunction

function automatic logic [4:0] fprf_from_parts(
	input logic s,
	input logic emax,
	input logic ezero,
	input logic fzero,
	input logic den_in
);
	begin
		if (emax & ~fzero)       fprf_from_parts = 5'b10001;
		else if (emax)           fprf_from_parts = s ? 5'b01001 : 5'b00101;
		else if (ezero & fzero)  fprf_from_parts = s ? 5'b10010 : 5'b00010;
		else if (ezero | den_in) fprf_from_parts = s ? 5'b11000 : 5'b10100;
		else                     fprf_from_parts = s ? 5'b01000 : 5'b00100;
	end
endfunction

function automatic logic [8:0] clamp_u9(input logic signed [14:0] x);
	begin
		if (x <= 15'sd0)        clamp_u9 = 9'd0;
		else if (x >= 15'sd256) clamp_u9 = 9'd256;
		else                    clamp_u9 = x[8:0];
	end
endfunction

function automatic logic [10:0] mux_b12_bexp(
	input logic [5:0] bn_lo6,
	input logic [5:0] bn_hi6,
	input logic [5:0] hi6_u,
	input logic [5:0] hi6_o,
	input logic       do_ue,
	input logic       do_oe
);
	logic [5:0] hi6;
	begin
		hi6 = do_ue ? hi6_u : (do_oe ? hi6_o : bn_hi6);
		mux_b12_bexp = {hi6[5] ^ hi6[4], hi6[3:0], bn_lo6};
	end
endfunction

function automatic logic is_gt163(input logic signed [13:0] d);
	is_gt163 = ~d[13] & ((|d[12:8]) | (d[7] & (d[6] | (d[5] & (|d[4:2])))));
endfunction

function automatic logic [1:0] lzc4_fn(input logic [3:0] n);
	begin
		casez (n)
			4'b1???: lzc4_fn = 2'd0;
			4'b01??: lzc4_fn = 2'd1;
			4'b001?: lzc4_fn = 2'd2;
			default: lzc4_fn = 2'd3;
		endcase
	end
endfunction

function automatic logic [3:0] lzc16_fn(input logic [15:0] v);
	logic n0, n1, n2;
	begin
		n0 = |v[15:12];
		n1 = |v[11:8];
		n2 = |v[7:4];
		if (n0)      lzc16_fn = {2'd0, lzc4_fn(v[15:12])};
		else if (n1) lzc16_fn = {2'd1, lzc4_fn(v[11:8])};
		else if (n2) lzc16_fn = {2'd2, lzc4_fn(v[7:4])};
		else         lzc16_fn = {2'd3, lzc4_fn(v[3:0])};
	end
endfunction

function automatic logic [5:0] tzc53_fn(input logic [52:0] v);
	logic [52:0] rev;
	logic [63:0] pad;
	logic [2:0]  nz;
	logic [3:0]  g [4];
	begin
		for (int i = 0; i < 53; i++) rev[i] = v[52 - i];
		pad = {rev, 11'h7FF};
		for (int k = 0; k < 4; k++)
			g[k] = lzc16_fn(pad[63 - 16*k -: 16]);
		for (int k = 0; k < 3; k++)
			nz[k] = |pad[63 - 16*k -: 16];
		casez (nz)
			3'b??1:  tzc53_fn = {2'd0, g[0]};
			3'b?10:  tzc53_fn = {2'd1, g[1]};
			3'b100:  tzc53_fn = {2'd2, g[2]};
			default: tzc53_fn = {2'd3, g[3]};
		endcase
	end
endfunction

typedef struct packed {
	logic simple;
	logic cmp;
	logic sel;
	logic rsp;
	logic algn_only;
	logic mul_only;
	logic res_only;
	logic div;
	logic rsq;
	logic isint;
	logic sub;
	logic neg;
	logic use_a, use_b, use_c;
	logic sgl;
} opdec_t;

function automatic opdec_t decode_op(input logic [4:0] op, input logic single);
	begin
		decode_op = '0;
		case (fpu_op_t'(op))
			FPU_ADD:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.algn_only = 1'b1; end
			FPU_SUB:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.algn_only = 1'b1; decode_op.sub = 1'b1; end
			FPU_MUL:    begin decode_op.use_a = 1'b1; decode_op.use_c = 1'b1; decode_op.mul_only = 1'b1; end
			FPU_DIV:    begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.div = 1'b1; end
			FPU_MADD:   begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; end
			FPU_MSUB:   begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.sub = 1'b1; end
			FPU_NMADD:  begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.neg = 1'b1; end
			FPU_NMSUB:  begin decode_op.use_a = 1'b1; decode_op.use_b = 1'b1; decode_op.use_c = 1'b1; decode_op.sub = 1'b1; decode_op.neg = 1'b1; end
			FPU_RSP:    begin decode_op.use_b = 1'b1; decode_op.rsp = 1'b1; decode_op.algn_only = 1'b1; end
			FPU_CTIW,
			FPU_CTIWZ:  begin decode_op.use_b = 1'b1; decode_op.isint = 1'b1; decode_op.algn_only = 1'b1; end
			FPU_RES:    begin decode_op.use_b = 1'b1; decode_op.div = 1'b1; decode_op.res_only = 1'b1; end
			FPU_RSQRTE: begin decode_op.use_b = 1'b1; decode_op.rsq = 1'b1; end
			default: begin
				decode_op.simple = 1'b1;
				decode_op.cmp    = (fpu_op_t'(op) == FPU_CMPU) | (fpu_op_t'(op) == FPU_CMPO);
				decode_op.sel    = (fpu_op_t'(op) == FPU_SEL);
			end
		endcase
		decode_op.sgl = single | (fpu_op_t'(op) == FPU_RSP);
	end
endfunction

function automatic logic [6:0] rsqrte_table(input logic [4:0] index);
	begin
		case (index)
			5'd0:  rsqrte_table = 7'h7C;  5'd1:  rsqrte_table = 7'h75;
			5'd2:  rsqrte_table = 7'h6E;  5'd3:  rsqrte_table = 7'h68;
			5'd4:  rsqrte_table = 7'h62;  5'd5:  rsqrte_table = 7'h5D;
			5'd6:  rsqrte_table = 7'h58;  5'd7:  rsqrte_table = 7'h53;
			5'd8:  rsqrte_table = 7'h4F;  5'd9:  rsqrte_table = 7'h4B;
			5'd10: rsqrte_table = 7'h47;  5'd11: rsqrte_table = 7'h43;
			5'd12: rsqrte_table = 7'h40;  5'd13: rsqrte_table = 7'h3D;
			5'd14: rsqrte_table = 7'h39;  5'd15: rsqrte_table = 7'h36;
			5'd16: rsqrte_table = 7'h32;  5'd17: rsqrte_table = 7'h2D;
			5'd18: rsqrte_table = 7'h28;  5'd19: rsqrte_table = 7'h24;
			5'd20: rsqrte_table = 7'h20;  5'd21: rsqrte_table = 7'h1C;
			5'd22: rsqrte_table = 7'h19;  5'd23: rsqrte_table = 7'h15;
			5'd24: rsqrte_table = 7'h12;  5'd25: rsqrte_table = 7'h0F;
			5'd26: rsqrte_table = 7'h0D;  5'd27: rsqrte_table = 7'h0A;
			5'd28: rsqrte_table = 7'h08;  5'd29: rsqrte_table = 7'h05;
			5'd30: rsqrte_table = 7'h03;  default: rsqrte_table = 7'h01;
		endcase
	end
endfunction

(* syn_encoding = "one-hot" *) typedef enum logic [3:0] {
	F_IDLE      = 4'd0,
	F_S1        = 4'd1,
	F_S2        = 4'd2,
	F_SPEC1     = 4'd3,
	F_SPEC2     = 4'd4,
	F_OUT_WAIT  = 4'd5,
	F_PRE_LD    = 4'd6,
	F_PRE_STEP  = 4'd7,
	F_PRE_GO1   = 4'd8,
	F_PRE_GO2   = 4'd9,
	F_DIV0      = 4'd10,
	F_DIV1      = 4'd11,
	F_DIV       = 4'd12,
	F_DIV_END   = 4'd13,
	F_RSQ       = 4'd14
} fstate_t;

(* syn_encoding = "one-hot" *) typedef enum logic [3:0] {
	B_IDLE       = 4'd0,
	B_ADD1       = 4'd1,
	B_ADD2       = 4'd2,
	B_LZC1       = 4'd3,
	B_LZC2       = 4'd4,
	B_NORM       = 4'd5,
	B_SH1        = 4'd6,
	B_SH2        = 4'd7,
	B_RND        = 4'd8,
	B_RND_SH     = 4'd9,
	B_RND_SPEC1  = 4'd10,
	B_RND_SPEC2  = 4'd11,
	B_PACK       = 4'd12
} bstate_t;

fstate_t fstate;
bstate_t bstate;
logic    out_valid_q;

// ---- Front-end request registers (immutable while fstate != F_IDLE; b_q[51:0] shares mz[51:0]) ----
logic [63:52]       a_hi_q, c_hi_q;
logic [63:0]        b_q;
logic               mz_hi_q;
fp_cls_t            ka_i_q, kb_i_q, kc_i_q;
logic               s1_arith_no_ef_q;
opdec_t             od_i_q;
logic [3:0]         cmp_lt4_q, cmp_eq4_q;
logic               fpscr_old_vx_q;
logic               fpscr_old_fex_nove_q;
logic [11:0]        ac_exp12_q;
logic signed [13:0] edist_s1_q;
logic [1:0]         simple_smode_q;
logic [4:0]         ctl_op_q;
logic [31:0]        fpscr_i_q;
logic [52:0]        mx, my;
wire  [52:0]        mz = {mz_hi_q, b_q[51:0]};

wire [63:0] a_full_s1 = {a_hi_q, mx[51:0]};
wire [63:0] c_full_s1 = {c_hi_q, my[51:0]};

// 4 dedicated Cyclone V 27x27 unsigned DSP blocks (reset-free)
logic [53:0] pp_ll;
logic [52:0] pp_lh;
logic [52:0] pp_hl;
logic [51:0] pp_hh;
always_ff @(posedge clk) begin
	pp_ll <= mx[26:0]  * my[26:0];
	pp_lh <= mx[26:0]  * my[52:27];
	pp_hl <= mx[52:27] * my[26:0];
	pp_hh <= mx[52:27] * my[52:27];
end

// ---- F_S1 pre-classified 2-cycle fast simple/compare path and exponent setup ----
fp_cls_t ka_w, kb_w, kc_w;
opdec_t  od_w;
assign ka_w = ka_i_q;
assign kb_w = kb_i_q;
assign kc_w = kc_i_q;
assign od_w = od_i_q;

wire fast_a_nan  = ka_i_q.nan;
wire fast_a_zero = ka_i_q.zero;
wire fast_b_nan  = kb_i_q.nan;
wire fast_b_zero = kb_i_q.zero;
wire fast_a_snan = ka_i_q.snan;
wire fast_b_snan = kb_i_q.snan;

logic [3:0] fsel_take_c;
always_comb begin
	for (int k = 0; k < 4; k++)
		fsel_take_c[k] = ~fast_a_nan & (fast_a_zero | ~a_hi_q[63]);
end

logic        simple_s63_w;
always_comb begin
	case (simple_smode_q)
		2'd1:    simple_s63_w = ~b_q[63];
		2'd2:    simple_s63_w = 1'b0;
		2'd3:    simple_s63_w = 1'b1;
		default: simple_s63_w = b_q[63];
	endcase
end
wire [63:0] simple_res_w = od_w.sel ? {
	fsel_take_c[3] ? c_full_s1[63:48] : b_q[63:48],
	fsel_take_c[2] ? c_full_s1[47:32] : b_q[47:32],
	fsel_take_c[1] ? c_full_s1[31:16] : b_q[31:16],
	fsel_take_c[0] ? c_full_s1[15:0]  : b_q[15:0]
} : {simple_s63_w, b_q[62:0]};

wire cmp_hi_lt_w = cmp_lt4_q[3] | (cmp_eq4_q[3] & cmp_lt4_q[2]);
wire cmp_hi_eq_w = cmp_eq4_q[3] & cmp_eq4_q[2];
wire cmp_lo_lt_w = cmp_lt4_q[1] | (cmp_eq4_q[1] & cmp_lt4_q[0]);
wire cmp_lo_eq_w = cmp_eq4_q[1] & cmp_eq4_q[0];
wire cmp_mag_lt  = cmp_hi_lt_w | (cmp_hi_eq_w & cmp_lo_lt_w);
wire cmp_mag_gt  = (~cmp_hi_lt_w & ~cmp_hi_eq_w) | (cmp_hi_eq_w & ~cmp_lo_lt_w & ~cmp_lo_eq_w);
wire cmp_eq_bits = (a_hi_q[63] == b_q[63]) & cmp_hi_eq_w & cmp_lo_eq_w;

wire       cmp_un = fast_a_nan | fast_b_nan;
wire       cmp_bz = fast_a_zero & fast_b_zero;
wire       cmp_lt = ~cmp_un & ~cmp_bz & ((a_hi_q[63] & ~b_q[63]) |
                    (~a_hi_q[63] & ~b_q[63] & cmp_mag_lt) |
                    (a_hi_q[63] & b_q[63] & cmp_mag_gt));
wire       cmp_eq = ~cmp_un & (cmp_bz | cmp_eq_bits);
wire       cmp_gt = ~cmp_un & ~cmp_lt & ~cmp_eq;
wire [3:0] cmp_cc = {cmp_lt, cmp_gt, cmp_eq, cmp_un};

wire        cmp_snan_w  = fast_a_snan | fast_b_snan;
wire        cmp_vxvc_w  = (fpu_op_t'(ctl_op_q) == FPU_CMPO) ? (cmp_snan_w ? ~fpscr_i_q[B_VE] : cmp_un) : 1'b0;
wire        cmp_vx_new  = fpscr_old_vx_q | cmp_snan_w | cmp_vxvc_w;
wire        cmp_fex_new = fpscr_old_fex_nove_q | (cmp_vx_new & fpscr_i_q[B_VE]);
wire        cmp_fx_new  = fpscr_i_q[31] | (cmp_snan_w & ~fpscr_i_q[B_VXSNAN]) | (cmp_vxvc_w & ~fpscr_i_q[B_VXVC]);
wire [11:0] cmp_set12_w = {4'd0, cmp_snan_w, 4'd0, cmp_vxvc_w, 2'd0};
wire [31:0] cmp_fpscr_w = {
	cmp_fx_new, cmp_fex_new, cmp_vx_new, fpscr_i_q[28:25],
	fpscr_i_q[24] | cmp_snan_w, fpscr_i_q[23:20],
	fpscr_i_q[19] | cmp_vxvc_w, fpscr_i_q[18:16],
	cmp_cc, fpscr_i_q[11:0]
};

wire [10:0]        a_exp11_w = {a_hi_q[62:53], a_hi_q[52] | ka_i_q.ez};
wire [10:0]        b_exp11_w = {b_q[62:53],    b_q[52]    | kb_i_q.ez};
wire [10:0]        c_exp11_w = {c_hi_q[62:53], c_hi_q[52] | kc_i_q.ez};
wire signed [13:0] a_e_w     = $signed({3'b000, a_exp11_w}) - 14'sd1075;
wire signed [13:0] b_e_w     = $signed({3'b000, b_exp11_w}) - 14'sd1075;
wire signed [13:0] c_e_w     = $signed({3'b000, c_exp11_w}) - 14'sd1075;

wire signed [13:0] s1_edist_w   = edist_s1_q;
wire signed [13:0] s1_eprod_fma = $signed({2'b00, ac_exp12_q}) - 14'sd2150;
wire signed [13:0] s1_eprod_add = $signed({3'b000, a_exp11_w}) - 14'sd1127;
wire signed [13:0] s1_eprod_w   = od_w.algn_only ? s1_eprod_add : s1_eprod_fma;
wire signed [13:0] s1_ez_m108_w = $signed({3'b000, b_exp11_w}) - 14'sd1183;

wire s1_s_prod = ka_w.s ^ kc_w.s;
wire s1_sb_eff = kb_w.s ^ od_w.sub;
wire s1_p_zero = (od_w.rsp | od_w.isint) ? 1'b1 :
                 od_w.algn_only ? ka_w.zero : (ka_w.zero | kc_w.zero);
wire s1_z_zero = od_w.mul_only ? 1'b1 : kb_w.zero;
wire s1_pin_z  = s1_p_zero | (~s1_z_zero & s1_edist_w[13]);
wire s1_big_z  = is_gt163(s1_edist_w);
wire s1_sr_z0  = s1_z_zero | s1_pin_z | s1_big_z;
wire [7:0]         s1_sr_w   = (s1_z_zero | (~s1_pin_z & s1_big_z)) ? 8'd192 :
                               s1_pin_z ? 8'd0 : s1_edist_w[7:0];
wire signed [13:0] s1_ewin_w = s1_pin_z ? s1_ez_m108_w : s1_eprod_w;

wire [2:0] s1_pre_need = {od_w.use_c & kc_w.den, od_w.use_b & kb_w.den, od_w.use_a & ka_w.den};
wire       s1_used_ef  = (od_w.use_a & (ka_w.nan | ka_w.inf)) |
                         (od_w.use_b & (kb_w.nan | kb_w.inf)) |
                         (od_w.use_c & (kc_w.nan | kc_w.inf));
wire       s1_sp_valid = od_w.div ? (s1_used_ef | (od_w.use_a & ka_w.zero) | kb_w.zero) :
                         od_w.rsq ? (kb_w.nan | kb_w.inf | kb_w.zero | kb_w.s) :
                                    (s1_used_ef | (s1_p_zero & s1_z_zero));
wire       s1_go_s2_w  = s1_arith_no_ef_q & (s1_pre_need == 3'b000) & ~(s1_p_zero & s1_z_zero);

// ---- Front-end latched working state ----
logic               s_p_f, s_z_f;
logic               p_zero_f, z_zero_f;
logic               pin_z_f;
logic signed [13:0] ex_f, ey_f, ez_f;
logic signed [13:0] e_win_f;
(* maxfan = 24 *) logic [7:0] sr_f;
logic [59:0]        z_s1_q;
logic [5:0]         mz_tz_q;

// Staged front-end special/fast output buffer (also holds NaN operand in F_S1 -> F_SPEC1 -> F_SPEC2)
logic [63:0] f_sp_result;
logic        f_sp_result_we;
logic [31:0] f_sp_fpscr;
logic [11:0] f_sp_set12;
logic        f_sp_fprf_we;
logic [4:0]  f_sp_fprf;
logic        f_sp_cmp;
logic        sp_is_int_q;

// ---- F_SPEC1 -> F_SPEC2 2-stage factored special formatter (3-bit sp_kind_b eliminates 41:1 64-bit mux) ----
localparam logic [2:0] SP_NAN   = 3'd0;
localparam logic [2:0] SP_QNAN  = 3'd1;
localparam logic [2:0] SP_INF   = 3'd2;
localparam logic [2:0] SP_ZERO  = 3'd3;
localparam logic [2:0] SP_IMIN  = 3'd4;
localparam logic [2:0] SP_IMAX  = 3'd5;
localparam logic [2:0] SP_IZERO = 3'd6;

wire        q_sb_eff   = kb_i_q.s ^ od_i_q.sub;
wire        q_s_prod   = ka_i_q.s ^ kc_i_q.s;
wire        q_rn_down  = (fpscr_i_q[1:0] == 2'b11);
wire        q_imz      = (ka_i_q.inf & kc_i_q.zero) | (ka_i_q.zero & kc_i_q.inf);
wire        q_nan_any  = (od_i_q.use_a & ka_i_q.nan)  | (od_i_q.use_b & kb_i_q.nan)  | (od_i_q.use_c & kc_i_q.nan);
wire        q_snan_any = (od_i_q.use_a & ka_i_q.snan) | (od_i_q.use_b & kb_i_q.snan) | (od_i_q.use_c & kc_i_q.snan);
wire [63:0] nan_res_w  = {f_sp_result[63:52], 1'b1, f_sp_result[50:29], od_i_q.sgl ? 29'd0 : f_sp_result[28:0]};

logic [2:0]  sp_kind_b, sp_kind_q;
logic        sp_sign_b, sp_sign_q;
logic [31:0] sp_set_w;
logic        sp_fprf_we_w;
logic [63:0] sp_result2_w;
fcls_t       sp_fcls2_w;

always_comb begin
	logic [2:0] kind;
	logic       sgn;
	kind         = SP_ZERO;
	sgn          = 1'b0;
	sp_set_w     = 32'd0;
	sp_fprf_we_w = 1'b1;

	case (fpu_op_t'(ctl_op_q))
	FPU_ADD, FPU_SUB: begin
		if (q_nan_any) kind = SP_NAN;
		else if (ka_i_q.inf & kb_i_q.inf) begin
			if (ka_i_q.s != q_sb_eff) begin sp_set_w[B_VXISI] = 1'b1; kind = SP_QNAN; end
			else begin kind = SP_INF; sgn = ka_i_q.s; end
		end
		else if (ka_i_q.inf) begin kind = SP_INF; sgn = ka_i_q.s; end
		else if (kb_i_q.inf) begin kind = SP_INF; sgn = q_sb_eff; end
		else begin kind = SP_ZERO; sgn = (ka_i_q.s == q_sb_eff) ? ka_i_q.s : q_rn_down; end
	end
	FPU_MUL: begin
		if (q_nan_any) kind = SP_NAN;
		else if (q_imz) begin sp_set_w[B_VXIMZ] = 1'b1; kind = SP_QNAN; end
		else if (ka_i_q.inf | kc_i_q.inf) begin kind = SP_INF; sgn = q_s_prod; end
		else begin kind = SP_ZERO; sgn = q_s_prod; end
	end
	FPU_MADD, FPU_MSUB, FPU_NMADD, FPU_NMSUB: begin
		if (q_imz) sp_set_w[B_VXIMZ] = 1'b1;
		if (q_nan_any) kind = SP_NAN;
		else if (q_imz) kind = SP_QNAN;
		else if (ka_i_q.inf | kc_i_q.inf) begin
			if (kb_i_q.inf & (q_sb_eff != q_s_prod)) begin sp_set_w[B_VXISI] = 1'b1; kind = SP_QNAN; end
			else begin kind = SP_INF; sgn = q_s_prod; end
		end
		else if (kb_i_q.inf) begin kind = SP_INF; sgn = q_sb_eff; end
		else begin kind = SP_ZERO; sgn = (q_s_prod == q_sb_eff) ? q_s_prod : q_rn_down; end
	end
	FPU_DIV: begin
		sgn = ka_i_q.s ^ kb_i_q.s;
		if (q_nan_any) kind = SP_NAN;
		else if (ka_i_q.inf & kb_i_q.inf) begin sp_set_w[B_VXIDI] = 1'b1; kind = SP_QNAN; end
		else if (ka_i_q.zero & kb_i_q.zero) begin sp_set_w[B_VXZDZ] = 1'b1; kind = SP_QNAN; end
		else if (ka_i_q.inf) kind = SP_INF;
		else if (kb_i_q.inf) kind = SP_ZERO;
		else if (kb_i_q.zero) begin sp_set_w[B_ZX] = 1'b1; kind = SP_INF; end
		else kind = SP_ZERO;
	end
	FPU_RES: begin
		sgn = kb_i_q.s;
		if (q_nan_any) kind = SP_NAN;
		else if (kb_i_q.inf) kind = SP_ZERO;
		else begin sp_set_w[B_ZX] = 1'b1; kind = SP_INF; end
	end
	FPU_RSP: begin
		sgn = kb_i_q.s;
		if (q_nan_any) kind = SP_NAN;
		else if (kb_i_q.inf) kind = SP_INF;
		else kind = SP_ZERO;
	end
	FPU_CTIW, FPU_CTIWZ: begin
		sp_fprf_we_w = 1'b0;
		sgn          = kb_i_q.s;
		if (q_nan_any) begin sp_set_w[B_VXCVI] = 1'b1; kind = SP_IMIN; end
		else if (kb_i_q.inf) begin
			sp_set_w[B_VXCVI] = 1'b1;
			kind = kb_i_q.s ? SP_IMIN : SP_IMAX;
		end
		else kind = SP_IZERO;
	end
	FPU_RSQRTE: begin
		sgn = kb_i_q.s;
		if (q_nan_any) kind = SP_NAN;
		else if (kb_i_q.zero) begin sp_set_w[B_ZX] = 1'b1; kind = SP_INF; end
		else if (kb_i_q.s) begin sp_set_w[B_VXSQRT] = 1'b1; kind = SP_QNAN; end
		else begin kind = SP_ZERO; sgn = 1'b0; end
	end
	default: ;
	endcase

	if (q_snan_any) sp_set_w[B_VXSNAN] = 1'b1;
	sp_kind_b = kind;
	sp_sign_b = sgn ^ od_i_q.neg;

	// F_SPEC2 formats the 64-bit result from registered sp_kind_q / sp_sign_q (1 LUT6 level)
	case (sp_kind_q)
		SP_NAN:   begin sp_result2_w = nan_res_w;                       sp_fcls2_w = FCLS_NAN;  end
		SP_QNAN:  begin sp_result2_w = QNAN;                            sp_fcls2_w = FCLS_NAN;  end
		SP_INF:   begin sp_result2_w = {sp_sign_q, 11'h7FF, 52'd0};     sp_fcls2_w = FCLS_INF;  end
		SP_IMIN:  begin sp_result2_w = 64'hFFF8000080000000;            sp_fcls2_w = FCLS_NAN;  end
		SP_IMAX:  begin sp_result2_w = 64'hFFF800007FFFFFFF;            sp_fcls2_w = FCLS_NAN;  end
		SP_IZERO: begin sp_result2_w = {31'h7FFC0000, sp_sign_q, 32'd0}; sp_fcls2_w = FCLS_NAN; end
		default:  begin sp_result2_w = {sp_sign_q, 63'd0};              sp_fcls2_w = FCLS_ZERO; end
	endcase
end

wire [11:0] sp_set12_w     = p_pack_set12(sp_set_w);
wire        sp_suppress2_w = ((|f_sp_set12[7:0]) & fpscr_i_q[B_VE]) | (f_sp_set12[9] & fpscr_i_q[B_ZE]);
wire        sp_fprf_we2_w  = ~sp_is_int_q & ~sp_suppress2_w;
wire [4:0]  sp_fprf2_w     = fprf_from_fcls(sp_fcls2_w, sp_sign_q);
wire        _unused_sp_fwe = sp_fprf_we_w;

// ---- Compact radix-{4,1} denormal input pre-normalizer + pure-registered-select shr_mz_fine7 ----
logic [2:0]         pre_mask_q;
logic [1:0]         pre_sel_q;
logic [52:0]        pre_sh_q;
logic signed [13:0] pre_exp_q;
logic signed [13:0] pre_ez_m108_q;
logic [7:0]         pre_edist_lo_q;
logic               pre_pin_z_q;
logic               pre_big_z_q;
wire [1:0]                  pre_next_sel = pre_mask_q[0] ? 2'd0 : pre_mask_q[1] ? 2'd1 : 2'd2;
wire [52:0]  pre_ld_w     = (pre_next_sel == 2'd0) ? mx : (pre_next_sel == 2'd1) ? mz : my;

wire [7:0]         pre_sr_w   = (z_zero_f | (~pre_pin_z_q & pre_big_z_q)) ? 8'd192 :
                                pre_pin_z_q ? 8'd0 : pre_edist_lo_q;
wire signed [13:0] pre_ewin_w = pre_pin_z_q ? pre_ez_m108_q : e_win_f;

// Pure registered shift selects (F_IDLE pre-shifts normal non-zero algn_only; F_S1 shifts FMA; F_PRE_GO2 shifts denormals)
wire        z_use_idle  = (fstate == F_IDLE);
wire        z_use_pre   = (fstate == F_PRE_GO2);
wire        b_nze_in_w  = |b[62:52];
wire        a_nze_in_w  = |a[62:52];
wire [2:0]  sh_add3_in  = a[54:52] - b[54:52];
wire [52:0] zfine_src_w = z_use_idle ? {b_nze_in_w, b[51:0]} : mz;
logic [2:0] z_sh3_0, z_sh3_1, z_sh3_2, z_sh3_3;
always_comb begin
	logic [2:0] sh3;
	sh3 = z_use_idle ? sh_add3_in : (z_use_pre ? pre_edist_lo_q[2:0] : edist_s1_q[2:0]);
	z_sh3_0 = sh3;
	z_sh3_1 = sh3;
	z_sh3_2 = sh3;
	z_sh3_3 = sh3;
end
wire [59:0] zfine_g0 = shr_mz_fine7(zfine_src_w, z_sh3_0);
wire [59:0] zfine_g1 = shr_mz_fine7(zfine_src_w, z_sh3_1);
wire [59:0] zfine_g2 = shr_mz_fine7(zfine_src_w, z_sh3_2);
wire [59:0] zfine_g3 = shr_mz_fine7(zfine_src_w, z_sh3_3);
wire [59:0] zfine_shared_w = {zfine_g3[59:45], zfine_g2[44:30], zfine_g1[29:15], zfine_g0[14:0]};
wire [5:0]  tzc_shared_w   = tzc53_fn(zfine_src_w);

// Locally duplicated 2-LUT state FFs for 1-LUT6 Front-to-Back handoff & output D-mux
// f_s1_fast_add_q latches unconditionally while fstate==F_IDLE, severing req_valid/ex_fpu_cq_fire_raw!
(* preserve, dont_merge *) logic f_s1_fast_add_q;
wire                    f_is_s1_add_q = (fstate == F_S1) & f_s1_fast_add_q;
(* maxfan = 24 *) logic f_is_s2_add_q;
(* maxfan = 24 *) logic f_is_s2_mul_q;
logic                   f_is_div_end_q;
(* maxfan = 32 *) logic b_is_idle_q;
(* maxfan = 32 *) logic b_is_pack_q;
(* maxfan = 24 *) logic b_is_rnd_fast_q;
(* maxfan = 24 *) logic out_v_dup_q;

// ---- F_S1 (algn_only fast bypass) / F_S2 partial product sum & coarse alignment ----
wire [78:0] p_csa_a    = {pp_hh, pp_ll[53:27]};
wire [52:0] p_csa_s    = p_csa_a[52:0] ^ pp_lh ^ pp_hl;
wire [52:0] p_csa_cy   = (p_csa_a[52:0] & pp_lh) | (p_csa_a[52:0] & pp_hl) | (pp_lh & pp_hl);
wire [78:0] p_opx      = {p_csa_a[78:53], p_csa_s};
wire [78:0] p_opy      = {25'd0, p_csa_cy, 1'b0};
wire [40:0] p_lo41     = {1'b0, p_opx[39:0]} + {1'b0, p_opy[39:0]};
wire [38:0] p_hi39_c0  = p_opx[78:40] + p_opy[78:40];
wire [39:0] p_hi39_c1r = {p_opx[78:40], 1'b1} + {p_opy[78:40], 1'b1};
wire [78:0] p_hi_sum_w = {p_lo41[40] ? p_hi39_c1r[39:1] : p_hi39_c0, p_lo41[39:0]};
wire [78:0] p_hi79_s2  = p_zero_f      ? 79'd0 :
                         f_is_s1_add_q ? {1'b0, mx, 25'd0} : p_hi_sum_w;

logic [83:0]  algn_mid84;
logic [160:0] zal_s2_w;
always_comb begin
	logic [160:0] pad161;
	if (pin_z_f) begin
		algn_mid84 = {mz, 31'd0};
	end
	else begin
		case (sr_f[4:3])
			2'd0:    algn_mid84 = {z_s1_q, 24'd0};
			2'd1:    algn_mid84 = {8'd0,  z_s1_q, 16'd0};
			2'd2:    algn_mid84 = {16'd0, z_s1_q, 8'd0};
			default: algn_mid84 = {24'd0, z_s1_q};
		endcase
	end
	pad161 = {algn_mid84, 77'd0};
	case (sr_f[7:5])
		3'd0:    zal_s2_w = pad161;
		3'd1:    zal_s2_w = {32'd0,  pad161[160:32]};
		3'd2:    zal_s2_w = {64'd0,  pad161[160:64]};
		3'd3:    zal_s2_w = {96'd0,  pad161[160:96]};
		3'd4:    zal_s2_w = {128'd0, pad161[160:128]};
		3'd5:    zal_s2_w = {160'd0, pad161[160]};
		default: zal_s2_w = 161'd0;
	endcase
end
wire        eff_sub_s2  = s_p_f ^ s_z_f;
wire        zst_s2_w    = ~z_zero_f & ({1'b0, sr_f} > (9'd108 + {3'd0, mz_tz_q}));
wire [26:0] p_lo27_s2   = (p_zero_f | f_is_s1_add_q) ? 27'd0 : pp_ll[26:0];
wire [26:0] rhs_lo27_s2 = zal_s2_w[26:0] ^ {27{eff_sub_s2}};
wire [27:0] a0_s2_w     = {1'b0, p_lo27_s2} + {1'b0, rhs_lo27_s2} + {27'd0, eff_sub_s2 & ~zst_s2_w};

// ---- Single-step radix-4 restoring divider (mux-free d_quo shift register + staged F_DIV0->F_DIV1 init) ----
logic [52:0] d_rem;
logic [56:0] d_quo;
logic [54:0] d_three;
logic [4:0]  d_cnt;
logic        d_init_lt_q;

wire [53:0] d_sub0_w   = {1'b0, mx} - {1'b0, mz};
wire [55:0] d_r4       = {1'b0, d_rem, 2'b00};
wire [55:0] d_t1       = d_r4 - {3'd0, mz};
wire [55:0] d_t2       = {({1'b0, d_rem, 1'b0} - {2'd0, mz}), 1'b0};
wire [55:0] d_t3       = d_r4 - {1'b0, d_three};
wire [1:0]  d_digit    = {~d_t2[55], ~d_t2[55] ? ~d_t3[55] : ~d_t1[55]};
wire [52:0] d_hi_w     = d_t3[55] ? d_t2[52:0] : d_t3[52:0];
wire [52:0] d_lo_w     = d_t1[55] ? d_r4[52:0] : d_t1[52:0];
wire [52:0] d_next     = d_t2[55] ? d_lo_w : d_hi_w;
wire [56:0] d_quo_next = {d_quo[54:0], d_digit};
wire d_rnz_lo = (|d_rem[26:21]) | (|d_rem[20:15]) | (|d_rem[14:9])  | (|d_rem[8:3])   | (|d_rem[2:0]);
wire d_rnz_hi = (|d_rem[52:47]) | (|d_rem[46:41]) | (|d_rem[40:35]) | (|d_rem[34:29]) | (|d_rem[28:27]);

// ---- Reciprocal square root estimate (F_RSQ -> f_sp_* -> F_OUT_WAIT) ----
wire signed [13:0] rsq_top     = ez_f + 14'sd52;
wire signed [13:0] rsq_half    = rsq_top >>> 1;
wire signed [13:0] rsq_exp     = -rsq_half - 14'sd1;
wire [10:0]        rsq_bexp    = rsq_exp[10:0] + 11'd1023;
wire [63:0]        rsq_res_w      = {1'b0, rsq_bexp, rsqrte_table({rsq_top[0], mz[51:48]}), 45'd0};
wire               f_is_rsq_w     = (fstate == F_RSQ);
wire [31:0]        sp_rsq_fpscr_w = fast_fpscr_update(
	fpscr_i_q, fpscr_old_vx_q, fpscr_old_fex_nove_q,
	f_is_rsq_w ? 12'd0    : f_sp_set12,
	1'b1, 1'b0, 1'b0,
	f_is_rsq_w ? 1'b1     : sp_fprf_we2_w,
	f_is_rsq_w ? 5'b00100 : sp_fprf2_w
);

// ---- Back-end working registers ----
logic                       sgl_q, int_q, neg_q;
logic [1:0]                 rn_q;
logic [31:0]                fpscr_q;
logic                       b_old_vx_q, b_old_fex_nove_q;
logic                       s_p, s_z;
(* maxfan = 24 *) logic     eff_sub_q;
logic [26:0]                a1_b0_q;
logic                       a1_c0_q;
logic [78:0]                p_hi79_q;
logic [134:0]               zal_rhs_hi_q;
logic                       zal_hi_nz_q;
logic                       zst;
logic [7:0]                 sr;
logic signed [13:0]         e_top_base_q;
logic [11:0]                ebias_n_q, ebias_n1_q;
logic [6:0]                 ip0_base_q, ls0_base_q;
logic [4:0]                 und0_base_q;
logic [8:0]                 thr_tiny0_q;
logic [8:0]                 thr_ovf00_q, thr_ovf01_q;

logic [161:0]               r_q;
(* maxfan = 32 *) logic     add_need_comp_q;
logic                       r_sign;
logic                       r_sticky;
(* maxfan = 32 *) logic [7:0] lz_q;
(* maxfan = 24 *) logic [5:0] lz_sh_q;
logic                       rzero_q;

// ---- B_ADD1 -> B_ADD2: <= 21-bit carry-select / parallel-increment hardware carry chains ----
wire         eff_sub    = eff_sub_q;
wire [82:0]  add_p83    = {4'd0, p_hi79_q};
wire [22:0]  a1_s0_raw  = {1'b0, add_p83[20:0], 1'b1} + {1'b0, zal_rhs_hi_q[20:0], a1_c0_q};
wire [20:0]  a1_s0      = a1_s0_raw[21:1];
wire         a1_c21     = a1_s0_raw[22];

wire [21:0]  a1_s1_c0   = {1'b0, add_p83[41:21]} + {1'b0, zal_rhs_hi_q[41:21]};
wire [22:0]  a1_s1_c1   = {1'b0, add_p83[41:21], 1'b1} + {1'b0, zal_rhs_hi_q[41:21], 1'b1};
wire [20:0]  a1_s1      = a1_c21 ? a1_s1_c1[21:1] : a1_s1_c0[20:0];
wire         a1_c42     = a1_c21 ? a1_s1_c1[22]   : a1_s1_c0[21];

wire [21:0]  a1_s2_c0   = {1'b0, add_p83[62:42]} + {1'b0, zal_rhs_hi_q[62:42]};
wire [22:0]  a1_s2_c1   = {1'b0, add_p83[62:42], 1'b1} + {1'b0, zal_rhs_hi_q[62:42], 1'b1};
wire [20:0]  a1_s2      = a1_c42 ? a1_s2_c1[21:1] : a1_s2_c0[20:0];
wire         a1_c63     = a1_c42 ? a1_s2_c1[22]   : a1_s2_c0[21];

wire [20:0]  a1_s3_c0   = {1'b0, add_p83[82:63]} + {1'b0, zal_rhs_hi_q[82:63]};
wire [21:0]  a1_s3_c1   = {1'b0, add_p83[82:63], 1'b1} + {1'b0, zal_rhs_hi_q[82:63], 1'b1};
wire [19:0]  a1_s3      = a1_c63 ? a1_s3_c1[20:1] : a1_s3_c0[19:0];
wire         a1_c110    = a1_c63 ? a1_s3_c1[21]   : a1_s3_c0[20];
wire [41:0]  a1_lo42    = {a1_s1, a1_s0};
wire [40:0]  a1_mid41   = {a1_s3, a1_s2};
wire         a1_top_c26 = &zal_rhs_hi_q[108:83];
wire [25:0]  a1_top_lo  = zal_rhs_hi_q[108:83]  + 26'd1;
wire [25:0]  a1_top_hi  = zal_rhs_hi_q[134:109] + 26'd1;
wire [51:0]  a1_hi_p1   = {a1_top_c26 ? a1_top_hi : zal_rhs_hi_q[134:109], a1_top_lo};
wire [161:0] raw162_w   = {
	a1_c110 ? a1_hi_p1 : zal_rhs_hi_q[134:83],
	a1_mid41,
	a1_lo42,
	a1_b0_q
};
wire add_need_comp_w = eff_sub & (zal_hi_nz_q | ~a1_c110);

wire         c2_z0  = (r_q[40:21]   == 20'd0) & (r_q[20:0]   == 21'd0);
wire         c2_z1  = (r_q[81:62]   == 20'd0) & (r_q[61:41]  == 21'd0);
wire         c2_z2  = (r_q[121:102] == 20'd0) & (r_q[101:82] == 20'd0);
wire [40:0]  c2_p0  = ~r_q[40:0]    + 41'd1;
wire [40:0]  c2_p1  = ~r_q[81:41]   + 41'd1;
wire [39:0]  c2_p2  = ~r_q[121:82]  + 40'd1;
wire [39:0]  c2_p3  = ~r_q[161:122] + 40'd1;
wire [161:0] comp162_w = {
	(c2_z0 & c2_z1 & c2_z2) ? c2_p3 : ~r_q[161:122],
	(c2_z0 & c2_z1)         ? c2_p2 : ~r_q[121:82],
	c2_z0                   ? c2_p1 : ~r_q[81:41],
	c2_p0
};

wire [7:0] add_plz      = p_hi79_q[78] ? 8'd55 : 8'd56;
wire [7:0] add_lz_eff   = (sr < add_plz) ? sr : add_plz;
wire       sub_z_big    = (sr <= (add_plz - 8'd2));
wire       sub_p_big    = (sr >= (add_plz + 8'd2));
wire [7:0] sub_lz       = sub_z_big ? (sr + 8'd1) : (add_plz + 8'd1);
wire       b1_skip_add2 = ~eff_sub | sub_p_big;

// ---- B_LZC1 -> B_LZC2: compact 14-FF 2-group 108-bit LZC (eliminates 135:1 mux restructuring) ----
logic       lzc_hi_v_q, lzc_lo_v_q;
logic [5:0] lzc_hi6_q,  lzc_lo6_q;
logic       lzc_hi_v_w, lzc_lo_v_w;
logic [5:0] lzc_hi6_w,  lzc_lo6_w;

always_comb begin
	logic [111:0] pad112;
	logic [6:0]   nz;
	logic [3:0]   g [0:6];
	pad112 = {r_q[107:0], 4'hF};
	for (int k = 0; k < 7; k++)
		g[k] = lzc16_fn(pad112[111 - 16*k -: 16]);
	for (int k = 0; k < 6; k++)
		nz[k] = |r_q[107 - 16*k -: 16];
	nz[6] = |r_q[11:0];

	lzc_hi_v_w = |nz[3:0];
	lzc_hi6_w  = nz[0] ? {2'd0, g[0]} : nz[1] ? {2'd1, g[1]} : nz[2] ? {2'd2, g[2]} : {2'd3, g[3]};
	lzc_lo_v_w = |nz[6:4];
	lzc_lo6_w  = nz[4] ? {2'd0, g[4]} : nz[5] ? {2'd1, g[5]} : {2'd2, g[6]};
end

wire       lzc_any_w  = lzc_hi_v_q | lzc_lo_v_q;
wire [6:0] lzc_raw7_w = lzc_hi_v_q ? {1'b0, lzc_hi6_q} : {1'b1, lzc_lo6_q};
wire [7:0] lzc_fin_w  = lzc_any_w  ? (8'd54 + {1'b0, lzc_raw7_w}) : 8'd162;

// ---- B_NORM: 3-stage Radix-4 (1-LUT6/stage, B_LZC2 pre-shifts <<64/<<128) barrel normalizer + carry-free sticky ----
logic [64:0] norm_top65_w;
logic        r_st_below_w;
logic [1:0]  r_st_mask2_w;
always_comb begin
	logic [127:0] sa;
	logic [79:0]  sb;
	logic [67:0]  sc;
	logic         lz_lo_nz;
	logic [3:0]   top_idx_lo;
	logic [2:0]   top_idx_hi;
	logic [5:0]   blk_nz;
	logic [15:0]  blk16, mask16, masked16;
	logic         norm_st_below_w;

	sa = r_q[161:34];

	case (lz_sh_q[5:4])
		2'd0:    sb = sa[127:48];
		2'd1:    sb = sa[111:32];
		2'd2:    sb = sa[95:16];
		default: sb = sa[79:0];
	endcase

	case (lz_sh_q[3:2])
		2'd0:    sc = sb[79:12];
		2'd1:    sc = sb[75:8];
		2'd2:    sc = sb[71:4];
		default: sc = sb[67:0];
	endcase

	case (lz_sh_q[1:0])
		2'd0:    norm_top65_w = sc[67:3];
		2'd1:    norm_top65_w = sc[66:2];
		2'd2:    norm_top65_w = sc[65:1];
		default: norm_top65_w = sc[64:0];
	endcase

	// lz_sh_q <= 63 -> (96 - lz_sh_q) is always in [33..96]; low 4 & upper 3 bits each fit in 1 LUT6
	lz_lo_nz   = |lz_sh_q[3:0];
	top_idx_lo = 4'd0 - lz_sh_q[3:0];
	top_idx_hi = 3'd6 - {1'b0, lz_sh_q[5:4]} - {2'd0, lz_lo_nz};
	for (int k = 0; k < 6; k++)
		blk_nz[k] = |r_q[16*k +: 16];
	case (top_idx_hi)
		3'd0:    begin norm_st_below_w = 1'b0;         blk16 = r_q[15:0];        end
		3'd1:    begin norm_st_below_w = blk_nz[0];    blk16 = r_q[31:16];       end
		3'd2:    begin norm_st_below_w = |blk_nz[1:0]; blk16 = r_q[47:32];       end
		3'd3:    begin norm_st_below_w = |blk_nz[2:0]; blk16 = r_q[63:48];       end
		3'd4:    begin norm_st_below_w = |blk_nz[3:0]; blk16 = r_q[79:64];       end
		3'd5:    begin norm_st_below_w = |blk_nz[4:0]; blk16 = r_q[95:80];       end
		default: begin norm_st_below_w = |blk_nz[5:0]; blk16 = {15'd0, r_q[96]}; end
	endcase
	mask16       = 16'hFFFF >> (~top_idx_lo);
	masked16     = blk16 & mask16;
	r_st_below_w = r_sticky | norm_st_below_w;
	r_st_mask2_w = {|masked16[15:8], |masked16[7:0]};
end

wire               ue_b      = fpscr_q[B_UE];
wire               oe_b      = fpscr_q[B_OE];
wire               n_fix_bn   = ~norm_top65_w[64];
wire [8:0]         lz_f0      = {1'b0, lz_q};
wire [8:0]         lz9_p1_w   = {1'b0, lz_q} + 9'd1;
wire [8:0]         lz_f1      = lz9_p1_w;
wire signed [13:0] top_adj_f0 = e_top_base_q - $signed({5'd0, lz_f0});
wire signed [13:0] top_adj_f1 = e_top_base_q - $signed({5'd0, lz_f1});
wire               n_tiny_f0  = (lz_f0 >= thr_tiny0_q);
wire               n_tiny_f1  = (lz_f1 >= thr_tiny0_q);
wire               n_tiny_w   = n_fix_bn ? n_tiny_f1 : n_tiny_f0;
wire               n_tiny_p1  = n_tiny_f1;
wire [4:0]         n_und_f0   = und0_base_q + lz_f0[4:0];
wire [4:0]         n_und_f1   = und0_base_q + lz_f1[4:0];
wire [6:0]         n_ip_f0    = ip0_base_q  + lz_f0[6:0];
wire [6:0]         n_ip_f1    = ip0_base_q  + lz_f1[6:0];
wire [6:0]         n_ls_f0    = ls0_base_q  + lz_f0[6:0];
wire [6:0]         n_ls_f1    = ls0_base_q  + lz_f1[6:0];
wire               n_lcap_f0  = sgl_q ? (top_adj_f0 < -14'sd151) : (top_adj_f0 < -14'sd1076);
wire               n_lcap_f1  = sgl_q ? (top_adj_f1 < -14'sd151) : (top_adj_f1 < -14'sd1076);
wire               n_tcap_f0  = sgl_q ? (top_adj_f0 < -14'sd150) : (top_adj_f0 < -14'sd1046);
wire               n_tcap_f1  = sgl_q ? (top_adj_f1 < -14'sd150) : (top_adj_f1 < -14'sd1046);

wire [6:0] n_l_f0  = int_q ? ((top_adj_f0 > 14'sd63) ? 7'd0 : (top_adj_f0 < -14'sd2) ? 7'd65 : n_ip_f0)
                   : (n_tiny_f0 & ~ue_b) ? (n_lcap_f0 ? 7'd65 : n_ls_f0)
                   : (sgl_q ? 7'd40 : 7'd11);
wire [6:0] n_l_f1  = int_q ? ((top_adj_f1 > 14'sd63) ? 7'd0 : (top_adj_f1 < -14'sd2) ? 7'd65 : n_ip_f1)
                   : (n_tiny_f1 & ~ue_b) ? (n_lcap_f1 ? 7'd65 : n_ls_f1)
                   : (sgl_q ? 7'd40 : 7'd11);
wire [4:0] n_tc_f0 = (~int_q & n_tiny_f0 & ~ue_b) ? (n_tcap_f0 ? 5'd24 : n_und_f0) : 5'd0;
wire [4:0] n_tc_f1 = (~int_q & n_tiny_f1 & ~ue_b) ? (n_tcap_f1 ? 5'd24 : n_und_f1) : 5'd0;
wire [6:0] n_l_w   = n_fix_bn ? n_l_f1  : n_l_f0;
wire [4:0] n_tc_w  = n_fix_bn ? n_tc_f1 : n_tc_f0;

/* synthesis translate_off */
wire [8:0]         sim_lz_adj9 = n_fix_bn ? lz9_p1_w : lz_f0;
wire signed [13:0] sim_top_adj = e_top_base_q - $signed({5'd0, sim_lz_adj9});
wire [4:0]         sim_n_und   = und0_base_q + sim_lz_adj9[4:0];
wire [6:0]         sim_n_ip    = ip0_base_q  + sim_lz_adj9[6:0];
wire [6:0]         sim_n_ls    = ls0_base_q  + sim_lz_adj9[6:0];
wire               sim_n_lcap  = sgl_q ? (sim_top_adj < -14'sd151) : (sim_top_adj < -14'sd1076);
wire               sim_n_tcap  = sgl_q ? (sim_top_adj < -14'sd150) : (sim_top_adj < -14'sd1046);
wire [6:0]         sim_n_l     = int_q ? ((sim_top_adj > 14'sd63) ? 7'd0 : (sim_top_adj < -14'sd2) ? 7'd65 : sim_n_ip)
                               : (n_tiny_w & ~ue_b) ? (sim_n_lcap ? 7'd65 : sim_n_ls)
                               : (sgl_q ? 7'd40 : 7'd11);
wire [4:0]         sim_n_tc    = (~int_q & n_tiny_w & ~ue_b) ? (sim_n_tcap ? 5'd24 : sim_n_und) : 5'd0;
always_ff @(posedge clk) begin
	if (~reset & (bstate == B_NORM) & ((n_l_w != sim_n_l) | (n_tc_w != sim_n_tc)))
		$fatal(1, "ppc604_fpu_wrap: B_NORM n_l_w/n_tc_w cofactor mismatch");
end
/* synthesis translate_on */

wire [11:0] bn_c0_f0    = ebias_n_q  - {3'd0, lz_f0};
wire [11:0] bn_c0_f1    = ebias_n_q  - {3'd0, lz_f1};
wire [11:0] bn_c1_f0    = ebias_n1_q - {3'd0, lz_f0};
wire [11:0] bn_c1_f1    = bn_c0_f0;
wire        n_ovf_c0_f0 = (lz_f0 < thr_ovf00_q);
wire        n_ovf_c0_f1 = (lz_f1 < thr_ovf00_q);
wire        n_ovf_c1_f0 = (lz_f0 < thr_ovf01_q);
wire        n_ovf_c1_f1 = (lz_f1 < thr_ovf01_q);
wire        n_ovf_c0_w  = n_fix_bn ? n_ovf_c0_f1 : n_ovf_c0_f0;
wire        n_ovf_c1_w  = n_fix_bn ? n_ovf_c1_f1 : n_ovf_c1_f0;
wire        do_ue_f0    = ~int_q & n_tiny_f0 & ue_b;
wire        do_ue_f1    = ~int_q & n_tiny_f1 & ue_b;
wire [5:0]  step6_b     = sgl_q ? 6'd3 : 6'd24;

wire [5:0] c0_hi_u_f0 = bn_c0_f0[11:6] + step6_b;
wire [5:0] c0_hi_o_f0 = bn_c0_f0[11:6] - step6_b;
wire [5:0] c0_hi_u_f1 = bn_c0_f1[11:6] + step6_b;
wire [5:0] c0_hi_o_f1 = bn_c0_f1[11:6] - step6_b;
wire [5:0] c1_hi_u_f0 = bn_c1_f0[11:6] + step6_b;
wire [5:0] c1_hi_o_f0 = bn_c1_f0[11:6] - step6_b;

wire [10:0] n_bexp_c0_f0 = mux_b12_bexp(bn_c0_f0[5:0], bn_c0_f0[11:6], c0_hi_u_f0, c0_hi_o_f0, do_ue_f0, n_ovf_c0_f0 & oe_b);
wire [10:0] n_bexp_c0_f1 = mux_b12_bexp(bn_c0_f1[5:0], bn_c0_f1[11:6], c0_hi_u_f1, c0_hi_o_f1, do_ue_f1, n_ovf_c0_f1 & oe_b);
wire [10:0] n_bexp_c1_f0 = mux_b12_bexp(bn_c1_f0[5:0], bn_c1_f0[11:6], c1_hi_u_f0, c1_hi_o_f0, do_ue_f0, n_ovf_c1_f0 & oe_b);
wire [10:0] n_bexp_c1_f1 = mux_b12_bexp(bn_c1_f1[5:0], bn_c1_f1[11:6], c0_hi_u_f0, c0_hi_o_f0, do_ue_f1, n_ovf_c1_f1 & oe_b);
wire [10:0] n_bexp_c0_w  = n_fix_bn ? n_bexp_c0_f1 : n_bexp_c0_f0;
wire [10:0] n_bexp_c1_w  = n_fix_bn ? n_bexp_c1_f1 : n_bexp_c1_f0;

// Single localized norm_top65_q bank next to r_q; 2-way pre-selected c0/c1 exponents in B_NORM
logic [64:0] norm_top65_q;
logic        r_st_below_q;
logic [1:0]  r_st_mask2_q;
logic        tiny_bn_q;
logic        fast_done_bn_q;
logic [6:0]  l_bn_q;
logic [4:0]  tc_bn_q;
logic [10:0] bexp_c0_q, bexp_c1_q;
logic        ovf_c0_q,  ovf_c1_q;

// ---- B_RND (carry-select 1-LUT6 normal round+pack -> out_*) / B_SH1 -> B_SH2 / B_RND_SH ----
wire n_fix_0 = ~norm_top65_q[64];
wire n_fix_1 = ~norm_top65_q[64];
wire n_fix_2 = ~norm_top65_q[64];
wire n_fix_3 = ~norm_top65_q[64];

wire [63:0] norm_w64 = {
	n_fix_1 ? norm_top65_q[63:32] : norm_top65_q[64:33],
	n_fix_0 ? norm_top65_q[31:0]  : norm_top65_q[32:1]
};
wire tiny_sel   = tiny_bn_q;
wire need_sh_w  = ~fast_done_bn_q;
wire r_st_pre_q = r_st_below_q | (|r_st_mask2_q);

wire st_low9_or  = |norm_top65_q[9:1];
wire st_mid28_or = |norm_top65_q[38:11];
wire st_hi_norm  = norm_top65_q[0] | st_low9_or |
                   (~n_fix_3 & norm_top65_q[10]) |
                   (sgl_q & (norm_top65_q[10] | st_mid28_or | (~n_fix_3 & norm_top65_q[39])));

wire k_lsb_norm = sgl_q ? norm_w64[40] : norm_w64[11];
wire rb_norm_w  = sgl_q ? norm_w64[39] : norm_w64[10];
wire sk_norm_w  = r_st_pre_q | st_hi_norm;
wire inx_norm   = rb_norm_w | sk_norm_w;

function automatic logic eval_rnd_up(
	input logic [1:0] rn,
	input logic       s,
	input logic       rb,
	input logic       sk,
	input logic       lsb
);
	begin
		case (rn)
			2'b00:   eval_rnd_up = rb & (sk | lsb);
			2'b01:   eval_rnd_up = 1'b0;
			2'b10:   eval_rnd_up = (rb | sk) & ~s;
			default: eval_rnd_up = (rb | sk) & s;
		endcase
	end
endfunction

// 5 parallel 6-input LUT copies split the 120-FF fanout across out_result/out_fpscr/out_set12/out_fprf
wire rnd_up_n0 = eval_rnd_up(rn_q, r_sign, rb_norm_w, sk_norm_w, k_lsb_norm);
wire rnd_up_n1 = eval_rnd_up(rn_q, r_sign, rb_norm_w, sk_norm_w, k_lsb_norm);
wire rnd_up_n2 = eval_rnd_up(rn_q, r_sign, rb_norm_w, sk_norm_w, k_lsb_norm);
wire rnd_up_n3 = eval_rnd_up(rn_q, r_sign, rb_norm_w, sk_norm_w, k_lsb_norm);
wire rnd_up_n4 = eval_rnd_up(rn_q, r_sign, rb_norm_w, sk_norm_w, k_lsb_norm);

function automatic logic [63:0] fmt_norm_res_only(
	input logic        is_rzero,
	input logic        is_sgl,
	input logic        is_oe,
	input logic        to_inf,
	input logic        res_s_norm,
	input logic        res_s_zero,
	input logic [10:0] bexp,
	input logic [51:0] frac,
	input logic        ovf
);
	begin
		if (is_rzero) begin
			fmt_norm_res_only = {res_s_zero, 63'd0};
		end
		else if (ovf & ~is_oe) begin
			if (to_inf)
				fmt_norm_res_only = {res_s_norm, 11'h7FF, 52'd0};
			else
				fmt_norm_res_only = is_sgl ? {res_s_norm, 63'h47EFFFFFE0000000} : {res_s_norm, 63'h7FEFFFFFFFFFFFFF};
		end
		else begin
			fmt_norm_res_only = {res_s_norm, bexp, frac};
		end
	end
endfunction

function automatic logic [4:0] fmt_norm_fprf_only(
	input logic is_rzero,
	input logic is_oe,
	input logic to_inf,
	input logic res_s_norm,
	input logic res_s_zero,
	input logic ovf,
	input logic emax,
	input logic ezero,
	input logic fzero
);
	logic s_eff, em, ez, fz;
	begin
		s_eff = is_rzero ? res_s_zero : res_s_norm;
		em    = 1'b0;
		ez    = 1'b0;
		fz    = 1'b0;
		if (is_rzero) begin
			ez = 1'b1; fz = 1'b1;
		end
		else if (ovf & ~is_oe) begin
			if (to_inf) begin em = 1'b1; fz = 1'b1; end
		end
		else begin
			em = emax; ez = ezero; fz = fzero;
		end
		fmt_norm_fprf_only = fprf_from_parts(s_eff, em, ez, fz, 1'b0);
	end
endfunction

wire p_to_inf    = (rn_q == 2'b00) | ((rn_q == 2'b10) & ~r_sign) | ((rn_q == 2'b11) & r_sign);
wire res_s_norm  = r_sign ^ neg_q;
wire res_s_zero  = (fpscr_q[1:0] == 2'b11) ^ neg_q;

// Pre-evaluate emax/ezero directly on registered bexp_c0/c1_q in parallel with 3-LUT6 fraction trees
wire emax_c0 = (bexp_c0_q == 11'h7FF), ezero_c0 = (bexp_c0_q == 11'd0);
wire emax_c1 = (bexp_c1_q == 11'h7FF), ezero_c1 = (bexp_c1_q == 11'd0);

wire d_all1_mid = (&norm_top65_q[63:58]) & (&norm_top65_q[57:52]) & (&norm_top65_q[51:46]) &
                  (&norm_top65_q[45:40]) & (&norm_top65_q[39:34]) & (&norm_top65_q[33:28]) &
                  (&norm_top65_q[27:22]) & (&norm_top65_q[21:16]) & (&norm_top65_q[15:12]);
wire s_all1_mid = (&norm_top65_q[63:58]) & (&norm_top65_q[57:52]) & (&norm_top65_q[51:46]) & (&norm_top65_q[45:41]);
wire s_nz_mid   = (|norm_top65_q[62:57]) | (|norm_top65_q[56:51]) | (|norm_top65_q[50:45]) | (|norm_top65_q[44:41]);
wire d_nz_lo    = (|norm_top65_q[40:35]) | (|norm_top65_q[34:29]) | (|norm_top65_q[28:23]) |
                  (|norm_top65_q[22:17]) | (|norm_top65_q[16:12]);
wire s_all0_mid = ~s_nz_mid;
wire d_all0_mid = ~s_nz_mid & ~d_nz_lo;

wire [51:0] frac_u0  = sgl_q ? {norm_w64[62:40], 29'd0} : norm_w64[62:11];
wire        ovf_u0   = ovf_c0_q;
wire        fz_u0    = sgl_q ? (s_all0_mid & (n_fix_2 ? ~norm_top65_q[40] : ~norm_top65_q[63]))
                             : (d_all0_mid & (n_fix_2 ? ~norm_top65_q[11] : ~norm_top65_q[63]));

// Shared 23-bit upper fraction incrementer across single-precision [62:40] and double-precision [62:40]
wire [29:0] d_inc_lo  = {1'b0, norm_w64[39:11]} + 30'd1;
wire [22:0] inc_hi23  = norm_w64[62:40] + 23'd1;
wire        d_c1      = d_all1_mid & (n_fix_2 ? norm_top65_q[11] : ~n_fix_2);
wire [51:0] d_frac_u1 = d_c1 ? 52'd0 : {d_inc_lo[29] ? inc_hi23 : norm_w64[62:40], d_inc_lo[28:0]};
wire        s_c1      = s_all1_mid & (n_fix_2 ? norm_top65_q[40] : ~n_fix_2);
wire [22:0] s_frac_u1 = s_c1 ? 23'd0 : inc_hi23;
wire        carry_u1  = sgl_q ? s_c1 : d_c1;
wire [51:0] frac_u1   = sgl_q ? {s_frac_u1, 29'd0} : d_frac_u1;
wire        ovf_u1    = carry_u1 ? ovf_c1_q : ovf_c0_q;

wire [4:0] fprf_u0    = fmt_norm_fprf_only(rzero_q, oe_b, p_to_inf, res_s_norm, res_s_zero,
                                           ovf_c0_q, emax_c0, ezero_c0, fz_u0);
wire [4:0] fprf_u1_c0 = fmt_norm_fprf_only(rzero_q, oe_b, p_to_inf, res_s_norm, res_s_zero,
                                           ovf_c0_q, emax_c0, ezero_c0, 1'b0);
wire [4:0] fprf_u1_c1 = fmt_norm_fprf_only(rzero_q, oe_b, p_to_inf, res_s_norm, res_s_zero,
                                           ovf_c1_q, emax_c1, ezero_c1, 1'b1);
wire [4:0] fprf_u1    = carry_u1 ? fprf_u1_c1 : fprf_u1_c0;

wire        rnd_ovf_w   = rnd_up_n2 ? ovf_u1 : ovf_u0;
wire [10:0] bexp_rnd_w  = (rnd_up_n2 & carry_u1) ? bexp_c1_q : bexp_c0_q;
wire [51:0] frac_rnd_w  = {
	rnd_up_n1 ? frac_u1[51:26] : frac_u0[51:26],
	rnd_up_n0 ? frac_u1[25:0]  : frac_u0[25:0]
};
wire [63:0] res_rnd_w   = fmt_norm_res_only(rzero_q, sgl_q, oe_b, p_to_inf, res_s_norm, res_s_zero,
                                            bexp_rnd_w, frac_rnd_w, rnd_ovf_w);
wire        rnd_fr_w       = ~rzero_q & rnd_up_n3;
wire        rnd_fi_w       = ~rzero_q & (inx_norm | (rnd_ovf_w & ~oe_b));
wire        rnd_ux_w       = ~rzero_q & ~int_q & tiny_sel & (ue_b | rnd_fi_w);
wire        rnd_ox_w       = ~rzero_q & rnd_ovf_w;
wire [11:0] rnd_set12_w    = {rnd_ox_w, rnd_ux_w, 1'b0, rnd_fi_w, 8'd0};
wire [4:0]  rnd_fprf_fpscr = rnd_up_n2 ? fprf_u1 : fprf_u0;
wire [4:0]  rnd_fprf_w     = rnd_up_n4 ? fprf_u1 : fprf_u0;

// In-place 2-cycle 65-bit right-shifter on {k_q, rb_q}
logic [63:0]                k_q;
logic                       rb_q;
logic                       sk_q;
(* maxfan = 16 *) logic [6:0] l_q;
logic        tiny_q;
logic        den_q;
logic [4:0]  tc_q;

logic [64:0] sh1_u_w, sh2_u_w;
logic        sh1_drop_w, sh2_drop_w;
always_comb begin
	logic [64:0] u0;
	u0 = {k_q, rb_q};
	case (l_q[6:3])
		4'd0:    begin sh1_u_w = u0;                  sh1_drop_w = 1'b0;        end
		4'd1:    begin sh1_u_w = {8'd0,  u0[64:8]};   sh1_drop_w = |u0[7:0];    end
		4'd2:    begin sh1_u_w = {16'd0, u0[64:16]};  sh1_drop_w = |u0[15:0];   end
		4'd3:    begin sh1_u_w = {24'd0, u0[64:24]};  sh1_drop_w = |u0[23:0];   end
		4'd4:    begin sh1_u_w = {32'd0, u0[64:32]};  sh1_drop_w = |u0[31:0];   end
		4'd5:    begin sh1_u_w = {40'd0, u0[64:40]};  sh1_drop_w = |u0[39:0];   end
		4'd6:    begin sh1_u_w = {48'd0, u0[64:48]};  sh1_drop_w = |u0[47:0];   end
		4'd7:    begin sh1_u_w = {56'd0, u0[64:56]};  sh1_drop_w = |u0[55:0];   end
		default: begin sh1_u_w = {64'd0, u0[64]};     sh1_drop_w = |u0[63:0];   end
	endcase
	case (l_q[2:0])
		3'd0:    begin sh2_u_w = u0;                sh2_drop_w = 1'b0;       end
		3'd1:    begin sh2_u_w = {1'd0, u0[64:1]};  sh2_drop_w = u0[0];      end
		3'd2:    begin sh2_u_w = {2'd0, u0[64:2]};  sh2_drop_w = |u0[1:0];   end
		3'd3:    begin sh2_u_w = {3'd0, u0[64:3]};  sh2_drop_w = |u0[2:0];   end
		3'd4:    begin sh2_u_w = {4'd0, u0[64:4]};  sh2_drop_w = |u0[3:0];   end
		3'd5:    begin sh2_u_w = {5'd0, u0[64:5]};  sh2_drop_w = |u0[4:0];   end
		3'd6:    begin sh2_u_w = {6'd0, u0[64:6]};  sh2_drop_w = |u0[5:0];   end
		default: begin sh2_u_w = {7'd0, u0[64:7]};  sh2_drop_w = |u0[6:0];   end
	endcase
end

wire  inx_sh_w = rb_q | sk_q;
logic rnd_up_sh;
always_comb begin
	case (rn_q)
		2'b00:   rnd_up_sh = rb_q & (sk_q | k_q[0]);
		2'b01:   rnd_up_sh = 1'b0;
		2'b10:   rnd_up_sh = inx_sh_w & ~r_sign;
		default: rnd_up_sh = inx_sh_w & r_sign;
	endcase
end
logic        sh2_all1_lo_q, sh2_all1_hi_q;
logic        sh2_all0_lo_q, sh2_all0_hi_q;
wire         sh2_all1_d_w = sh2_all1_lo_q & sh2_all1_hi_q;
wire         sh2_all0_d_w = sh2_all0_lo_q & sh2_all0_hi_q;
wire         k_lo32_all1  = &k_q[31:0];
wire [31:0]  kr_sh_lo32   = k_q[31:0] + {31'd0, rnd_up_sh};
wire [32:0]  kr_sh_hi33   = {1'b0, k_q[63:32]} + {32'd0, rnd_up_sh & k_lo32_all1};
wire [64:0]  kr_sh_w      = {kr_sh_hi33, kr_sh_lo32};
wire         kr52_sh_w    = k_q[52] ^ (rnd_up_sh & sh2_all1_d_w);
wire         fz_sh_d_w    = rnd_up_sh ? sh2_all1_d_w : sh2_all0_d_w;

// Pre-registered slow B_PACK status fields (64-bit slow result is pre-packed into idle p_hi79_q[63:0])
logic up_q;
logic inexact_q;
logic p_ezero_q;
logic p_fzero_q;
logic p_is_zero_q;
logic p_den_out_q;

// B_RND_SPEC1 -> B_RND_SPEC2 (unified 2-stage rare-path formatter for fctiw/fctiwz & single/double subnormals)
logic [24:0] s2_snorm_q;
logic        s2_kzero_q;
wire         s2_carry      = s2_snorm_q[24];
wire [10:0]  s2_bexp       = (s2_carry ? 11'd898 : 11'd897) - {6'd0, tc_q};
wire         s2_sden       = (tc_q > 5'd1) | (~s2_carry & (tc_q == 5'd1));
wire         i2_iovf       = r_sign ? ((|{rb_q, k_q[63:32]}) | (k_q[31] & (|k_q[30:0]))) : (|{rb_q, k_q[63:31]});
wire [31:0]  i2_ival       = i2_iovf ? (r_sign ? 32'h80000000 : 32'h7FFFFFFF) :
                             r_sign  ? (32'd0 - k_q[31:0]) : k_q[31:0];
wire         ni_flush_slow = den_q & fpscr_q[2] & ~rzero_q;
wire         sp2_is_zero   = sgl_q ? s2_kzero_q : p_is_zero_q;
wire [10:0]  sp2_bexp      = sgl_q ? s2_bexp    : {10'd0, ~p_ezero_q};
wire [51:0]  sp2_frac      = sgl_q ? {s2_carry ? 23'd0 : s2_snorm_q[22:0], 29'd0}
                                   : (p_ezero_q ? k_q[51:0] : 52'd0);

logic        r2_iovf_q;

// ---- Slow B_PACK status formatter (64-bit slow_res_w comes directly from registered k_q[63:0]) ----
wire [63:0]  slow_res_w = k_q;
logic [11:0] slow_set12_w;
logic        slow_fr_w;
logic        slow_fi_w;
logic [4:0]  slow_fprf_w;

always_comb begin
	logic res_s;
	logic ezero, fzero, den_f;
	res_s        = res_s_norm;
	ezero        = 1'b0;
	fzero        = 1'b0;
	den_f        = 1'b0;
	slow_set12_w = 12'd0;
	slow_fr_w    = up_q;
	slow_fi_w    = inexact_q;
	slow_fprf_w  = 5'd0;

	if (int_q) begin
		slow_fr_w       = up_q & ~r2_iovf_q;
		slow_fi_w       = inexact_q & ~r2_iovf_q;
		slow_set12_w[0] = r2_iovf_q; // B_VXCVI
		slow_set12_w[8] = slow_fi_w; // B_XX
	end
	else begin
		if (rzero_q) begin
			res_s = res_s_zero;
			ezero = 1'b1; fzero = 1'b1;
		end
		else if (p_is_zero_q | ni_flush_slow) begin
			ezero = 1'b1; fzero = 1'b1;
		end
		else begin
			ezero = p_ezero_q;
			fzero = p_fzero_q;
			den_f = p_den_out_q;
		end

		slow_fi_w        = inexact_q | ni_flush_slow;
		slow_set12_w[10] = tiny_q & (ue_b | inexact_q | ni_flush_slow); // B_UX
		slow_set12_w[8]  = slow_fi_w;                                   // B_XX

		if (ni_flush_slow)
			slow_fr_w = 1'b0;
		if (rzero_q) begin
			slow_set12_w = 12'd0;
			slow_fr_w    = 1'b0;
			slow_fi_w    = 1'b0;
		end
		slow_fprf_w = fprf_from_parts(res_s, 1'b0, ezero, fzero, den_f);
	end
end

wire        slow_sup_w     = slow_set12_w[0] & fpscr_q[B_VE];

wire out_can_load     = ~out_valid_q | resp_ready;
wire fast_out_free    = b_is_idle_q & out_can_load;
wire back_out_v_w     = b_is_pack_q | ((bstate == B_RND) & ~need_sh_w);
wire front_out_v_w    = b_is_idle_q & (((fstate == F_S1) & od_w.simple) | (fstate == F_OUT_WAIT));
wire out_load_en      = out_can_load & (back_out_v_w | front_out_v_w);
wire b_in_rnd_w       = ~b_is_idle_q & ~b_is_pack_q;
wire f_is_wait_w      = (fstate == F_OUT_WAIT);

wire [11:0] back_set12_w   = b_in_rnd_w ? rnd_set12_w    : slow_set12_w;
wire        back_fr_w      = b_in_rnd_w ? rnd_fr_w       : (slow_fr_w & ~slow_sup_w);
wire        back_fi_w      = b_in_rnd_w ? rnd_fi_w       : (slow_fi_w & ~slow_sup_w);
wire        back_fprf_we_w = b_in_rnd_w ? 1'b1           : (~int_q & ~slow_sup_w);
wire [4:0]  back_fprf_fps  = b_in_rnd_w ? rnd_fprf_fpscr : slow_fprf_w;
wire [31:0] back_fpscr_w   = fast_fpscr_update(fpscr_q, b_old_vx_q, b_old_fex_nove_q, back_set12_w,
                                               1'b1, back_fr_w, back_fi_w, back_fprf_we_w, back_fprf_fps);

wire [63:0] front_res_w     = f_is_wait_w ? f_sp_result    : simple_res_w;
wire        front_res_we_w  = f_is_wait_w ? f_sp_result_we : 1'b1;
wire [31:0] front_fpscr_w   = f_is_wait_w ? f_sp_fpscr     : (od_w.cmp ? cmp_fpscr_w : fpscr_i_q);
wire [3:0]  front_cr_w      = f_is_wait_w ? (f_sp_cmp ? f_sp_fpscr[15:12] : f_sp_fpscr[31:28])
                                          : (od_w.cmp ? cmp_cc : fpscr_i_q[31:28]);
wire        front_fex_w     = f_is_wait_w ? f_sp_fpscr[30] : (od_w.cmp ? cmp_fex_new : fpscr_i_q[30]);
wire [11:0] front_set12_w   = f_is_wait_w ? f_sp_set12     : (od_w.cmp ? cmp_set12_w : 12'd0);
wire        front_fprf_we_w = f_is_wait_w ? f_sp_fprf_we   : od_w.cmp;
wire [4:0]  front_fprf_w    = f_is_wait_w ? f_sp_fprf      : (od_w.cmp ? {1'b0, cmp_cc} : 5'd0);
wire        front_cmp_w     = f_is_wait_w ? f_sp_cmp       : od_w.cmp;

wire [63:0] non_rnd_res_w    = b_is_idle_q ? front_res_w    : slow_res_w;
wire        non_rnd_res_we_w = b_is_idle_q ? front_res_we_w : ~slow_sup_w;
wire [4:0]  non_rnd_fprf_w   = b_is_idle_q ? front_fprf_w   : slow_fprf_w;

wire [63:0] nxt_out_result    = b_in_rnd_w  ? res_rnd_w     : non_rnd_res_w;
wire        nxt_out_result_we = b_in_rnd_w  ? 1'b1          : non_rnd_res_we_w;
wire [31:0] nxt_out_fpscr     = b_is_idle_q ? front_fpscr_w : back_fpscr_w;
wire [3:0]  nxt_out_cr        = b_is_idle_q ? front_cr_w    : back_fpscr_w[31:28];
wire        nxt_out_fex       = b_is_idle_q ? front_fex_w   : back_fpscr_w[30];
wire [11:0] nxt_out_set12     = b_is_idle_q ? front_set12_w : back_set12_w;
wire        nxt_out_fr        = b_is_idle_q ? 1'b0          : back_fr_w;
wire        nxt_out_fi        = b_is_idle_q ? 1'b0          : back_fi_w;
wire        nxt_out_fprf_we   = b_is_idle_q ? front_fprf_we_w : back_fprf_we_w;
wire [4:0]  nxt_out_fprf      = b_in_rnd_w  ? rnd_fprf_w    : non_rnd_fprf_w;
wire        nxt_out_cmp       = b_is_idle_q ? front_cmp_w   : 1'b0;

wire b_handoff_rdy    = b_is_idle_q | ((b_is_pack_q | b_is_rnd_fast_q) & ~out_v_dup_q);
wire hand_s1_to_add   = f_is_s1_add_q  & b_handoff_rdy;
wire hand_s2_to_add   = f_is_s2_add_q  & b_handoff_rdy;
wire hand_s2_to_norm  = f_is_s2_mul_q  & b_handoff_rdy;
wire hand_div_to_norm = f_is_div_end_q & b_handoff_rdy;
wire hand_to_add      = hand_s1_to_add | hand_s2_to_add;
wire hand_to_norm     = hand_s2_to_norm | hand_div_to_norm;
wire hand_arith       = hand_to_add | hand_to_norm;
wire signed [14:0] e_win15_n    = $signed({e_win_f[13], e_win_f});
wire signed [13:0] pre_eprod_n  = od_i_q.algn_only ? (ex_f - 14'sd52) : (ex_f + ey_f);
wire signed [13:0] pre_ezm108_n = ez_f - 14'sd108;

// Registered output stage
logic [63:0] out_result;
logic        out_result_we;
logic [31:0] out_fpscr;
logic [3:0]  out_cr;
logic        out_fex;
logic [11:0] out_set12;
logic        out_fr;
logic        out_fi;
logic        out_fprf_we;
logic [4:0]  out_fprf;
logic        out_cmp;

// Reset-free datapath registers
wire        a_nze_w   = a_nze_in_w;
wire        b_nze_w   = b_nze_in_w;
wire        c_nze_w   = |c[62:52];
opdec_t     od_in_w;
assign od_in_w        = decode_op(ctl_op, ctl_single);
wire        a_ef_in_w = (&a[62:57]) & (&a[56:52]);
wire        b_ef_in_w = (&b[62:57]) & (&b[56:52]);
wire        c_ef_in_w = (&c[62:57]) & (&c[56:52]);

wire a_fn_lo = (|a[25:20]) | (|a[19:14]) | (|a[13:8])  | (|a[7:2])   | (|a[1:0]);
wire a_fn_hi = (|a[51:46]) | (|a[45:40]) | (|a[39:34]) | (|a[33:28]) | (|a[27:26]);
wire b_fn_lo = (|b[25:20]) | (|b[19:14]) | (|b[13:8])  | (|b[7:2])   | (|b[1:0]);
wire b_fn_hi = (|b[51:46]) | (|b[45:40]) | (|b[39:34]) | (|b[33:28]) | (|b[27:26]);
wire c_fn_lo = (|c[25:20]) | (|c[19:14]) | (|c[13:8])  | (|c[7:2])   | (|c[1:0]);
wire c_fn_hi = (|c[51:46]) | (|c[45:40]) | (|c[39:34]) | (|c[33:28]) | (|c[27:26]);

// Parallel ADD/SUB (1-LUT 3:2 CSA + 1 carry chain) and FMA exponent distance
wire [12:0] add_x0 = {2'b00, a[62:52]};
wire [12:0] add_x1 = {2'b11, ~b[62:52]};
wire [12:0] add_s1 = add_x0 ^ add_x1 ^ 13'h0039;
wire [12:0] add_c1 = {(add_x0[11:0] & add_x1[11:0]) | (add_x0[11:0] & 12'h039) | (add_x1[11:0] & 12'h039), 1'b0};

wire [13:0] fma_x0 = {3'b000, a[62:52]};
wire [13:0] fma_x1 = {3'b000, c[62:52]};
wire [13:0] fma_x2 = ~{3'b000, b[62:52]};
wire [13:0] fma_s1 = fma_x0 ^ fma_x1 ^ fma_x2;
wire [13:0] fma_c1 = {(fma_x0[12:0] & fma_x1[12:0]) | (fma_x0[12:0] & fma_x2[12:0]) | (fma_x1[12:0] & fma_x2[12:0]), 1'b0};
wire [13:0] fma_s2 = fma_s1 ^ fma_c1 ^ 14'h3C3A;
wire [13:0] fma_c2 = {(fma_s1[12:0] & fma_c1[12:0]) | (fma_s1[12:0] & 13'h1C3A) | (fma_c1[12:0] & 13'h1C3A), 1'b0};

wire signed [12:0] edist_add_in_w = $signed(add_s1 + add_c1);
wire signed [13:0] edist_fma_in_w = $signed(fma_s2 + fma_c2);
wire signed [13:0] pre_edist_n    = pre_eprod_n - pre_ezm108_n;
wire               p_zero_add_in  = od_in_w.rsp | od_in_w.isint;
wire               pin_z_add_in   = p_zero_add_in | edist_add_in_w[12];
wire               big_z_add_in   = is_gt163($signed({edist_add_in_w[12], edist_add_in_w}));
wire [7:0]         sr_add_in_w    = pin_z_add_in ? 8'd0 : (big_z_add_in ? 8'd192 : edist_add_in_w[7:0]);
wire signed [13:0] ewin_add_in_w  = pin_z_add_in
                                  ? ($signed({3'b000, b[62:52]}) - 14'sd1183)
                                  : ($signed({3'b000, a[62:52]}) - 14'sd1127);
// Fast F_S1 -> B_ADD1 path fires on normal non-zero exponent operands (zero fraction-tree load on sr_f!)
wire               in_s1_fast_add = od_in_w.algn_only & b_nze_w & ~b_ef_in_w &
                                    (~od_in_w.use_a | (a_nze_w & ~a_ef_in_w));

// Pre-muxed non-critical r_q sources keep B_ADD1 raw162_w and F_S2 mul_r162_w to a single 5-input LUT6
wire [161:0] mul_r162_w = {56'd0, p_hi_sum_w, pp_ll[26:0]};
wire         r_we_w     = (bstate == B_ADD1) | ((bstate == B_ADD2) & add_need_comp_q) |
                          (bstate == B_LZC2) | hand_to_norm;
logic [161:0] r_slow_w;
always_comb begin
	if (bstate == B_ADD2)
		r_slow_w = comp162_w;
	else if (bstate == B_LZC2)
		r_slow_w = lzc_fin_w[7] ? {r_q[33:0], 128'd0} :
		           lzc_fin_w[6] ? {r_q[97:0], 64'd0}  : r_q;
	else
		r_slow_w = {d_quo, 105'd0};
end

// Isolated radix-4 divider remainder (pure 2:1 mux) & mux-free quotient shift register (hardware sclr)
wire d_is_div1 = (fstate == F_DIV1);
always_ff @(posedge clk) begin
	if (d_is_div1 | (fstate == F_DIV)) begin
		d_rem <= d_is_div1 ? z_s1_q[52:0]          : d_next;
		d_quo <= d_is_div1 ? {56'd0, ~d_init_lt_q} : d_quo_next;
	end
end

always_ff @(posedge clk) begin
	// Single one-hot wire fstate == F_IDLE drives LAB hardware clock-enable (no req_valid fanout cone)
	if (fstate == F_IDLE) begin
		a_hi_q               <= a[63:52];
		c_hi_q               <= c[63:52];
		b_q                  <= b;
		mz_hi_q              <= b_nze_w;
		ka_i_q               <= fast_cls_from_fn(a, a_fn_lo, a_fn_hi);
		kb_i_q               <= fast_cls_from_fn(b, b_fn_lo, b_fn_hi);
		kc_i_q               <= fast_cls_from_fn(c, c_fn_lo, c_fn_hi);
		s1_arith_no_ef_q     <= ~od_in_w.simple & ~od_in_w.div & ~od_in_w.rsq &
		                        ~(od_in_w.use_a & a_ef_in_w) & ~(od_in_w.use_b & b_ef_in_w) & ~(od_in_w.use_c & c_ef_in_w);
		od_i_q               <= od_in_w;
		simple_smode_q       <= (fpu_op_t'(ctl_op) == FPU_NEG)  ? 2'd1 :
		                        (fpu_op_t'(ctl_op) == FPU_ABS)  ? 2'd2 :
		                        (fpu_op_t'(ctl_op) == FPU_NABS) ? 2'd3 : 2'd0;
		cmp_lt4_q            <= {a[62:48] <  b[62:48], a[47:32] <  b[47:32], a[31:16] <  b[31:16], a[15:0] <  b[15:0]};
		cmp_eq4_q            <= {a[62:48] == b[62:48], a[47:32] == b[47:32], a[31:16] == b[31:16], a[15:0] == b[15:0]};
		fpscr_old_vx_q       <= |(fpscr_in & 32'h01F80700);
		fpscr_old_fex_nove_q <= (fpscr_in[28] & fpscr_in[6]) | (fpscr_in[27] & fpscr_in[5]) |
		                        (fpscr_in[26] & fpscr_in[4]) | (fpscr_in[25] & fpscr_in[3]);
		ac_exp12_q           <= {1'b0, a[62:52]} + {1'b0, c[62:52]};
		edist_s1_q           <= od_in_w.algn_only ? $signed({edist_add_in_w[12], edist_add_in_w}) : edist_fma_in_w;
		mx                   <= {a_nze_w, a[51:0]};
		my                   <= od_in_w.algn_only ? 53'h10000000000000 : {c_nze_w, c[51:0]};
		ctl_op_q             <= ctl_op;
		fpscr_i_q            <= fpscr_in;
		mz_tz_q              <= tzc_shared_w;
		s_p_f                <= (od_in_w.rsp | od_in_w.isint) ? b[63] : a[63];
		s_z_f                <= (od_in_w.rsp | od_in_w.isint) ? b[63] : (b[63] ^ od_in_w.sub);
		p_zero_f             <= p_zero_add_in;
		z_zero_f             <= 1'b0;
		pin_z_f              <= pin_z_add_in;
		e_win_f              <= ewin_add_in_w;
		sr_f                 <= sr_add_in_w;
	end

	if ((fstate == F_IDLE) | ((fstate == F_S1) & ~f_is_s1_add_q) | (fstate == F_PRE_GO2) | (fstate == F_DIV0)) begin
		z_s1_q <= (fstate == F_DIV0) ? {7'd0, d_sub0_w[53] ? mx : d_sub0_w[52:0]} : zfine_shared_w;
	end

	if (fstate == F_S1) begin
		if (~f_is_s1_add_q) begin
			s_p_f    <= (od_w.rsp | od_w.isint | od_w.res_only) ? kb_w.s :
			            od_w.algn_only ? ka_w.s :
			            od_w.div       ? (ka_w.s ^ kb_w.s) : s1_s_prod;
			s_z_f    <= (od_w.rsp | od_w.isint) ? kb_w.s :
			            od_w.mul_only  ? s1_s_prod : s1_sb_eff;
			p_zero_f <= s1_p_zero;
			z_zero_f <= s1_z_zero;
			pin_z_f  <= s1_pin_z;
			e_win_f  <= s1_ewin_w;
			sr_f     <= s1_sr_w;
		end
		if (od_w.res_only)
			mx <= 53'h10000000000000;
		ex_f       <= od_w.res_only ? -14'sd52 : a_e_w;
		ey_f       <= c_e_w;
		ez_f       <= b_e_w;
		pre_mask_q <= s1_pre_need;

		if (od_w.simple) begin
			if (~fast_out_free) begin
				f_sp_result    <= simple_res_w;
				f_sp_result_we <= 1'b1;
				f_sp_fpscr     <= od_w.cmp ? cmp_fpscr_w : fpscr_i_q;
				f_sp_set12     <= od_w.cmp ? cmp_set12_w : 12'd0;
				f_sp_fprf_we   <= od_w.cmp;
				f_sp_fprf      <= od_w.cmp ? {1'b0, cmp_cc} : 5'd0;
				f_sp_cmp       <= od_w.cmp;
			end
		end
		else begin
			// Reuse f_sp_result unconditionally when ~simple to keep s1_sp_valid off the 64-bit enable
			f_sp_result <= (od_w.use_a & ka_w.nan) ? a_full_s1 :
			               (od_w.use_b & kb_w.nan) ? b_q : c_full_s1;
		end
	end

	if (fstate == F_SPEC1) begin
		sp_kind_q   <= sp_kind_b;
		sp_sign_q   <= sp_sign_b;
		sp_is_int_q <= od_i_q.isint;
		f_sp_set12  <= sp_set12_w;
		f_sp_cmp    <= 1'b0;
	end

	if ((fstate == F_SPEC2) | f_is_rsq_w) begin
		f_sp_result    <= f_is_rsq_w ? rsq_res_w : sp_result2_w;
		f_sp_result_we <= f_is_rsq_w | ~sp_suppress2_w;
		f_sp_fprf_we   <= f_is_rsq_w | sp_fprf_we2_w;
		f_sp_fprf      <= f_is_rsq_w ? 5'b00100 : sp_fprf2_w;
		f_sp_fpscr     <= sp_rsq_fpscr_w;
		if (f_is_rsq_w) begin
			f_sp_set12 <= 12'd0;
			f_sp_cmp   <= 1'b0;
		end
	end

	if (fstate == F_PRE_LD) begin
		pre_sel_q <= pre_next_sel;
		pre_sh_q  <= pre_ld_w;
		case (pre_next_sel)
			2'd0:    begin pre_exp_q <= ex_f; pre_mask_q[0] <= 1'b0; end
			2'd1:    begin pre_exp_q <= ez_f; pre_mask_q[1] <= 1'b0; end
			default: begin pre_exp_q <= ey_f; pre_mask_q[2] <= 1'b0; end
		endcase
	end

	if (fstate == F_PRE_STEP) begin
		if (~pre_sh_q[52]) begin
			pre_sh_q  <= {pre_sh_q[51:0], 1'd0};
			pre_exp_q <= pre_exp_q - 14'sd1;
		end
		else begin
			case (pre_sel_q)
				2'd0:    begin mx                    <= pre_sh_q; ex_f <= pre_exp_q; end
				2'd1:    begin {mz_hi_q, b_q[51:0]} <= pre_sh_q; ez_f <= pre_exp_q; end
				default: begin my                    <= pre_sh_q; ey_f <= pre_exp_q; end
			endcase
		end
	end

	if (fstate == F_PRE_GO1) begin
		e_win_f        <= pre_eprod_n;
		pre_ez_m108_q  <= pre_ezm108_n;
		pre_edist_lo_q <= pre_edist_n[7:0];
		pre_pin_z_q    <= p_zero_f | (~z_zero_f & pre_edist_n[13]);
		pre_big_z_q    <= is_gt163(pre_edist_n);
		mz_tz_q        <= tzc_shared_w;
	end

	if (fstate == F_PRE_GO2) begin
		e_win_f <= pre_ewin_w;
		sr_f    <= pre_sr_w;
		pin_z_f <= pre_pin_z_q;
	end

	if (fstate == F_DIV0) begin
		d_init_lt_q <= d_sub0_w[53];
		d_three     <= {2'b00, mz} + {1'b0, mz, 1'b0};
		d_cnt       <= od_i_q.sgl ? 5'd13 : 5'd27;
		e_win_f     <= (ex_f - ez_f) - (od_i_q.sgl ? 14'sd133 : 14'sd161);
	end

	if ((fstate == F_DIV) & (d_cnt != 5'd0)) begin
		d_cnt <= d_cnt - 5'd1;
	end

	// Back-end datapath stages (1-LUT6 r_q D-mux for B_ADD1 raw162_w and F_S2 mul_r162_w)
	if (r_we_w) begin
		r_q <= (bstate == B_ADD1) ? raw162_w :
		       hand_s2_to_norm    ? mul_r162_w : r_slow_w;
	end

	if (bstate == B_ADD1) begin
		add_need_comp_q <= add_need_comp_w;
		r_sign          <= add_need_comp_w ? s_z : s_p;
		r_sticky        <= zst;
		lz_q            <= ~eff_sub ? add_lz_eff      : (add_plz + 8'd1);
		lz_sh_q         <= ~eff_sub ? add_lz_eff[5:0] : (add_plz[5:0] + 6'd1);
		rzero_q         <= 1'b0;
	end

	if (bstate == B_ADD2) begin
		if (~eff_sub) begin
			lz_q    <= add_lz_eff;
			lz_sh_q <= add_lz_eff[5:0];
			rzero_q <= 1'b0;
		end
		else if (sub_z_big | sub_p_big) begin
			lz_q    <= sub_lz;
			lz_sh_q <= sub_lz[5:0];
			rzero_q <= 1'b0;
		end
	end

	if (bstate == B_LZC1) begin
		lzc_hi_v_q <= lzc_hi_v_w;
		lzc_lo_v_q <= lzc_lo_v_w;
		lzc_hi6_q  <= lzc_hi6_w;
		lzc_lo6_q  <= lzc_lo6_w;
	end

	if (bstate == B_LZC2) begin
		lz_q    <= lzc_fin_w;
		lz_sh_q <= lzc_fin_w[5:0];
		rzero_q <= ~lzc_any_w & ~r_sticky;
	end

	// Unconditional norm_top65_q avoids 65-bit 4:1 hold mux; exponent/sticky FFs latch on B_NORM
	norm_top65_q <= norm_top65_w;
	if (bstate == B_NORM) begin
		r_st_below_q   <= r_st_below_w;
		r_st_mask2_q   <= r_st_mask2_w;
		tiny_bn_q      <= n_tiny_w;
		fast_done_bn_q <= ~int_q & (~n_tiny_w | ue_b);
		l_bn_q         <= n_l_w;
		tc_bn_q        <= n_tc_w;
		bexp_c0_q      <= n_bexp_c0_w;
		bexp_c1_q      <= n_bexp_c1_w;
		ovf_c0_q       <= n_ovf_c0_w;
		ovf_c1_q       <= n_ovf_c1_w;
	end

	// Unconditional load in B_RND removes need_sh_w/tiny*_q from 79-bit k_q/l_q/tc_q datapath enable
	if (bstate == B_RND) begin
		tiny_q <= ~int_q & tiny_sel;
		den_q  <= ~int_q & tiny_sel & ~ue_b;
		tc_q   <= tc_bn_q;
		k_q    <= norm_w64;
		rb_q   <= 1'b0;
		sk_q   <= r_st_pre_q | (~n_fix_3 & norm_top65_q[0]);
		l_q    <= l_bn_q;
	end

	if (bstate == B_SH1) begin
		{k_q, rb_q} <= sh1_u_w;
		sk_q        <= sk_q | sh1_drop_w;
	end

	if (bstate == B_SH2) begin
		{k_q, rb_q}   <= sh2_u_w;
		sk_q          <= sk_q | sh2_drop_w;
		sh2_all1_lo_q <= &sh2_u_w[26:1];
		sh2_all1_hi_q <= &sh2_u_w[52:27];
		sh2_all0_lo_q <= (sh2_u_w[26:1]  == 26'd0);
		sh2_all0_hi_q <= (sh2_u_w[52:27] == 26'd0);
	end

	if (bstate == B_RND_SH) begin
		{rb_q, k_q} <= kr_sh_w;
		up_q        <= rnd_up_sh;
		inexact_q   <= inx_sh_w;
		p_ezero_q   <= ~kr52_sh_w;
		p_fzero_q   <= kr52_sh_w | fz_sh_d_w;
		p_is_zero_q <= ~kr52_sh_w & fz_sh_d_w;
		p_den_out_q <= ~kr52_sh_w;
	end

	if (bstate == B_RND_SPEC1) begin
		if (int_q)
			k_q[31:0] <= i2_ival;
		r2_iovf_q  <= i2_iovf;
		s2_snorm_q <= k_q[24:0] << tc_q;
		s2_kzero_q <= (k_q[24:0] == 25'd0);
	end

	if (bstate == B_RND_SPEC2) begin
		if (int_q)
			k_q <= {31'h7FFC0000, r_sign & (k_q[31:0] == 32'd0), k_q[31:0]};
		else if (rzero_q)
			k_q <= {res_s_zero, 63'd0};
		else if (sp2_is_zero | ni_flush_slow)
			k_q <= {res_s_norm, 63'd0};
		else
			k_q <= {res_s_norm, sp2_bexp, sp2_frac};
		if (sgl_q) begin
			p_ezero_q   <= 1'b0;
			p_fzero_q   <= s2_carry | (s2_snorm_q[22:0] == 23'd0);
			p_is_zero_q <= s2_kzero_q;
			p_den_out_q <= s2_sden;
		end
	end

	// Front-to-Back arithmetic handoff (F_S2 enters B_ADD1; F_DIV_END enters B_NORM; +161 folded into constants)
	if (hand_arith) begin
		sgl_q            <= od_i_q.sgl;
		int_q            <= od_i_q.isint;
		neg_q            <= od_i_q.neg;
		rn_q             <= (fpu_op_t'(ctl_op_q) == FPU_CTIWZ) ? 2'b01 : fpscr_i_q[1:0];
		fpscr_q          <= fpscr_i_q;
		b_old_vx_q       <= fpscr_old_vx_q;
		b_old_fex_nove_q <= fpscr_old_fex_nove_q;
		s_p              <= s_p_f;
		s_z              <= s_z_f;
		eff_sub_q        <= s_p_f ^ s_z_f;
		e_top_base_q     <= e_win_f + 14'sd161;
		ebias_n_q        <= e_win_f[11:0] + 12'd1184;
		ebias_n1_q       <= e_win_f[11:0] + 12'd1185;
		ip0_base_q       <= 7'd30 - e_win_f[6:0];
		ls0_base_q       <= (od_i_q.sgl ? 7'd9 : 7'd108) - e_win_f[6:0];
		und0_base_q      <= 5'd1 - e_win_f[4:0];
		thr_tiny0_q      <= clamp_u9(e_win15_n + (od_i_q.sgl ? 15'sd288 : 15'sd1184));
		thr_ovf00_q      <= clamp_u9(e_win15_n + (od_i_q.sgl ? 15'sd34  : -15'sd862));
		thr_ovf01_q      <= clamp_u9(e_win15_n + (od_i_q.sgl ? 15'sd35  : -15'sd861));
	end

	if (hand_to_add) begin
		a1_b0_q      <= a0_s2_w[26:0];
		a1_c0_q      <= a0_s2_w[27];
		p_hi79_q     <= p_hi79_s2;
		zal_rhs_hi_q <= {1'b0, zal_s2_w[160:27]} ^ {135{eff_sub_s2}};
		zal_hi_nz_q  <= |zal_s2_w[160:110];
		zst          <= zst_s2_w;
		sr           <= sr_f;
	end

	if (hand_s2_to_norm) begin
		r_sign   <= s_p_f;
		r_sticky <= 1'b0;
		lz_q     <= 8'd56;
		lz_sh_q  <= 6'd56;
		rzero_q  <= 1'b0;
	end

	if (hand_div_to_norm) begin
		r_sign   <= s_p_f;
		r_sticky <= d_rnz_lo | d_rnz_hi;
		lz_q     <= od_i_q.sgl ? (d_quo[28] ? 8'd28 : 8'd29) : {7'd0, ~d_quo[56]};
		lz_sh_q  <= od_i_q.sgl ? (d_quo[28] ? 6'd28 : 6'd29) : {5'd0, ~d_quo[56]};
		rzero_q  <= 1'b0;
	end

	// Decoupled D-input mux (pure registered state selects) and hardware clock-enable out_load_en
	if (out_load_en) begin
		out_result    <= nxt_out_result;
		out_result_we <= nxt_out_result_we;
		out_fpscr     <= nxt_out_fpscr;
		out_cr        <= nxt_out_cr;
		out_fex       <= nxt_out_fex;
		out_set12     <= nxt_out_set12;
		out_fr        <= nxt_out_fr;
		out_fi        <= nxt_out_fi;
		out_fprf_we   <= nxt_out_fprf_we;
		out_fprf      <= nxt_out_fprf;
		out_cmp       <= nxt_out_cmp;
	end
end

// Control FSMs (fstate, bstate, out_valid_q, and pre-registered handoff controls)
wire fast_load_fire   = out_can_load & front_out_v_w;
wire pack_load_fire   = out_can_load & back_out_v_w;
wire b_rnd_fast_enter = (bstate == B_NORM) & ~int_q & (~n_tiny_p1 | ue_b);
wire b_rnd_fast_hold  = (bstate == B_RND)  & ~need_sh_w & ~out_can_load;

fstate_t fstate_n;
bstate_t bstate_n;
logic    out_valid_n;

always_comb begin
	fstate_n = fstate;
	case (fstate)
		F_IDLE: begin
			if (req_valid)
				fstate_n = F_S1;
		end
		F_S1: begin
			if (f_is_s1_add_q) begin
				if (hand_s1_to_add)
					fstate_n = F_IDLE;
			end
			else if (od_w.simple)
				fstate_n = fast_out_free ? F_IDLE : F_OUT_WAIT;
			else if (s1_sp_valid)
				fstate_n = F_SPEC1;
			else if (s1_pre_need != 3'b000)
				fstate_n = F_PRE_LD;
			else if (od_w.div)
				fstate_n = F_DIV0;
			else if (od_w.rsq)
				fstate_n = F_RSQ;
			else
				fstate_n = F_S2;
		end
		F_S2: begin
			if (hand_s2_to_add | hand_s2_to_norm)
				fstate_n = F_IDLE;
		end
		F_SPEC1: begin
			fstate_n = F_SPEC2;
		end
		F_SPEC2, F_RSQ: begin
			fstate_n = F_OUT_WAIT;
		end
		F_OUT_WAIT: begin
			if (fast_out_free)
				fstate_n = F_IDLE;
		end
		F_PRE_LD: fstate_n = F_PRE_STEP;
		F_PRE_STEP: begin
			if (pre_sh_q[52])
				fstate_n = (pre_mask_q != 3'b000) ? F_PRE_LD : F_PRE_GO1;
		end
		F_PRE_GO1: fstate_n = F_PRE_GO2;
		F_PRE_GO2: fstate_n = od_i_q.div ? F_DIV0 : od_i_q.rsq ? F_RSQ : F_S2;
		F_DIV0:    fstate_n = F_DIV1;
		F_DIV1:    fstate_n = F_DIV;
		F_DIV: begin
			if (d_cnt == 5'd0)
				fstate_n = F_DIV_END;
		end
		F_DIV_END: begin
			if (hand_div_to_norm)
				fstate_n = F_IDLE;
		end
		default: fstate_n = F_IDLE;
	endcase

	bstate_n = bstate;
	case (bstate)
		B_ADD1:     bstate_n = b1_skip_add2 ? B_NORM : B_ADD2;
		B_ADD2:     bstate_n = (~eff_sub | sub_z_big | sub_p_big) ? B_NORM : B_LZC1;
		B_LZC1:     bstate_n = B_LZC2;
		B_LZC2:     bstate_n = B_NORM;
		B_NORM:     bstate_n = B_RND;
		B_RND: begin
			if (need_sh_w)
				bstate_n = B_SH1;
			else if (out_can_load)
				bstate_n = B_IDLE;
		end
		B_SH1:       bstate_n = B_SH2;
		B_SH2:       bstate_n = B_RND_SH;
		B_RND_SH:    bstate_n = B_RND_SPEC1;
		B_RND_SPEC1: bstate_n = B_RND_SPEC2;
		B_RND_SPEC2: bstate_n = B_PACK;
		B_PACK: begin
			if (out_can_load)
				bstate_n = B_IDLE;
		end
		default: ;
	endcase

	if (hand_to_add)
		bstate_n = B_ADD1;
	else if (hand_to_norm)
		bstate_n = B_NORM;

	out_valid_n = out_valid_q;
	if (pack_load_fire | fast_load_fire)
		out_valid_n = 1'b1;
	else if (out_valid_q & resp_ready)
		out_valid_n = 1'b0;
end

wire s2_enter_from_s1  = (fstate == F_S1) & ~f_is_s1_add_q & s1_go_s2_w;
wire s2_enter_from_pre = (fstate == F_PRE_GO2) & ~od_i_q.div & ~od_i_q.rsq;
wire f_is_s2_add_n     = ((s2_enter_from_s1 | s2_enter_from_pre) & ~od_i_q.mul_only) |
                         (f_is_s2_add_q & ~hand_s2_to_add);
wire f_is_s2_mul_n     = ((s2_enter_from_s1 | s2_enter_from_pre) &  od_i_q.mul_only) |
                         (f_is_s2_mul_q & ~hand_s2_to_norm);
wire f_is_div_end_n    = ((fstate == F_DIV) & (d_cnt == 5'd0)) |
                         (f_is_div_end_q & ~hand_div_to_norm);

always_ff @(posedge clk) begin
	if (fstate == F_IDLE)
		f_s1_fast_add_q <= in_s1_fast_add;
end

/* synthesis translate_off */
logic sim_f_is_s1_add_q;
always_ff @(posedge clk) begin
	if (reset | flush) begin
		sim_f_is_s1_add_q <= 1'b0;
	end else begin
		sim_f_is_s1_add_q <= ((fstate == F_IDLE) & req_valid & in_s1_fast_add) |
		                     (sim_f_is_s1_add_q & ~hand_s1_to_add);
		if (f_is_s1_add_q != sim_f_is_s1_add_q)
			$fatal(1, "ppc604_fpu_pipe: f_s1_fast_add_q mismatch");
	end
end
/* synthesis translate_on */

always_ff @(posedge clk) begin
	if (reset | flush) begin
		fstate          <= F_IDLE;
		bstate          <= B_IDLE;
		out_valid_q     <= 1'b0;
		f_is_s2_add_q   <= 1'b0;
		f_is_s2_mul_q   <= 1'b0;
		f_is_div_end_q  <= 1'b0;
		b_is_idle_q     <= 1'b1;
		b_is_pack_q     <= 1'b0;
		b_is_rnd_fast_q <= 1'b0;
		out_v_dup_q     <= 1'b0;
	end
	else begin
		fstate          <= fstate_n;
		bstate          <= bstate_n;
		out_valid_q     <= out_valid_n;
		f_is_s2_add_q   <= f_is_s2_add_n;
		f_is_s2_mul_q   <= f_is_s2_mul_n;
		f_is_div_end_q  <= f_is_div_end_n;
		b_is_idle_q     <= (bstate_n == B_IDLE);
		b_is_pack_q     <= (bstate_n == B_PACK);
		b_is_rnd_fast_q <= (bstate_n == B_RND) & (b_rnd_fast_enter | b_rnd_fast_hold);
		out_v_dup_q     <= out_valid_n;
	end
end

assign req_ready   = (fstate == F_IDLE);
assign resp_valid  = out_valid_q;
assign result      = out_result;
assign result_we   = out_result_we;
assign fpscr_out   = out_fpscr;
assign cr_out      = out_cr;
assign fex         = out_fex;
assign set_out     = p_unpack_set12(out_set12);
assign fr_out      = out_fr;
assign fi_out      = out_fi;
assign fprf_we_out      = out_fprf_we;
assign fprf_out         = out_fprf;
assign cmp_out          = out_cmp;
assign early_rnd_done_o = b_is_rnd_fast_q |
                          (b_is_idle_q & (((fstate == F_S1) & od_w.simple) | ((fstate == F_OUT_WAIT) & f_sp_result_we)));

endmodule


module ppc604_fpu_wrap
(
	input  logic        clk,
	input  logic        reset,
	input  logic        flush,

	// Direct / queued FPU arithmetic & compare request port (EX -> FPU)
	input  logic        req_valid,
	output logic        req_ready,
	output logic        cq_req_ready_o,
	input  logic        req_cq_push,
	input  logic [31:0] req_pc,
	input  logic [31:0] req_insn,
	input  logic [4:0]  req_frd,
	input  logic        req_frd_wr,
	input  logic        req_fpscr_wr,
	input  logic        req_cr_wr,
	input  logic [2:0]  req_cr_fld,
	input  logic [4:0]  ctl_op,
	input  logic        ctl_single,
	input  logic        ctl_rc,
	input  logic [63:0] a,
	input  logic [63:0] b,
	input  logic [63:0] c,
	input  logic [31:0] fpscr_in,

	// Direct (non-queued) registered response port
	output logic        resp_valid,
	input  logic        resp_ready,
	output logic [63:0] result,
	output logic        result_we,
	output logic [31:0] fpscr_out,
	output logic [3:0]  cr_out,
	output logic        fex,
	output logic [31:0] set_out,
	output logic        fr_out,
	output logic        fi_out,
	output logic        fprf_we_out,
	output logic [4:0]  fprf_out,
	output logic        cmp_out,

	// In-order FP Completion Queue commit port (CQ -> WB)
	input  logic [31:0] arch_fpscr_in,
	input  logic        cq_pop_ready,
	output logic        cq_pop_valid,
	output logic [31:0] cq_pop_pc,
	output logic [31:0] cq_pop_insn,
	output logic [4:0]  cq_pop_frd,
	output logic        cq_pop_frd_we,
	output logic        cq_pop_fpscr_wr,
	output logic        cq_pop_cr_wr,
	output logic [2:0]  cq_pop_cr_fld,
	output logic [63:0] cq_pop_result,
	output logic [31:0] cq_pop_fpscr_out,
	output logic [3:0]  cq_pop_cr_out,
	output logic        cq_pop_fex,
	output logic [31:0] cq_fpr_busy,
	output logic [31:0] cq_fpr_raw_busy,
	output logic [1:0]  cq_alloc_ptr_o,
	output logic [2:0]  cq_slot_v_o,
	output logic [2:0]  cq_slot_raw_v_o,
	output logic [4:0]  cq_slot_frd0_o,
	output logic [4:0]  cq_slot_frd1_o,
	output logic [4:0]  cq_slot_frd2_o,
	output logic [4:0]  cq_head_frd_o,
	output logic        cq_pipe_byp_valid,
	output logic [4:0]  cq_pipe_byp_frd,
	output logic [3:0]  cq_count,
	output logic        cq_full,
	output logic        cq_empty,

	// Registered FPSCR direct-manipulation port (mtfsf/mtfsfi/mtfsb0/mtfsb1/mcrfs)
	input  logic        fsys_valid,
	input  logic [4:0]  fsys_op,
	input  logic [31:0] fsys_insn,
	input  logic [31:0] fsys_fpscr_in,
	input  logic [31:0] fsys_frb_lo,
	output logic        fsys_resp_valid,
	output logic [31:0] fsys_fpscr_out,
	output logic [3:0]  fsys_cr_out,
	output logic        fsys_fex_out,

	// Registered D2 -> WB lfs single-to-double denormal converter
	input  logic        lfs_valid_i,
	input  logic [31:0] lfs_word_i,
	output logic        lfs_valid_o,
	output logic [63:0] lfs_double_o,
	output logic [6:0]  lfs_cls_o,
	output logic        lfs_is_den_o,

	// Registered stfs double-to-single converter
	input  logic        stfs_valid_i,
	input  logic [63:0] stfs_double_i,
	output logic        stfs_valid_o,
	output logic [31:0] stfs_word_o
);

import DSPPC604_pkg::*;

// Pack/unpack the 12 sticky FPSCR exception bits (p[7:0] maps 1:1 to VX_ALL = 0x01F80700)
function automatic logic [11:0] pack_set12(input logic [31:0] s);
	pack_set12 = {s[28:19], s[9:8]};
endfunction

function automatic logic [31:0] unpack_set12(input logic [11:0] p);
	unpack_set12 = {3'd0, p[11:2], 9'd0, p[1:0], 8'd0};
endfunction

logic        pipe_req_ready;
logic        pipe_resp_valid;
logic        pipe_resp_ready;
logic [63:0] pipe_result;
logic        pipe_result_we;
logic [31:0] pipe_fpscr_out;
logic [3:0]  pipe_cr_out;
logic        pipe_fex;
logic [31:0] pipe_set_out;
logic        pipe_fr_out;
logic        pipe_fi_out;
logic        pipe_fprf_we_out;
logic [4:0]  pipe_fprf_out;
logic        pipe_cmp_out;
logic        pipe_early_rnd_done;
wire  [3:0]  _unused_pipe_cr = pipe_cr_out;

// 3-bit in-flight direct/CQ route tag FIFO + 3-slot Reservation-Station CQ ring (+ 1 registered cq_pop_* stage = 4 CQ slots)
function automatic logic [1:0] inc_mod3(input logic [1:0] x);
	inc_mod3 = (x == 2'd2) ? 2'd0 : (x + 2'd1);
endfunction

logic [2:0] im_is_cq_v;
logic [1:0] im_head, im_tail;
logic [1:0] im_cnt;

typedef struct packed {
	logic [31:0] pc;
	logic [31:0] insn;
	logic [4:0]  frd;
	logic        frd_wr;
	logic        fpscr_wr;
	logic        cr_wr;
	logic [2:0]  cr_fld;
} cq_meta_t;

typedef struct packed {
	logic [63:0] value;
	logic        we;
	logic [11:0] set12;
	logic        has_vx;
	logic        fr;
	logic        fi;
	logic        fprf_we;
	logic [4:0]  fprf;
	logic        is_cmp;
} cq_res_t;

localparam int CQ_RES_W = $bits(cq_res_t);

cq_meta_t                     cq_m0, cq_m1, cq_m2;
(* ramstyle = "M10K, no_rw_check" *) logic [CQ_RES_W-1:0] cq_r_ram [0:3];
logic [CQ_RES_W-1:0]          cq_r_ram_q, cq_r_byp_q;
logic                         cq_r_use_byp_q;
logic [2:0]                   cq_alloc_v;
(* maxfan = 24 *) logic [1:0] cq_head;
logic [1:0]                   cq_wb_ptr;
logic [1:0]                   cq_alloc_ptr;
logic [1:0]                   cq_ring_cnt;
logic [1:0]                   cq_r_cnt;
(* maxfan = 16 *) logic       cq_r_empty_q;
logic [3:0]                   cq_total_cnt;

assign cq_count = cq_total_cnt;
assign cq_full  = (cq_ring_cnt == 2'd3) | (im_cnt == 2'd3);
assign cq_empty = (cq_total_cnt == 4'd0);

wire req_can_accept   = pipe_req_ready & (im_cnt < 2'd3) & (~req_cq_push | (cq_ring_cnt < 2'd3));
wire req_fire         = req_valid & req_can_accept;
wire cq_alloc_fire    = req_fire & req_cq_push;
assign req_ready      = req_can_accept;
assign cq_req_ready_o = pipe_req_ready & (im_cnt < 2'd3) & (cq_ring_cnt < 2'd3);

wire im_head_raw_cq = (im_head == 2'd0) ? im_is_cq_v[0] : (im_head == 2'd1) ? im_is_cq_v[1] : im_is_cq_v[2];
wire im_head_is_cq  = (im_cnt != 2'd0) & im_head_raw_cq;

// CQ slots are pre-allocated on issue, so CQ completion never stalls u_fpu_pipe
wire cq_pop_free    = ~cq_pop_valid | cq_pop_ready;
wire cq_do_pop      = ~cq_r_empty_q & cq_pop_free;
wire pipe_to_cq     = pipe_resp_valid & im_head_is_cq;
wire cq_bypass      = pipe_to_cq & cq_r_empty_q & cq_pop_free;
wire cq_fifo_push   = pipe_to_cq & ~cq_bypass;
wire pipe_to_direct = pipe_resp_valid & (im_cnt != 2'd0) & ~im_head_raw_cq;
assign pipe_resp_ready = im_head_is_cq | resp_ready;

ppc604_fpu_pipe u_fpu_pipe (
	.clk         (clk),
	.reset       (reset),
	.flush       (flush),
	.req_valid   (req_fire),
	.req_ready   (pipe_req_ready),
	.ctl_op      (ctl_op),
	.ctl_single  (ctl_single),
	.ctl_rc      (ctl_rc),
	.a           (a),
	.b           (b),
	.c           (c),
	.fpscr_in    (fpscr_in),
	.resp_valid  (pipe_resp_valid),
	.resp_ready  (pipe_resp_ready),
	.result      (pipe_result),
	.result_we   (pipe_result_we),
	.fpscr_out   (pipe_fpscr_out),
	.cr_out      (pipe_cr_out),
	.fex         (pipe_fex),
	.set_out     (pipe_set_out),
	.fr_out      (pipe_fr_out),
	.fi_out      (pipe_fi_out),
	.fprf_we_out      (pipe_fprf_we_out),
	.fprf_out         (pipe_fprf_out),
	.cmp_out          (pipe_cmp_out),
	.early_rnd_done_o (pipe_early_rnd_done)
);

// Direct response outputs (registered inside u_fpu_pipe)
assign resp_valid  = pipe_to_direct;
assign result      = pipe_result;
assign result_we   = pipe_result_we;
assign fpscr_out   = pipe_fpscr_out;
assign cr_out      = pipe_cr_out;
assign fex         = pipe_fex;
assign set_out     = pipe_set_out;
assign fr_out      = pipe_fr_out;
assign fi_out      = pipe_fi_out;
assign fprf_we_out = pipe_fprf_we_out;
assign fprf_out    = pipe_fprf_out;
assign cmp_out     = pipe_cmp_out;

wire [11:0] pipe_s12_w = pack_set12(pipe_set_out);
cq_meta_t   cq_meta_push_w;
cq_res_t    pipe_res_w;
always_comb begin
	cq_meta_push_w.pc       = req_pc;
	cq_meta_push_w.insn     = req_insn;
	cq_meta_push_w.frd      = req_frd;
	cq_meta_push_w.frd_wr   = req_frd_wr;
	cq_meta_push_w.fpscr_wr = req_fpscr_wr;
	cq_meta_push_w.cr_wr    = req_cr_wr;
	cq_meta_push_w.cr_fld   = req_cr_fld;

	pipe_res_w.value        = pipe_result;
	pipe_res_w.we           = pipe_result_we;
	pipe_res_w.set12        = pipe_s12_w;
	pipe_res_w.has_vx       = |pipe_s12_w[7:0];
	pipe_res_w.fr           = pipe_fr_out;
	pipe_res_w.fi           = pipe_fi_out;
	pipe_res_w.fprf_we      = pipe_fprf_we_out;
	pipe_res_w.fprf         = pipe_fprf_out;
	pipe_res_w.is_cmp       = pipe_cmp_out;
end

// 3:1 CQ head metadata mux + M10K-backed result FIFO (1-entry bypass avoids same-address RDW)
cq_meta_t cq_hm;
cq_res_t  cq_hr_fifo, cq_hr;
always_comb begin
	case (cq_head)
		2'd0:    cq_hm = cq_m0;
		2'd1:    cq_hm = cq_m1;
		default: cq_hm = cq_m2;
	endcase
end
assign cq_hr_fifo = cq_r_use_byp_q ? cq_res_t'(cq_r_byp_q) : cq_res_t'(cq_r_ram_q);
assign cq_hr      = cq_r_empty_q ? pipe_res_w : cq_hr_fifo;

// Parallel pre-muxed FPSCR FX/FEX/VX commit merge
function automatic logic [31:0] merge_cq_fpscr(
	input logic [31:0] base_f,
	input logic        base_vx_in,
	input logic        fpscr_wr,
	input cq_res_t     hr
);
	logic [11:0] b12;
	logic [3:0]  nexc;
	logic        vx, ox, ux, zx, xx, fex_b, fx_b;
	logic [31:0] m;
	begin
		b12   = pack_set12(base_f);
		nexc  = {
			|(hr.set12[11:9] & ~b12[11:9]),
			|(hr.set12[8:6]  & ~b12[8:6]),
			|(hr.set12[5:3]  & ~b12[5:3]),
			|(hr.set12[2:0]  & ~b12[2:0])
		};
		vx    = base_vx_in | hr.has_vx;
		ox    = base_f[28] | hr.set12[11];
		ux    = base_f[27] | hr.set12[10];
		zx    = base_f[26] | hr.set12[9];
		xx    = base_f[25] | hr.set12[8];
		fex_b = (vx & base_f[7]) | (ox & base_f[6]) |
		        (ux & base_f[5]) | (zx & base_f[4]) |
		        (xx & base_f[3]);
		fx_b  = base_f[31] | (|nexc);
		if (fpscr_wr) begin
			m        = base_f | unpack_set12(hr.set12);
			m[31]    = fx_b;
			m[30]    = fex_b;
			m[29]    = vx;
			if (~hr.is_cmp) begin
				m[18] = hr.fr;
				m[17] = hr.fi;
			end
			if (hr.fprf_we)
				m[16:12] = hr.is_cmp ? {base_f[16], hr.fprf[3:0]} : hr.fprf;
		end
		else begin
			m = base_f;
		end
		merge_cq_fpscr = m;
	end
endfunction

wire        cq_fwd_fpscr      = cq_pop_valid & cq_pop_fpscr_wr;
wire        arch_vx           = |(arch_fpscr_in & 32'h01F80700);
wire [31:0] cq_base_f         = cq_fwd_fpscr ? cq_pop_fpscr_out     : arch_fpscr_in;
wire        cq_base_vx        = cq_fwd_fpscr ? cq_pop_fpscr_out[29] : arch_vx;
wire [31:0] cq_h_fpscr_merged = merge_cq_fpscr(cq_base_f, cq_base_vx, cq_hm.fpscr_wr, cq_hr);
wire [3:0]  cq_h_cr_merged    = cq_hr.is_cmp ? cq_hr.fprf[3:0] : cq_h_fpscr_merged[31:28];

wire pipe_done_fire = pipe_resp_valid & pipe_resp_ready & (im_cnt != 2'd0);
wire cq_commit_load = cq_do_pop | cq_bypass;
wire cq_retire_fire = cq_pop_valid & cq_pop_ready;
wire cq_early_byp_w = pipe_early_rnd_done & ~pipe_resp_valid & im_head_is_cq & cq_r_empty_q & cq_pop_free;
wire cq_head_fwd_w  = cq_commit_load | cq_early_byp_w;
wire [1:0] next_cq_head = (reset | flush) ? 2'd0 : (cq_commit_load ? inc_mod3(cq_head) : cq_head);
wire       cq_r_same_rw = cq_fifo_push & (cq_wb_ptr == next_cq_head);

assign cq_alloc_ptr_o  = cq_alloc_ptr;
assign cq_slot_v_o     = {cq_alloc_v[2] & cq_m2.frd_wr, cq_alloc_v[1] & cq_m1.frd_wr, cq_alloc_v[0] & cq_m0.frd_wr};
assign cq_slot_raw_v_o = {
	cq_slot_v_o[2] & ~(cq_head_fwd_w & (cq_head == 2'd2)),
	cq_slot_v_o[1] & ~(cq_head_fwd_w & (cq_head == 2'd1)),
	cq_slot_v_o[0] & ~(cq_head_fwd_w & (cq_head == 2'd0))
};
assign cq_slot_frd0_o  = cq_m0.frd;
assign cq_slot_frd1_o  = cq_m1.frd;
assign cq_slot_frd2_o  = cq_m2.frd;
assign cq_head_frd_o   = cq_hm.frd;

always_comb begin
	cq_fpr_busy     = 32'd0;
	cq_fpr_raw_busy = 32'd0;
	if (cq_slot_v_o[0]) begin
		cq_fpr_busy[cq_m0.frd] = 1'b1;
		if (cq_slot_raw_v_o[0])
			cq_fpr_raw_busy[cq_m0.frd] = 1'b1;
	end
	if (cq_slot_v_o[1]) begin
		cq_fpr_busy[cq_m1.frd] = 1'b1;
		if (cq_slot_raw_v_o[1])
			cq_fpr_raw_busy[cq_m1.frd] = 1'b1;
	end
	if (cq_slot_v_o[2]) begin
		cq_fpr_busy[cq_m2.frd] = 1'b1;
		if (cq_slot_raw_v_o[2])
			cq_fpr_raw_busy[cq_m2.frd] = 1'b1;
	end
	if (cq_pop_valid & cq_pop_frd_we)
		cq_fpr_busy[cq_pop_frd] = 1'b1;
end

// Reset-free scalar CQ metadata, M10K result FIFO, and commit payload registers
always_ff @(posedge clk) begin
	if (cq_alloc_fire & (cq_alloc_ptr == 2'd0)) cq_m0 <= cq_meta_push_w;
	if (cq_alloc_fire & (cq_alloc_ptr == 2'd1)) cq_m1 <= cq_meta_push_w;
	if (cq_alloc_fire & (cq_alloc_ptr == 2'd2)) cq_m2 <= cq_meta_push_w;

	if (cq_fifo_push)
		cq_r_ram[cq_wb_ptr] <= pipe_res_w;
	cq_r_ram_q <= cq_r_ram[next_cq_head];
	if (cq_r_same_rw)
		cq_r_byp_q <= pipe_res_w;

	if (cq_pop_free) begin
		cq_pop_pc        <= cq_hm.pc;
		cq_pop_insn      <= cq_hm.insn;
		cq_pop_frd       <= cq_hm.frd;
		cq_pop_frd_we    <= cq_hm.frd_wr & cq_hr.we;
		cq_pop_fpscr_wr  <= cq_hm.fpscr_wr;
		cq_pop_cr_wr     <= cq_hm.cr_wr;
		cq_pop_cr_fld    <= cq_hm.cr_fld;
		cq_pop_result    <= cq_hr.value;
		cq_pop_fpscr_out <= cq_h_fpscr_merged;
		cq_pop_cr_out    <= cq_h_cr_merged;
		cq_pop_fex       <= cq_h_fpscr_merged[30];
	end
	if (cq_early_byp_w)
		cq_pipe_byp_frd <= cq_hm.frd;
end

// Control pointers, valid masks, and counters
always_ff @(posedge clk) begin
	cq_pipe_byp_valid <= cq_early_byp_w & cq_hm.frd_wr & ~(reset | flush);
	cq_r_use_byp_q    <= cq_r_same_rw & ~(reset | flush);
	if (req_fire) begin
		im_is_cq_v[im_tail] <= req_cq_push;
		im_tail             <= inc_mod3(im_tail);
	end
	if (pipe_done_fire)
		im_head <= inc_mod3(im_head);
	case ({req_fire, pipe_done_fire})
		2'b10:   im_cnt <= im_cnt + 2'd1;
		2'b01:   im_cnt <= im_cnt - 2'd1;
		default: ;
	endcase

	if (cq_commit_load) begin
		cq_alloc_v[cq_head] <= 1'b0;
		cq_head             <= inc_mod3(cq_head);
	end
	if (cq_alloc_fire) begin
		cq_alloc_v[cq_alloc_ptr] <= 1'b1;
		cq_alloc_ptr             <= inc_mod3(cq_alloc_ptr);
	end
	if (pipe_to_cq)
		cq_wb_ptr <= inc_mod3(cq_wb_ptr);

	case ({cq_alloc_fire, cq_commit_load})
		2'b10:   cq_ring_cnt <= cq_ring_cnt + 2'd1;
		2'b01:   cq_ring_cnt <= cq_ring_cnt - 2'd1;
		default: ;
	endcase

	case ({cq_fifo_push, cq_do_pop})
		2'b10: begin
			cq_r_cnt     <= cq_r_cnt + 2'd1;
			cq_r_empty_q <= 1'b0;
		end
		2'b01: begin
			cq_r_cnt     <= cq_r_cnt - 2'd1;
			cq_r_empty_q <= (cq_r_cnt == 2'd1);
		end
		default: ;
	endcase

	if (cq_commit_load)
		cq_pop_valid <= 1'b1;
	else if (cq_pop_ready)
		cq_pop_valid <= 1'b0;

	case ({cq_alloc_fire, cq_retire_fire})
		2'b10:   cq_total_cnt <= cq_total_cnt + 4'd1;
		2'b01:   cq_total_cnt <= cq_total_cnt - 4'd1;
		default: ;
	endcase

	if (reset | flush) begin
		im_is_cq_v   <= 3'd0;
		im_head      <= 2'd0;
		im_tail      <= 2'd0;
		im_cnt       <= 2'd0;
		cq_alloc_v   <= 3'd0;
		cq_head      <= 2'd0;
		cq_wb_ptr    <= 2'd0;
		cq_alloc_ptr <= 2'd0;
		cq_ring_cnt  <= 2'd0;
		cq_r_cnt     <= 2'd0;
		cq_r_empty_q <= 1'b1;
		cq_total_cnt      <= 4'd0;
		cq_pop_valid      <= 1'b0;
		cq_pipe_byp_valid <= 1'b0;
	end
end

// ---- 2-stage pipelined FPSCR direct-manipulation unit (factored clr/set masks prevent 34:1 mux bloat) ----
localparam logic [31:0] FSYS_EXC_BITS = 32'h9FF80700;
localparam logic [31:0] FSYS_VX_ALL   = 32'h01F80700;
localparam logic [31:0] FSYS_WRITABLE = 32'h9FFFF7FF;

wire _unused_fsys_insn = |{fsys_insn[31:26], fsys_insn[16], fsys_insn[11:0]};

wire fsys_is_mtfsf  = (sys_op_t'(fsys_op) == SYS_MTFSF);
wire fsys_is_mtfsfi = (sys_op_t'(fsys_op) == SYS_MTFSFI);
wire fsys_is_mtfsb0 = (sys_op_t'(fsys_op) == SYS_MTFSB0);
wire                fsys_is_mtfsb1 = (sys_op_t'(fsys_op) == SYS_MTFSB1);
wire fsys_is_mcrfs  = (sys_op_t'(fsys_op) == SYS_MCRFS);

logic [31:0] fsys_n_w;
logic [3:0]  fsys_cr_w;
always_comb begin
	logic [7:0]  fm;
	logic [2:0]  crfd, crfs;
	logic [3:0]  imm;
	logic [31:0] fm_mask, fld_mask, src_mask, bit_mask, clr_w, set_w;

	fm   = fsys_insn[24:17];
	crfd = fsys_insn[25:23];
	crfs = fsys_insn[20:18];
	imm  = fsys_insn[15:12];

	for (int f = 0; f < 8; f++) begin
		fm_mask[31 - 4*f -: 4]  = {4{fm[7 - f]}};
		fld_mask[31 - 4*f -: 4] = {4{crfd == 3'(f)}};
		src_mask[31 - 4*f -: 4] = {4{crfs == 3'(f)}};
	end
	for (int bi = 0; bi < 32; bi++)
		bit_mask[31 - bi] = (fsys_insn[25:21] == 5'(bi));

	clr_w = ((
		({32{fsys_is_mtfsf}}  & fm_mask)  |
		({32{fsys_is_mtfsfi}} & fld_mask) |
		({32{fsys_is_mtfsb0}} & bit_mask)
	) & FSYS_WRITABLE) | ({32{fsys_is_mcrfs}} & src_mask & FSYS_EXC_BITS);

	set_w = (
		({32{fsys_is_mtfsf}}  & fm_mask  & fsys_frb_lo) |
		({32{fsys_is_mtfsfi}} & fld_mask & {8{imm}})    |
		({32{fsys_is_mtfsb1}} & bit_mask)
	) & FSYS_WRITABLE;

	fsys_n_w = (fsys_fpscr_in & ~clr_w) | set_w;
	if (fsys_is_mtfsb1 & (|(bit_mask & FSYS_EXC_BITS & ~fsys_fpscr_in)))
		fsys_n_w[31] = 1'b1;

	case (crfs)
		3'd0:    fsys_cr_w = fsys_fpscr_in[31:28];
		3'd1:    fsys_cr_w = fsys_fpscr_in[27:24];
		3'd2:    fsys_cr_w = fsys_fpscr_in[23:20];
		3'd3:    fsys_cr_w = fsys_fpscr_in[19:16];
		3'd4:    fsys_cr_w = fsys_fpscr_in[15:12];
		3'd5:    fsys_cr_w = fsys_fpscr_in[11:8];
		3'd6:    fsys_cr_w = fsys_fpscr_in[7:4];
		default: fsys_cr_w = fsys_fpscr_in[3:0];
	endcase
end

logic        fsys_v_q;
logic [31:0] fsys_n_q;
logic [3:0]  fsys_cr_q;

wire fsys_vx_w  = |(fsys_n_q & FSYS_VX_ALL);
wire fsys_fex_w = (fsys_vx_w & fsys_n_q[7])    | (fsys_n_q[28] & fsys_n_q[6]) |
                  (fsys_n_q[27] & fsys_n_q[5]) | (fsys_n_q[26] & fsys_n_q[4]) |
                  (fsys_n_q[25] & fsys_n_q[3]);

always_ff @(posedge clk) begin
	fsys_v_q  <= fsys_valid & ~reset & ~flush;
	fsys_n_q  <= fsys_n_w;
	fsys_cr_q <= fsys_cr_w;

	fsys_resp_valid <= fsys_v_q & ~reset & ~flush;
	fsys_fpscr_out  <= {fsys_n_q[31], fsys_fex_w, fsys_vx_w, fsys_n_q[28:0]};
	fsys_cr_out     <= fsys_cr_q;
end
assign fsys_fex_out = fsys_fpscr_out[30];

// ---- 2-stage registered D2 -> WB lfs single-to-double denormal converter ----
function automatic logic [4:0] lzc23_1based(input logic [22:0] f);
	begin
		lzc23_1based = 5'd23;
		for (int k = 0; k < 23; k++) begin
			if (f[k]) lzc23_1based = 5'(23 - k);
		end
	end
endfunction

logic        lfs_v_q;
logic [31:0] lfs_w_q;
logic [4:0]  lfs_lzc_q;
logic        lfs_ez_q, lfs_ef_q, lfs_fz_q;

wire         lfs_den_w = lfs_ez_q & ~lfs_fz_q;
wire [22:0]  lfs_sh_w  = lfs_w_q[22:0] << lfs_lzc_q;
wire [10:0]  lfs_exp_w = 11'd897 - {6'd0, lfs_lzc_q};

fp_cls_t lfs_cls_w;
always_comb begin
	lfs_cls_w.s    = lfs_w_q[31];
	lfs_cls_w.ez   = lfs_ez_q & lfs_fz_q;
	lfs_cls_w.zero = lfs_ez_q & lfs_fz_q;
	lfs_cls_w.den  = 1'b0;
	lfs_cls_w.inf  = lfs_ef_q & lfs_fz_q;
	lfs_cls_w.nan  = lfs_ef_q & ~lfs_fz_q;
	lfs_cls_w.snan = lfs_ef_q & ~lfs_fz_q & ~lfs_w_q[22];
end

logic [63:0] lfs_dbl_w;
always_comb begin
	if (lfs_den_w)
		lfs_dbl_w = {lfs_w_q[31], lfs_exp_w, lfs_sh_w, 29'd0};
	else if (lfs_ez_q | lfs_ef_q)
		lfs_dbl_w = {lfs_w_q[31], lfs_w_q[30], {3{lfs_w_q[30]}}, lfs_w_q[29:0], 29'd0};
	else
		lfs_dbl_w = {lfs_w_q[31], lfs_w_q[30], {3{~lfs_w_q[30]}}, lfs_w_q[29:0], 29'd0};
end

always_ff @(posedge clk) begin
	lfs_v_q   <= lfs_valid_i & ~reset & ~flush;
	lfs_w_q   <= lfs_word_i;
	lfs_lzc_q <= lzc23_1based(lfs_word_i[22:0]);
	lfs_ez_q  <= (lfs_word_i[30:23] == 8'd0);
	lfs_ef_q  <= (lfs_word_i[30:23] == 8'hFF);
	lfs_fz_q  <= (lfs_word_i[22:0]  == 23'd0);

	lfs_valid_o  <= lfs_v_q & ~reset & ~flush;
	lfs_double_o <= lfs_dbl_w;
	lfs_cls_o    <= lfs_cls_w;
	lfs_is_den_o <= lfs_den_w;
end

// ---- 2-stage registered stfs double-to-single converter ----
wire [10:0]  stfs_sh_w = 11'd897 - stfs_double_i[62:52];
wire         stfs_unused_lo = |stfs_double_i[28:0];
wire         _unused_stfs = stfs_unused_lo;

logic         stfs_v_q;
logic [63:29] stfs_hi_q;
logic         stfs_den_q;
logic         stfs_zero_q;
logic [4:0]   stfs_sh_q;

wire [23:0] stfs_m_w = stfs_zero_q ? 24'd0 : ({1'b1, stfs_hi_q[51:29]} >> stfs_sh_q);

always_ff @(posedge clk) begin
	stfs_v_q    <= stfs_valid_i & ~reset & ~flush;
	stfs_hi_q   <= stfs_double_i[63:29];
	stfs_den_q  <= (stfs_double_i[62:52] <= 11'd896);
	stfs_zero_q <= (stfs_double_i[62:52] <= 11'd873);
	stfs_sh_q   <= stfs_sh_w[4:0];

	stfs_valid_o <= stfs_v_q & ~reset & ~flush;
	stfs_word_o  <= stfs_den_q ? {stfs_hi_q[63], 8'd0, stfs_m_w[22:0]}
	                           : {stfs_hi_q[63:62], stfs_hi_q[58:29]};
end

endmodule

`default_nettype wire

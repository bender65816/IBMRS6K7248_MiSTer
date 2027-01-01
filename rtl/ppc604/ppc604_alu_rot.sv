`default_nettype none

// Fast PowerPC 604/604e EX-stage ALU, barrel rotator/shifter, branch resolver,
// and dedicated parallel 32-bit AGU (MPC604UM Ch. 2, Ch. 6).
// Consumes the ID/RF pre-fetched 32-bit (mb, me) mask for rlwinm/rlwimi/rlwnm.

module ppc604_alu_rot
(
	input  logic [2:0]  alu_op,
	input  logic        inv_a,
	input  logic [1:0]  cin,
	input  logic [1:0]  log_op,
	input  logic        log_inv_b,
	input  logic        log_inv_out,
	input  logic [2:0]  rot_op,
	input  logic        sh_reg,
	input  logic [4:0]  sh,
	input  logic [31:0] prefetched_mask,
	input  logic        ext_byte,
	input  logic        is_signed,
	input  logic        oe,

	input  logic [31:0] a,
	input  logic [31:0] b,
	input  logic        ca_in,
	input  logic        so_in,

	// Parallel 32-bit AGU feeding D1 directly
	input  logic [31:0] agu_base,
	input  logic [31:0] agu_offset,
	input  logic        agu_dcbz,
	output logic [31:0] agu_ea,
	output logic [31:0] agu_ea_raw,

	// tw / twi condition check
	input  logic [4:0]  trap_to,
	output logic        trap_hit,

	// Branch condition and target resolution
	input  logic [1:0]  br_kind,
	input  logic        br_aa,
	input  logic        br_cf,
	input  logic [4:0]  br_bo,
	input  logic [4:0]  br_bi,
	input  logic [31:0] pc,
	input  logic [31:0] br_imm,
	input  logic [29:0] br_cf_tgt,
	input  logic [31:0] cr_in,
	input  logic [31:0] lr_in,
	input  logic [31:0] ctr_in,
	input  logic [31:0] pred_pc,
	output logic        br_taken,
	output logic        br_ctr_dec,
	output logic [31:0] ctr_next,
	output logic [31:0] br_target,
	output logic [31:0] seq_pc,
	output logic [31:0] next_pc,
	output logic        br_mispredict,

	// ALU results and flags
	output logic [31:0] result,
	output logic        ca_out,
	output logic        ov_out,
	output logic        so_out,
	output logic [3:0]  cr_out
);

import DSPPC604_pkg::*;

// Parallel AGU (no inv_a or carry-in muxes before the carry chain)
wire [31:0] ea_sum = agu_base + agu_offset;
assign agu_ea_raw  = ea_sum;
assign agu_ea      = agu_dcbz ? {ea_sum[31:5], 5'b00000} : ea_sum;

// 32-bit adder (add*, subf*, neg, cmp*, tw*)
wire [31:0] add_a   = inv_a ? ~a : a;
wire        add_ci  = (cin_t'(cin) == CIN_ONE) | ((cin_t'(cin) == CIN_CA) & ca_in);
wire [32:0] add_sum = {1'b0, add_a} + {1'b0, b} + {32'd0, add_ci};
wire        add_ov  = (add_a[31] == b[31]) & (add_sum[31] != add_a[31]);

// Compare and trap evaluation (decoded as b - a; eq factored to final 2:1 mux)
wire s_ge = add_sum[31] ^ add_ov;
wire u_lt = add_sum[32];
logic eq, lt_u, lt_s, lt, gt;
always_comb begin
	eq       = (a == b);
	lt_u     = u_lt & ~eq;
	lt_s     = ~s_ge & ~eq;
	lt       = is_signed ? lt_s : lt_u;
	gt       = ~lt & ~eq;
	trap_hit = eq ? trap_to[2]
	              : ((s_ge ? trap_to[3] : trap_to[4]) |
	                 (u_lt ? trap_to[1] : trap_to[0]));
end

// Logical operations
logic [31:0] log_b;
logic [31:0] log_raw;
logic [31:0] log_res;

always_comb begin
	log_b = log_inv_b ? ~b : b;
	case (log_op_t'(log_op))
		LOG_OR:  log_raw = a | log_b;
		LOG_XOR: log_raw = a ^ log_b;
		default: log_raw = a & log_b;
	endcase
	log_res = log_inv_out ? ~log_raw : log_raw;
end

// Dedicated low-depth left rotator (rlwinm/rlwnm/rlwimi/slw) and right shifter
// (srw/sraw), plus meet-in-the-middle zero-detect:
//   (rotl(a, s[4:0]) & M) != 0  <==>  (rotl(a, s[1:0]) & rotr(M, 4*s[4:2])) != 0
// Rotating a left by s[1:0] (L2) in parallel with rotating M right by 4*s[3:2]
// (L2) and speculating s[4]=0/1 cuts rlwinm/rlwnm/rlwimi zero & CR0 to 6 LUTs.
// Prefix-OR trees on a likewise compute sr_z, slw_z, and sraw_ca in 5-6 LUTs.
wire [5:0]  sh_n     = sh_reg ? b[5:0] : {1'b0, sh};
wire        is_slw   = (rot_op_t'(rot_op) == ROT_SLW);
wire        is_imi   = (rot_op_t'(rot_op) == ROT_RLWIMI);
wire        is_sraw  = (rot_op_t'(rot_op) == ROT_SRAW);
wire        is_rsh   = (rot_op_t'(rot_op) == ROT_SRW) | is_sraw;
wire        is_rlw   = ~is_rsh & ~is_slw;

// Left rotate stages 1 & 2 (L2, L3) + parallel mask right-rotate by 4*sh_n[3:2] (L2)
logic [31:0] rl_s1, rl_s2, mr_s1;
always_comb begin
	case (sh_n[1:0])
		2'd1:    rl_s1 = {a[30:0], a[31]};
		2'd2:    rl_s1 = {a[29:0], a[31:30]};
		2'd3:    rl_s1 = {a[28:0], a[31:29]};
		default: rl_s1 = a;
	endcase
	case (sh_n[3:2])
		2'd1:    rl_s2 = {rl_s1[27:0], rl_s1[31:28]};
		2'd2:    rl_s2 = {rl_s1[23:0], rl_s1[31:24]};
		2'd3:    rl_s2 = {rl_s1[19:0], rl_s1[31:20]};
		default: rl_s2 = rl_s1;
	endcase
	case (sh_n[3:2])
		2'd1:    mr_s1 = {prefetched_mask[3:0],  prefetched_mask[31:4]};
		2'd2:    mr_s1 = {prefetched_mask[7:0],  prefetched_mask[31:8]};
		2'd3:    mr_s1 = {prefetched_mask[11:0], prefetched_mask[31:12]};
		default: mr_s1 = prefetched_mask;
	endcase
end

// Stage 3 merged with mask/insert (L4: 1 LUT5 for rlw_res, 1 LUT4 for slw_res)
wire [31:0] imi_b = is_imi ? b : 32'd0;
logic [31:0] sl_mask_g, rlw_res, slw_res;
always_comb begin
	for (int k = 0; k < 32; k++) begin : g_left_m
		logic rbit;
		sl_mask_g[k] = ~sh_n[5] & (sh_n[4:0] <= k[4:0]);
		rbit         = sh_n[4] ? rl_s2[k ^ 16] : rl_s2[k];
		rlw_res[k]   = prefetched_mask[k] ? rbit : imi_b[k];
		slw_res[k]   = sl_mask_g[k] & rbit;
	end
end

// Right shift stages 1 & 2 (L2, L3) + merged stage 3 (L4)
wire        sr_fill = is_sraw & a[31];
logic [31:0] sr_s1, sr_s2, sr_w;
always_comb begin
	case (sh_n[1:0])
		2'd1:    sr_s1 = {sr_fill, a[31:1]};
		2'd2:    sr_s1 = {{2{sr_fill}}, a[31:2]};
		2'd3:    sr_s1 = {{3{sr_fill}}, a[31:3]};
		default: sr_s1 = a;
	endcase
	case (sh_n[3:2])
		2'd1:    sr_s2 = {{4{sr_fill}},  sr_s1[31:4]};
		2'd2:    sr_s2 = {{8{sr_fill}},  sr_s1[31:8]};
		2'd3:    sr_s2 = {{12{sr_fill}}, sr_s1[31:12]};
		default: sr_s2 = sr_s1;
	endcase
	for (int k = 0; k < 32; k++) begin : g_sr_w
		if (k >= 16)
			sr_w[k] = (sh_n[5] | sh_n[4]) ? sr_fill : sr_s2[k];
		else
			sr_w[k] = sh_n[5] ? sr_fill : (sh_n[4] ? sr_s2[k + 16] : sr_s2[k]);
	end
end

// 2-level nibble prefix-OR shift flags (sr_z, slw_z, sraw_ca):
// Selects 4-bit boundary nibble & upper-nibble OR by sh_n[4:2] in parallel,
// bit-reversing the slw nibble so srw/sraw and slw share ONE 6-input LUT6
// intra-nibble check (finishes sh_fast_z at L5 -> zero/cr_out at L6!).
logic [7:0] a_nib_or;
logic [7:0] nib_hi_or, nib_lo_or;
logic [7:0] ca_in_nib, ca_g_nz;

always_comb begin
	for (int g = 0; g < 8; g++) begin : g_nib_or
		a_nib_or[g] = |a[4*g +: 4];
	end
	for (int g = 0; g < 8; g++) begin : g_nib_pfor
		logic [3:0] nh;
		nh = a[4*g +: 4];
		nib_hi_or[g] = (g == 7) ? 1'b0 : |(a_nib_or >> (g + 1));
		nib_lo_or[g] = (g == 7) ? 1'b0 : |(a_nib_or & (8'hFF >> (g + 1)));

		// For sraw carry by s = 4*g + lo: lost bits are a[4*g + lo - 1 : 0]
		case (sh_n[1:0])
			2'd1:    ca_in_nib[g] = nh[0];
			2'd2:    ca_in_nib[g] = |nh[1:0];
			2'd3:    ca_in_nib[g] = |nh[2:0];
			default: ca_in_nib[g] = 1'b0;
		endcase
		ca_g_nz[g] = ca_in_nib[g] | ((g == 0) ? 1'b0 : |(a_nib_or & (8'hFF >> (8 - g))));
	end
end

// L2: four 4:1 nibble selects on sh_n[3:2] -> L3: single 4:1 LUT6 on {is_rsh, sh_n[4]}
logic [3:0] sr_q0, sr_q1, sl_q0, sl_q1;
logic       up_sr0, up_sr1, up_sl0, up_sl1;
logic [3:0] sh_bnd_nib;
logic       sh_up_or;
logic       sh_in_nz;
always_comb begin
	case (sh_n[3:2])
		2'd1: begin
			sr_q0  = a[7:4];   sr_q1  = a[23:20];
			sl_q0  = {a[24], a[25], a[26], a[27]};
			sl_q1  = {a[8],  a[9],  a[10], a[11]};
			up_sr0 = nib_hi_or[1]; up_sr1 = nib_hi_or[5];
			up_sl0 = nib_lo_or[1]; up_sl1 = nib_lo_or[5];
		end
		2'd2: begin
			sr_q0  = a[11:8];  sr_q1  = a[27:24];
			sl_q0  = {a[20], a[21], a[22], a[23]};
			sl_q1  = {a[4],  a[5],  a[6],  a[7]};
			up_sr0 = nib_hi_or[2]; up_sr1 = nib_hi_or[6];
			up_sl0 = nib_lo_or[2]; up_sl1 = nib_lo_or[6];
		end
		2'd3: begin
			sr_q0  = a[15:12]; sr_q1  = a[31:28];
			sl_q0  = {a[16], a[17], a[18], a[19]};
			sl_q1  = {a[0],  a[1],  a[2],  a[3]};
			up_sr0 = nib_hi_or[3]; up_sr1 = nib_hi_or[7];
			up_sl0 = nib_lo_or[3]; up_sl1 = nib_lo_or[7];
		end
		default: begin
			sr_q0  = a[3:0];   sr_q1  = a[19:16];
			sl_q0  = {a[28], a[29], a[30], a[31]};
			sl_q1  = {a[12], a[13], a[14], a[15]};
			up_sr0 = nib_hi_or[0]; up_sr1 = nib_hi_or[4];
			up_sl0 = nib_lo_or[0]; up_sl1 = nib_lo_or[4];
		end
	endcase

	case ({is_rsh, sh_n[4]})
		2'b00:   begin sh_bnd_nib = sl_q0; sh_up_or = up_sl0; end
		2'b01:   begin sh_bnd_nib = sl_q1; sh_up_or = up_sl1; end
		2'b10:   begin sh_bnd_nib = sr_q0; sh_up_or = up_sr0; end
		default: begin sh_bnd_nib = sr_q1; sh_up_or = up_sr1; end
	endcase

	case (sh_n[1:0])
		2'd1:    sh_in_nz = |sh_bnd_nib[3:1];
		2'd2:    sh_in_nz = |sh_bnd_nib[3:2];
		2'd3:    sh_in_nz = sh_bnd_nib[3];
		default: sh_in_nz = |sh_bnd_nib[3:0];
	endcase
end

wire ca_nz     = ca_g_nz[sh_n[4:2]];
wire sh_fast_z = ~sr_fill & (sh_n[5] | ~(sh_in_nz | sh_up_or));
wire sraw_ca   = a[31] & (sh_n[5] | ca_nz);

// Meet-in-the-middle zero-detect for rlwinm/rlwnm/rlwimi:
// L2 (rl_s1 & mr_s1) -> L3 (11x 3-way AND-OR for sh_n[4]=0/1) -> L4 (4x LUT6)
// -> L5 (rl_nz and rl_gt in 1 LUT6 each) -> L6 (4:1 mux into zero/cr_out[2:1])!
wire imi_nz = is_imi & (|(b & ~prefetched_mask));
logic [10:0] nz0, nz1;
always_comb begin
	for (int k = 0; k < 10; k++) begin : g_rlw_nz
		nz0[k] = (rl_s1[3*k]     & mr_s1[3*k])          |
		         (rl_s1[3*k + 1] & mr_s1[3*k + 1])      |
		         (rl_s1[3*k + 2] & mr_s1[3*k + 2]);
		nz1[k] = (rl_s1[3*k]     & mr_s1[(3*k) ^ 16])     |
		         (rl_s1[3*k + 1] & mr_s1[(3*k + 1) ^ 16]) |
		         (rl_s1[3*k + 2] & mr_s1[(3*k + 2) ^ 16]);
	end
	nz0[10] = (rl_s1[30] & mr_s1[30]) | (rl_s1[31] & mr_s1[31]);
	nz1[10] = (rl_s1[30] & mr_s1[14]) | (rl_s1[31] & mr_s1[15]);
end
wire nz0_lo = |nz0[5:0];
wire nz0_hi = (|nz0[10:6]) | imi_nz;
wire nz1_lo = |nz1[5:0];
wire nz1_hi = (|nz1[10:6]) | imi_nz;
wire rl_nz  = sh_n[4] ? (nz1_lo | nz1_hi) : (nz0_lo | nz0_hi);

// Fast sign bit for all 6 rotate/shift ops (finishes by L4-L5)
wire sr_n  = a[31] & (is_sraw | ~(|sh_n));
wire slw_n = ~sh_n[5] & (sh_n[4] ? rl_s2[15] : rl_s2[31]);
wire rlw_n = prefetched_mask[31] ? (sh_n[4] ? rl_s2[15] : rl_s2[31]) : (is_imi & b[31]);
wire rot_n = is_rsh ? sr_n : is_slw ? slw_n : rlw_n;

// Fast 2-level count leading zeros (8 nibbles -> 8:3 select)
logic [7:0]  clz_nz;
logic [1:0]  clz_nib [8];
logic [5:0]  clz_val;

always_comb begin
	for (int g = 0; g < 8; g++) begin : g_clz_nib
		logic [3:0] n;
		n = a[31 - 4*g -: 4];
		clz_nz[g] = |n;
		if      (n[3]) clz_nib[g] = 2'd0;
		else if (n[2]) clz_nib[g] = 2'd1;
		else if (n[1]) clz_nib[g] = 2'd2;
		else           clz_nib[g] = 2'd3;
	end

	if      (clz_nz[0]) clz_val = {1'b0, 3'd0, clz_nib[0]};
	else if (clz_nz[1]) clz_val = {1'b0, 3'd1, clz_nib[1]};
	else if (clz_nz[2]) clz_val = {1'b0, 3'd2, clz_nib[2]};
	else if (clz_nz[3]) clz_val = {1'b0, 3'd3, clz_nib[3]};
	else if (clz_nz[4]) clz_val = {1'b0, 3'd4, clz_nib[4]};
	else if (clz_nz[5]) clz_val = {1'b0, 3'd5, clz_nib[5]};
	else if (clz_nz[6]) clz_val = {1'b0, 3'd6, clz_nib[6]};
	else if (clz_nz[7]) clz_val = {1'b0, 3'd7, clz_nib[7]};
	else                clz_val = 6'd32;
end

// Sign extension
wire [31:0] exts_res = ext_byte ? {{24{a[7]}}, a[7:0]} : {{16{a[15]}}, a[15:0]};

// Carry-free zero-detection for add_sum[31:0] == 0:
// (A + B + ci == 0 mod 2^32) iff (A[0]^B[0]^ci == 0) and for all i>=1: (A[i]^B[i]) == (A[i-1]|B[i-1]).
// Eliminates the 15-level carry-chain -> 32-bit NOR -> CR0 critical path!
wire [31:0] add_z_err = {
	(add_a[31:1] ^ b[31:1]) ^ (add_a[30:0] | b[30:0]),
	add_a[0] ^ b[0] ^ add_ci
};
wire add_z  = ~(|add_z_err);
wire log_z  = ~(|log_res);
wire exts_z = ext_byte ? ~(|a[7:0]) : ~(|a[15:0]);
wire exts_n = ext_byte ? a[7] : a[15];

assign ov_out = add_ov;
assign so_out = so_in | (oe & add_ov);
assign ca_out = (alu_op_t'(alu_op) == ALU_ROT) ? sraw_ca : add_sum[32];

// Flat 4:1 result mux (L5) and single-LUT6 CR0[2:1] merge (L6)
wire [2:0] cr_add = {add_sum[31], ~add_sum[31] & ~add_z, add_z};
wire [2:0] cr_log = {log_res[31], ~log_res[31] & ~log_z, log_z};
wire [2:0] cr_clz = {1'b0,        ~a[31],                a[31]};
wire [2:0] cr_ext = {exts_n,      ~exts_n      & ~exts_z, exts_z};
wire [2:0] cr_cmp = {lt, gt, eq};

wire       is_rot_op = (alu_op_t'(alu_op) == ALU_ROT);
wire [1:0] res_sel   = ~is_rot_op ? 2'd0 : is_rsh ? 2'd3 : is_slw ? 2'd2 : 2'd1;

logic [31:0] non_rot_res;
logic        non_rot_gt;
logic        non_rot_eq;
logic        cr_lt_w;
logic        cr_so_w;

always_comb begin
	case (alu_op_t'(alu_op))
		ALU_LOGIC: begin
			non_rot_res = log_res;
			non_rot_gt  = cr_log[1];
			non_rot_eq  = cr_log[0];
			cr_lt_w     = cr_log[2];
			cr_so_w     = so_out;
		end
		ALU_ROT: begin
			non_rot_res = add_sum[31:0];
			non_rot_gt  = cr_add[1];
			non_rot_eq  = cr_add[0];
			cr_lt_w     = rot_n;
			cr_so_w     = so_out;
		end
		ALU_CNTLZ: begin
			non_rot_res = {26'd0, clz_val};
			non_rot_gt  = cr_clz[1];
			non_rot_eq  = cr_clz[0];
			cr_lt_w     = cr_clz[2];
			cr_so_w     = so_out;
		end
		ALU_EXTS: begin
			non_rot_res = exts_res;
			non_rot_gt  = cr_ext[1];
			non_rot_eq  = cr_ext[0];
			cr_lt_w     = cr_ext[2];
			cr_so_w     = so_out;
		end
		ALU_CMP: begin
			non_rot_res = add_sum[31:0];
			non_rot_gt  = cr_cmp[1];
			non_rot_eq  = cr_cmp[0];
			cr_lt_w     = cr_cmp[2];
			cr_so_w     = so_in;
		end
		default: begin
			non_rot_res = add_sum[31:0];
			non_rot_gt  = cr_add[1];
			non_rot_eq  = cr_add[0];
			cr_lt_w     = cr_add[2];
			cr_so_w     = so_out;
		end
	endcase

	case (res_sel)
		2'd1:    result = rlw_res;
		2'd2:    result = slw_res;
		2'd3:    result = sr_w;
		default: result = non_rot_res;
	endcase

	cr_out[3] = cr_lt_w;
	cr_out[2] = is_rot_op ? (~rot_n & (is_rlw ? rl_nz : ~sh_fast_z)) : non_rot_gt;
	cr_out[1] = is_rot_op ? (is_rlw ? ~rl_nz : sh_fast_z)            : non_rot_eq;
	cr_out[0] = cr_so_w;
end

// Branch condition and target resolution
wire        is_br      = (br_t'(br_kind) != BR_NONE);
wire        cr_bit     = cr_in[5'd31 - br_bi];
wire        ctr_ne_one = (ctr_in != 32'd1);
wire        ctr_ok     = br_bo[2] | (ctr_ne_one ^ br_bo[1]);
wire        cond_ok    = br_bo[4] | (cr_bit == br_bo[3]);
wire [31:0] ctr_m1     = ctr_in - 32'd1;
wire [31:0] br_imm_tgt = (br_aa ? 32'd0 : pc) + br_imm;

assign br_ctr_dec = is_br & ~br_cf & ~br_bo[2];
assign ctr_next   = br_ctr_dec ? ctr_m1 : ctr_in;
assign br_taken   = (is_br | br_cf) & ctr_ok & cond_ok;
assign seq_pc     = pc + (br_cf ? 32'd8 : 32'd4);

always_comb begin
	case (br_t'(br_kind))
		BR_LR:   br_target = {lr_in[31:2], 2'b00};
		BR_CTR:  br_target = {ctr_in[31:2], 2'b00};
		default: br_target = br_cf ? {br_cf_tgt, 2'b00} : br_imm_tgt;
	endcase
end

// Balanced 3-level LUT6 32-bit inequality comparator (prevents 8-level chain)
function automatic logic neq32(input logic [31:0] x, input logic [31:0] y);
	logic [10:0] d;
	begin
		for (int k = 0; k < 10; k++) begin
			d[k] = (x[3*k]     != y[3*k])     |
			       (x[3*k + 1] != y[3*k + 1]) |
			       (x[3*k + 2] != y[3*k + 2]);
		end
		d[10] = (x[30] != y[30]) | (x[31] != y[31]);
		neq32 = (|d[5:0]) | (|d[10:6]);
	end
endfunction

// Balanced 3-level LUT6 32-bit comparators on pre-muxed seq_pc and br_target
wire seq_miss        = neq32(seq_pc, pred_pc);
wire tgt_miss        = neq32(br_target, pred_pc);
assign next_pc       = br_taken ? br_target : seq_pc;
assign br_mispredict = br_taken ? tgt_miss : seq_miss;

endmodule

`default_nettype wire

/*
 * Bare-metal Dhrystone 2.1 (dhry2reg) kernel for PowerPC 604 CPI benchmarking.
 * Mirrors UnixBench 6.0.1 dhry2reg structure and verification checks without libc.
 */

#include "bench_common.h"

#define NOINLINE __attribute__((noinline))

typedef enum { Ident_1 = 0, Ident_2 = 1, Ident_3 = 2, Ident_4 = 3, Ident_5 = 4 } Enumeration;

typedef int One_Thirty;
typedef int One_Fifty;
typedef char Capital_Letter;
typedef int Boolean;
typedef char Str_30[31];
typedef int Arr_1_Dim[50];
typedef int Arr_2_Dim[50][50];

typedef struct record {
	struct record *Ptr_Comp;
	Enumeration Discr;
	union {
		struct {
			Enumeration Enum_Comp;
			int Int_Comp;
			char Str_Comp[31];
		} var_1;
		struct {
			Enumeration E_Comp_2;
			char Str_2_Comp[31];
		} var_2;
		struct {
			char Ch_1_Comp;
			char Ch_2_Comp;
		} var_3;
	} variant;
} Rec_Type, *Rec_Pointer;

static Rec_Type Rec_Buf_0;
static Rec_Type Rec_Buf_1;

static Rec_Pointer Ptr_Glob;
static Rec_Pointer Next_Ptr_Glob;
static int Int_Glob;
static Boolean Bool_Glob;
static char Ch_1_Glob;
static char Ch_2_Glob;
static Arr_1_Dim Arr_1_Glob;
static Arr_2_Dim Arr_2_Glob;

static NOINLINE char *bench_strcpy(char *dst, const char *src) {
	char *d = dst;
	while ((*d++ = *src++) != '\0') {
	}
	return dst;
}

static NOINLINE int bench_strcmp(const char *s1, const char *s2) {
	while (*s1 && (*s1 == *s2)) {
		s1++;
		s2++;
	}
	return (int)(unsigned char)*s1 - (int)(unsigned char)*s2;
}

static NOINLINE void bench_rec_copy(Rec_Type *dst, const Rec_Type *src) {
	const uint32_t *s = (const uint32_t *)src;
	uint32_t *d = (uint32_t *)dst;
	uint32_t words = (uint32_t)(sizeof(Rec_Type) / sizeof(uint32_t));
	for (uint32_t i = 0; i < words; i++) {
		d[i] = s[i];
	}
}

static NOINLINE Boolean Func_3(Enumeration Enum_Par_Val) {
	register Enumeration Enum_Loc = Enum_Par_Val;
	if (Enum_Loc == Ident_3)
		return 1;
	return 0;
}

static NOINLINE void Proc_6(Enumeration Enum_Val_Par, Enumeration *Enum_Ref_Par) {
	*Enum_Ref_Par = Enum_Val_Par;
	if (!Func_3(Enum_Val_Par))
		*Enum_Ref_Par = Ident_4;
	switch (Enum_Val_Par) {
	case Ident_1:
		*Enum_Ref_Par = Ident_1;
		break;
	case Ident_2:
		if (Int_Glob > 100)
			*Enum_Ref_Par = Ident_1;
		else
			*Enum_Ref_Par = Ident_4;
		break;
	case Ident_3:
		*Enum_Ref_Par = Ident_2;
		break;
	case Ident_4:
		break;
	case Ident_5:
		*Enum_Ref_Par = Ident_3;
		break;
	}
}

static NOINLINE void Proc_7(One_Fifty Int_1_Par_Val, One_Fifty Int_2_Par_Val, One_Fifty *Int_Par_Ref) {
	One_Fifty Int_Loc = Int_1_Par_Val + 2;
	*Int_Par_Ref = Int_2_Par_Val + Int_Loc;
}

static NOINLINE void Proc_8(Arr_1_Dim Arr_1_Par_Ref, Arr_2_Dim Arr_2_Par_Ref, int Int_1_Par_Val, int Int_2_Par_Val) {
	register One_Fifty Int_Index;
	register One_Fifty Int_Loc = Int_1_Par_Val + 5;

	Arr_1_Par_Ref[Int_Loc] = Int_2_Par_Val;
	Arr_1_Par_Ref[Int_Loc + 1] = Arr_1_Par_Ref[Int_Loc];
	Arr_1_Par_Ref[Int_Loc + 30] = Int_Loc;
	for (Int_Index = Int_Loc; Int_Index <= Int_Loc + 1; ++Int_Index)
		Arr_2_Par_Ref[Int_Loc][Int_Index] = Int_Loc;
	Arr_2_Par_Ref[Int_Loc][Int_Loc - 1] += 1;
	Arr_2_Par_Ref[Int_Loc + 20][Int_Loc] = Arr_1_Par_Ref[Int_Loc];
	Int_Glob = 5;
}

static NOINLINE Enumeration Func_1(Capital_Letter Ch_1_Par_Val, Capital_Letter Ch_2_Par_Val) {
	Capital_Letter Ch_1_Loc = Ch_1_Par_Val;
	Capital_Letter Ch_2_Loc = Ch_1_Loc;
	if (Ch_2_Loc != Ch_2_Par_Val)
		return Ident_1;
	Ch_1_Glob = Ch_1_Loc;
	return Ident_2;
}

static NOINLINE Boolean Func_2(Str_30 Str_1_Par_Ref, Str_30 Str_2_Par_Ref) {
	register One_Thirty Int_Loc = 2;
	Capital_Letter Ch_Loc = 'A';

	while (Int_Loc <= 2) {
		if (Func_1(Str_1_Par_Ref[Int_Loc], Str_2_Par_Ref[Int_Loc + 1]) == Ident_1) {
			Ch_Loc = 'A';
			Int_Loc += 1;
		}
	}
	if (Ch_Loc >= 'W' && Ch_Loc < 'Z')
		Int_Loc = 7;
	if (Ch_Loc == 'R') {
		return 1;
	} else {
		if (bench_strcmp(Str_1_Par_Ref, Str_2_Par_Ref) > 0) {
			Int_Loc += 7;
			Int_Glob = Int_Loc;
			return 1;
		} else {
			return 0;
		}
	}
}

static NOINLINE void Proc_3(Rec_Pointer *Ptr_Ref_Par) {
	if (Ptr_Glob != 0)
		*Ptr_Ref_Par = Ptr_Glob->Ptr_Comp;
	Proc_7(10, Int_Glob, &Ptr_Glob->variant.var_1.Int_Comp);
}

static NOINLINE void Proc_1(register Rec_Pointer Ptr_Val_Par) {
	register Rec_Pointer Next_Record = Ptr_Val_Par->Ptr_Comp;

	bench_rec_copy(Next_Record, Ptr_Glob);
	Ptr_Val_Par->variant.var_1.Int_Comp = 5;
	Next_Record->variant.var_1.Int_Comp = Ptr_Val_Par->variant.var_1.Int_Comp;
	Next_Record->Ptr_Comp = Ptr_Val_Par->Ptr_Comp;
	Proc_3(&Next_Record->Ptr_Comp);
	if (Next_Record->Discr == Ident_1) {
		Next_Record->variant.var_1.Int_Comp = 6;
		Proc_6(Ptr_Val_Par->variant.var_1.Enum_Comp, &Next_Record->variant.var_1.Enum_Comp);
		Next_Record->Ptr_Comp = Ptr_Glob->Ptr_Comp;
		Proc_7(Next_Record->variant.var_1.Int_Comp, 10, &Next_Record->variant.var_1.Int_Comp);
	} else {
		bench_rec_copy(Ptr_Val_Par, Ptr_Val_Par->Ptr_Comp);
	}
}

static NOINLINE void Proc_2(One_Fifty *Int_Par_Ref) {
	One_Fifty Int_Loc = *Int_Par_Ref + 10;
	Enumeration Enum_Loc = Ident_1;

	do {
		if (Ch_1_Glob == 'A') {
			Int_Loc -= 1;
			*Int_Par_Ref = Int_Loc - Int_Glob;
			Enum_Loc = Ident_1;
		}
	} while (Enum_Loc != Ident_1);
}

static NOINLINE void Proc_4(void) {
	Boolean Bool_Loc = (Ch_1_Glob == 'A');
	Bool_Glob = Bool_Loc | Bool_Glob;
	Ch_2_Glob = 'B';
}

static NOINLINE void Proc_5(void) {
	Ch_1_Glob = 'A';
	Bool_Glob = 0;
}

static NOINLINE int dhrystone_run_iters(uint32_t loops, int *out_i1, int *out_i2, int *out_i3, Enumeration *out_enum) {
	One_Fifty Int_1_Loc = 0;
	register One_Fifty Int_2_Loc = 0;
	One_Fifty Int_3_Loc = 0;
	register char Ch_Index;
	Enumeration Enum_Loc = Ident_1;
	Str_30 Str_1_Loc;
	Str_30 Str_2_Loc;

	bench_strcpy(Str_1_Loc, "DHRYSTONE PROGRAM, 1'ST STRING");

	for (uint32_t run = 0; run < loops; run++) {
		Proc_5();
		Proc_4();
		Int_1_Loc = 2;
		Int_2_Loc = 3;
		bench_strcpy(Str_2_Loc, "DHRYSTONE PROGRAM, 2'ND STRING");
		Enum_Loc = Ident_2;
		Bool_Glob = !Func_2(Str_1_Loc, Str_2_Loc);
		while (Int_1_Loc < Int_2_Loc) {
			Int_3_Loc = 5 * Int_1_Loc - Int_2_Loc;
			Proc_7(Int_1_Loc, Int_2_Loc, &Int_3_Loc);
			Int_1_Loc += 1;
		}
		Proc_8(Arr_1_Glob, Arr_2_Glob, Int_1_Loc, Int_3_Loc);
		Proc_1(Ptr_Glob);
		for (Ch_Index = 'A'; Ch_Index <= Ch_2_Glob; ++Ch_Index) {
			if (Enum_Loc == Func_1(Ch_Index, 'C')) {
				Proc_6(Ident_1, &Enum_Loc);
				bench_strcpy(Str_2_Loc, "DHRYSTONE PROGRAM, 3'RD STRING");
				Int_2_Loc = (int)run;
				Int_Glob = (int)run;
			}
		}
		Int_2_Loc = Int_2_Loc * Int_1_Loc;
		Int_1_Loc = Int_2_Loc / Int_3_Loc;
		Int_2_Loc = 7 * (Int_2_Loc - Int_3_Loc) - Int_1_Loc;
		Proc_2(&Int_1_Loc);
	}

	*out_i1 = Int_1_Loc;
	*out_i2 = Int_2_Loc;
	*out_i3 = Int_3_Loc;
	*out_enum = Enum_Loc;
	return 0;
}

int run_dhrystone_bench(uint32_t warmup_loops, uint32_t meas_loops) {
	int i1 = 0, i2 = 0, i3 = 0;
	Enumeration el = Ident_1;

	Next_Ptr_Glob = &Rec_Buf_0;
	Ptr_Glob = &Rec_Buf_1;

	Ptr_Glob->Ptr_Comp = Next_Ptr_Glob;
	Ptr_Glob->Discr = Ident_1;
	Ptr_Glob->variant.var_1.Enum_Comp = Ident_3;
	Ptr_Glob->variant.var_1.Int_Comp = 40;
	bench_strcpy(Ptr_Glob->variant.var_1.Str_Comp, "DHRYSTONE PROGRAM, SOME STRING");
	Arr_2_Glob[8][7] = 10;

	/* Warmup L1I, L1D, BTB, RAS */
	dhrystone_run_iters(warmup_loops, &i1, &i2, &i3, &el);

	/* Reset Arr_2_Glob[8][7] for exact verification of measured loops */
	Arr_2_Glob[8][7] = 10;

	bench_mark(CMD_DHRY_BEGIN, meas_loops, 0);
	dhrystone_run_iters(meas_loops, &i1, &i2, &i3, &el);
	bench_mark(CMD_DHRY_END, meas_loops, (uint32_t)Arr_2_Glob[8][7]);

	/* Verify Dhrystone 2.1 invariants */
	if (Int_Glob != 5) return 1;
	if (Bool_Glob != 1) return 2;
	if (Ch_1_Glob != 'A') return 3;
	if (Ch_2_Glob != 'B') return 4;
	if (Arr_1_Glob[8] != 7) return 5;
	if (Arr_2_Glob[8][7] != (int)(meas_loops + 10u)) return 6;
	if (Ptr_Glob->Discr != Ident_1) return 7;
	if (Ptr_Glob->variant.var_1.Enum_Comp != Ident_3) return 8;
	if (Ptr_Glob->variant.var_1.Int_Comp != 17) return 9;
	if (i1 != 5 || i2 != 13 || i3 != 7 || el != Ident_2) return 10;

	return 0;
}

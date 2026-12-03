// <cfloat> alone: self-contained, expected macros and namespace declarations.
#include <cfloat>

#ifndef FLT_ROUNDS
#error "FLT_ROUNDS is missing"
#endif
#ifndef FLT_EVAL_METHOD
#error "FLT_EVAL_METHOD is missing"
#endif
#ifndef FLT_RADIX
#error "FLT_RADIX is missing"
#endif
#ifndef DECIMAL_DIG
#error "DECIMAL_DIG is missing"
#endif
#ifndef FLT_HAS_SUBNORM
#error "FLT_HAS_SUBNORM is missing"
#endif
#ifndef FLT_MANT_DIG
#error "FLT_MANT_DIG is missing"
#endif
#ifndef FLT_DECIMAL_DIG
#error "FLT_DECIMAL_DIG is missing"
#endif
#ifndef FLT_DIG
#error "FLT_DIG is missing"
#endif
#ifndef FLT_MIN_EXP
#error "FLT_MIN_EXP is missing"
#endif
#ifndef FLT_MIN_10_EXP
#error "FLT_MIN_10_EXP is missing"
#endif
#ifndef FLT_MAX_EXP
#error "FLT_MAX_EXP is missing"
#endif
#ifndef FLT_MAX_10_EXP
#error "FLT_MAX_10_EXP is missing"
#endif
#ifndef FLT_MAX
#error "FLT_MAX is missing"
#endif
#ifndef FLT_EPSILON
#error "FLT_EPSILON is missing"
#endif
#ifndef FLT_MIN
#error "FLT_MIN is missing"
#endif
#ifndef FLT_TRUE_MIN
#error "FLT_TRUE_MIN is missing"
#endif
#ifndef DBL_HAS_SUBNORM
#error "DBL_HAS_SUBNORM is missing"
#endif
#ifndef DBL_MANT_DIG
#error "DBL_MANT_DIG is missing"
#endif
#ifndef DBL_DECIMAL_DIG
#error "DBL_DECIMAL_DIG is missing"
#endif
#ifndef DBL_DIG
#error "DBL_DIG is missing"
#endif
#ifndef DBL_MIN_EXP
#error "DBL_MIN_EXP is missing"
#endif
#ifndef DBL_MIN_10_EXP
#error "DBL_MIN_10_EXP is missing"
#endif
#ifndef DBL_MAX_EXP
#error "DBL_MAX_EXP is missing"
#endif
#ifndef DBL_MAX_10_EXP
#error "DBL_MAX_10_EXP is missing"
#endif
#ifndef DBL_MAX
#error "DBL_MAX is missing"
#endif
#ifndef DBL_EPSILON
#error "DBL_EPSILON is missing"
#endif
#ifndef DBL_MIN
#error "DBL_MIN is missing"
#endif
#ifndef DBL_TRUE_MIN
#error "DBL_TRUE_MIN is missing"
#endif
#ifndef LDBL_HAS_SUBNORM
#error "LDBL_HAS_SUBNORM is missing"
#endif
#ifndef LDBL_MANT_DIG
#error "LDBL_MANT_DIG is missing"
#endif
#ifndef LDBL_DECIMAL_DIG
#error "LDBL_DECIMAL_DIG is missing"
#endif
#ifndef LDBL_DIG
#error "LDBL_DIG is missing"
#endif
#ifndef LDBL_MIN_EXP
#error "LDBL_MIN_EXP is missing"
#endif
#ifndef LDBL_MIN_10_EXP
#error "LDBL_MIN_10_EXP is missing"
#endif
#ifndef LDBL_MAX_EXP
#error "LDBL_MAX_EXP is missing"
#endif
#ifndef LDBL_MAX_10_EXP
#error "LDBL_MAX_10_EXP is missing"
#endif
#ifndef LDBL_MAX
#error "LDBL_MAX is missing"
#endif
#ifndef LDBL_EPSILON
#error "LDBL_EPSILON is missing"
#endif
#ifndef LDBL_MIN
#error "LDBL_MIN is missing"
#endif
#ifndef LDBL_TRUE_MIN
#error "LDBL_TRUE_MIN is missing"
#endif

static_assert(FLT_RADIX == __FLT_RADIX__);
static_assert(FLT_MANT_DIG == __FLT_MANT_DIG__);
static_assert(DBL_MANT_DIG == __DBL_MANT_DIG__);
static_assert(LDBL_MANT_DIG == __LDBL_MANT_DIG__);
static_assert(FLT_MAX == __FLT_MAX__);
static_assert(DBL_MIN == __DBL_MIN__);

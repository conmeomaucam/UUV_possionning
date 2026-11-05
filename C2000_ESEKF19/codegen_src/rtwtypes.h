/*
 * rtwtypes.h
 *
 * Định nghĩa kiểu dữ liệu chuẩn C99 / TI C2000 (TMS320F28379D) độc lập,
 * tương thích đồng thời với cả trình biên dịch TI cl2000.exe và MATLAB MEX.
 */

#ifndef RTWTYPES_H
#define RTWTYPES_H

#if defined(MATLAB_MEX_FILE)
#include "tmwtypes.h"
#else
#include <stdbool.h>
#include <stdint.h>

#ifndef __TMWTYPES__
#define __TMWTYPES__

#if defined(__TMS320C28XX__) && !defined(MATLAB_MEX_FILE)
/* Include cac thu vien tieu chuan C truoc khi dinh nghia double -> float de tranh xung dot long double */
#include <stddef.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#define double float
#endif

typedef signed char        int8_T;
typedef unsigned char      uint8_T;
typedef int16_t            int16_T;
typedef uint16_t           uint16_T;
typedef int32_t            int32_T;
typedef uint32_t           uint32_T;
typedef int64_t            int64_T;
typedef uint64_t           uint64_T;
typedef float              real32_T;
typedef double             real64_T;
typedef double             real_T;
typedef double             time_T;
typedef bool               boolean_T;
typedef int                int_T;
typedef unsigned int       uint_T;
typedef unsigned long      ulong_T;
typedef char               char_T;
typedef unsigned char      uchar_T;
typedef char_T             byte_T;

#ifndef false
#define false (0U)
#endif
#ifndef true
#define true  (1U)
#endif

#endif /* __TMWTYPES__ */
#endif /* MATLAB_MEX_FILE */

#endif /* RTWTYPES_H */

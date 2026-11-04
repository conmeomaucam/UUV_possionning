/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * mldivide.h
 *
 * Code generation for function 'mldivide'
 *
 */

#ifndef MLDIVIDE_H
#define MLDIVIDE_H

/* Include files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void b_mldivide(const double A[49], double B[7]);

void c_mldivide(const double A[36], double B[6]);

void mldivide(const double A[9], const double B[3], double Y[3]);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (mldivide.h) */

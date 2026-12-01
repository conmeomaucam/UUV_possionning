/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * diag.h
 *
 * Code generation for function 'diag'
 *
 */

#ifndef DIAG_H
#define DIAG_H

/* Include files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void b_diag(const double v[7], double d[49]);

void c_diag(const double v[6], double d[36]);

void diag(const double v[19], double d[361]);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (diag.h) */

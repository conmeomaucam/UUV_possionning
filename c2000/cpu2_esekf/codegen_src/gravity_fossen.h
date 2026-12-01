/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * gravity_fossen.h
 *
 * Code generation for function 'gravity_fossen'
 *
 */

#ifndef GRAVITY_FOSSEN_H
#define GRAVITY_FOSSEN_H

/* Include files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
extern void gravity_fossen(double latitude, double depth, boolean_T is_degree,
                           double *g, double g_ned[3], double *dg_dz);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (gravity_fossen.h) */

/*
 * File: gravity_fossen.h
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

#ifndef GRAVITY_FOSSEN_H
#define GRAVITY_FOSSEN_H

/* Include Files */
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
/*
 * File trailer for gravity_fossen.h
 *
 * [EOF]
 */

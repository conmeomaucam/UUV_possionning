/*
 * File: esekf19_init.h
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

#ifndef ESEKF19_INIT_H
#define ESEKF19_INIT_H

/* Include Files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
extern void esekf19_init(const double initial_rpy[3], double gravity,
                         const double noise_cfg[8], double x[20], double P[361],
                         double Q[361]);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for esekf19_init.h
 *
 * [EOF]
 */

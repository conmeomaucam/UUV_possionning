/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * esekf19_align.h
 *
 * Code generation for function 'esekf19_align'
 *
 */

#ifndef ESEKF19_ALIGN_H
#define ESEKF19_ALIGN_H

/* Include files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
extern void esekf19_align(double align_state[11], const double imu_meas[6],
                          const double mag_meas[3], const double gnss_meas[7],
                          double depth_meas, const double flags[4],
                          const double cfg[23], const double noise_cfg[8],
                          boolean_T *is_done, double state_init[20],
                          double P_init[361], double Q_init[361]);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (esekf19_align.h) */

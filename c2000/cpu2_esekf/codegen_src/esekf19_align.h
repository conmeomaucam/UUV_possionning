/*
 * File: esekf19_align.h
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

#ifndef ESEKF19_ALIGN_H
#define ESEKF19_ALIGN_H

/* Include Files */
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
/*
 * File trailer for esekf19_align.h
 *
 * [EOF]
 */

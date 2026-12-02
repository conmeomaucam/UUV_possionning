/*
 * File: esekf19_inject_error.h
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

#ifndef ESEKF19_INJECT_ERROR_H
#define ESEKF19_INJECT_ERROR_H

/* Include Files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void esekf19_inject_error(const double delta_state[19], double covariance[361],
                          double position[3], double velocity[3],
                          double quaternion[4], double accel_bias[3],
                          double gyro_bias[3], double *scale,
                          double boresight[3]);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for esekf19_inject_error.h
 *
 * [EOF]
 */

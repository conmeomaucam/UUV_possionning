/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * esekf19_inject_error.h
 *
 * Code generation for function 'esekf19_inject_error'
 *
 */

#ifndef ESEKF19_INJECT_ERROR_H
#define ESEKF19_INJECT_ERROR_H

/* Include files */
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
/* End of code generation (esekf19_inject_error.h) */

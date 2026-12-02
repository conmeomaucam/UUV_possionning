/*
 * File: esekf19_step.h
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

#ifndef ESEKF19_STEP_H
#define ESEKF19_STEP_H

/* Include Files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
extern void esekf19_step(double state[20], double covariance[361],
                         const double process_noise[361],
                         const double gyro_meas[3], const double accel_meas[3],
                         const double gnss_meas[7], double depth_meas,
                         const double dvl_meas[3],
                         const double measurement_flags[4],
                         const double cfg[23], const double mag_meas[3],
                         double update_status[4], double nis[4]);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for esekf19_step.h
 *
 * [EOF]
 */

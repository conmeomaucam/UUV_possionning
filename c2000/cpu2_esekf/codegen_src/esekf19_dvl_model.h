/*
 * File: esekf19_dvl_model.h
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

#ifndef ESEKF19_DVL_MODEL_H
#define ESEKF19_DVL_MODEL_H

/* Include Files */
#include "rtwtypes.h"
#include <stddef.h>
#include <stdlib.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void esekf19_dvl_model(const double state[20], const double gyro_meas[3],
                       const double cfg[23], double h_dvl[3], double H_dvl[57],
                       double R_dvl[9], double velocity_at_dvl[3],
                       double body_rate_relative[3], double Cbs[9]);

#ifdef __cplusplus
}
#endif

#endif
/*
 * File trailer for esekf19_dvl_model.h
 *
 * [EOF]
 */

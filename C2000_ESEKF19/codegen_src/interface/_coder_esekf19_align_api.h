/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * _coder_esekf19_align_api.h
 *
 * Code generation for function 'esekf19_align'
 *
 */

#ifndef _CODER_ESEKF19_ALIGN_API_H
#define _CODER_ESEKF19_ALIGN_API_H

/* Include files */
#include "emlrt.h"
#include "mex.h"
#include "tmwtypes.h"
#include <string.h>

/* Variable Declarations */

#ifdef __cplusplus
extern "C" {
#endif

extern emlrtCTX emlrtRootTLSGlobal;
extern emlrtContext emlrtContextGlobal;

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
void esekf19_align(real_T align_state[11], const real_T imu_meas[6],
                   const real_T mag_meas[3], const real_T gnss_meas[7],
                   real_T depth_meas, const real_T flags[4],
                   const real_T cfg[23], const real_T noise_cfg[8],
                   boolean_T *is_done, real_T state_init[20],
                   real_T P_init[361], real_T Q_init[361]);

void esekf19_align_api(const mxArray *const prhs[8], int32_T nlhs,
                       const mxArray *plhs[5]);

void esekf19_align_atexit(void);

void esekf19_align_initialize(void);

void esekf19_align_terminate(void);

void esekf19_align_xil_shutdown(void);

void esekf19_align_xil_terminate(void);

void esekf19_init(const real_T initial_rpy[3], real_T gravity,
                  const real_T noise_cfg[8], real_T x[20], real_T P[361],
                  real_T Q[361]);

void esekf19_init_api(const mxArray *const prhs[3], int32_T nlhs,
                      const mxArray *plhs[3]);

void esekf19_step(real_T state[20], real_T covariance[361],
                  real_T process_noise[361], const real_T gyro_meas[3],
                  const real_T accel_meas[3], const real_T gnss_meas[7],
                  real_T depth_meas, const real_T dvl_meas[3],
                  const real_T measurement_flags[4], const real_T cfg[23],
                  const real_T mag_meas[3], real_T update_status[4],
                  real_T nis[4]);

void esekf19_step_api(const mxArray *const prhs[11], int32_T nlhs,
                      const mxArray *plhs[4]);

void gravity_fossen(real_T latitude, real_T depth, boolean_T is_degree,
                    real_T *g, real_T g_ned[3], real_T *dg_dz);

void gravity_fossen_api(const mxArray *const prhs[3], int32_T nlhs,
                        const mxArray *plhs[3]);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (_coder_esekf19_align_api.h) */

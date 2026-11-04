/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * _coder_esekf19_align_mex.h
 *
 * Code generation for function 'esekf19_align'
 *
 */

#ifndef _CODER_ESEKF19_ALIGN_MEX_H
#define _CODER_ESEKF19_ALIGN_MEX_H

/* Include files */
#include "emlrt.h"
#include "mex.h"
#include "tmwtypes.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Function Declarations */
MEXFUNCTION_LINKAGE void mexFunction(int32_T nlhs, mxArray *plhs[],
                                     int32_T nrhs, const mxArray *prhs[]);

emlrtCTX mexFunctionCreateRootTLS(void);

void unsafe_esekf19_align_mexFunction(int32_T nlhs, mxArray *plhs[5],
                                      int32_T nrhs, const mxArray *prhs[8]);

void unsafe_esekf19_init_mexFunction(int32_T nlhs, mxArray *plhs[3],
                                     int32_T nrhs, const mxArray *prhs[3]);

void unsafe_esekf19_step_mexFunction(int32_T nlhs, mxArray *plhs[4],
                                     int32_T nrhs, const mxArray *prhs[11]);

void unsafe_gravity_fossen_mexFunction(int32_T nlhs, mxArray *plhs[3],
                                       int32_T nrhs, const mxArray *prhs[3]);

#ifdef __cplusplus
}
#endif

#endif
/* End of code generation (_coder_esekf19_align_mex.h) */

/*
 * File: norm.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

/* Include Files */
#include "norm.h"
#include <math.h>

#if defined(__TMS320C28XX__)
#define ESEKF_NORM_SCALE_FLOOR 1e-30f
#else
#define ESEKF_NORM_SCALE_FLOOR 3.3121686421112381E-170
#endif

/* Function Definitions */
/*
 * Arguments    : const double x[4]
 * Return Type  : double
 */
double b_norm(const double x[4])
{
  double absxk;
  double scale;
  double t;
  double y;
  scale = ESEKF_NORM_SCALE_FLOOR;
  absxk = fabs(x[0]);
  if (absxk > ESEKF_NORM_SCALE_FLOOR) {
    y = 1.0;
    scale = absxk;
  } else {
    t = absxk / ESEKF_NORM_SCALE_FLOOR;
    y = t * t;
  }
  absxk = fabs(x[1]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }
  absxk = fabs(x[2]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }
  absxk = fabs(x[3]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }
  return scale * sqrt(y);
}

/*
 * Arguments    : const double x[3]
 * Return Type  : double
 */
double c_norm(const double x[3])
{
  double absxk;
  double scale;
  double t;
  double y;
  scale = ESEKF_NORM_SCALE_FLOOR;
  absxk = fabs(x[0]);
  if (absxk > ESEKF_NORM_SCALE_FLOOR) {
    y = 1.0;
    scale = absxk;
  } else {
    t = absxk / ESEKF_NORM_SCALE_FLOOR;
    y = t * t;
  }
  absxk = fabs(x[1]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }
  absxk = fabs(x[2]);
  if (absxk > scale) {
    t = scale / absxk;
    y = y * t * t + 1.0;
    scale = absxk;
  } else {
    t = absxk / scale;
    y += t * t;
  }
  return scale * sqrt(y);
}

/*
 * File trailer for norm.c
 *
 * [EOF]
 */

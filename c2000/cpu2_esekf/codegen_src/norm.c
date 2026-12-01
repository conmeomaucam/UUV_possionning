/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * norm.c
 *
 * Code generation for function 'norm'
 *
 */

/* Include files */
#include "norm.h"
#include <math.h>

/* Function Definitions */
double b_norm(const double x[4])
{
  double absxk;
  double scale;
  double t;
  double y;
  scale = 1.29246971E-26 /* realmin(single) scale: an toan cho double 32-bit (C2000 COFF) */;
  absxk = fabs(x[0]);
  if (absxk > 1.29246971E-26 /* realmin(single) scale: an toan cho double 32-bit (C2000 COFF) */) {
    y = 1.0;
    scale = absxk;
  } else {
    t = absxk / 1.29246971E-26 /* realmin(single) scale: an toan cho double 32-bit (C2000 COFF) */;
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

double c_norm(const double x[3])
{
  double absxk;
  double scale;
  double t;
  double y;
  scale = 1.29246971E-26 /* realmin(single) scale: an toan cho double 32-bit (C2000 COFF) */;
  absxk = fabs(x[0]);
  if (absxk > 1.29246971E-26 /* realmin(single) scale: an toan cho double 32-bit (C2000 COFF) */) {
    y = 1.0;
    scale = absxk;
  } else {
    t = absxk / 1.29246971E-26 /* realmin(single) scale: an toan cho double 32-bit (C2000 COFF) */;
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

/* End of code generation (norm.c) */

/*
 * File: diag.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

/* Include Files */
#include "diag.h"
#include <string.h>

/* Function Definitions */
/*
 * Arguments    : const double v[7]
 *                double d[49]
 * Return Type  : void
 */
void b_diag(const double v[7], double d[49])
{
  int j;
  memset(&d[0], 0, 49U * sizeof(double));
  for (j = 0; j < 7; j++) {
    d[j + 7 * j] = v[j];
  }
}

/*
 * Arguments    : const double v[6]
 *                double d[36]
 * Return Type  : void
 */
void c_diag(const double v[6], double d[36])
{
  int j;
  memset(&d[0], 0, 36U * sizeof(double));
  for (j = 0; j < 6; j++) {
    d[j + 6 * j] = v[j];
  }
}

/*
 * Arguments    : const double v[19]
 *                double d[361]
 * Return Type  : void
 */
void diag(const double v[19], double d[361])
{
  int j;
  memset(&d[0], 0, 361U * sizeof(double));
  for (j = 0; j < 19; j++) {
    d[j + 19 * j] = v[j];
  }
}

/*
 * File trailer for diag.c
 *
 * [EOF]
 */

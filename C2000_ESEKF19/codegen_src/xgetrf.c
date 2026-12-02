/*
 * File: xgetrf.c
 *
 * MATLAB Coder version            : 25.2
 * C/C++ source code generated on  : 01-Dec-2026 15:47:55
 */

/* Include Files */
#include "xgetrf.h"
#include <math.h>

/* Function Definitions */
/*
 * Arguments    : double A[36]
 *                int ipiv[6]
 * Return Type  : int
 */
int b_xgetrf(double A[36], int ipiv[6])
{
  int ijA;
  int info;
  int j;
  int k;
  for (k = 0; k < 6; k++) {
    ipiv[k] = k + 1;
  }
  info = 0;
  for (j = 0; j < 5; j++) {
    double smax;
    int a;
    int b;
    int i;
    int jA;
    int jj;
    int jp1j;
    int mmj;
    mmj = 4 - j;
    b = j * 7;
    jj = j * 7;
    jp1j = b + 2;
    jA = 7 - j;
    a = 0;
    smax = fabs(A[jj]);
    for (k = 2; k < jA; k++) {
      double s;
      s = fabs(A[(b + k) - 1]);
      if (s > smax) {
        a = k - 1;
        smax = s;
      }
    }
    if (A[jj + a] != 0.0) {
      if (a != 0) {
        jA = j + a;
        ipiv[j] = jA + 1;
        for (k = 0; k < 6; k++) {
          a = j + k * 6;
          smax = A[a];
          i = jA + k * 6;
          A[a] = A[i];
          A[i] = smax;
        }
      }
      jA = (jj - j) + 6;
      for (k = jp1j; k <= jA; k++) {
        A[k - 1] /= A[jj];
      }
    } else {
      info = j + 1;
    }
    jA = jj;
    for (k = 0; k <= mmj; k++) {
      smax = A[(b + k * 6) + 6];
      if (smax != 0.0) {
        a = jA + 8;
        i = (jA - j) + 12;
        for (ijA = a; ijA <= i; ijA++) {
          A[ijA - 1] += A[((jj + ijA) - jA) - 7] * -smax;
        }
      }
      jA += 6;
    }
  }
  if ((info == 0) && (A[35] == 0.0)) {
    info = 6;
  }
  return info;
}

/*
 * Arguments    : double A[49]
 *                int ipiv[7]
 * Return Type  : int
 */
int xgetrf(double A[49], int ipiv[7])
{
  int ijA;
  int info;
  int j;
  int k;
  for (k = 0; k < 7; k++) {
    ipiv[k] = k + 1;
  }
  info = 0;
  for (j = 0; j < 6; j++) {
    double smax;
    int a;
    int b;
    int i;
    int jA;
    int jp1j;
    int mmj;
    mmj = 5 - j;
    b = j << 3;
    jp1j = b + 2;
    jA = 8 - j;
    a = 0;
    smax = fabs(A[b]);
    for (k = 2; k < jA; k++) {
      double s;
      s = fabs(A[(b + k) - 1]);
      if (s > smax) {
        a = k - 1;
        smax = s;
      }
    }
    if (A[b + a] != 0.0) {
      if (a != 0) {
        jA = j + a;
        ipiv[j] = jA + 1;
        for (k = 0; k < 7; k++) {
          a = j + k * 7;
          smax = A[a];
          i = jA + k * 7;
          A[a] = A[i];
          A[i] = smax;
        }
      }
      jA = (b - j) + 7;
      for (k = jp1j; k <= jA; k++) {
        A[k - 1] /= A[b];
      }
    } else {
      info = j + 1;
    }
    jA = b;
    for (k = 0; k <= mmj; k++) {
      smax = A[(b + k * 7) + 7];
      if (smax != 0.0) {
        a = jA + 9;
        i = (jA - j) + 14;
        for (ijA = a; ijA <= i; ijA++) {
          A[ijA - 1] += A[((b + ijA) - jA) - 8] * -smax;
        }
      }
      jA += 7;
    }
  }
  if ((info == 0) && (A[48] == 0.0)) {
    info = 7;
  }
  return info;
}

/*
 * File trailer for xgetrf.c
 *
 * [EOF]
 */

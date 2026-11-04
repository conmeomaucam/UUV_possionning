/*
 * Trial License - for use to evaluate programs for possible purchase as
 * an end-user only.
 *
 * main.c
 *
 * Code generation for function 'main'
 *
 */

/*************************************************************************/
/* This automatically generated example C main file shows how to call    */
/* entry-point functions that MATLAB Coder generated. You must customize */
/* this file for your application. Do not modify this file directly.     */
/* Instead, make a copy of this file, modify it, and integrate it into   */
/* your development environment.                                         */
/*                                                                       */
/* This file initializes entry-point function arguments to a default     */
/* size and value before calling the entry-point functions. It does      */
/* not store or use any values returned from the entry-point functions.  */
/* If necessary, it does pre-allocate memory for returned values.        */
/* You can use this file as a starting point for a main function that    */
/* you can deploy in your application.                                   */
/*                                                                       */
/* After you copy the file, and before you deploy it, you must make the  */
/* following changes:                                                    */
/* * For variable-size function arguments, change the example sizes to   */
/* the sizes that your application requires.                             */
/* * Change the example values of function arguments to the values that  */
/* your application requires.                                            */
/* * If the entry-point functions return values, store these values or   */
/* otherwise use them as required by your application.                   */
/*                                                                       */
/*************************************************************************/

/* Include files */
#include "main.h"
#include "esekf19_align.h"
#include "esekf19_align_initialize.h"
#include "esekf19_align_terminate.h"
#include "esekf19_init.h"
#include "esekf19_step.h"
#include "gravity_fossen.h"
#include <string.h>

/* Function Declarations */
static void argInit_11x1_real_T(double result[11]);

static void argInit_19x19_real_T(double result[361]);

static void argInit_20x1_real_T(double result[20]);

static void argInit_23x1_real_T(double result[23]);

static void argInit_3x1_real_T(double result[3]);

static void argInit_4x1_real_T(double result[4]);

static void argInit_6x1_real_T(double result[6]);

static void argInit_7x1_real_T(double result[7]);

static void argInit_8x1_real_T(double result[8]);

static boolean_T argInit_boolean_T(void);

static double argInit_real_T(void);

/* Function Definitions */
static void argInit_11x1_real_T(double result[11])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 11; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_19x19_real_T(double result[361])
{
  int i;
  /* Loop over the array to initialize each element. */
  for (i = 0; i < 361; i++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[i] = argInit_real_T();
  }
}

static void argInit_20x1_real_T(double result[20])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 20; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_23x1_real_T(double result[23])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 23; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_3x1_real_T(double result[3])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 3; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_4x1_real_T(double result[4])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 4; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_6x1_real_T(double result[6])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 6; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_7x1_real_T(double result[7])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 7; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static void argInit_8x1_real_T(double result[8])
{
  int idx0;
  /* Loop over the array to initialize each element. */
  for (idx0 = 0; idx0 < 8; idx0++) {
    /* Set the value of the array element.
Change this value to the value that the application requires. */
    result[idx0] = argInit_real_T();
  }
}

static boolean_T argInit_boolean_T(void)
{
  return false;
}

static double argInit_real_T(void)
{
  return 0.0;
}

int main(int argc, char **argv)
{
  (void)argc;
  (void)argv;
  /* Initialize the application.
You do not need to do this more than one time. */
  esekf19_align_initialize();
  /* Invoke the entry-point functions.
You can call entry-point functions multiple times. */
  main_esekf19_align();
  main_esekf19_init();
  main_gravity_fossen();
  main_esekf19_step();
  /* Terminate the application.
You do not need to do this more than one time. */
  esekf19_align_terminate();
  return 0;
}

void main_esekf19_align(void)
{
  double P_init[361];
  double Q_init[361];
  double dv4[23];
  double state_init[20];
  double align_state[11];
  double dv5[8];
  double dv2[7];
  double dv[6];
  double dv3[4];
  double dv1[3];
  boolean_T is_done;
  /* Initialize function 'esekf19_align' input arguments. */
  /* Initialize function input argument 'align_state'. */
  /* Initialize function input argument 'imu_meas'. */
  /* Initialize function input argument 'mag_meas'. */
  /* Initialize function input argument 'gnss_meas'. */
  /* Initialize function input argument 'flags'. */
  /* Initialize function input argument 'cfg'. */
  /* Initialize function input argument 'noise_cfg'. */
  /* Call the entry-point 'esekf19_align'. */
  argInit_11x1_real_T(align_state);
  argInit_6x1_real_T(dv);
  argInit_3x1_real_T(dv1);
  argInit_7x1_real_T(dv2);
  argInit_4x1_real_T(dv3);
  argInit_23x1_real_T(dv4);
  argInit_8x1_real_T(dv5);
  esekf19_align(align_state, dv, dv1, dv2, argInit_real_T(), dv3, dv4, dv5,
                &is_done, state_init, P_init, Q_init);
}

void main_esekf19_init(void)
{
  double P[361];
  double Q[361];
  double x[20];
  double dv1[8];
  double dv[3];
  /* Initialize function 'esekf19_init' input arguments. */
  /* Initialize function input argument 'initial_rpy'. */
  /* Initialize function input argument 'noise_cfg'. */
  /* Call the entry-point 'esekf19_init'. */
  argInit_3x1_real_T(dv);
  argInit_8x1_real_T(dv1);
  esekf19_init(dv, argInit_real_T(), dv1, x, P, Q);
}

void main_esekf19_step(void)
{
  double covariance[361];
  double covariance_tmp[361];
  double dv2[23];
  double state[20];
  double dv[7];
  double dv1[4];
  double nis[4];
  double update_status[4];
  double gyro_meas_tmp[3];
  /* Initialize function 'esekf19_step' input arguments. */
  /* Initialize function input argument 'state'. */
  /* Initialize function input argument 'covariance'. */
  argInit_19x19_real_T(covariance_tmp);
  /* Initialize function input argument 'process_noise'. */
  /* Initialize function input argument 'gyro_meas'. */
  argInit_3x1_real_T(gyro_meas_tmp);
  /* Initialize function input argument 'accel_meas'. */
  /* Initialize function input argument 'gnss_meas'. */
  /* Initialize function input argument 'dvl_meas'. */
  /* Initialize function input argument 'measurement_flags'. */
  /* Initialize function input argument 'cfg'. */
  /* Initialize function input argument 'mag_meas'. */
  /* Call the entry-point 'esekf19_step'. */
  argInit_20x1_real_T(state);
  memcpy(&covariance[0], &covariance_tmp[0], 361U * sizeof(double));
  argInit_7x1_real_T(dv);
  argInit_4x1_real_T(dv1);
  argInit_23x1_real_T(dv2);
  esekf19_step(state, covariance, covariance_tmp, gyro_meas_tmp, gyro_meas_tmp,
               dv, argInit_real_T(), gyro_meas_tmp, dv1, dv2, gyro_meas_tmp,
               update_status, nis);
}

void main_gravity_fossen(void)
{
  double g_ned[3];
  double dg_dz;
  double g;
  double latitude_tmp;
  /* Initialize function 'gravity_fossen' input arguments. */
  latitude_tmp = argInit_real_T();
  /* Call the entry-point 'gravity_fossen'. */
  gravity_fossen(latitude_tmp, latitude_tmp, argInit_boolean_T(), &g, g_ned,
                 &dg_dz);
}

/* End of code generation (main.c) */

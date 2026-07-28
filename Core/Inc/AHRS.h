#ifndef __AHRS_H
#define __AHRS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"
#include <math.h>
#include "arm_math.h"
/*==========================
    EKF PARAMETERS
==========================*/

#define STATE_SIZE          4
#define MEASUREMENT_SIZE    3

/*==========================
    AHRS STRUCTURE
==========================*/

typedef struct
{
    /* Quaternion State */

    float q[4];

    /* Covariance Matrix */

    float P[STATE_SIZE][STATE_SIZE]; //How uncertain am I about my quaternion?

    /* Process Noise */

    float Q[STATE_SIZE][STATE_SIZE];

    /* Measurement Noise */

    float R[MEASUREMENT_SIZE][MEASUREMENT_SIZE];

    /* State Transition Matrix */

    float F[STATE_SIZE][STATE_SIZE];  //"How does the quaternion change after rotating?"

    /* Measurement Jacobian */

    float H[MEASUREMENT_SIZE][STATE_SIZE]; //since accelometer is non liner so for the proper cal this is wat we implemnt

    /* Kalman Gain */
    float K[STATE_SIZE][MEASUREMENT_SIZE]; //Its dimensions are 4 × 3 because it maps the 3 measurement errors into corrections for the 4 quaternion states.
 // If K becomes large, the filter follows the accelerometer more. If K becomes small, it relies more on the gyroscope prediction.

}AHRS_t;


/*==========================
    INITIALIZATION
==========================*/

void AHRS_Init(AHRS_t *ekf);


/*==========================
    EKF FUNCTIONS
==========================*/

void AHRS_Predict(AHRS_t *ekf,
                  float gx,
                  float gy,
                  float gz,
                  float dt);

void AHRS_Update(AHRS_t *ekf,
                 float ax,
                 float ay,
                 float az);


/*==========================
    OUTPUT
==========================*/

void AHRS_GetEuler(AHRS_t *ekf,
                   float *roll,
                   float *pitch,
                   float *yaw);


/*==========================
    INTERNAL FUNCTIONS
==========================*/

void Quaternion_Normalize(float q[4]);

void Quaternion_ToEuler(float q[4],
                        float *roll,
                        float *pitch,
                        float *yaw);

void Build_F(AHRS_t *ekf,
             float gx,
             float gy,
             float gz,
             float dt);

void Build_H(AHRS_t *ekf);

void Predict_Gravity(float q[4],
                     float g[3]);

void Normalize_Accel(float *ax,
                     float *ay,
                     float *az);


void Matrix4x4_Multiply(float A[4][4],
                        float B[4][4],
                        float C[4][4]);


void Matrix4x4_Transpose(float A[4][4],
                         float AT[4][4]);

#ifdef __cplusplus
}
#endif
#endif

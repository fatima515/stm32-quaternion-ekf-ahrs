#ifndef __MPU9250_H
#define __MPU9250_H

#include "main.h"
//#include "i2c.h"

/*=========================================================
                    MPU9250 Address
=========================================================*/

#define MPU9250_ADDR           (0x68<<1)

/*=========================================================
                    Registers
=========================================================*/

#define SMPLRT_DIV             0x19
#define CONFIG                 0x1A
#define GYRO_CONFIG            0x1B
#define ACCEL_CONFIG           0x1C
#define PWR_MGMT_1             0x6B
#define ACCEL_XOUT_H           0x3B
#define GYRO_XOUT_H            0x43

/*=========================================================
                    Scale Factors
=========================================================*/

/* Accelerometer ±4g */
#define ACCEL_SCALE            8192.0f

/* Gyroscope ±500 dps */
#define GYRO_SCALE             65.5f

/*=========================================================
                    IMU Structure
=========================================================*/

typedef struct
{
    float ax;
    float ay;
    float az;

    float gx;
    float gy;
    float gz;

}MPU9250_t;

/*=========================================================
                Gyroscope Bias
=========================================================*/

extern float GyroBiasX;
extern float GyroBiasY;
extern float GyroBiasZ;

/*=========================================================
                Function Prototypes
=========================================================*/

void MPU9250_Init(void);

void MPU9250_CalibrateGyro(void);

void MPU9250_Read(MPU9250_t *imu);

#endif

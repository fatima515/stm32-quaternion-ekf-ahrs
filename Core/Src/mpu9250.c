//#include "main.h"
#include "mpu9250.h"

extern I2C_HandleTypeDef hi2c1;

float GyroBiasX = 0.0f;
float GyroBiasY = 0.0f;
float GyroBiasZ = 0.0f;

static uint8_t Data[14];

/*=========================================================
                Initialize MPU9250
=========================================================*/
void MPU9250_Init(void)
{
    uint8_t temp;

    /* Wake up MPU9250 */
    temp = 0x00;
    HAL_I2C_Mem_Write(&hi2c1,
                      MPU9250_ADDR,
                      PWR_MGMT_1,
                      I2C_MEMADD_SIZE_8BIT,
                      &temp,
                      1,
                      HAL_MAX_DELAY);

    HAL_Delay(100);

    /* Sample Rate = 200 Hz */
    temp = 0x04;
    HAL_I2C_Mem_Write(&hi2c1,
                      MPU9250_ADDR,
                      SMPLRT_DIV,
                      I2C_MEMADD_SIZE_8BIT,
                      &temp,
                      1,
                      HAL_MAX_DELAY);

    /* Digital Low Pass Filter = 184 Hz */
    temp = 0x01;
    HAL_I2C_Mem_Write(&hi2c1,
                      MPU9250_ADDR,
                      CONFIG,
                      I2C_MEMADD_SIZE_8BIT,
                      &temp,
                      1,
                      HAL_MAX_DELAY);

    /* Gyroscope ±500 dps */
    temp = 0x08;
    HAL_I2C_Mem_Write(&hi2c1,
                      MPU9250_ADDR,
                      GYRO_CONFIG,
                      I2C_MEMADD_SIZE_8BIT,
                      &temp,
                      1,
                      HAL_MAX_DELAY);

    /* Accelerometer ±4g */
    temp = 0x08;
    HAL_I2C_Mem_Write(&hi2c1,
                      MPU9250_ADDR,
                      ACCEL_CONFIG,
                      I2C_MEMADD_SIZE_8BIT,
                      &temp,
                      1,
                      HAL_MAX_DELAY);
}

/*=========================================================
                Gyroscope Calibration
=========================================================*/
void MPU9250_CalibrateGyro(void)
{
    long sumX = 0;
    long sumY = 0;
    long sumZ = 0;

    uint8_t gyroData[6];

    for(int i = 0; i < 1000; i++)
    {
        HAL_I2C_Mem_Read(&hi2c1,
                         MPU9250_ADDR,
                         GYRO_XOUT_H,
                         I2C_MEMADD_SIZE_8BIT,
                         gyroData,
                         6,
                         HAL_MAX_DELAY);

        int16_t gx = (gyroData[0] << 8) | gyroData[1];
        int16_t gy = (gyroData[2] << 8) | gyroData[3];
        int16_t gz = (gyroData[4] << 8) | gyroData[5];

        sumX += gx;
        sumY += gy;
        sumZ += gz;

        HAL_Delay(5);
    }

    GyroBiasX = (float)sumX / 1000.0f;
    GyroBiasY = (float)sumY / 1000.0f;
    GyroBiasZ = (float)sumZ / 1000.0f;
}

/*=========================================================
                Read MPU9250
=========================================================*/
void MPU9250_Read(MPU9250_t *imu)
{
    HAL_I2C_Mem_Read(&hi2c1,
                     MPU9250_ADDR,
                     ACCEL_XOUT_H,
                     I2C_MEMADD_SIZE_8BIT,
                     Data,
                     14,
                     HAL_MAX_DELAY);

    int16_t AccX = (Data[0] << 8) | Data[1];
    int16_t AccY = (Data[2] << 8) | Data[3];
    int16_t AccZ = (Data[4] << 8) | Data[5];

    int16_t GyroX = (Data[8] << 8) | Data[9];
    int16_t GyroY = (Data[10] << 8) | Data[11];
    int16_t GyroZ = (Data[12] << 8) | Data[13];

    /* Accelerometer in g */
    imu->ax = (float)AccX / ACCEL_SCALE;
    imu->ay = (float)AccY / ACCEL_SCALE;
    imu->az = (float)AccZ / ACCEL_SCALE;

    /* Gyroscope in rad/sec */

    imu->gx = (((float)GyroX - GyroBiasX)
               / GYRO_SCALE)
               * 0.0174533f;


    imu->gy = (((float)GyroY - GyroBiasY)
               / GYRO_SCALE)
               * 0.0174533f;


    imu->gz = (((float)GyroZ - GyroBiasZ)
               / GYRO_SCALE)
               * 0.0174533f;
}
